#!/usr/bin/env python3
"""Simulated hardware-independent Safety MCU node for LuxBot.

Mirrors the real safety MCU contract:
  - Subscribes to upper-level velocity commands (/cmd_vel_nav)
  - Monitors 4-corner 5x5 2D ToF drop sensors (/drop/{fl,fr,rl,rr}/points) and /imu/data
  - Publishes safe vetted commands to chassis (/cmd_vel) at 50 Hz (<= 20 ms E-stop latency)
  - Publishes hardware safety diagnostics on /safety/status at 20 Hz

Safety interlock rules:
  - Fail-safe startup: stay locked (WAIT_SENSORS) until all 4 drop ToF sensors deliver valid data
  - If FL or FR drop sensor > drop_trigger_m -> block forward motion (v > 0), allow slow reverse escape
  - If RL or RR drop sensor > drop_trigger_m -> block reverse motion (v < 0), allow slow forward escape
  - If both ends blocked or tilt > max_tilt_deg -> full E-stop (v = 0, w = 0)
  - If upper command stream times out (> watchdog_timeout_s) -> stop cleanly
"""

import math
import struct
from typing import Dict

from geometry_msgs.msg import Twist
from lux_interfaces.msg import SafetyStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2


class SimSafetyMcuNode(Node):
    def __init__(self) -> None:
        super().__init__('sim_safety_mcu_node')

        self.declare_parameter('drop_trigger_m', 0.25)
        self.declare_parameter('drop_clear_m', 0.21)
        self.declare_parameter('clear_confirm_cycles', 10)  # 10 cycles @ 50Hz = 0.20s stable clear
        self.declare_parameter('max_tilt_deg', 30.0)
        self.declare_parameter('watchdog_timeout_s', 0.6)
        self.declare_parameter('escape_speed_mps', 0.18)
        self.declare_parameter('max_linear_mps', 0.45)
        self.declare_parameter('max_angular_rps', 0.80)

        self.drop_trigger_m = float(self.get_parameter('drop_trigger_m').value)
        self.drop_clear_m = float(self.get_parameter('drop_clear_m').value)
        self.clear_confirm_cycles = int(self.get_parameter('clear_confirm_cycles').value)
        self.max_tilt_deg = float(self.get_parameter('max_tilt_deg').value)
        self.watchdog_timeout_s = float(self.get_parameter('watchdog_timeout_s').value)
        self.escape_speed_mps = float(self.get_parameter('escape_speed_mps').value)
        self.max_linear_mps = float(self.get_parameter('max_linear_mps').value)
        self.max_angular_rps = float(self.get_parameter('max_angular_rps').value)

        # Latest sensor states (initialize conservatively to safe nominal 0.18 m until first scan arrives)
        self.drop_ranges: Dict[str, float] = {'fl': 0.18, 'fr': 0.18, 'rl': 0.18, 'rr': 0.18}
        self.drop_received: Dict[str, bool] = {'fl': False, 'fr': False, 'rl': False, 'rr': False}
        self.drop_latched: Dict[str, bool] = {'fl': False, 'fr': False, 'rl': False, 'rr': False}
        self.clear_counters: Dict[str, int] = {'fl': 0, 'fr': 0, 'rl': 0, 'rr': 0}
        self.roll_deg = 0.0
        self.pitch_deg = 0.0

        self.latest_cmd = Twist()
        self.last_cmd_time_ns = 0
        self.prev_reason = 'WAIT_SENSORS'
        self.latest_status: SafetyStatus = SafetyStatus()

        # Subscriptions
        self.create_subscription(Twist, '/cmd_vel_nav', self._cmd_cb, 10)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, qos_profile_sensor_data)
        for corner in ('fl', 'fr', 'rl', 'rr'):
            self.create_subscription(
                PointCloud2,
                f'/drop/{corner}/points',
                lambda msg, c=corner: self._drop_pc_cb(msg, c),
                qos_profile_sensor_data,
            )

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(SafetyStatus, '/safety/status', 10)

        # 50 Hz hard-safety control loop (20 ms response) + 20 Hz status telemetry
        self.ctrl_timer = self.create_timer(0.02, self._control_loop)
        self.status_timer = self.create_timer(0.05, self._publish_status)

        self.get_logger().info(
            f'sim_safety_mcu_node active: trigger={self.drop_trigger_m:.2f}m, '
            f'clear={self.drop_clear_m:.2f}m, watchdog={self.watchdog_timeout_s:.2f}s '
            '(sub=/cmd_vel_nav -> pub=/cmd_vel).'
        )

    def _cmd_cb(self, msg: Twist) -> None:
        self.latest_cmd = msg
        self.last_cmd_time_ns = self.get_clock().now().nanoseconds

    def _drop_pc_cb(self, msg: PointCloud2, corner: str) -> None:
        # 5x5 2D multi-zone ToF: take minimum finite range across all 25 rays so 4 cm panel gaps
        # can NEVER false-trigger regardless of robot yaw angle (0~360 deg).
        offsets = {f.name: f.offset for f in msg.fields}
        if 'x' not in offsets or 'y' not in offsets or 'z' not in offsets:
            return
        ox, oy, oz = offsets['x'], offsets['y'], offsets['z']
        step = msg.point_step
        data = msg.data
        n_pts = msg.width * msg.height
        fmt = '>f' if msg.is_bigendian else '<f'

        min_r = 3.0
        found = False
        for i in range(n_pts):
            base = i * step
            x = struct.unpack_from(fmt, data, base + ox)[0]
            y = struct.unpack_from(fmt, data, base + oy)[0]
            z = struct.unpack_from(fmt, data, base + oz)[0]
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                r = math.sqrt(x * x + y * y + z * z)
                if r >= 0.05:
                    if r < min_r:
                        min_r = r
                    found = True

        self.drop_ranges[corner] = min_r if found else 3.0
        self.drop_received[corner] = True

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        # Roll (X-axis) and Pitch (Y-axis) from quaternion
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        self.roll_deg = math.degrees(roll)
        self.pitch_deg = math.degrees(pitch)

    def _evaluate_safety(self) -> SafetyStatus:
        now_ns = self.get_clock().now().nanoseconds
        st = SafetyStatus()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = 'base_footprint'

        # Update hysteresis latch per corner so sensor bounce never prematurely unlocks brakes
        for c in ('fl', 'fr', 'rl', 'rr'):
            r = self.drop_ranges[c]
            if r > self.drop_trigger_m:
                self.drop_latched[c] = True
                self.clear_counters[c] = 0
            elif self.drop_latched[c]:
                if r < self.drop_clear_m:
                    self.clear_counters[c] += 1
                    if self.clear_counters[c] >= self.clear_confirm_cycles:
                        self.drop_latched[c] = False
                        self.clear_counters[c] = 0
                else:
                    self.clear_counters[c] = 0

        st.drop_fl_triggered = self.drop_latched['fl']
        st.drop_fr_triggered = self.drop_latched['fr']
        st.drop_rl_triggered = self.drop_latched['rl']
        st.drop_rr_triggered = self.drop_latched['rr']

        st.front_blocked = st.drop_fl_triggered or st.drop_fr_triggered
        st.rear_blocked = st.drop_rl_triggered or st.drop_rr_triggered
        st.tilt_overlimit = (
            abs(self.roll_deg) > self.max_tilt_deg or abs(self.pitch_deg) > self.max_tilt_deg
        )

        if self.last_cmd_time_ns == 0:
            st.watchdog_timeout = True
        else:
            dt_s = (now_ns - self.last_cmd_time_ns) * 1e-9
            st.watchdog_timeout = dt_s > self.watchdog_timeout_s

        vals = list(self.drop_ranges.values())
        st.drop_fl_m = float(self.drop_ranges['fl'])
        st.drop_fr_m = float(self.drop_ranges['fr'])
        st.drop_rl_m = float(self.drop_ranges['rl'])
        st.drop_rr_m = float(self.drop_ranges['rr'])
        st.min_drop_range_m = float(min(vals))
        st.max_drop_range_m = float(max(vals))
        st.pitch_deg = float(self.pitch_deg)
        st.roll_deg = float(self.roll_deg)

        sensors_ready = all(self.drop_received.values())

        reasons = []
        if not sensors_ready:
            reasons.append('WAIT_SENSORS')
        if st.tilt_overlimit:
            reasons.append('TILT_OVERLIMIT')
        if st.front_blocked:
            reasons.append('FRONT_DROPOFF')
        if st.rear_blocked:
            reasons.append('REAR_DROPOFF')
        st.estop_active = bool(reasons)
        st.reason = '+'.join(reasons) if reasons else 'OK'
        return st

    def _control_loop(self) -> None:
        st = self._evaluate_safety()
        self.latest_status = st

        if st.reason != self.prev_reason:
            if st.estop_active:
                self.get_logger().warn(
                    f'[SAFETY INTERLOCK] {st.reason} '
                    f'(fl={self.drop_ranges["fl"]:.2f}, fr={self.drop_ranges["fr"]:.2f}, '
                    f'rl={self.drop_ranges["rl"]:.2f}, rr={self.drop_ranges["rr"]:.2f} m)'
                )
            else:
                self.get_logger().info('[SAFETY CLEAR] All 4 drop ToF sensors online and on panel surface.')
            self.prev_reason = st.reason

        out = Twist()
        if st.watchdog_timeout or st.tilt_overlimit or not all(self.drop_received.values()):
            # Fail-safe zero output until all drop sensors report in, or on watchdog/tilt fault
            self.cmd_pub.publish(out)
            return

        v = max(-self.max_linear_mps, min(self.max_linear_mps, self.latest_cmd.linear.x))
        w = max(-self.max_angular_rps, min(self.max_angular_rps, self.latest_cmd.angular.z))

        if st.front_blocked and st.rear_blocked:
            v, w = 0.0, 0.0
        elif st.front_blocked:
            # Front edge detected: hard-block forward motion & pivot-in-place, allow slow reverse escape
            if v >= 0.0:
                v, w = 0.0, 0.0
            else:
                v = max(-self.escape_speed_mps, v)
                w = max(-0.25, min(0.25, w))
        elif st.rear_blocked:
            # Rear edge detected: hard-block reverse motion & pivot-in-place, allow slow forward escape
            if v <= 0.0:
                v, w = 0.0, 0.0
            else:
                v = min(self.escape_speed_mps, v)
                w = max(-0.25, min(0.25, w))

        out.linear.x = float(v)
        out.angular.z = float(w)
        self.cmd_pub.publish(out)

    def _publish_status(self) -> None:
        if self.latest_status.reason:
            self.status_pub.publish(self.latest_status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimSafetyMcuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
