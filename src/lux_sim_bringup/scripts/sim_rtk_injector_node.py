#!/usr/bin/env python3
"""Simulated Dual-Antenna RTK Conditioner, Heading Solver & Fault Injector.

Why this node exists:
  1. Gazebo Harmonic's NavSat plugin publishes zero position_covariance, which breaks
     robot_localization / navsat_transform_node. This node populates realistic covariances.
  2. Computes true-north / ENU dual-antenna heading from main (front) and aux (rear) antennas
     without relying on a magnetometer (unusable near steel PV frames and DC cables).
  3. Provides /sim/set_rtk_mode service to inject FIXED / FLOAT / SINGLE / LOST faults at runtime.
"""

import math
import random
from typing import Optional

from lux_interfaces.msg import GnssHeading
from lux_interfaces.srv import SetRtkFaultMode
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus

WGS84_A = 6378137.0
WGS84_E2 = 0.00669437999014


def wgs84_radii(lat_rad: float):
    sin_lat = math.sin(lat_rad)
    denom = math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    rn = WGS84_A / denom
    rm = WGS84_A * (1.0 - WGS84_E2) / (denom ** 3)
    return rm, rn

MODE_SPECS = {
    'FIXED':  (GnssHeading.MODE_FIXED,  NavSatStatus.STATUS_GBAS_FIX, 0.015, 0.025, 0.015),
    'FLOAT':  (GnssHeading.MODE_FLOAT,  NavSatStatus.STATUS_SBAS_FIX, 0.300, 0.450, 0.150),
    'SINGLE': (GnssHeading.MODE_SINGLE, NavSatStatus.STATUS_FIX,      1.500, 2.500, 0.500),
    'LOST':   (GnssHeading.MODE_LOST,   NavSatStatus.STATUS_NO_FIX,   99.0,  99.0,  3.140),
}


class SimRtkInjectorNode(Node):
    def __init__(self) -> None:
        super().__init__('sim_rtk_injector_node')

        self.declare_parameter('initial_mode', 'FIXED')
        mode_name = str(self.get_parameter('initial_mode').value).upper()
        if mode_name not in MODE_SPECS:
            mode_name = 'FIXED'

        self.mode_name = mode_name
        self.custom_noise_m = 0.0

        # Slowly drifting bias for realistic FLOAT / SINGLE degradation
        self.drift_e_m = 0.0
        self.drift_n_m = 0.0

        self.last_main_raw: Optional[NavSatFix] = None
        self.last_aux_raw: Optional[NavSatFix] = None

        self.create_subscription(
            NavSatFix, '/gnss/main/fix_raw', self._main_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            NavSatFix, '/gnss/aux/fix_raw', self._aux_cb, qos_profile_sensor_data
        )

        self.main_pub = self.create_publisher(NavSatFix, '/gnss/main/fix', 10)
        self.aux_pub = self.create_publisher(NavSatFix, '/gnss/aux/fix', 10)
        self.heading_pub = self.create_publisher(GnssHeading, '/gnss/heading', 10)

        self.create_service(SetRtkFaultMode, '/sim/set_rtk_mode', self._set_mode_cb)

        self.get_logger().info(
            f'sim_rtk_injector_node active (mode={self.mode_name}). '
            'Call /sim/set_rtk_mode with FIXED|FLOAT|SINGLE|LOST to inject faults.'
        )

    def _set_mode_cb(self, req: SetRtkFaultMode.Request, resp: SetRtkFaultMode.Response):
        target = req.mode.strip().upper()
        if target not in MODE_SPECS:
            resp.success = False
            resp.message = f'Unknown mode "{req.mode}". Use FIXED, FLOAT, SINGLE, or LOST.'
            return resp

        self.mode_name = target
        self.custom_noise_m = float(req.extra_noise_m) if req.extra_noise_m > 0.0 else 0.0
        if target == 'FIXED':
            self.drift_e_m = 0.0
            self.drift_n_m = 0.0
        resp.success = True
        resp.message = f'RTK simulation mode switched to {self.mode_name}.'
        self.get_logger().warn(f'[RTK INJECTOR] {resp.message}')
        return resp

    def _condition_fix(self, raw: NavSatFix, apply_extra_noise: bool) -> NavSatFix:
        _, nav_status, default_xy, default_z, _ = MODE_SPECS[self.mode_name]
        sigma_xy = self.custom_noise_m if self.custom_noise_m > 0.0 else default_xy
        sigma_z = default_z

        out = NavSatFix()
        out.header = raw.header
        out.status.status = nav_status
        out.status.service = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_COMPASS

        if self.mode_name == 'LOST':
            out.latitude = float('nan')
            out.longitude = float('nan')
            out.altitude = float('nan')
            out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            return out

        lat_rad = math.radians(raw.latitude)
        rm, rn = wgs84_radii(lat_rad)
        de, dn, du = 0.0, 0.0, 0.0
        if apply_extra_noise:
            if self.mode_name == 'FIXED':
                # Realistic RTK-FIXED centimeter-level white noise
                de = random.gauss(0.0, sigma_xy)
                dn = random.gauss(0.0, sigma_xy)
                du = random.gauss(0.0, sigma_z)
            elif self.mode_name in ('FLOAT', 'SINGLE'):
                # Correlated random walk + white noise
                step = 0.04 if self.mode_name == 'FLOAT' else 0.25
                self.drift_e_m = max(-sigma_xy * 2.0, min(sigma_xy * 2.0, self.drift_e_m + random.gauss(0.0, step)))
                self.drift_n_m = max(-sigma_xy * 2.0, min(sigma_xy * 2.0, self.drift_n_m + random.gauss(0.0, step)))
                de = self.drift_e_m + random.gauss(0.0, sigma_xy * 0.35)
                dn = self.drift_n_m + random.gauss(0.0, sigma_xy * 0.35)
                du = random.gauss(0.0, sigma_z * 0.5)

        out.latitude = raw.latitude + math.degrees(dn / rm)
        out.longitude = raw.longitude + math.degrees(de / (rn * max(0.1, math.cos(lat_rad))))
        out.altitude = raw.altitude + du

        var_xy = sigma_xy * sigma_xy
        var_z = sigma_z * sigma_z
        out.position_covariance = [
            var_xy, 0.0, 0.0,
            0.0, var_xy, 0.0,
            0.0, 0.0, var_z,
        ]
        out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return out

    def _main_cb(self, msg: NavSatFix) -> None:
        self.last_main_raw = msg
        cond = self._condition_fix(msg, apply_extra_noise=True)
        self.main_pub.publish(cond)
        self._publish_heading(msg.header.stamp)

    def _aux_cb(self, msg: NavSatFix) -> None:
        self.last_aux_raw = msg
        cond = self._condition_fix(msg, apply_extra_noise=False)
        self.aux_pub.publish(cond)

    def _publish_heading(self, stamp) -> None:
        rtk_mode, _, _, _, heading_std = MODE_SPECS[self.mode_name]
        h = GnssHeading()
        h.header.stamp = stamp
        h.header.frame_id = 'map'
        h.rtk_mode = rtk_mode
        h.heading_std_rad = float(heading_std)

        if self.mode_name in ('LOST', 'SINGLE') or self.last_main_raw is None or self.last_aux_raw is None:
            h.heading_valid = False
            h.heading_enu_rad = 0.0
            h.baseline_m = 0.0
            self.heading_pub.publish(h)
            return

        # Compute local ENU vector from aux (rear) -> main (front) using WGS84 radii
        lat_ref = math.radians(self.last_aux_raw.latitude)
        rm, rn = wgs84_radii(lat_ref)
        d_north = math.radians(self.last_main_raw.latitude - self.last_aux_raw.latitude) * rm
        d_east = (
            math.radians(self.last_main_raw.longitude - self.last_aux_raw.longitude)
            * rn
            * math.cos(lat_ref)
        )
        baseline = math.hypot(d_east, d_north)

        if baseline < 0.20:
            h.heading_valid = False
            h.baseline_m = float(baseline)
        else:
            raw_yaw = math.atan2(d_north, d_east)
            noisy_yaw = raw_yaw + random.gauss(0.0, heading_std)
            # Wrap to [-pi, pi]
            h.heading_enu_rad = float(math.atan2(math.sin(noisy_yaw), math.cos(noisy_yaw)))
            h.heading_valid = True
            h.baseline_m = float(baseline)

        self.heading_pub.publish(h)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimRtkInjectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
