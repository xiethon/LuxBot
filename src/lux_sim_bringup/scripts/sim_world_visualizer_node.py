#!/usr/bin/env python3
"""Publish PV array geometry as ROS 2 MarkerArray for Foxglove 3D visualization.

Reads the exact same sim_world.yaml used to generate Gazebo's solar_farm.sdf,
guaranteeing 0-offset alignment between Gazebo physics and Foxglove 3D display.
"""

import math
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


class SimWorldVisualizerNode(Node):
    def __init__(self) -> None:
        super().__init__('sim_world_visualizer_node')

        default_cfg = str(
            Path(get_package_share_directory('lux_sim_bringup'))
            / 'config'
            / 'sim_world.yaml'
        )
        self.declare_parameter('config_file', default_cfg)
        cfg_path = Path(self.get_parameter('config_file').get_parameter_value().string_value)

        with cfg_path.open('r', encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(MarkerArray, '/sim/world_markers', qos)
        self.markers = self._build_markers()

        # Publish immediately and refresh at 1 Hz so late-connecting Foxglove clients always see it
        self.publish_markers()
        self.timer = self.create_timer(1.0, self.publish_markers)
        self.get_logger().info(
            f'Publishing {len(self.markers.markers)} PV markers from {cfg_path.name} '
            f'(tilt_deg={self.cfg["pv_array"]["tilt_deg"]}).'
        )

    def _build_markers(self) -> MarkerArray:
        pv = self.cfg['pv_array']
        obstacles = self.cfg.get('obstacles', [])

        rows = int(pv['rows'])
        cols = int(pv['cols'])
        plen = float(pv['panel_length_m'])
        pwid = float(pv['panel_width_m'])
        pthick = float(pv['panel_thickness_m'])
        border = float(pv['frame_border_m'])
        gap = float(pv['gap_m'])
        z_top = float(pv['table_height_m'])
        start_x = float(pv['start_x_m'])
        tilt_rad = math.radians(float(pv['tilt_deg']))

        total_len = cols * plen + (cols - 1) * gap
        total_wid = rows * pwid + (rows - 1) * gap
        center_x = start_x + total_len / 2.0
        center_z = z_top - pthick / 2.0

        qx = math.sin(tilt_rad / 2.0)
        qw = math.cos(tilt_rad / 2.0)

        arr = MarkerArray()
        mid = 0

        def make_box(ns: str, x: float, y: float, z: float, sx: float, sy: float, sz: float, rgba):
            nonlocal mid
            m = Marker()
            m.header.frame_id = 'map'
            m.ns = ns
            m.id = mid
            mid += 1
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = z
            m.pose.orientation.x = qx
            m.pose.orientation.w = qw
            m.scale.x = sx
            m.scale.y = sy
            m.scale.z = sz
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        # Individual panels: non-overlapping silver frame base + dark-blue solar glass top (prevents Z-fighting)
        frame_thick = pthick * 0.70          # bottom 70% (28 mm)
        glass_thick = pthick - frame_thick   # top 30% (12 mm), flush with physical z_top
        frame_z_off = -glass_thick / 2.0
        glass_z_off = frame_thick / 2.0

        for r in range(rows):
            for c in range(cols):
                lx = -total_len / 2.0 + plen / 2.0 + c * (plen + gap)
                ly = -total_wid / 2.0 + pwid / 2.0 + r * (pwid + gap)
                wx = center_x + lx
                wy = ly * math.cos(tilt_rad)
                wz = center_z + ly * math.sin(tilt_rad)

                # Outer silver aluminum frame (sits cleanly underneath glass, zero coplanar overlap)
                arr.markers.append(
                    make_box(
                        'pv_frames',
                        wx,
                        wy,
                        wz + frame_z_off,
                        plen,
                        pwid,
                        frame_thick,
                        (0.82, 0.85, 0.88, 1.0),
                    )
                )
                # Inner dark-blue glass (12 mm proud above frame top face -> zero Z-fighting at any distance)
                arr.markers.append(
                    make_box(
                        'pv_glass',
                        wx,
                        wy,
                        wz + glass_z_off,
                        plen - 2.0 * border,
                        pwid - 2.0 * border,
                        glass_thick,
                        (0.07, 0.18, 0.45, 1.0),
                    )
                )

        # Support pillars evenly spaced along the array length
        pillar_h = max(0.2, z_top - pthick)
        num_pillar_cols = max(3, int(total_len // 10.0) + 1)
        x_start_p = start_x + 1.0
        x_end_p = start_x + total_len - 1.0
        pillar_xs = [
            x_start_p + i * (x_end_p - x_start_p) / (num_pillar_cols - 1)
            for i in range(num_pillar_cols)
        ]
        for px in pillar_xs:
            for py in [-total_wid * 0.35, total_wid * 0.35]:
                m = Marker()
                m.header.frame_id = 'map'
                m.ns = 'pv_pillars'
                m.id = mid
                mid += 1
                m.type = Marker.CYLINDER
                m.action = Marker.ADD
                m.pose.position.x = px
                m.pose.position.y = py
                m.pose.position.z = pillar_h / 2.0
                m.pose.orientation.w = 1.0
                m.scale.x = 0.16
                m.scale.y = 0.16
                m.scale.z = pillar_h
                m.color.r, m.color.g, m.color.b, m.color.a = (0.40, 0.43, 0.47, 1.0)
                arr.markers.append(m)

        # Surface obstacles
        for obs in obstacles:
            ox, oy = float(obs['x']), float(obs['y'])
            sx, sy, sz = [float(v) for v in obs['size']]
            m = make_box(
                'pv_obstacles',
                ox,
                oy,
                z_top + sz / 2.0,
                sx,
                sy,
                sz,
                (0.90, 0.50, 0.12, 1.0),
            )
            m.pose.orientation.x = 0.0
            m.pose.orientation.w = 1.0
            arr.markers.append(m)

        # Row label text (placed off to the side so it never overlaps the robot)
        txt = Marker()
        txt.header.frame_id = 'map'
        txt.ns = 'pv_labels'
        txt.id = mid
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = start_x - 1.8
        txt.pose.position.y = -total_wid / 2.0 - 0.8
        txt.pose.position.z = z_top + 0.6
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.45
        txt.color.r, txt.color.g, txt.color.b, txt.color.a = (1.0, 1.0, 1.0, 0.95)
        txt.text = f'PV_ROW_01 ({cols}x{rows}, tilt={pv["tilt_deg"]}deg)'
        arr.markers.append(txt)

        return arr

    def publish_markers(self) -> None:
        now = self.get_clock().now().to_msg()
        for m in self.markers.markers:
            m.header.stamp = now
        self.pub.publish(self.markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimWorldVisualizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
