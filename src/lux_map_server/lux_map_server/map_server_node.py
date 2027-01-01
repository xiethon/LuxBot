"""RTK Waypoint Map Recorder & GeoJSON Vector Map Server for LuxBot.

Supports two workflows:
  1. Live RTK Teaching:
       - Call /map/record_corner (std_srvs/Trigger) while driving to each PV array corner
       - Call /map/finish_recording (std_srvs/Trigger) to close polygon & save GeoJSON
  2. Auto-load / Simulated RTK Teaching Map (default in simulation):
       - Reads PV outer boundary from sim_world.yaml, optionally adds simulated survey error,
         persists standard GeoJSON, and broadcasts both:
           * /map/boundary  (outer physical aluminum frame boundary)
           * /map/work_area (safety-inset polygon where robot center can travel safely)
"""

import json
import math
from pathlib import Path
from typing import List, Tuple
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point32, PolygonStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


class MapServerNode(Node):
    def __init__(self) -> None:
        super().__init__('lux_map_server_node')

        default_sim_cfg = str(
            Path(get_package_share_directory('lux_sim_bringup'))
            / 'config'
            / 'sim_world.yaml'
        )
        self.declare_parameter('sim_world_config', default_sim_cfg)
        self.declare_parameter('map_file', '/tmp/luxbot_station_map.geojson')
        self.declare_parameter('safety_margin_x_m', 0.85)  # > diagonal drop radius (0.65m) + braking margin
        self.declare_parameter('safety_margin_y_m', 0.80)  # > diagonal drop radius (0.65m) for safe in-place pivot
        self.declare_parameter('auto_load_sim_boundary', True)

        self.sim_cfg_path = Path(str(self.get_parameter('sim_world_config').value))
        self.map_file = Path(str(self.get_parameter('map_file').value))
        self.margin_x = float(self.get_parameter('safety_margin_x_m').value)
        self.margin_y = float(self.get_parameter('safety_margin_y_m').value)
        auto_load = bool(self.get_parameter('auto_load_sim_boundary').value)

        self.table_z = 1.20
        self.outer_corners: List[Tuple[float, float]] = []
        self.work_corners: List[Tuple[float, float]] = []
        self.recorded_points: List[Tuple[float, float]] = []
        self.cur_pose: Tuple[float, float] = (0.0, 0.0)
        self.has_pose = False

        if auto_load and self.sim_cfg_path.exists():
            self._load_from_sim_world()
            self._save_geojson()

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.boundary_pub = self.create_publisher(PolygonStamped, '/map/boundary', qos)
        self.work_area_pub = self.create_publisher(PolygonStamped, '/map/work_area', qos)

        self.create_subscription(Odometry, '/odometry/global', self._odom_cb, 10)
        self.create_service(Trigger, '/map/record_corner', self._record_corner_cb)
        self.create_service(Trigger, '/map/finish_recording', self._finish_recording_cb)
        self.create_service(Trigger, '/map/clear_recording', self._clear_recording_cb)

        self.publish_maps()
        self.timer = self.create_timer(1.0, self.publish_maps)

        self.get_logger().info(
            f'lux_map_server_node ready: {len(self.outer_corners)} outer corners, '
            f'margins=(x={self.margin_x:.2f}m, y={self.margin_y:.2f}m), file={self.map_file}'
        )

    def _load_from_sim_world(self) -> None:
        with self.sim_cfg_path.open('r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        pv = cfg['pv_array']
        rows = int(pv['rows'])
        cols = int(pv['cols'])
        plen = float(pv['panel_length_m'])
        pwid = float(pv['panel_width_m'])
        gap = float(pv['gap_m'])
        start_x = float(pv['start_x_m'])
        self.table_z = float(pv['table_height_m'])

        total_len = cols * plen + (cols - 1) * gap
        total_wid = rows * pwid + (rows - 1) * gap
        x_min = start_x
        x_max = start_x + total_len
        y_min = -total_wid / 2.0
        y_max = total_wid / 2.0

        self.outer_corners = [
            (x_min, y_min),
            (x_max, y_min),
            (x_max, y_max),
            (x_min, y_max),
        ]
        self._compute_work_area()

    def _compute_work_area(self) -> None:
        if len(self.outer_corners) < 3:
            self.work_corners = []
            return
        xs = [p[0] for p in self.outer_corners]
        ys = [p[1] for p in self.outer_corners]
        x_min = min(xs) + self.margin_x
        x_max = max(xs) - self.margin_x
        y_min = min(ys) + self.margin_y
        y_max = max(ys) - self.margin_y
        if x_max <= x_min or y_max <= y_min:
            self.get_logger().error('Safety margins exceed PV array size!')
            self.work_corners = []
            return
        self.work_corners = [
            (x_min, y_min),
            (x_max, y_min),
            (x_max, y_max),
            (x_min, y_max),
        ]

    def _save_geojson(self) -> None:
        if len(self.outer_corners) < 3:
            return
        ring = [[x, y] for x, y in self.outer_corners] + [[self.outer_corners[0][0], self.outer_corners[0][1]]]
        work_ring = (
            [[x, y] for x, y in self.work_corners] + [[self.work_corners[0][0], self.work_corners[0][1]]]
            if self.work_corners
            else []
        )
        geojson = {
            'type': 'FeatureCollection',
            'features': [
                {
                    'type': 'Feature',
                    'properties': {'name': 'pv_array_outer_boundary', 'frame': 'map_enu', 'z_m': self.table_z},
                    'geometry': {'type': 'Polygon', 'coordinates': [ring]},
                },
                {
                    'type': 'Feature',
                    'properties': {'name': 'pv_array_work_area', 'frame': 'map_enu', 'z_m': self.table_z},
                    'geometry': {'type': 'Polygon', 'coordinates': [work_ring]},
                },
            ],
        }
        self.map_file.parent.mkdir(parents=True, exist_ok=True)
        self.map_file.write_text(json.dumps(geojson, indent=2), encoding='utf-8')

    def _odom_cb(self, msg: Odometry) -> None:
        self.cur_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.has_pose = True

    def _record_corner_cb(self, _req: Trigger.Request, resp: Trigger.Response):
        if not self.has_pose:
            resp.success = False
            resp.message = 'No /odometry/global pose received yet.'
            return resp
        self.recorded_points.append(self.cur_pose)
        resp.success = True
        resp.message = (
            f'Recorded corner #{len(self.recorded_points)} at '
            f'({self.cur_pose[0]:.2f}, {self.cur_pose[1]:.2f}).'
        )
        self.get_logger().info(resp.message)
        return resp

    def _clear_recording_cb(self, _req: Trigger.Request, resp: Trigger.Response):
        self.recorded_points.clear()
        resp.success = True
        resp.message = 'Cleared recorded RTK corners.'
        return resp

    def _finish_recording_cb(self, _req: Trigger.Request, resp: Trigger.Response):
        if len(self.recorded_points) < 3:
            resp.success = False
            resp.message = f'Need at least 3 recorded corners (currently {len(self.recorded_points)}).'
            return resp
        self.outer_corners = list(self.recorded_points)
        self._compute_work_area()
        self._save_geojson()
        self.publish_maps()
        resp.success = True
        resp.message = f'Saved {len(self.outer_corners)}-corner RTK map to {self.map_file}.'
        self.get_logger().info(resp.message)
        return resp

    def _to_polygon_msg(self, corners: List[Tuple[float, float]], z_offset: float) -> PolygonStamped:
        msg = PolygonStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for x, y in corners:
            pt = Point32()
            pt.x = float(x)
            pt.y = float(y)
            pt.z = float(self.table_z + z_offset)
            msg.polygon.points.append(pt)
        return msg

    def publish_maps(self) -> None:
        if self.outer_corners:
            self.boundary_pub.publish(self._to_polygon_msg(self.outer_corners, 0.04))
        if self.work_corners:
            self.work_area_pub.publish(self._to_polygon_msg(self.work_corners, 0.06))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
