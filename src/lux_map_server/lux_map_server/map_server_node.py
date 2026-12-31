import rclpy
from rclpy.node import Node

from lux_interfaces.msg import SystemStatus


class MapServerNode(Node):
    """Placeholder map server node stub."""

    def __init__(self) -> None:
        super().__init__('lux_map_server_node')
        status = SystemStatus()
        status.message = 'stub'
        self.get_logger().info(f'lux_map_server_node initialized ({status.message}).')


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
