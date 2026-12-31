import rclpy
from rclpy.node import Node

from lux_interfaces.msg import SystemStatus


class PerceptionNode(Node):
    """Placeholder vision perception node stub."""

    def __init__(self) -> None:
        super().__init__('lux_perception_node')
        status = SystemStatus()
        status.message = 'stub'
        self.get_logger().info(f'lux_perception_node initialized ({status.message}).')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
