import rclpy
from rclpy.node import Node


class ConfigurableNode(Node):

    def __init__(self):
        super().__init__('config_node')

        # Declare parameters
        self.declare_parameter('max_speed', 0.5)
        self.declare_parameter('threshold', 1.5)
        self.declare_parameter('robot_name', 'robot1')
        self.declare_parameter('publish_rate', 10.0)
        

        # Get parameters
        self.max_speed = self.get_parameter('max_speed').value
        self.threshold = self.get_parameter('threshold').value
        self.name = self.get_parameter('robot_name').value
        self.publish_rate = self.get_parameter('publish_rate').value

        # Log values
        self.get_logger().info(
            f'Started: {self.name} | '
            f'max={self.max_speed} | '
            f'thresh={self.threshold} | '
            f'rate={self.publish_rate}'
        )


def main(args=None):
    rclpy.init(args=args)

    node = ConfigurableNode()   # ✅ create instance
    rclpy.spin(node)

    rclpy.shutdown()