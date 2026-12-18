import rclpy
from rclpy.node import Node
from my_interfaces.msg import RobotStatus
from std_msgs.msg import Header


class StatusPublisher(Node):

    def __init__(self):
        super().__init__('status_pub')

        # Create publisher
        self.pub = self.create_publisher(
            RobotStatus,
            '/robot/status',
            10
        )

        # Create timer
        self.timer = self.create_timer(
            1.0,
            self.publish_status
        )

    def publish_status(self):
        msg = RobotStatus()

        # Fill header
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        # Fill message fields
        msg.robot_name = 'Shehu-Bot'
        msg.robot_id = 1
        msg.linear_velocity = 0.5
        msg.angular_velocity = 0.0
        msg.is_moving = True
        msg.battery_percentage = 82.5
        msg.status_message = 'Navigating'

        msg.error_code = RobotStatus.STATUS_OK

        # Publish
        self.pub.publish(msg)

        # Log
        self.get_logger().info(
            f'Published: {msg.status_message} | batt={msg.battery_percentage}%'
        )


def main(args=None):
    rclpy.init(args=args)

    node = StatusPublisher()
    rclpy.spin(node)

    rclpy.shutdown()