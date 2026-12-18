import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

class BatteryServer(Node):

    def __init__(self):
        super().__init__('battery_server')

        self.battery = 75.0  # Example battery level

        self.srv = self.create_service(
            Trigger,
            '/battery_status',
            self.handle_check
        )

        self.get_logger().info(
            'Battery Server is ready. Call /battery_status'
        )

    def handle_check(self, req, res):
        res.success = self.battery > 20.0

        level = 'OK' if res.success else 'LOW'

        res.message = (
            f"Battery level is {self.battery:.1f}%. Status: {level}."
        )

        self.get_logger().info(
            f"Battery status checked: {res.message}"
        )

        return res


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(BatteryServer())
    rclpy.shutdown()