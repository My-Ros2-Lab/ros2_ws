import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

class BatteryClient(Node):

    def __init__(self):
        super().__init__('battery_client')

        # FIX: Changed '/battery/check' to '/battery_status'
        self.cli = self.create_client(Trigger, '/battery_status')

        # FIX: Updated the log message to reflect the correct service name
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Waiting for /battery_status service...')

        self.get_logger().info('Connected to battery server!')

    def check_battery(self):
        req = Trigger.Request()
        future = self.cli.call_async(req)
        
        # This spins the node locally until the server responds
        rclpy.spin_until_future_complete(self, future)

        result = future.result()
        self.get_logger().info(
            f'Battery status: {result.message}, success: {result.success}'
        )

        return result


def main(args=None):
    rclpy.init(args=args)

    client = BatteryClient()
    client.check_battery()

    rclpy.shutdown()