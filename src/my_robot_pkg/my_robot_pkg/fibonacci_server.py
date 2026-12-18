import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from action_tutorials_interfaces.action import Fibonacci
import time


class FibServer(Node):

    def __init__(self):
        super().__init__('fib_server')

        self._server = ActionServer(
            self,
            Fibonacci,
            'fibonacci',
            self.execute_cb
        )

        self.get_logger().info('Fibonacci Action Server has been started.')

    async def execute_cb(self, goal_handle):
        order = goal_handle.request.order

        self.get_logger().info(f'Goal: Fibonacci ({order})')

        feedback = Fibonacci.Feedback()
        seq = [0, 1]

        for i in range(1, order):
            seq.append(seq[-1] + seq[-2])

            feedback.partial_sequence = seq
            goal_handle.publish_feedback(feedback)

            time.sleep(0.3)  # simulate work

        goal_handle.succeed()

        result = Fibonacci.Result()
        result.sequence = seq

        self.get_logger().info(f'Goal succeeded: {seq}')

        return result


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(FibServer())
    rclpy.shutdown()