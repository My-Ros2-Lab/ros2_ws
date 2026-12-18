import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped

class GoalSender(Node):
    def __init__(self):
        super().__init__('goal_sender')

        # Create an action client that connects to Nav2's navigation action server
        self.client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        self.get_logger().info('Waiting for Nav2 action server...')
        self.client.wait_for_server()
        self.get_logger().info('Nav2 action server is ready!')

    def send_goal(self, x, y, yaw=0.0):
        """Send the robot to (x, y) facing yaw radians."""
        goal_msg = NavigateToPose.Goal()

        # Fill the goal pose
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()

        # Target position
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0

        # Convert yaw angle to quaternion (around Z axis)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal_msg.pose = pose

        self.get_logger().info(f'Sending goal: x={x} y={y} yaw={yaw:.2f} rad')

        # Send goal and attach callbacks
        future = self.client.send_goal_async(
            goal_msg,
            feedback_callback=self.on_feedback
        )
        future.add_done_callback(self.on_goal_accepted)

    def on_goal_accepted(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected by Nav2!')
            rclpy.shutdown()
            return

        self.get_logger().info('Goal accepted!')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_result)

    def on_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        if hasattr(fb, 'distance_remaining'):
            self.get_logger().info(f'Distance remaining: {fb.distance_remaining:.2f} m')
        else:
            self.get_logger().info('Navigating...')

    def on_result(self, future):
        status = future.result().status
        # GoalStatus.STATUS_SUCCEEDED == 4 in action_msgs
        if status == 4:
            self.get_logger().info('Navigation complete! Goal succeeded.')
        else:
            self.get_logger().warn(f'Navigation ended with status code: {status}')

        # Cleanly shut down node upon reaching goal
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = GoalSender()

    # Send goal: go to (2.0, 1.5) facing forward
    node.send_goal(x=1.5, y=1.5, yaw=0.0)

    try:
        rclpy.spin(node)
    except SystemExit:
        pass


if __name__ == '__main__':
    main()