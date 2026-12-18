import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class PatrolNode(Node):
    def __init__(self):
        super().__init__('patrol_node')
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.patrol_loop)
        self.start_time = time.time()
        self.moving_forward = True
        self.get_logger().info('Patrol Node has started! Robot will move back and forth.')

    def patrol_loop(self):
        msg = Twist()
        elapsed_time = time.time() - self.start_time

        # Switch directions every 4 seconds (moves roughly 1.2 meters at 0.3 m/s)
        if elapsed_time > 4.0:
            self.moving_forward = not self.moving_forward
            self.start_time = time.time() # Reset timer clock
            self.get_logger().info('Switching robot direction...')

        if self.moving_forward:
            msg.linear.x = 0.3  # Go Forward
        else:
            msg.linear.x = -0.3 # Come Backward

        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Send a final stop command when killing the node
        stop_msg = Twist()
        node.publisher_.publish(stop_msg)
        node.get_logger().info('Stopping Patrol Node safely.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()