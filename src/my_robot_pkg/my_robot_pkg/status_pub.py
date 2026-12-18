#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class StatusPublisher(Node):
    def __init__(self):
        super().__init__('status_pub')
        self.pub = self.create_publisher(String, '/robot_status', 10)
        self.timer = self.create_timer(2.0, self.timer_callback)
        self.get_logger().info("Status Monitoring Node Started.")

    def timer_callback(self):
        msg = String()
        msg.data = "Robot Navigation System: ACTIVE & AUTONOMOUS"
        self.pub.publish(msg)
        self.get_logger().info("Dispatched system heartbeat metrics to /robot_status")

def main(args=None):
    rclpy.init(args=args)
    node = StatusPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()