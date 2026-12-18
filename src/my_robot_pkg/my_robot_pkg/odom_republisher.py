#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster


class OdomRepublisher(Node):
    def __init__(self):
        super().__init__("odom_republisher")
        self._sub = self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self._pub = self.create_publisher(Odometry, "/odom_sim", 10)
        self._clock_sub = self.create_subscription(Clock, "/clock", self.clock_callback, 10)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._sim_time = None

    def clock_callback(self, msg):
        self._sim_time = msg.clock

    def _timestamp(self):
        if self._sim_time is not None:
            return self._sim_time
        return self.get_clock().now().to_msg()

    def odom_callback(self, msg):
        stamp = self._timestamp()

        new_msg = Odometry()
        new_msg.header.stamp = stamp
        new_msg.header.frame_id = msg.header.frame_id
        new_msg.child_frame_id = msg.child_frame_id
        new_msg.pose = msg.pose
        new_msg.twist = msg.twist
        self._pub.publish(new_msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = "odom"
        tf_msg.child_frame_id = "base_footprint"
        tf_msg.transform.translation.x = msg.pose.pose.position.x
        tf_msg.transform.translation.y = msg.pose.pose.position.y
        tf_msg.transform.translation.z = msg.pose.pose.position.z
        tf_msg.transform.rotation = msg.pose.pose.orientation
        self._tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomRepublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()