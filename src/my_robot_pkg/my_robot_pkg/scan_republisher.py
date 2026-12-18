#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan


class ScanRepublisher(Node):
    def __init__(self):
        super().__init__("scan_republisher")
        self._sub = self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self._pub = self.create_publisher(LaserScan, "/scan_sim", 10)
        self._clock_sub = self.create_subscription(Clock, "/clock", self.clock_callback, 10)
        self._sim_time = None

    def clock_callback(self, msg):
        self._sim_time = msg.clock

    def _timestamp(self):
        if self._sim_time is not None:
            return self._sim_time
        return self.get_clock().now().to_msg()

    def scan_callback(self, msg):
        stamp = self._timestamp()

        new_msg = LaserScan()
        new_msg.header.stamp = stamp
        new_msg.header.frame_id = msg.header.frame_id
        new_msg.angle_min = msg.angle_min
        new_msg.angle_max = msg.angle_max
        new_msg.angle_increment = msg.angle_increment
        new_msg.time_increment = msg.time_increment
        new_msg.scan_time = msg.scan_time
        new_msg.range_min = msg.range_min
        new_msg.range_max = msg.range_max
        new_msg.ranges = msg.ranges
        new_msg.intensities = msg.intensities
        self._pub.publish(new_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanRepublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()