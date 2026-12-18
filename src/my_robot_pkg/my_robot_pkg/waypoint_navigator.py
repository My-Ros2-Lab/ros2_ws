#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


WAYPOINTS = [
    [0.0,  0.0],
    [0.0,  1.0],
    [0.0,  2.0],
    [0.0,  1.0],
    [0.0,  0.0],
    [0.0, -1.0],
    [0.0, -2.0],
    [0.0,  0.0],
]


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')
        self.declare_parameter('waypoint_timeout', 60.0)
        self.waypoint_timeout = self.get_parameter('waypoint_timeout').value
        self.navigator = BasicNavigator()

    def run(self):
        poses = []
        for wp in WAYPOINTS:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x = float(wp[0])
            p.pose.position.y = float(wp[1])
            p.pose.orientation.w = 1.0   # neutral orientation — Nav2 ignores it now
            poses.append(p)

        self.navigator.waitUntilNav2Active()
        self.get_logger().info(f"Nav2 active. {len(poses)} waypoints.")

        for i, pose in enumerate(poses):
            self.get_logger().info(
                f"\n--- Waypoint {i+1}/{len(poses)}: "
                f"({pose.pose.position.x:.1f}, {pose.pose.position.y:.1f}) ---"
            )

            self.navigator.goToPose(pose)
            start = self.get_clock().now()

            while not self.navigator.isTaskComplete():
                elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
                if elapsed > self.waypoint_timeout:
                    self.get_logger().error("Timeout! Cancelling...")
                    self.navigator.cancelTask()
                    break

                fb = self.navigator.getFeedback()
                if fb and hasattr(fb, 'distance_remaining'):
                    self.get_logger().info(
                        f"  Dist: {fb.distance_remaining:.2f} m",
                        throttle_duration_sec=3.0
                    )
                rclpy.spin_once(self, timeout_sec=0.1)

            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info("✅ Reached")
            else:
                self.get_logger().error("❌ Failed — skipping...")

        self.get_logger().info("\n=== ALL WAYPOINTS COMPLETE ===")


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNavigator()
    try:
        node.run()
    except KeyboardInterrupt:
        node.navigator.cancelTask()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()