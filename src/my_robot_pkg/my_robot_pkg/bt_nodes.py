#!/usr/bin/env python3
"""Custom BT nodes for robot decision-making (py_trees + rclpy)."""

import py_trees
from py_trees.common import Status
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class CheckBattery(py_trees.behaviour.Behaviour):
    """
    BT Condition: checks battery level.
    Returns SUCCESS if battery > threshold.
    Returns FAILURE if battery <= threshold.
    """
    def __init__(self, name, node: Node, threshold=20.0):
        super().__init__(name)
        self.node = node
        self.threshold = threshold
        self.battery = 100.0
        
        # Create subscription in __init__ — avoids setup() propagation issues
        self.sub = node.create_subscription(
            Float32, '/battery_level',
            self._on_battery, 10)

    def _on_battery(self, msg):
        self.battery = msg.data

    def update(self):
        if self.battery > self.threshold:
            return Status.SUCCESS
        self.node.get_logger().warn(
            f'Battery low: {self.battery}%! Aborting mission.')
        return Status.FAILURE


class NavigateToWaypoint(py_trees.behaviour.Behaviour):
    """BT Action: navigate to a waypoint (mocked with 3s timer)."""
    def __init__(self, name, node: Node, x, y):
        super().__init__(name)
        self.node = node
        self.x = x
        self.y = y
        self.start_time = None

    def initialise(self):
        """Called when BT first enters this node."""
        self.node.get_logger().info(f'Navigating to ({self.x}, {self.y})')
        self.start_time = self.node.get_clock().now()

    def update(self):
        """Called every tick while node is RUNNING."""
        elapsed = (self.node.get_clock().now() - self.start_time).nanoseconds / 1e9
        if elapsed < 3.0:
            return Status.RUNNING
        self.node.get_logger().info(f'Reached ({self.x}, {self.y})')
        return Status.SUCCESS

    def terminate(self, new_status):
        """Called when leaving this node."""
        self.start_time = None


def build_tree(node: Node):
    """Build the behaviour tree."""
    root = py_trees.composites.Sequence(name='Mission', memory=True)

    battery_check = CheckBattery('Battery OK?', node, threshold=20.0)
    waypoint1 = NavigateToWaypoint('Go to A', node, x=2.0, y=0.0)
    waypoint2 = NavigateToWaypoint('Go to B', node, x=2.0, y=2.0)
    waypoint3 = NavigateToWaypoint('Return home', node, x=0.0, y=0.0)

    root.add_children([battery_check, waypoint1, waypoint2, waypoint3])
    return root


def main(args=None):
    rclpy.init(args=args)
    node = Node('bt_patrol_node')
    tree = build_tree(node)

    def tick_tree():
        tree.tick_once()
        if tree.status in (Status.SUCCESS, Status.FAILURE):
            if tree.status == Status.SUCCESS:
                node.get_logger().info('Mission complete!')
            else:
                node.get_logger().error('Mission failed!')
            # Stop the timer so it stops ticking
            timer.cancel()

    timer = node.create_timer(0.1, tick_tree)  # 10 Hz

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Clean shutdown check
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()