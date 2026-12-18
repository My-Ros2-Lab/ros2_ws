# File: test/test_robot_launch.py

import unittest
import time

import pytest
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers

import rclpy
from std_msgs.msg import String

# launch_test marker: lets plain "pytest test/" run this file correctly too
@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the node to test. """
    node = launch_ros.actions.Node(
        package="my_robot_pkg",
        executable="status_pub",
        name="test_publisher"
    )
    return (
        launch.LaunchDescription([
            node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {"node_under_test": node},
    )

class TestPublisherLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("launch_test_node")
        cls.received = []
        cls.node.create_subscription(
            String, "/robot_status",
            lambda msg: cls.received.append(msg.data), 10
        )
        
    @classmethod   
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        
    def test_receives_messages(self):
        """Test that the publisher sends messages. """
        deadline = time.time() + 10.0
        while time.time() < deadline and len(self.received) < 3:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertGreaterEqual(len(self.received), 3)
        