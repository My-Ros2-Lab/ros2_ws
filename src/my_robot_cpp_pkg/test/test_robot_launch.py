# File: test/test_robot_launch.py
# Phase 3, Section 2.4: Launch Testing with launch_testing

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy


@pytest.mark.launch_test
def generate_test_description():
    """Launch my_first_node and hand control over to launch_testing."""
    my_first_node = launch_ros.actions.Node(
        package='my_robot_cpp_pkg',
        executable='my_first_node',
        name='my_first_node',
        output='screen',
    )

    return (
        launch.LaunchDescription([
            my_first_node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'my_first_node': my_first_node},
    )


class TestMyFirstNodeLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_launch_observer')

    def tearDown(self):
        self.node.destroy_node()

    def test_node_is_running(self):
        """Verify my_first_node appears in the active ROS 2 node graph."""
        found = False
        end_time = time.time() + 5.0

        while time.time() < end_time:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if 'my_first_node' in self.node.get_node_names():
                found = True
                break

        self.assertTrue(
            found,
            f"Expected 'my_first_node' in active nodes, got: {self.node.get_node_names()}",
        )


@launch_testing.post_shutdown_test()
class TestProcessOutput(unittest.TestCase):
    def test_exit_code(self, proc_info, my_first_node):
        """Verify the node shut down cleanly."""
        launch_testing.asserts.assertExitCodes(
            proc_info,
            allowable_exit_codes=[0, -2, -15],
            process=my_first_node,
        )
