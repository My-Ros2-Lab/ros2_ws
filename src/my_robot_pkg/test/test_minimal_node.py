# cat << 'EOF' > ~/ros2_ws/src/my_robot_pkg/test/test_minimal_node.py
import pytest
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


@pytest.fixture(scope="module")
def ros_context():
    """Initialize and shutdown ROS 2 for the test session."""
    rclpy.init()
    yield
    rclpy.shutdown()


def test_node_creation(ros_context):
    """Test that a ROS 2 node can be created."""
    node = Node("test_node")
    assert node.get_name() == "test_node"
    node.destroy_node()


def test_publisher_creation(ros_context):
    """Test that a publisher can be created."""
    node = Node("test_pub_node")
    pub = node.create_publisher(String, "/test_topic", 10)
    assert pub is not None
    node.destroy_node()


def test_subscription_creation(ros_context):
    """Test that a subscription can be created."""
    node = Node("test_sub_node")
    received = []

    def cb(msg):
        received.append(msg.data)

    sub = node.create_subscription(String, "/test_sub_topic", cb, 10)
    assert sub is not None
    node.destroy_node()

