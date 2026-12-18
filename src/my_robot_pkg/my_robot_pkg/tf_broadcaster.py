import rclpy
from rclpy.node import Node
import tf2_ros
from geometry_msgs.msg import TransformStamped


class TFBroadcaster(Node):
    def __init__(self):
        super().__init__('tf_broadcaster')
        self.br = tf2_ros.TransformBroadcaster(self)
        self.timer = self.create_timer(0.05, self.broadcast)
        self.x = 0.0

    def broadcast(self):
        self.x += 0.001

        t = TransformStamped()

        # Timestamp
        t.header.stamp = self.get_clock().now().to_msg()

        # FROM: parent frame
        t.header.frame_id = 'odom'

        # TO: child frame
        t.child_frame_id = 'base_link'

        # Translation
        t.transform.translation.x = self.x
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0

        # Rotation (identity quaternion)
        t.transform.rotation.w = 1.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0

        # Send transform
        self.br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = TFBroadcaster()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()