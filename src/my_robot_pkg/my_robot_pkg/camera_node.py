import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class CameraNode(Node):

  def __init__(self):
    super().__init__('camera_node')

    # cv_bridge converts between ROS Image and OpenCV Mat
    self.bridge = CvBridge()

    # Subscribe to raw camera image
    self.sub = self.create_subscription(
        Image, '/camera/image_raw', self.on_image, 10
    )

    # Publish processed image
    self.pub = self.create_publisher(Image, '/camera/processed', 10)

    # Publish text status
    self.status_pub = self.create_publisher(String, '/camera/status', 10)

    self.get_logger().info('Camera node ready. Waiting for images...')

  def on_image(self, msg):
    try:
      # Step 1: Convert ROS Image to OpenCV BGR format
      cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
      self.get_logger().info(f'Processing frame {msg.header.stamp.sec}', throttle_duration_sec=2.0)
      
      # Step 2: Process with OpenCV
      processed = self.process(cv_img)

      # Step 3: Convert back to ROS Image and publish
      out_msg = self.bridge.cv2_to_imgmsg(processed, encoding='bgr8')
      out_msg.header = msg.header
      self.pub.publish(out_msg)

    except Exception as e:
      self.get_logger().error(f'Failed to process image: {str(e)}')

  def process(self, img):
    """Debug: show original + edges side-by-side."""
    h, w = img.shape[:2]

    # Original image (resized to half width for side-by-side)
    original = cv2.resize(img, (w // 2, h))

    # Edge detection
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(blurred, 50, 150)
    edges_bgr = cv2.cvtColor(edges, cv2.COLOR_GRAY2BGR)
    edges_bgr = cv2.resize(edges_bgr, (w // 2, h))

    # Stack horizontally: original | edges
    result = cv2.hconcat([original, edges_bgr])

    # Overlay text
    cv2.putText(result, 'ORIGINAL', (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    cv2.putText(result, 'EDGES', (w // 2 + 10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    # Status
    status = String()
    status.data = f'Processing {w}x{h} image'
    self.status_pub.publish(status)

    return result


def main(args=None):
  rclpy.init(args=args)
  node = CameraNode()

  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
  main()