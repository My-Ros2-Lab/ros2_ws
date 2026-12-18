#!/usr/bin/env python3
"""
colour_detector.py  (Phase 2, Sections 6 + 10)

Detects the largest blob of a target colour in the camera image.

Subscribes:  /camera/image_raw        (sensor_msgs/Image)
Publishes:   /detection/image         (sensor_msgs/Image)  annotated image, every frame
             /detection/centroid      (geometry_msgs/Point) only when an object is found
                                       x = pixel column, y = pixel row, z = area in pixels

Parameters:
  target_colour  (string, default 'red')   red | green | blue | yellow
  min_area       (double, default 300.0)   ignore blobs smaller than this (noise)
  image_topic    (string, default '/camera/image_raw')
  reliable_qos   (bool,   default True)    True matches the Gazebo camera (RELIABLE).
                                           Set False only for best-effort cameras.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

# OpenCV HSV: H 0-180, S 0-255, V 0-255.
# Red wraps around H=0, so it needs TWO ranges (0-10 and 170-180).
HSV_RANGES = {
    'red':    [((0, 120, 50), (10, 255, 255)), ((170, 120, 50), (180, 255, 255))],
    'green':  [((35, 80, 50), (85, 255, 255))],
    'blue':   [((100, 120, 50), (130, 255, 255))],
    'yellow': [((20, 100, 80), (35, 255, 255))],
}


class ColourDetector(Node):

    def __init__(self):
        super().__init__('colour_detector')

        self.declare_parameter('target_colour', 'red')
        self.declare_parameter('min_area', 300.0)
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('reliable_qos', True)

        colour = str(self.get_parameter('target_colour').value).strip().lower()
        if colour not in HSV_RANGES:
            self.get_logger().warn(
                f"Unknown colour '{colour}'. Choose from {list(HSV_RANGES)}. Using 'red'.")
            colour = 'red'
        self.colour = colour
        self.ranges = [(np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
                       for lo, hi in HSV_RANGES[colour]]
        self.min_area = float(self.get_parameter('min_area').value)
        image_topic = str(self.get_parameter('image_topic').value)

        self.bridge = CvBridge()
        self.kernel = np.ones((5, 5), np.uint8)

        # The Gazebo camera publishes RELIABLE. A best-effort subscriber loses
        # most large image messages on a busy PC (seen on WSL: ~0.5 frames/s),
        # so subscribe RELIABLE, keeping only the newest 2 frames.
        if bool(self.get_parameter('reliable_qos').value):
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2,
                             reliability=ReliabilityPolicy.RELIABLE)
        else:
            qos = qos_profile_sensor_data
        self.sub = self.create_subscription(Image, image_topic, self.on_image, qos)
        self.img_pub = self.create_publisher(Image, '/detection/image', 10)
        self.pt_pub = self.create_publisher(Point, '/detection/centroid', 10)

        self.get_logger().info(
            f'Colour detector ready: target={self.colour}, min_area={self.min_area:.0f}px, '
            f'listening on {image_topic}')

    def on_image(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().warn(f'cv_bridge error: {e}', throttle_duration_sec=5.0)
            return

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in self.ranges:
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lo, hi))

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

        # [-2] works with both OpenCV 3 (3 return values) and OpenCV 4 (2 values)
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]

        annotated = img.copy()
        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)
            if area >= self.min_area:
                x, y, w, h = cv2.boundingRect(largest)
                cx, cy = x + w // 2, y + h // 2

                cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.circle(annotated, (cx, cy), 5, (255, 0, 0), -1)
                cv2.putText(annotated, f'{self.colour} ({area:.0f}px)',
                            (x, max(y - 10, 15)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (0, 255, 0), 2)

                pt = Point()
                pt.x = float(cx)
                pt.y = float(cy)
                pt.z = float(area)
                self.pt_pub.publish(pt)
                self.get_logger().info(
                    f'Detected {self.colour}: centre=({cx},{cy}) area={area:.0f}px',
                    throttle_duration_sec=1.0)

        out = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        out.header = msg.header
        self.img_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ColourDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
