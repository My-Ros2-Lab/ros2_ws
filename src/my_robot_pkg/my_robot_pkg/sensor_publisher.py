import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import random

class SensorPublisher(Node):
    def __init__(self):
        super().__init__('sensor_pub')
        self.pub = self.create_publisher(Float32, 'sensor/distance', 10)
        self.timer = self.create_timer(0.5, self.publish_reading)
        self.get_logger().info('Publisher ready on' '/sensor/distance')
        
    def publish_reading(self):
        msg = Float32()   
        msg.data = random.uniform(0.1, 5.0)  # Simulate a distance reading between 0.1 and 5.0 meters
        self.pub.publish(msg)
        self.get_logger().info(f'Published: {msg.data:.2f} meters')
        
        
def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(SensorPublisher())
    rclpy.shutdown()