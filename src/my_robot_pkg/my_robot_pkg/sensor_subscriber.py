import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

OBSTACLE_THRESHOLD = 0.5  # Distance threshold

class SensorSubscriber(Node):

    def __init__(self):
        super().__init__('sensor_sub')

        self.sub = self.create_subscription(
            Float32,
            '/sensor/distance',
            self.on_reading,
            10
        )

        self.get_logger().info('Subscriber ready. Listening on /sensor/distance')

    def on_reading(self, msg):   # ✅ OUTSIDE __init__
        dist = msg.data

        if dist < OBSTACLE_THRESHOLD:
            self.get_logger().warn(
                f'Obstacle detected at {dist:.2f} meters! -> STOP!'
            )
        else:
            self.get_logger().info(
                f'Path clear. Distance: {dist:.2f} meters.'
            )


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(SensorSubscriber())
    rclpy.shutdown()