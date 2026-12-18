import rclpy
import math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('avoider')

        # Declare parameters matching your launch configurations
        self.declare_parameter('front_threshold', 0.6)
        self.declare_parameter('forward_speed', 0.3)
        self.declare_parameter('turn_speed', 0.8)

        # Subscribe to LiDAR
        self.sub = self.create_subscription(
            LaserScan, '/scan', self.on_scan, 10
        )

        # Publish velocity commands
        self.pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )
        
        # NEW: Memory property to lock turning behavior (0 = straight, 1 = left, -1 = right)
        self.turning_dir = 0

        self.get_logger().info('Obstacle Avoider Initialized and listening to /scan...')

    def on_scan(self, msg):
        # 1. READ LIVE PARAMETERS EVERY TRIGGER FRAME
        front_th = self.get_parameter('front_threshold').value
        fwd = self.get_parameter('forward_speed').value
        turn = self.get_parameter('turn_speed').value

        r = msg.ranges
        num_samples = len(r)

        def valid(x):
            return x > msg.range_min and x < msg.range_max and not math.isinf(x) and not math.isnan(x)

        # 2. DYNAMICALLY CALCULATE SECTORS BASED ON LIDAR SIZE
        # Instead of hardcoding 30 indices, let's look at percentage blocks of the scan
        cone_30_deg = num_samples // 12  # Dynamic slice matching roughly 30 degrees

        # Front slice: combines the left side of the nose and right side of the nose
        front_indices = list(r[:cone_30_deg]) + list(r[-cone_30_deg:])
        front = [x for x in front_indices if valid(x)]
        
        # Left slice: next sector counter-clockwise
        left = [x for x in r[cone_30_deg : cone_30_deg * 3] if valid(x)]
        
        # Right slice: next sector clockwise
        right = [x for x in r[-cone_30_deg * 3 : -cone_30_deg] if valid(x)]

        mf = min(front) if front else 999.0
        ml = min(left) if left else 999.0
        mr = min(right) if right else 999.0

        cmd = Twist()


        # Obstacle ahead: turn away from closer side
        if mf < front_th:
            cmd.linear.x = 0.0
            
            # If we aren't already turning, pick a direction and lock it in
            if self.turning_dir == 0:
                self.turning_dir = 1 if ml > mr else -1

            # Use the locked direction instead of calculating it every frame
            cmd.angular.z = turn * self.turning_dir
            
            self.get_logger().warn(f'OBSTACLE at {mf:.2f} m - turning stably!')
        else:
            # Path is clear: Reset memory and move forward
            self.turning_dir = 0
            cmd.linear.x = fwd
            cmd.angular.z = 0.0

        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)

    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()