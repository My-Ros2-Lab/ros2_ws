import rclpy
from rclpy.node import Node


class MyFirstNode(Node):
    def __init__(self):
        super().__init__('my_first_node')
        self.get_logger().info('Node started successfully')
        
        self.timer = self.create_timer(1.0, self.tick)
        self.counter = 0
        
    def tick(self):
        """Timer callback runs every 1 second"""
        self.counter += 1
        self.get_logger().info(f'Tick:#{self.counter}')
        
        
def main(args=None):
        rclpy.init(args=args)
        
        node = MyFirstNode()
        rclpy.spin(node)
        
        node.destroy_node()
        rclpy.shutdown()
        
if __name__ == '__main__':
        main()