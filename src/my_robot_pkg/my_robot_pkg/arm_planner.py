#!/usr/bin/env python3
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, PlanningOptions, Constraints, PositionConstraint, OrientationConstraint
from geometry_msgs.msg import PoseStamped
from shape_msgs.msg import SolidPrimitive
import time

class ArmPlanner(Node):
    def __init__(self):
        super().__init__('arm_planner')
        self._action_client = ActionClient(self, MoveGroup, 'move_action')
        self.get_logger().info('Waiting for move_group action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Connected!')

    def send_goal(self, target_pose):
        goal_msg = MoveGroup.Goal()
        
        # Build motion plan request
        req = MotionPlanRequest()
        req.group_name = 'panda_arm'
        req.max_velocity_scaling_factor = 0.1
        req.max_acceleration_scaling_factor = 0.1
        
        # Constraints
        constraints = Constraints()
        
        # Position constraint
        pc = PositionConstraint()
        pc.header.frame_id = 'panda_link0'
        pc.link_name = 'panda_link8'
        pc.target_point_offset.x = target_pose.pose.position.x
        pc.target_point_offset.y = target_pose.pose.position.y
        pc.target_point_offset.z = target_pose.pose.position.z
        
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.1, 0.1, 0.1]
        pc.constraint_region.primitives.append(box)
        pc.constraint_region.primitive_poses.append(target_pose.pose)
        pc.weight = 1.0
        
        constraints.position_constraints.append(pc)
        req.goal_constraints.append(constraints)
        
        goal_msg.request = req
        
        # Planning options
        options = PlanningOptions()
        options.plan_only = False
        goal_msg.planning_options = options
        
        self.get_logger().info('Sending goal...')
        self._send_goal_future = self._action_client.send_goal_async(goal_msg)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            return
        self.get_logger().info('Goal accepted, waiting for result...')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Result: {result.error_code.val}')
        rclpy.shutdown()

def main():
    rclpy.init()
    node = ArmPlanner()
    
    target = PoseStamped()
    target.header.frame_id = 'panda_link0'
    target.pose.position.x = 0.3
    target.pose.position.y = 0.2
    target.pose.position.z = 0.5
    target.pose.orientation.w = 1.0
    
    node.send_goal(target)
    rclpy.spin(node)

if __name__ == '__main__':
    main()