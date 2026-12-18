#!/usr/bin/env python3
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, PlanningOptions, Constraints, PositionConstraint
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import PoseStamped
import time

class ArmPlanner(Node):
    def __init__(self):
        super().__init__('arm_planner')
        self._action_client = ActionClient(self, MoveGroup, 'move_action')
        self._collision_pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        self.get_logger().info('Waiting for move_group action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Connected!')

    def add_collision_object(self, name, shape_type, x, y, z, dims):
        co = CollisionObject()
        co.id = name
        co.header.frame_id = 'panda_link0'
        co.operation = CollisionObject.ADD

        shape = SolidPrimitive()
        if shape_type == 'box':
            shape.type = SolidPrimitive.BOX
            shape.dimensions = dims
        elif shape_type == 'cylinder':
            shape.type = SolidPrimitive.CYLINDER
            shape.dimensions = dims
        elif shape_type == 'sphere':
            shape.type = SolidPrimitive.SPHERE
            shape.dimensions = dims

        pose = PoseStamped()
        pose.header.frame_id = 'panda_link0'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0

        co.primitives.append(shape)
        co.primitive_poses.append(pose.pose)
        self._collision_pub.publish(co)
        self.get_logger().info(f'Added {shape_type}: {name} at ({x}, {y}, {z})')
        time.sleep(0.5)

    def move_to_named_state(self, state_name):
        """Move arm to a named state (e.g., 'ready', 'extended')"""
        self.get_logger().info(f'Moving to {state_name}...')
        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'panda_arm'
        req.max_velocity_scaling_factor = 0.1
        req.max_acceleration_scaling_factor = 0.1

        # Named state goal
        req.start_state.is_diff = False
        req.goal_constraints = []  # Will use named state instead

        # Use named state via workspace_parameters (hack for named states in action)
        # Actually, we need to use a pose goal instead for action interface
        # Let's use a safe pose that corresponds to "ready"
        target = PoseStamped()
        target.header.frame_id = 'panda_link0'
        if state_name == 'ready':
            target.pose.position.x = 0.3
            target.pose.position.y = 0.0
            target.pose.position.z = 0.5
            target.pose.orientation.w = 1.0

        constraints = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = 'panda_link0'
        pc.link_name = 'panda_link8'
        pc.target_point_offset.x = target.pose.position.x
        pc.target_point_offset.y = target.pose.position.y
        pc.target_point_offset.z = target.pose.position.z
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.1, 0.1, 0.1]
        pc.constraint_region.primitives.append(box)
        pc.constraint_region.primitive_poses.append(target.pose)
        pc.weight = 1.0
        constraints.position_constraints.append(pc)
        req.goal_constraints.append(constraints)

        goal_msg.request = req
        options = PlanningOptions()
        options.plan_only = False
        goal_msg.planning_options = options

        future = self._action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if goal_handle.accepted:
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future)
            self.get_logger().info(f'{state_name} reached!')
            time.sleep(1.0)
        else:
            self.get_logger().warn(f'Failed to reach {state_name}')

    def send_goal(self, target_pose):
        self.get_logger().info('Sending goal...')
        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'panda_arm'
        req.max_velocity_scaling_factor = 0.1
        req.max_acceleration_scaling_factor = 0.1

        constraints = Constraints()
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
        options = PlanningOptions()
        options.plan_only = False
        goal_msg.planning_options = options

        self._send_goal_future = self._action_client.send_goal_async(goal_msg)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            return
        self.get_logger().info('Goal accepted, waiting...')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Result code: {result.error_code.val}')
        rclpy.shutdown()

def main():
    rclpy.init()
    node = ArmPlanner()

    # ── STEP 1: Move to safe "ready" position first ──
    node.move_to_named_state('ready')

    # ── STEP 2: Add collision objects AWAY from the arm ──
    # Box: further in front (x=0.6), not blocking the arm
    node.add_collision_object('wall_box', 'box', 0.6, 0.0, 0.25, [0.05, 0.4, 0.5])

    # Cylinder: to the left side, away from arm
    node.add_collision_object('pillar', 'cylinder', 0.4, 0.35, 0.2, [0.08, 0.4])

    # Sphere: floating above and behind, not touching
    node.add_collision_object('floating_ball', 'sphere', 0.2, -0.3, 0.6, [0.08])

    time.sleep(2.0)

    # ── STEP 3: Move to target that requires going around obstacles ──
    target = PoseStamped()
    target.header.frame_id = 'panda_link0'
    target.pose.position.x = 0.4   # Forward
    target.pose.position.y = -0.25 # Right side (opposite of pillar)
    target.pose.position.z = 0.4  # Mid height
    target.pose.orientation.w = 1.0

    node.send_goal(target)
    rclpy.spin(node)

if __name__ == '__main__':
    main()