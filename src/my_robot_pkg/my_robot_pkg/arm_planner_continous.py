#!/usr/bin/env python3
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest, PlanningOptions, Constraints,
    PositionConstraint, JointConstraint, CollisionObject
)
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

    # ── COLLISION OBJECTS ──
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
        self.get_logger().info(f'Added {shape_type}: {name}')
        time.sleep(0.5)

    # ── CONTINUOUS TRAJECTORY: move to a pose and BLOCK until done ──
    def move_to_pose_blocking(self, x, y, z, description=""):
        """Plans and executes a single pose, waits until finished."""
        if description:
            self.get_logger().info(f'Moving to: {description}')

        target = PoseStamped()
        target.header.frame_id = 'panda_link0'
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = z
        target.pose.orientation.w = 1.0

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'panda_arm'
        req.max_velocity_scaling_factor = 0.1
        req.max_acceleration_scaling_factor = 0.1

        constraints = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = 'panda_link0'
        pc.link_name = 'panda_link8'
        pc.target_point_offset.x = x
        pc.target_point_offset.y = y
        pc.target_point_offset.z = z

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.05, 0.05, 0.05]
        pc.constraint_region.primitives.append(box)
        pc.constraint_region.primitive_poses.append(target.pose)
        pc.weight = 1.0

        constraints.position_constraints.append(pc)
        req.goal_constraints.append(constraints)

        goal_msg.request = req
        options = PlanningOptions()
        options.plan_only = False
        goal_msg.planning_options = options

        # Send and wait (blocking)
        future = self._action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f'Goal rejected: {description}')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        success = result.error_code.val == 1

        if success:
            self.get_logger().info(f'Reached: {description}')
        else:
            self.get_logger().error(f'Failed: {description} (code {result.error_code.val})')
        time.sleep(0.5)
        return success

    # ── GRIPPER CONTROL ──
    def control_gripper(self, finger_position=0.04):
        """
        Control the panda gripper.
        finger_position: 0.0 = fully open, 0.04 = closed (adjust as needed)
        """
        state = "CLOSING" if finger_position > 0.02 else "OPENING"
        self.get_logger().info(f'{state} gripper...')

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'hand'  # The gripper planning group
        req.max_velocity_scaling_factor = 1.0
        req.max_acceleration_scaling_factor = 1.0

        constraints = Constraints()
        jc = JointConstraint()
        jc.joint_name = 'panda_finger_joint1'
        jc.position = finger_position
        jc.tolerance_above = 0.005
        jc.tolerance_below = 0.005
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)

        req.goal_constraints.append(constraints)

        goal_msg.request = req
        options = PlanningOptions()
        options.plan_only = False
        goal_msg.planning_options = options

        future = self._action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if goal_handle and goal_handle.accepted:
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future)
            self.get_logger().info('Gripper action complete')
        else:
            self.get_logger().warn('Gripper goal rejected')

def main():
    rclpy.init()
    node = ArmPlanner()

    # ── SCENE SETUP ──
    # Add obstacles away from start position
    node.add_collision_object('wall_box', 'box', 0.6, 0.0, 0.25, [0.05, 0.4, 0.5])
    node.add_collision_object('pillar', 'cylinder', 0.4, 0.35, 0.2, [0.08, 0.4])
    node.add_collision_object('ball', 'sphere', 0.2, -0.3, 0.6, [0.08])
    time.sleep(2.0)

    # ── CONTINUOUS TRAJECTORY ──
    # Define a sequence of waypoints (the arm visits each one)
    waypoints = [
        (0.3,  0.0,  0.5,  "ready position"),
        (0.3,  0.2,  0.5,  "approach from left"),
        (0.4,  0.2,  0.4,  "move down"),
        (0.4, -0.2,  0.4,  "sweep right"),
        (0.3, -0.2,  0.5,  "move up"),
        (0.3,  0.0,  0.5,  "return to ready"),
    ]

    for x, y, z, desc in waypoints:
        success = node.move_to_pose_blocking(x, y, z, desc)
        if not success:
            node.get_logger().error('Stopping trajectory sequence')
            break

    # ── GRIPPER DEMO ──
    node.control_gripper(finger_position=0.04)  # Close
    time.sleep(1.0)
    node.control_gripper(finger_position=0.00)  # Open

    node.get_logger().info('All done!')
    rclpy.shutdown()

if __name__ == '__main__':
    main()