#!/usr/bin/env python3
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest, PlanningOptions, Constraints,
    PositionConstraint, JointConstraint, CollisionObject, AttachedCollisionObject
)
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import PoseStamped
import time

class ArmPlanner(Node):
    def __init__(self):
        super().__init__('arm_planner')
        self._action_client = ActionClient(self, MoveGroup, 'move_action')
        self._collision_pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        self._attached_pub = self.create_publisher(AttachedCollisionObject, '/attached_collision_object', 10)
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
        self.get_logger().info(f'Added {shape_type}: {name}')
        time.sleep(1.0)

    def attach_object(self, object_name, link_name='panda_link8'):
        """Attach object to gripper so it moves with the arm"""
        self.get_logger().info(f'>>> ATTACHING {object_name} to {link_name}')
        aco = AttachedCollisionObject()
        aco.link_name = link_name
        aco.object.id = object_name
        aco.object.operation = CollisionObject.ADD
        self._attached_pub.publish(aco)
        time.sleep(1.0)

    def detach_object(self, object_name):
        """Detach object from gripper"""
        self.get_logger().info(f'>>> DETACHING {object_name}')
        aco = AttachedCollisionObject()
        aco.object.id = object_name
        aco.object.operation = CollisionObject.REMOVE
        self._attached_pub.publish(aco)
        time.sleep(1.0)

    def move_to_pose_blocking(self, x, y, z, description=""):
        if description:
            self.get_logger().info(f'>>> {description}')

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

        future = self._action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f'REJECTED: {description}')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        success = result.error_code.val == 1

        if success:
            self.get_logger().info(f'DONE: {description}')
        else:
            self.get_logger().error(f'FAILED: {description} (code {result.error_code.val})')
        time.sleep(1.0)
        return success

    def control_gripper(self, open_gripper=True):
        state = "OPENING" if open_gripper else "CLOSING"
        self.get_logger().info(f'>>> {state} gripper...')

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'hand'
        req.max_velocity_scaling_factor = 1.0
        req.max_acceleration_scaling_factor = 1.0

        constraints = Constraints()
        jc = JointConstraint()
        jc.joint_name = 'panda_finger_joint1'
        jc.position = 0.04 if not open_gripper else 0.0
        jc.tolerance_above = 0.01
        jc.tolerance_below = 0.01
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
            self.get_logger().info(f'Gripper {state} complete')
        else:
            self.get_logger().warn('Gripper action failed!')
        time.sleep(1.0)

    def grasp_sequence(self, obj_x, obj_y, obj_z):
        self.get_logger().info('========== GRASP SEQUENCE START ==========')

        # 1. Approach
        self.move_to_pose_blocking(obj_x, obj_y, obj_z + 0.2, "1. Approach above object")

        # 2. Move down
        self.move_to_pose_blocking(obj_x, obj_y, obj_z + 0.05, "2. Move down to grasp")

        # 3. Close gripper
        self.control_gripper(open_gripper=False)

        # 4. ATTACH object to gripper (THIS IS THE KEY!)
        self.attach_object('grasp_target', link_name='panda_link8')

        # 5. Lift up (box comes with it!)
        self.move_to_pose_blocking(obj_x, obj_y, obj_z + 0.25, "3. Lift object")

        # 6. Move to drop zone
        self.move_to_pose_blocking(obj_x + 0.15, obj_y - 0.25, obj_z + 0.25, "4. Move to drop zone")

        # 7. DETACH object (drop it)
        self.detach_object('grasp_target')

        # 8. Open gripper
        self.control_gripper(open_gripper=True)

        # 9. Retreat
        self.move_to_pose_blocking(obj_x + 0.15, obj_y - 0.25, obj_z + 0.35, "5. Retreat")

        self.get_logger().info('========== GRASP COMPLETE ==========')

def main():
    rclpy.init()
    node = ArmPlanner()

    # Add a BIG box to grasp (10cm cube)
    node.add_collision_object('grasp_target', 'box', 0.4, 0.0, 0.05, [0.1, 0.1, 0.1])

    # Wait for RViz
    time.sleep(3.0)

    # Grasp it!
    node.grasp_sequence(0.4, 0.0, 0.05)

    node.get_logger().info('ALL DONE!')
    rclpy.shutdown()

if __name__ == '__main__':
    main()