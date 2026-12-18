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
from visualization_msgs.msg import MarkerArray, Marker
import time
import random

class ArmPlanner(Node):
    def __init__(self):
        super().__init__('arm_planner')
        self._action_client = ActionClient(self, MoveGroup, 'move_action')
        self._collision_pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        self._attached_pub = self.create_publisher(AttachedCollisionObject, '/attached_collision_object', 10)
        self._marker_pub = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        
        self.get_logger().info('Waiting for move_group action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Connected!')
        
        # Vision database: maps object name -> color
        self.vision_db = {}
        self.objects = []  # List of (name, x, y, z, color)

    # ── VISION SYSTEM ──
    def setup_scene(self):
        """Create 3x3 grid of colored objects"""
        self.get_logger().info('Setting up 3x3 sorting grid...')
        
        # Grid positions (x, y) - z is table height
        positions = [
            (0.32, -0.08), (0.32, 0.00), (0.32, 0.08),
            (0.40, -0.08), (0.40, 0.00), (0.40, 0.08),
            (0.48, -0.08), (0.48, 0.00), (0.48, 0.08),
        ]
        
        # 3 red, 3 blue, 3 black - shuffled
        colors = ['red']*3 + ['blue']*3 + ['black']*3
        random.seed(42)  # For reproducible demo
        random.shuffle(colors)
        
        color_rgb = {
            'red':   (1.0, 0.0, 0.0),
            'blue':  (0.0, 0.0, 1.0),
            'black': (0.1, 0.1, 0.1),
        }
        
        markers = MarkerArray()
        
        for i, ((x, y), color) in enumerate(zip(positions, colors)):
            name = f'obj_{i}_{color}'
            z = 0.05
            
            # Store in vision database
            self.vision_db[name] = color
            self.objects.append((name, x, y, z, color))
            
            # Add collision object (for MoveIt planning)
            self.add_collision_object(name, x, y, z, [0.06, 0.06, 0.06])
            
            # Add visual marker (for color in RViz)
            marker = Marker()
            marker.header.frame_id = 'panda_link0'
            marker.ns = 'sorting_objects'
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = z
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.06
            marker.scale.y = 0.06
            marker.scale.z = 0.06
            r, g, b = color_rgb[color]
            marker.color.r = r
            marker.color.g = g
            marker.color.b = b
            marker.color.a = 1.0
            markers.markers.append(marker)
            
            self.get_logger().info(f'  [{i}] {name} at ({x:.2f}, {y:.2f}) -> {color.upper()}')
        
        self._marker_pub.publish(markers)
        self.get_logger().info('Scene setup complete!')
        time.sleep(2.0)

    def detect_color(self, x, y, tolerance=0.02):
        """Simulated vision: detect color of object at position (x,y)"""
        self.get_logger().info(f'  [VISION] Scanning position ({x:.2f}, {y:.2f})...')
        time.sleep(1.5)  # Simulate camera processing time
        
        for name, ox, oy, oz, color in self.objects:
            if abs(ox - x) < tolerance and abs(oy - y) < tolerance:
                self.get_logger().info(f'  [VISION] DETECTED: {color.upper()} ({name})')
                return name, color
        
        self.get_logger().warn('  [VISION] No object detected!')
        return None, None

    # ── COLLISION & ATTACH ──
    def add_collision_object(self, name, x, y, z, dims):
        co = CollisionObject()
        co.id = name
        co.header.frame_id = 'panda_link0'
        co.operation = CollisionObject.ADD

        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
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
        time.sleep(0.5)

    def remove_collision_object(self, name):
        co = CollisionObject()
        co.id = name
        co.header.frame_id = 'panda_link0'
        co.operation = CollisionObject.REMOVE
        self._collision_pub.publish(co)
        time.sleep(0.3)

    def attach_object(self, object_name, link_name='panda_link8'):
        self.get_logger().info(f'  [GRASP] Attaching {object_name}')
        aco = AttachedCollisionObject()
        aco.link_name = link_name
        aco.object.id = object_name
        aco.object.operation = CollisionObject.ADD
        self._attached_pub.publish(aco)
        time.sleep(0.8)

    def detach_object(self, object_name):
        self.get_logger().info(f'  [GRASP] Dropping {object_name}')
        aco = AttachedCollisionObject()
        aco.object.id = object_name
        aco.object.operation = CollisionObject.REMOVE
        self._attached_pub.publish(aco)
        time.sleep(0.8)

    # ── ARM MOVEMENT ──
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
            self.get_logger().error(f'FAILED: {description}')
        time.sleep(0.8)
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
        time.sleep(0.5)

    # ── SORTING LOGIC ──
    def get_drop_zone(self, color):
        """Return drop position based on color"""
        zones = {
            'red':   (0.30,  0.35, 0.05),  # LEFT
            'blue':  (0.30, -0.35, 0.05),  # RIGHT
            'black': (0.65,  0.00, 0.05),  # BACK
        }
        return zones.get(color, (0.3, 0.0, 0.05))

    def sort_all_objects(self):
        """Main sorting loop: scan, detect, pick, sort"""
        self.get_logger().info('\n========================================')
        self.get_logger().info('  STARTING COLOR SORTING OPERATION')
        self.get_logger().info('========================================\n')
        
        # Open gripper to start
        self.control_gripper(open_gripper=True)
        
        # Process each object in the grid
        for i, (name, x, y, z, true_color) in enumerate(self.objects):
            self.get_logger().info(f'\n--- OBJECT {i+1}/9 ---')
            
            # 1. SCAN: Move camera above object
            self.move_to_pose_blocking(x, y, z + 0.2, f'1. Scanning object at ({x:.2f}, {y:.2f})')
            
            # 2. VISION: Detect color
            detected_name, detected_color = self.detect_color(x, y)
            if not detected_color:
                self.get_logger().error('Skipping - no object found')
                continue
            
            # 3. PICK: Move down, grasp, attach
            self.move_to_pose_blocking(x, y, z + 0.08, '2. Lowering to grasp')
            self.control_gripper(open_gripper=False)
            self.attach_object(detected_name)
            
            # 4. LIFT: Pick up
            self.move_to_pose_blocking(x, y, z + 0.25, '3. Lifting object')
            
            # 5. SORT: Move to color zone
            drop_x, drop_y, drop_z = self.get_drop_zone(detected_color)
            self.move_to_pose_blocking(drop_x, drop_y, drop_z + 0.2, 
                f'4. Moving to {detected_color.upper()} zone ({drop_x:.2f}, {drop_y:.2f})')
            
            # 6. DROP: Lower, detach, open
            self.move_to_pose_blocking(drop_x, drop_y, drop_z + 0.08, '5. Lowering to drop')
            self.detach_object(detected_name)
            self.control_gripper(open_gripper=True)
            
            # 7. RETREAT
            self.move_to_pose_blocking(drop_x, drop_y, drop_z + 0.25, '6. Retreating')
            
            self.get_logger().info(f'✓ SORTED: {detected_color} -> {detected_color.upper()} ZONE')
        
        self.get_logger().info('\n========================================')
        self.get_logger().info('  SORTING COMPLETE!')
        self.get_logger().info('========================================')

def main():
    rclpy.init()
    node = ArmPlanner()
    
    # Setup the 3x3 grid with colored objects
    node.setup_scene()
    
    # Run the sorting operation
    node.sort_all_objects()
    
    node.get_logger().info('ALL DONE! Check RViz for sorted colors.')
    rclpy.shutdown()

if __name__ == '__main__':
    main()