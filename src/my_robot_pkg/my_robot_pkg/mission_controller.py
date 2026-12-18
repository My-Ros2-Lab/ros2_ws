#!/usr/bin/env python3
"""
mission_controller.py  (Phase 2, Section 10)

Top-level coordinator: patrols waypoints with Nav2 and STOPS the robot when the
colour detector confirms the target.

State machine:
  WAIT_NAV2 -> PATROL -> STOPPING -> DONE
  WAIT_NAV2 : wait until bt_navigator is ACTIVE, the action server is up and
              the map->base_link transform exists (SLAM or AMCL is running)
  PATROL    : send waypoints one by one, looping up to max_patrol_loops times
  STOPPING  : target confirmed -> cancel the active Nav2 goal
  DONE      : publish zero velocity a few times, mission over

Subscribes:  /detection/centroid  (geometry_msgs/Point, z = blob area)
Publishes:   /cmd_vel             (zero Twist after stopping)
Action:      navigate_to_pose     (nav2_msgs/NavigateToPose)

Parameters:
  waypoints         flat list [x, y, yaw_deg, x, y, yaw_deg, ...] in the map frame
  target_min_area   blob area (px) that counts as "target found"   (default 1000)
  confirm_frames    consecutive detections needed (default 3)       - rejects noise
  max_patrol_loops  give up after this many full loops (default 3)
"""
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

WAIT_NAV2 = 'WAIT_NAV2'
PATROL = 'PATROL'
STOPPING = 'STOPPING'
DONE = 'DONE'

# x, y, yaw(deg) - matches worlds/mission.world (robot starts at 0,0 facing +X)
DEFAULT_WAYPOINTS = [
    1.5, 1.5, 90.0,
    -1.5, 1.5, 180.0,
    -1.5, -1.5, -90.0,
    1.5, -1.5, -45.0,
]

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')

        self.declare_parameter('waypoints', DEFAULT_WAYPOINTS)
        self.declare_parameter('target_min_area', 1000.0)
        self.declare_parameter('confirm_frames', 3)
        self.declare_parameter('max_patrol_loops', 3)
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')

        flat = [float(v) for v in self.get_parameter('waypoints').value]
        if not flat or len(flat) % 3 != 0:
            raise ValueError('waypoints must be a flat list of [x, y, yaw_deg] triples')
        self.waypoints = [(flat[i], flat[i + 1], math.radians(flat[i + 2]))
                          for i in range(0, len(flat), 3)]
        self.min_area = float(self.get_parameter('target_min_area').value)
        self.confirm_frames = int(self.get_parameter('confirm_frames').value)
        self.max_loops = int(self.get_parameter('max_patrol_loops').value)
        self.global_frame = str(self.get_parameter('global_frame').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)

        # Mission state
        self.state = WAIT_NAV2
        self.wp_index = 0
        self.loops_done = 0
        self.goal_handle = None        # active (accepted) Nav2 goal
        self.goal_pending = False      # goal sent, waiting for accept/reject
        self.need_goal = False
        self.next_goal_time = self.get_clock().now()
        self.state_request_in_flight = False
        self.hits = 0
        self.last_hit_time = None
        self.zero_cmds_left = 0

        # ROS interfaces
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.det_sub = self.create_subscription(
            Point, '/detection/centroid', self.on_detection, 10)
        self.timer = self.create_timer(0.2, self.tick)

        self.get_logger().info(
            f'Mission controller up: {len(self.waypoints)} waypoints, '
            f'target area >= {self.min_area:.0f}px for {self.confirm_frames} frames. '
            'Waiting for Nav2...')

    # ------------------------------------------------------------------ main loop
    def tick(self):
        if self.state == WAIT_NAV2:
            self.check_nav2_ready()
        elif self.state == PATROL:
            if (self.need_goal and not self.goal_pending and self.goal_handle is None
                    and self.get_clock().now() >= self.next_goal_time):
                self.need_goal = False
                self.send_next_goal()
        elif self.state == DONE and self.zero_cmds_left > 0:
            self.cmd_pub.publish(Twist())
            self.zero_cmds_left -= 1

    # ------------------------------------------------------------------ startup
    def check_nav2_ready(self):
        if self.state_request_in_flight:
            return
        if not self.state_client.service_is_ready() or not self.nav_client.server_is_ready():
            self.get_logger().info('Waiting for Nav2 (bt_navigator)...',
                                   throttle_duration_sec=5.0)
            return
        if not self.tf_buffer.can_transform(self.global_frame, self.robot_frame, Time()):
            self.get_logger().info(
                f'Waiting for {self.global_frame}->{self.robot_frame} transform (SLAM/AMCL)...',
                throttle_duration_sec=5.0)
            return
        self.state_request_in_flight = True
        future = self.state_client.call_async(GetState.Request())
        future.add_done_callback(self.on_nav2_state)

    def on_nav2_state(self, future):
        self.state_request_in_flight = False
        try:
            res = future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'get_state failed: {e}')
            return
        if res is None or self.state != WAIT_NAV2:
            return
        if res.current_state.id != State.PRIMARY_STATE_ACTIVE:
            self.get_logger().info(
                f'bt_navigator is {res.current_state.label}, waiting for active...',
                throttle_duration_sec=5.0)
            return
        self.get_logger().info('Nav2 is active. Mission started - patrolling.')
        self.state = PATROL
        self.need_goal = True

    # ------------------------------------------------------------------ navigation
    def make_pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.global_frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        return p

    def send_next_goal(self):
        if self.loops_done >= self.max_loops:
            self.get_logger().warn(
                f'Target not found after {self.max_loops} patrol loops. Mission ended.')
            self.state = DONE
            return
        x, y, yaw = self.waypoints[self.wp_index]
        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(x, y, yaw)
        self.get_logger().info(
            f'Waypoint {self.wp_index + 1}/{len(self.waypoints)} '
            f'(loop {self.loops_done + 1}): x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f} deg')
        self.goal_pending = True
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        self.goal_pending = False
        try:
            gh = future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'send_goal failed: {e}')
            gh = None

        if gh is None or not gh.accepted:
            if self.state == STOPPING:
                self.finish_stop()
                return
            self.get_logger().warn('Goal rejected by Nav2, retrying in 2 s...')
            self.retry_later(2.0)
            return

        self.goal_handle = gh
        gh.get_result_async().add_done_callback(self.on_result)
        if self.state == STOPPING:
            # Target was confirmed while this goal was being accepted
            self.get_logger().info('Cancelling just-accepted goal.')
            gh.cancel_goal_async()

    def on_result(self, future):
        self.goal_handle = None
        try:
            status = future.result().status
        except Exception:  # noqa: BLE001
            status = GoalStatus.STATUS_UNKNOWN

        if self.state == STOPPING:
            self.finish_stop()
            return
        if self.state != PATROL:
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Reached waypoint {self.wp_index + 1}.')
            delay = 0.5
        else:
            self.get_logger().warn(
                f'Waypoint {self.wp_index + 1} ended with {STATUS_NAMES.get(status, status)}'
                ' - skipping to next.')
            delay = 1.0

        self.wp_index += 1
        if self.wp_index >= len(self.waypoints):
            self.wp_index = 0
            self.loops_done += 1
            self.get_logger().info(f'Patrol loop {self.loops_done} complete.')
        self.retry_later(delay)

    def retry_later(self, seconds):
        self.need_goal = True
        self.next_goal_time = self.get_clock().now() + Duration(seconds=seconds)

    # ------------------------------------------------------------------ detection
    def on_detection(self, msg):
        if self.state != PATROL:
            return
        if msg.z < self.min_area:
            return
        now = self.get_clock().now()
        if self.last_hit_time is None or (now - self.last_hit_time) > Duration(seconds=1.0):
            self.hits = 0
        self.hits += 1
        self.last_hit_time = now
        if self.hits >= self.confirm_frames:
            self.on_target_found(msg)

    def on_target_found(self, msg):
        self.state = STOPPING
        self.get_logger().info(
            f'TARGET FOUND! centroid=({msg.x:.0f},{msg.y:.0f}) area={msg.z:.0f}px')
        if self.goal_handle is not None:
            self.get_logger().info('Cancelling current Nav2 goal...')
            self.goal_handle.cancel_goal_async()
            # on_result() fires with CANCELED and calls finish_stop()
        elif not self.goal_pending:
            self.finish_stop()
        # else: on_goal_response() will cancel the goal as soon as it is accepted

    def finish_stop(self):
        if self.state == DONE:
            return
        self.state = DONE
        self.zero_cmds_left = 10  # 2 s of zero velocity at 5 Hz
        self.cmd_pub.publish(Twist())
        self.get_logger().info('Mission complete: robot stopped at the target.')


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
