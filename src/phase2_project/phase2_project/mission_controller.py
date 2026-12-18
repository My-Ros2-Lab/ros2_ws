#!/usr/bin/env python3
"""
mission_controller.py  (Phase 2, Section 10)

Top-level coordinator: patrols waypoints with Nav2, and when the colour
detector confirms the target it stops the patrol and drives up to the target.

State machine:
  WAIT_NAV2 -> PATROL -> STOPPING -> SETTLE (-> SEARCH) -> APPROACH -> ALIGN -> DONE
  WAIT_NAV2 : wait until bt_navigator is ACTIVE, the action server is up and
              the map->base_link transform exists (SLAM or AMCL is running)
  PATROL    : send waypoints one by one, looping up to max_patrol_loops times
  STOPPING  : target confirmed -> cancel the active patrol goal
  SETTLE    : hold still, then take a FRESH detection. Camera frames arrive late
              on a slow PC, so a frame taken while turning gives a wrong bearing.
  SEARCH    : target left the view while braking -> turn slowly until seen again
  APPROACH  : bearing from the camera (pixel column) + distance from the LiDAR
              -> target position on the map -> Nav2 goal stop_distance short of it
  ALIGN     : rotate on the spot until the robot points straight at the target
  DONE      : publish zero velocity, mission over

Subscribes:  /detection/centroid  (geometry_msgs/Point, z = blob area)
             /scan                (sensor_msgs/LaserScan)
Publishes:   /cmd_vel             (zero while settling, rotation for SEARCH/ALIGN)
Action:      navigate_to_pose     (nav2_msgs/NavigateToPose)

Parameters:
  waypoints         flat list [x, y, yaw_deg, x, y, yaw_deg, ...] in the map frame
  target_min_area   blob area (px) that counts as "target found"   (default 1000)
  confirm_frames    detections needed to confirm the target (default 2) - rejects noise
  confirm_window_sec  max gap between those detections, sim seconds (default 3.0)
  max_patrol_loops  give up after this many full loops (default 3)
  approach_target   drive up to the target after finding it (default True)
  stop_distance     final distance robot centre -> target face, m (default 0.6)
  camera_hfov       camera horizontal field of view, rad (default 1.047)
  image_width       camera image width, px (default 640)
  settle_sec        how long to hold still before measuring, sim s (default 2.0)
  align_tolerance_deg  final heading error allowed (default 4.0)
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
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

WAIT_NAV2 = 'WAIT_NAV2'
PATROL = 'PATROL'
STOPPING = 'STOPPING'
SETTLE = 'SETTLE'
SEARCH = 'SEARCH'
APPROACH = 'APPROACH'
ALIGN = 'ALIGN'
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
        self.declare_parameter('confirm_frames', 2)
        self.declare_parameter('confirm_window_sec', 3.0)
        self.declare_parameter('max_patrol_loops', 3)
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('approach_target', True)
        self.declare_parameter('stop_distance', 0.6)
        self.declare_parameter('camera_hfov', 1.047)
        self.declare_parameter('image_width', 640.0)
        self.declare_parameter('settle_sec', 2.0)
        self.declare_parameter('align_tolerance_deg', 4.0)

        flat = [float(v) for v in self.get_parameter('waypoints').value]
        if not flat or len(flat) % 3 != 0:
            raise ValueError('waypoints must be a flat list of [x, y, yaw_deg] triples')
        self.waypoints = [(flat[i], flat[i + 1], math.radians(flat[i + 2]))
                          for i in range(0, len(flat), 3)]
        self.min_area = float(self.get_parameter('target_min_area').value)
        self.confirm_frames = int(self.get_parameter('confirm_frames').value)
        self.confirm_window = Duration(
            seconds=float(self.get_parameter('confirm_window_sec').value))
        self.max_loops = int(self.get_parameter('max_patrol_loops').value)
        self.global_frame = str(self.get_parameter('global_frame').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)
        self.approach = bool(self.get_parameter('approach_target').value)
        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.camera_hfov = float(self.get_parameter('camera_hfov').value)
        self.image_width = float(self.get_parameter('image_width').value)
        self.settle = Duration(seconds=float(self.get_parameter('settle_sec').value))
        self.align_tol = math.radians(float(self.get_parameter('align_tolerance_deg').value))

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
        self.target_msg = None         # latest detection of the confirmed target
        self.last_scan = None
        self.fresh_det = None          # detection received while SETTLE/SEARCH
        self.fresh_det_time = None
        self.phase_start = self.get_clock().now()   # start of SETTLE/SEARCH/ALIGN
        self.search_dir = 1.0
        self.target_xy = None          # target position on the map

        # ROS interfaces
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.det_sub = self.create_subscription(
            Point, '/detection/centroid', self.on_detection, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.timer = self.create_timer(0.1, self.tick)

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
        elif self.state == SETTLE:
            self.tick_settle()
        elif self.state == SEARCH:
            self.tick_search()
        elif self.state == ALIGN:
            self.tick_align()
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
                self.after_stopped()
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
            self.after_stopped()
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
    def on_scan(self, msg):
        self.last_scan = msg

    def on_detection(self, msg):
        if msg.z < self.min_area:
            return
        if self.state == STOPPING:
            self.target_msg = msg  # keep the freshest view while braking
            return
        if self.state == SETTLE:
            self.fresh_det = msg
            self.fresh_det_time = self.get_clock().now()
            return
        if self.state == SEARCH:
            self.get_logger().info('Target back in view.')
            self.target_msg = msg
            self.enter_settle()
            return
        if self.state != PATROL:
            return
        now = self.get_clock().now()
        if self.last_hit_time is None or (now - self.last_hit_time) > self.confirm_window:
            self.hits = 0
        self.hits += 1
        self.last_hit_time = now
        if self.hits >= self.confirm_frames:
            self.on_target_found(msg)

    def on_target_found(self, msg):
        self.state = STOPPING
        self.target_msg = msg
        self.get_logger().info(
            f'TARGET FOUND! centroid=({msg.x:.0f},{msg.y:.0f}) area={msg.z:.0f}px')
        if self.goal_handle is not None:
            self.get_logger().info('Cancelling current Nav2 goal...')
            self.goal_handle.cancel_goal_async()
            # on_result() fires with CANCELED and calls after_stopped()
        elif not self.goal_pending:
            self.after_stopped()
        # else: on_goal_response() will cancel the goal as soon as it is accepted

    # ------------------------------------------------------------------ settle / search
    def after_stopped(self):
        """Patrol goal is gone. Measure and approach the target, or finish here."""
        if not self.approach:
            self.finish_stop('Mission complete: robot stopped where it found the target.')
            return
        self.enter_settle()

    def enter_settle(self):
        self.state = SETTLE
        self.phase_start = self.get_clock().now()
        self.fresh_det = None
        self.fresh_det_time = None
        self.cmd_pub.publish(Twist())
        self.get_logger().info('Holding still to measure the target...')

    def tick_settle(self):
        self.cmd_pub.publish(Twist())
        now = self.get_clock().now()
        measure_from = self.phase_start + self.settle
        if not now >= measure_from:
            return
        if self.fresh_det is not None and self.fresh_det_time >= measure_from:
            self.start_approach(self.fresh_det)
            return
        if (now - measure_from) > Duration(seconds=4.0):
            self.enter_search()

    def enter_search(self):
        last = self.fresh_det or self.target_msg
        # turn towards the side of the image where the target was last seen
        self.search_dir = 1.0 if (last is None or last.x < self.image_width / 2.0) else -1.0
        self.state = SEARCH
        self.phase_start = self.get_clock().now()
        self.get_logger().info(
            f'Target not in view - turning {"left" if self.search_dir > 0 else "right"} '
            'to find it...')

    def tick_search(self):
        if (self.get_clock().now() - self.phase_start) > Duration(seconds=30.0):
            self.finish_stop('Lost the target - mission stopped.')
            return
        cmd = Twist()
        cmd.angular.z = 0.4 * self.search_dir
        self.cmd_pub.publish(cmd)

    # ------------------------------------------------------------------ approach
    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, Time())
        except Exception:  # noqa: BLE001
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x, tf.transform.translation.y, yaw

    def measure_target(self, det):
        """Return ((tx, ty, dist, bearing), '') or (None, reason)."""
        scan = self.last_scan
        if scan is None or not scan.ranges or scan.angle_increment == 0.0:
            return None, 'no LiDAR scan'

        # Pixel column -> bearing in the robot frame (+ = left, like ROS)
        half = self.image_width / 2.0
        bearing = -((det.x - half) / half) * (self.camera_hfov / 2.0)

        # LiDAR distance along that bearing (closest valid beam within +-3 beams)
        n = len(scan.ranges)
        centre = int(round((bearing - scan.angle_min) / scan.angle_increment))
        ranges = []
        for k in range(centre - 3, centre + 4):
            r = scan.ranges[k % n]
            if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                ranges.append(r)
        if not ranges:
            return None, 'no LiDAR return in the target direction'
        dist = min(ranges)

        pose = self.robot_pose()
        if pose is None:
            return None, f'no {self.global_frame}->{self.robot_frame} transform'
        rx, ry, yaw = pose
        heading = yaw + bearing
        return (rx + dist * math.cos(heading), ry + dist * math.sin(heading),
                dist, bearing), ''

    def start_approach(self, det):
        meas, reason = self.measure_target(det)
        if meas is None:
            self.get_logger().warn(f'Cannot measure target ({reason}) - stopping here.')
            self.finish_stop('Mission complete: robot stopped where it found the target.')
            return
        tx, ty, dist, bearing = meas
        self.target_xy = (tx, ty)
        self.get_logger().info(
            f'Target measured: {dist:.2f} m away, bearing {math.degrees(bearing):.0f} deg, '
            f'map position x={tx:.2f} y={ty:.2f}')

        travel = dist - self.stop_distance
        if travel < 0.05:
            self.enter_align()
            return
        rx, ry, _ = self.robot_pose()
        heading = math.atan2(ty - ry, tx - rx)
        gx = rx + travel * math.cos(heading)
        gy = ry + travel * math.sin(heading)
        self.state = APPROACH
        self.get_logger().info(
            f'Approaching target: goal x={gx:.2f} y={gy:.2f} yaw={math.degrees(heading):.0f} deg')
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = self.make_pose(gx, gy, heading)
        self.goal_pending = True
        self.nav_client.send_goal_async(nav_goal).add_done_callback(
            self.on_approach_response)

    def on_approach_response(self, future):
        self.goal_pending = False
        try:
            gh = future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'send_goal failed: {e}')
            gh = None
        if gh is None or not gh.accepted:
            self.get_logger().warn('Approach goal rejected by Nav2 - turning to face target here.')
            self.enter_align()
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(self.on_approach_result)

    def on_approach_result(self, future):
        self.goal_handle = None
        try:
            status = future.result().status
        except Exception:  # noqa: BLE001
            status = GoalStatus.STATUS_UNKNOWN
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(
                f'Approach ended with {STATUS_NAMES.get(status, status)} - '
                'turning to face target from here.')
        self.enter_align()

    # ------------------------------------------------------------------ align
    def enter_align(self):
        self.state = ALIGN
        self.phase_start = self.get_clock().now()
        self.get_logger().info('Turning to face the target...')

    def tick_align(self):
        timed_out = (self.get_clock().now() - self.phase_start) > Duration(seconds=20.0)
        pose = self.robot_pose()
        if pose is None or self.target_xy is None:
            if timed_out:
                self.finish_stop('Mission complete: robot stopped near the target.')
            return
        rx, ry, yaw = pose
        tx, ty = self.target_xy
        err = math.atan2(ty - ry, tx - rx) - yaw
        err = math.atan2(math.sin(err), math.cos(err))   # wrap to [-pi, pi]
        if abs(err) <= self.align_tol:
            self.finish_stop(
                f'Mission complete: robot arrived at the target and is facing it '
                f'({math.hypot(tx - rx, ty - ry):.2f} m away).')
            return
        if timed_out:
            self.finish_stop('Mission complete: robot stopped near the target '
                             f'(still {math.degrees(err):.0f} deg off).')
            return
        cmd = Twist()
        w = max(-0.6, min(0.6, 1.2 * err))
        if abs(w) < 0.2:
            w = math.copysign(0.2, err)
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)

    def finish_stop(self, message='Mission complete.'):
        if self.state == DONE:
            return
        self.state = DONE
        self.zero_cmds_left = 20  # 2 s of zero velocity at 10 Hz
        self.cmd_pub.publish(Twist())
        self.get_logger().info(message)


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
