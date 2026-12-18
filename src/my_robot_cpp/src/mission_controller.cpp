// mission_controller.cpp  (Phase 2, Section 10) - C++ twin of mission_controller.py
//
// Patrols waypoints with Nav2; when the colour detector confirms the target it
// stops, measures the target (camera bearing + LiDAR range), drives up to it and
// turns to face it.
//   WAIT_NAV2 -> PATROL -> STOPPING -> SETTLE (-> SEARCH) -> APPROACH -> ALIGN -> DONE
// Parameters: waypoints [x, y, yaw_deg, ...], target_min_area, confirm_frames,
//             confirm_window_sec, max_patrol_loops, global_frame, robot_frame,
//             approach_target, stop_distance, camera_hfov, image_width,
//             settle_sec, align_tolerance_deg

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;
using NavToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavToPose>;
using GetState = lifecycle_msgs::srv::GetState;

struct Waypoint
{
  double x, y, yaw;
};

// The goal-response callback type differs between rclcpp versions
// (shared_future<GoalHandle> in older releases, GoalHandle::SharedPtr in newer).
// These two overloads let one generic lambda work with both.
inline GoalHandleNav::SharedPtr unwrap(const GoalHandleNav::SharedPtr & gh) {return gh;}
inline GoalHandleNav::SharedPtr unwrap(std::shared_future<GoalHandleNav::SharedPtr> f)
{
  return f.get();
}

class MissionController : public rclcpp::Node
{
public:
  enum class Mode { WAIT_NAV2, PATROL, STOPPING, SETTLE, SEARCH, APPROACH, ALIGN, DONE };

  MissionController()
  : rclcpp::Node("mission_controller")
  {
    const std::vector<double> default_wps = {
      1.5, 1.5, 90.0,
      -1.5, 1.5, 180.0,
      -1.5, -1.5, -90.0,
      1.5, -1.5, -45.0};
    const auto flat = declare_parameter<std::vector<double>>("waypoints", default_wps);
    min_area_ = declare_parameter<double>("target_min_area", 1000.0);
    confirm_frames_ = declare_parameter<int>("confirm_frames", 2);
    confirm_window_ = declare_parameter<double>("confirm_window_sec", 3.0);
    max_loops_ = declare_parameter<int>("max_patrol_loops", 3);
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_link");
    approach_ = declare_parameter<bool>("approach_target", true);
    stop_distance_ = declare_parameter<double>("stop_distance", 0.6);
    camera_hfov_ = declare_parameter<double>("camera_hfov", 1.047);
    image_width_ = declare_parameter<double>("image_width", 640.0);
    settle_sec_ = declare_parameter<double>("settle_sec", 2.0);
    align_tol_ = declare_parameter<double>("align_tolerance_deg", 4.0) * M_PI / 180.0;

    if (flat.empty() || flat.size() % 3 != 0) {
      throw std::runtime_error("waypoints must be a flat list of [x, y, yaw_deg] triples");
    }
    for (size_t i = 0; i < flat.size(); i += 3) {
      waypoints_.push_back({flat[i], flat[i + 1], flat[i + 2] * M_PI / 180.0});
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    nav_client_ = rclcpp_action::create_client<NavToPose>(this, "navigate_to_pose");
    state_client_ = create_client<GetState>("/bt_navigator/get_state");
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    det_sub_ = create_subscription<geometry_msgs::msg::Point>(
      "/detection/centroid", 10,
      [this](geometry_msgs::msg::Point::ConstSharedPtr msg) {on_detection(msg);});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {last_scan_ = msg;});
    next_goal_time_ = now();
    phase_start_ = now();
    timer_ = create_wall_timer(100ms, [this]() {tick();});

    RCLCPP_INFO(
      get_logger(), "Mission controller up: %zu waypoints, target area >= %.0fpx for %d "
      "frames. Waiting for Nav2...", waypoints_.size(), min_area_, confirm_frames_);
  }

private:
  static double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
  double since(const rclcpp::Time & t) {return (now() - t).seconds();}

  // ---------------------------------------------------------------- main loop
  void tick()
  {
    switch (mode_) {
      case Mode::WAIT_NAV2:
        check_nav2_ready();
        break;
      case Mode::PATROL:
        if (need_goal_ && !goal_pending_ && !goal_handle_ && now() >= next_goal_time_) {
          need_goal_ = false;
          send_next_goal();
        }
        break;
      case Mode::SETTLE:
        tick_settle();
        break;
      case Mode::SEARCH:
        tick_search();
        break;
      case Mode::ALIGN:
        tick_align();
        break;
      case Mode::DONE:
        if (zero_cmds_left_ > 0) {
          cmd_pub_->publish(geometry_msgs::msg::Twist());
          --zero_cmds_left_;
        }
        break;
      default:
        break;
    }
  }

  // ---------------------------------------------------------------- startup
  void check_nav2_ready()
  {
    if (state_request_in_flight_) {
      return;
    }
    if (!state_client_->service_is_ready() || !nav_client_->action_server_is_ready()) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for Nav2 (bt_navigator)...");
      return;
    }
    if (!tf_buffer_->canTransform(global_frame_, robot_frame_, tf2::TimePointZero)) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for %s->%s transform (SLAM/AMCL)...",
        global_frame_.c_str(), robot_frame_.c_str());
      return;
    }
    state_request_in_flight_ = true;
    state_client_->async_send_request(
      std::make_shared<GetState::Request>(),
      [this](rclcpp::Client<GetState>::SharedFuture future) {on_nav2_state(future);});
  }

  void on_nav2_state(rclcpp::Client<GetState>::SharedFuture future)
  {
    state_request_in_flight_ = false;
    auto res = future.get();
    if (!res || mode_ != Mode::WAIT_NAV2) {
      return;
    }
    if (res->current_state.id != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000, "bt_navigator is %s, waiting for active...",
        res->current_state.label.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "Nav2 is active. Mission started - patrolling.");
    mode_ = Mode::PATROL;
    need_goal_ = true;
  }

  // ---------------------------------------------------------------- patrol
  geometry_msgs::msg::PoseStamped make_pose(double x, double y, double yaw)
  {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = global_frame_;
    p.header.stamp = now();
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.orientation.z = std::sin(yaw / 2.0);
    p.pose.orientation.w = std::cos(yaw / 2.0);
    return p;
  }

  void send_next_goal()
  {
    if (loops_done_ >= max_loops_) {
      RCLCPP_WARN(
        get_logger(), "Target not found after %d patrol loops. Mission ended.", max_loops_);
      mode_ = Mode::DONE;
      return;
    }
    const auto & wp = waypoints_[wp_index_];
    NavToPose::Goal goal;
    goal.pose = make_pose(wp.x, wp.y, wp.yaw);
    RCLCPP_INFO(
      get_logger(), "Waypoint %zu/%zu (loop %d): x=%.2f y=%.2f yaw=%.0f deg",
      wp_index_ + 1, waypoints_.size(), loops_done_ + 1, wp.x, wp.y, wp.yaw * 180.0 / M_PI);

    rclcpp_action::Client<NavToPose>::SendGoalOptions opts;
    opts.goal_response_callback = [this](auto gh_or_future) {
        on_goal_response(unwrap(gh_or_future));
      };
    opts.result_callback = [this](const GoalHandleNav::WrappedResult & result) {
        on_result(result);
      };
    goal_pending_ = true;
    nav_client_->async_send_goal(goal, opts);
  }

  void on_goal_response(GoalHandleNav::SharedPtr gh)
  {
    goal_pending_ = false;
    if (!gh) {
      if (mode_ == Mode::STOPPING) {
        after_stopped();
        return;
      }
      RCLCPP_WARN(get_logger(), "Goal rejected by Nav2, retrying in 2 s...");
      retry_later(2.0);
      return;
    }
    goal_handle_ = gh;
    if (mode_ == Mode::STOPPING) {
      RCLCPP_INFO(get_logger(), "Cancelling just-accepted goal.");
      nav_client_->async_cancel_goal(gh);
    }
  }

  void on_result(const GoalHandleNav::WrappedResult & result)
  {
    goal_handle_.reset();
    if (mode_ == Mode::STOPPING) {
      after_stopped();
      return;
    }
    if (mode_ != Mode::PATROL) {
      return;
    }
    double delay = 1.0;
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_INFO(get_logger(), "Reached waypoint %zu.", wp_index_ + 1);
      delay = 0.5;
    } else {
      RCLCPP_WARN(
        get_logger(), "Waypoint %zu did not succeed (code %d) - skipping to next.",
        wp_index_ + 1, static_cast<int>(result.code));
    }
    ++wp_index_;
    if (wp_index_ >= waypoints_.size()) {
      wp_index_ = 0;
      ++loops_done_;
      RCLCPP_INFO(get_logger(), "Patrol loop %d complete.", loops_done_);
    }
    retry_later(delay);
  }

  void retry_later(double seconds)
  {
    need_goal_ = true;
    next_goal_time_ = now() + rclcpp::Duration::from_seconds(seconds);
  }

  // ---------------------------------------------------------------- detection
  void on_detection(const geometry_msgs::msg::Point::ConstSharedPtr & msg)
  {
    if (msg->z < min_area_) {
      return;
    }
    switch (mode_) {
      case Mode::STOPPING:
        target_ = *msg;  // keep the freshest view while braking
        return;
      case Mode::SETTLE:
        fresh_det_ = *msg;
        fresh_det_time_ = now();
        has_fresh_det_ = true;
        return;
      case Mode::SEARCH:
        RCLCPP_INFO(get_logger(), "Target back in view.");
        target_ = *msg;
        enter_settle();
        return;
      case Mode::PATROL:
        break;
      default:
        return;
    }
    const auto t = now();
    if (!has_last_hit_ || (t - last_hit_time_).seconds() > confirm_window_) {
      hits_ = 0;
    }
    ++hits_;
    last_hit_time_ = t;
    has_last_hit_ = true;
    if (hits_ >= confirm_frames_) {
      on_target_found(*msg);
    }
  }

  void on_target_found(const geometry_msgs::msg::Point & msg)
  {
    mode_ = Mode::STOPPING;
    target_ = msg;
    RCLCPP_INFO(
      get_logger(), "TARGET FOUND! centroid=(%.0f,%.0f) area=%.0fpx", msg.x, msg.y, msg.z);
    if (goal_handle_) {
      RCLCPP_INFO(get_logger(), "Cancelling current Nav2 goal...");
      nav_client_->async_cancel_goal(goal_handle_);
      // on_result() fires with CANCELED and calls after_stopped()
    } else if (!goal_pending_) {
      after_stopped();
    }
    // else: on_goal_response() cancels the goal as soon as it is accepted
  }

  // ---------------------------------------------------------------- settle / search
  void after_stopped()
  {
    if (!approach_) {
      finish_stop("Mission complete: robot stopped where it found the target.");
      return;
    }
    enter_settle();
  }

  void enter_settle()
  {
    mode_ = Mode::SETTLE;
    phase_start_ = now();
    has_fresh_det_ = false;
    cmd_pub_->publish(geometry_msgs::msg::Twist());
    RCLCPP_INFO(get_logger(), "Holding still to measure the target...");
  }

  void tick_settle()
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
    const double elapsed = since(phase_start_);
    if (elapsed < settle_sec_) {
      return;
    }
    // Only trust a frame that arrived after the robot had time to stop
    if (has_fresh_det_ && (fresh_det_time_ - phase_start_).seconds() >= settle_sec_) {
      start_approach(fresh_det_);
      return;
    }
    if (elapsed > settle_sec_ + 4.0) {
      enter_search();
    }
  }

  void enter_search()
  {
    const auto & last = has_fresh_det_ ? fresh_det_ : target_;
    search_dir_ = (last.x < image_width_ / 2.0) ? 1.0 : -1.0;
    mode_ = Mode::SEARCH;
    phase_start_ = now();
    RCLCPP_INFO(
      get_logger(), "Target not in view - turning %s to find it...",
      search_dir_ > 0 ? "left" : "right");
  }

  void tick_search()
  {
    if (since(phase_start_) > 30.0) {
      finish_stop("Lost the target - mission stopped.");
      return;
    }
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = 0.4 * search_dir_;
    cmd_pub_->publish(cmd);
  }

  // ---------------------------------------------------------------- approach
  bool robot_pose(double & x, double & y, double & yaw)
  {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(global_frame_, robot_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return false;
    }
    const auto & q = tf.transform.rotation;
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return true;
  }

  // Target position on the map from camera bearing + LiDAR range. Empty string = OK.
  std::string measure_target(
    const geometry_msgs::msg::Point & det, double & tx, double & ty,
    double & dist, double & bearing)
  {
    if (!last_scan_ || last_scan_->ranges.empty() || last_scan_->angle_increment == 0.0f) {
      return "no LiDAR scan";
    }
    const auto & scan = *last_scan_;
    const double half = image_width_ / 2.0;
    bearing = -((det.x - half) / half) * (camera_hfov_ / 2.0);

    const int n = static_cast<int>(scan.ranges.size());
    const int centre = static_cast<int>(std::lround((bearing - scan.angle_min) /
      scan.angle_increment));
    dist = -1.0;
    for (int k = centre - 3; k <= centre + 3; ++k) {
      const float r = scan.ranges[((k % n) + n) % n];
      if (std::isfinite(r) && r >= scan.range_min && r <= scan.range_max) {
        dist = (dist < 0.0) ? r : std::min(dist, static_cast<double>(r));
      }
    }
    if (dist < 0.0) {
      return "no LiDAR return in the target direction";
    }
    double rx, ry, yaw;
    if (!robot_pose(rx, ry, yaw)) {
      return "no " + global_frame_ + "->" + robot_frame_ + " transform";
    }
    tx = rx + dist * std::cos(yaw + bearing);
    ty = ry + dist * std::sin(yaw + bearing);
    return "";
  }

  void start_approach(const geometry_msgs::msg::Point & det)
  {
    double tx, ty, dist, bearing;
    const std::string err = measure_target(det, tx, ty, dist, bearing);
    if (!err.empty()) {
      RCLCPP_WARN(get_logger(), "Cannot measure target (%s) - stopping here.", err.c_str());
      finish_stop("Mission complete: robot stopped where it found the target.");
      return;
    }
    target_x_ = tx;
    target_y_ = ty;
    has_target_xy_ = true;
    RCLCPP_INFO(
      get_logger(), "Target measured: %.2f m away, bearing %.0f deg, map position "
      "x=%.2f y=%.2f", dist, bearing * 180.0 / M_PI, tx, ty);

    const double travel = dist - stop_distance_;
    double rx, ry, yaw;
    if (travel < 0.05 || !robot_pose(rx, ry, yaw)) {
      enter_align();
      return;
    }
    const double heading = std::atan2(ty - ry, tx - rx);
    const double gx = rx + travel * std::cos(heading);
    const double gy = ry + travel * std::sin(heading);
    mode_ = Mode::APPROACH;
    RCLCPP_INFO(
      get_logger(), "Approaching target: goal x=%.2f y=%.2f yaw=%.0f deg",
      gx, gy, heading * 180.0 / M_PI);

    NavToPose::Goal goal;
    goal.pose = make_pose(gx, gy, heading);
    rclcpp_action::Client<NavToPose>::SendGoalOptions opts;
    opts.goal_response_callback = [this](auto gh_or_future) {
        goal_pending_ = false;
        auto gh = unwrap(gh_or_future);
        if (!gh) {
          RCLCPP_WARN(
            get_logger(), "Approach goal rejected by Nav2 - turning to face target here.");
          enter_align();
          return;
        }
        goal_handle_ = gh;
      };
    opts.result_callback = [this](const GoalHandleNav::WrappedResult & result) {
        goal_handle_.reset();
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_WARN(
            get_logger(), "Approach ended with code %d - turning to face target from here.",
            static_cast<int>(result.code));
        }
        enter_align();
      };
    goal_pending_ = true;
    nav_client_->async_send_goal(goal, opts);
  }

  // ---------------------------------------------------------------- align
  void enter_align()
  {
    mode_ = Mode::ALIGN;
    phase_start_ = now();
    RCLCPP_INFO(get_logger(), "Turning to face the target...");
  }

  void tick_align()
  {
    const bool timed_out = since(phase_start_) > 20.0;
    double rx, ry, yaw;
    if (!has_target_xy_ || !robot_pose(rx, ry, yaw)) {
      if (timed_out) {
        finish_stop("Mission complete: robot stopped near the target.");
      }
      return;
    }
    const double err = wrap(std::atan2(target_y_ - ry, target_x_ - rx) - yaw);
    char buf[160];
    if (std::fabs(err) <= align_tol_) {
      std::snprintf(
        buf, sizeof(buf),
        "Mission complete: robot arrived at the target and is facing it (%.2f m away).",
        std::hypot(target_x_ - rx, target_y_ - ry));
      finish_stop(buf);
      return;
    }
    if (timed_out) {
      std::snprintf(
        buf, sizeof(buf),
        "Mission complete: robot stopped near the target (still %.0f deg off).",
        err * 180.0 / M_PI);
      finish_stop(buf);
      return;
    }
    double w = std::max(-0.6, std::min(0.6, 1.2 * err));
    if (std::fabs(w) < 0.2) {
      w = std::copysign(0.2, err);
    }
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = w;
    cmd_pub_->publish(cmd);
  }

  void finish_stop(const std::string & message)
  {
    if (mode_ == Mode::DONE) {
      return;
    }
    mode_ = Mode::DONE;
    zero_cmds_left_ = 20;  // 2 s of zero velocity at 10 Hz
    cmd_pub_->publish(geometry_msgs::msg::Twist());
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
  }

  // ---------------------------------------------------------------- members
  std::vector<Waypoint> waypoints_;
  double min_area_{1000.0};
  int confirm_frames_{2};
  double confirm_window_{3.0};
  int max_loops_{3};
  std::string global_frame_, robot_frame_;
  bool approach_{true};
  double stop_distance_{0.6};
  double camera_hfov_{1.047};
  double image_width_{640.0};
  double settle_sec_{2.0};
  double align_tol_{0.07};

  Mode mode_{Mode::WAIT_NAV2};
  size_t wp_index_{0};
  int loops_done_{0};
  GoalHandleNav::SharedPtr goal_handle_;
  bool goal_pending_{false};
  bool need_goal_{false};
  rclcpp::Time next_goal_time_;
  rclcpp::Time phase_start_;
  bool state_request_in_flight_{false};
  int hits_{0};
  bool has_last_hit_{false};
  rclcpp::Time last_hit_time_;
  int zero_cmds_left_{0};

  geometry_msgs::msg::Point target_;
  geometry_msgs::msg::Point fresh_det_;
  rclcpp::Time fresh_det_time_;
  bool has_fresh_det_{false};
  double search_dir_{1.0};
  double target_x_{0.0}, target_y_{0.0};
  bool has_target_xy_{false};
  sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<NavToPose>::SharedPtr nav_client_;
  rclcpp::Client<GetState>::SharedPtr state_client_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr det_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionController>());
  rclcpp::shutdown();
  return 0;
}
