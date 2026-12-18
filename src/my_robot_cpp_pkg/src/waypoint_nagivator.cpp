#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/follow_waypoints.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

using FW = nav2_msgs::action::FollowWaypoints;
using GoalHandleFW = rclcpp_action::ClientGoalHandle<FW>;

class WaypointNavigator : public rclcpp::Node {
public:
  WaypointNavigator() : rclcpp::Node("wp_nav") {
    client_ = rclcpp_action::create_client<FW>(this, "follow_waypoints");

    RCLCPP_INFO(this->get_logger(), "Waiting for Nav2 waypoint follower action server...");
    while (!client_->wait_for_action_server(std::chrono::seconds(2))) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for Nav2 action server.");
        return;
      }
      RCLCPP_INFO(this->get_logger(), "Nav2 waypoint follower server not available, waiting...");
    }
    RCLCPP_INFO(this->get_logger(), "Nav2 waypoint follower action server is ready!");
  }

  geometry_msgs::msg::PoseStamped make_pose(double x, double y, double yaw) {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.header.stamp = this->now();
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.position.z = 0.0;
    
    // Convert yaw to quaternion orientation around Z axis
    p.pose.orientation.x = 0.0;
    p.pose.orientation.y = 0.0;
    p.pose.orientation.z = std::sin(yaw / 2.0);
    p.pose.orientation.w = std::cos(yaw / 2.0);
    return p;
  }

  void navigate() {
    auto goal = FW::Goal();
    goal.poses = {
        make_pose(2.0, 0.0, 0.0),
        make_pose(2.0, 2.0, M_PI / 2.0),
        make_pose(0.0, 2.0, M_PI),
        make_pose(0.0, 0.0, -M_PI / 2.0),
    };

    RCLCPP_INFO(this->get_logger(), "Sending %zu waypoints to Nav2...", goal.poses.size());

    auto opts = rclcpp_action::Client<FW>::SendGoalOptions();

    // Goal response callback
    opts.goal_response_callback =
      [this](const GoalHandleFW::SharedPtr & goal_handle) {
        if (!goal_handle) {
          RCLCPP_ERROR(this->get_logger(), "Waypoint navigation goal was rejected by Nav2!");
          rclcpp::shutdown();
        } else {
          RCLCPP_INFO(this->get_logger(), "Waypoint goal accepted by Nav2! Beginning loop...");
        }
      };

    // Feedback callback
    opts.feedback_callback =
      [this](GoalHandleFW::SharedPtr, const std::shared_ptr<const FW::Feedback> fb) {
        RCLCPP_INFO(this->get_logger(), "Currently executing waypoint index: %u", fb->current_waypoint);
      };

    // Result callback
    opts.result_callback =
      [this](const GoalHandleFW::WrappedResult & result) {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(this->get_logger(), "All waypoints completed successfully!");
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(this->get_logger(), "Waypoint navigation was aborted!");
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(this->get_logger(), "Waypoint navigation was canceled!");
            break;
          default:
            RCLCPP_ERROR(this->get_logger(), "Unknown result code!");
            break;
        }
        rclcpp::shutdown();
      };

    client_->async_send_goal(goal, opts);
  }

private:
  rclcpp_action::Client<FW>::SharedPtr client_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto n = std::make_shared<WaypointNavigator>();
  n->navigate();
  rclcpp::spin(n);
  return 0;
}