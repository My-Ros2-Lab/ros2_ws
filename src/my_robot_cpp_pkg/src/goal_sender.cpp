#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

using NavToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavToPose = rclcpp_action::ClientGoalHandle<NavToPose>;

class GoalSender : public rclcpp::Node {
public:
  GoalSender() : rclcpp::Node("goal_sender") {
    client_ = rclcpp_action::create_client<NavToPose>(this, "navigate_to_pose");

    RCLCPP_INFO(this->get_logger(), "Waiting for Nav2 action server...");
    while (!client_->wait_for_action_server(std::chrono::seconds(2))) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for Nav2 action server.");
        return;
      }
      RCLCPP_INFO(this->get_logger(), "Nav2 action server not available, waiting...");
    }
    RCLCPP_INFO(this->get_logger(), "Nav2 action server is ready!");
  }

  void send_goal(double x, double y, double yaw = 0.0) {
    auto goal_msg = NavToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.header.stamp = this->now();

    // Target position
    goal_msg.pose.pose.position.x = x;
    goal_msg.pose.pose.position.y = y;
    goal_msg.pose.pose.position.z = 0.0;

    // Quaternion orientation from yaw
    goal_msg.pose.pose.orientation.x = 0.0;
    goal_msg.pose.pose.orientation.y = 0.0;
    goal_msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal_msg.pose.pose.orientation.w = std::cos(yaw / 2.0);

    auto send_goal_options = rclcpp_action::Client<NavToPose>::SendGoalOptions();

    // Goal response callback
    send_goal_options.goal_response_callback =
      [this](const GoalHandleNavToPose::SharedPtr & goal_handle) {
        if (!goal_handle) {
          RCLCPP_ERROR(this->get_logger(), "Goal was rejected by Nav2!");
          rclcpp::shutdown();
        } else {
          RCLCPP_INFO(this->get_logger(), "Goal accepted by Nav2! Tracking execution...");
        }
      };

    // Feedback callback
    send_goal_options.feedback_callback =
      [this](GoalHandleNavToPose::SharedPtr, const std::shared_ptr<const NavToPose::Feedback> feedback) {
        RCLCPP_INFO(this->get_logger(), "Distance remaining: %.2f m", feedback->distance_remaining);
      };

    // Result callback
    send_goal_options.result_callback =
      [this](const GoalHandleNavToPose::WrappedResult & result) {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(this->get_logger(), "Navigation complete! Goal succeeded.");
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(this->get_logger(), "Goal was aborted by Nav2!");
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(this->get_logger(), "Goal was canceled!");
            break;
          default:
            RCLCPP_ERROR(this->get_logger(), "Unknown result code!");
            break;
        }
        rclcpp::shutdown();
      };

    RCLCPP_INFO(this->get_logger(), "Sending goal: x=%.2f y=%.2f yaw=%.2f rad", x, y, yaw);
    client_->async_send_goal(goal_msg, send_goal_options);
  }

private:
  rclcpp_action::Client<NavToPose>::SharedPtr client_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoalSender>();

  // Send goal: go to (2.0, 1.5) facing forward
  node->send_goal(2.0, 1.5, 0.0);

  rclcpp::spin(node);
  return 0;
}