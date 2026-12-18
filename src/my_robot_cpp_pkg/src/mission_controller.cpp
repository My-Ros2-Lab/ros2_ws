// mission_controller.cpp
// Combines Nav2 + colour detection into one autonomous mission

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>
#include <vector>
#include <memory>
#include <algorithm>

using NavToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavToPose = rclcpp_action::ClientGoalHandle<NavToPose>;

struct Waypoint {
    double x, y, yaw;
};

class MissionController : public rclcpp::Node {
public:
    MissionController()
        : Node("mission_controller"),
          target_found_(false),
          current_wp_(0) {

        // ── Parameters ─────────────────────────────────────────
        declare_parameter<std::vector<double>>("waypoint_x", {1.0, 2.0, 2.0, 0.5});
        declare_parameter<std::vector<double>>("waypoint_y", {0.0, 0.5, 2.0, 2.0});
        declare_parameter<std::vector<double>>("waypoint_yaw", {0.0, 0.0, M_PI / 2, M_PI});
        declare_parameter("area_threshold", 1000.0);

        auto xs = get_parameter("waypoint_x").as_double_array();
        auto ys = get_parameter("waypoint_y").as_double_array();
        auto yaws = get_parameter("waypoint_yaw").as_double_array();
        area_threshold_ = get_parameter("area_threshold").as_double();

        size_t n = std::min({xs.size(), ys.size(), yaws.size()});
        for (size_t i = 0; i < n; ++i) {
            waypoints_.push_back({xs[i], ys[i], yaws[i]});
        }

        // ── ROS Interfaces ─────────────────────────────────────
        nav_client_ = rclcpp_action::create_client<NavToPose>(this, "navigate_to_pose");

        det_sub_ = create_subscription<geometry_msgs::msg::Point>(
            "/detection/centroid", 10,
            std::bind(&MissionController::on_detect, this, std::placeholders::_1));

        // ── Start Mission ──────────────────────────────────────
        RCLCPP_INFO(get_logger(), "Waiting for Nav2 action server...");
        if (!nav_client_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(get_logger(), "Nav2 action server not available!");
            throw std::runtime_error("Nav2 action server not available");
        }
        RCLCPP_INFO(get_logger(), "Nav2 connected. Starting patrol...");
        send_next_waypoint();
    }

private:
    // ── Detection Callback ───────────────────────────────────
    void on_detect(const geometry_msgs::msg::Point::SharedPtr msg) {
        if (target_found_) return;

        if (msg->z > area_threshold_) {
            target_found_ = true;
            RCLCPP_INFO(get_logger(),
                "TARGET FOUND!  Centroid: (%.0f, %.0f)  Area: %.0fpx",
                msg->x, msg->y, msg->z);

            if (goal_handle_) {
                RCLCPP_INFO(get_logger(), "Cancelling current navigation goal...");
                nav_client_->async_cancel_goal(goal_handle_);
            } else {
                RCLCPP_INFO(get_logger(), "Mission complete! Robot stopping.");
            }
        }
    }

    // ── Navigation Helpers ───────────────────────────────────
    geometry_msgs::msg::PoseStamped make_pose(const Waypoint& wp) {
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = "map";
        p.header.stamp = get_clock()->now();
        p.pose.position.x = wp.x;
        p.pose.position.y = wp.y;
        p.pose.position.z = 0.0;
        p.pose.orientation.x = 0.0;
        p.pose.orientation.y = 0.0;
        p.pose.orientation.z = std::sin(wp.yaw / 2.0);
        p.pose.orientation.w = std::cos(wp.yaw / 2.0);
        return p;
    }

    void send_next_waypoint() {
        if (target_found_) return;

        if (current_wp_ >= static_cast<int>(waypoints_.size())) {
            current_wp_ = 0;
            RCLCPP_INFO(get_logger(), "Patrol loop complete. Restarting...");
        }

        const auto& wp = waypoints_[current_wp_];
        RCLCPP_INFO(get_logger(),
            "Waypoint %d: sending goal to (%.2f, %.2f, yaw=%.2f)",
            current_wp_, wp.x, wp.y, wp.yaw);

        auto goal = NavToPose::Goal();
        goal.pose = make_pose(wp);

        auto send_goal_options = rclcpp_action::Client<NavToPose>::SendGoalOptions();

        // Called when Nav2 accepts or rejects the goal
        send_goal_options.goal_response_callback =
            [this](std::shared_ptr<GoalHandleNavToPose> goal_handle) {
                if (!goal_handle) {
                    RCLCPP_WARN(get_logger(), "Goal was rejected by Nav2.");
                    send_next_waypoint();  // retry same waypoint
                    return;
                }
                goal_handle_ = goal_handle;
                current_wp_++;  // only advance after acceptance
                RCLCPP_INFO(get_logger(), "Goal accepted.");
            };

        // Called when the goal finishes (success, abort, or cancel)
        send_goal_options.result_callback =
            [this](const GoalHandleNavToPose::WrappedResult& result) {
                if (target_found_) return;

                switch (result.code) {
                    case rclcpp_action::ResultCode::SUCCEEDED:
                        RCLCPP_INFO(get_logger(), "Waypoint reached successfully.");
                        break;
                    case rclcpp_action::ResultCode::CANCELED:
                        RCLCPP_INFO(get_logger(), "Waypoint cancelled.");
                        return;
                    case rclcpp_action::ResultCode::ABORTED:
                        RCLCPP_WARN(get_logger(), "Waypoint aborted! Moving on...");
                        send_next_waypoint();
                        return;
                    default:
                        RCLCPP_WARN(get_logger(), "Navigation ended with unknown status.");
                        break;
                }

                if (!target_found_) {
                    send_next_waypoint();
                }
            };

        nav_client_->async_send_goal(goal, send_goal_options);
    }

    // ── Members ──────────────────────────────────────────────
    bool target_found_;
    int current_wp_;
    double area_threshold_;
    std::vector<Waypoint> waypoints_;
    rclcpp_action::Client<NavToPose>::SharedPtr nav_client_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr det_sub_;
    std::shared_ptr<GoalHandleNavToPose> goal_handle_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MissionController>();

    try {
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node->get_logger(), "Exception: %s", e.what());
    }

    rclcpp::shutdown();
    return 0;
}