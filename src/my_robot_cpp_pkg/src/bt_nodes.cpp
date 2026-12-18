#include <behaviortree_cpp/behavior_tree.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <chrono>

// Condition Node: Check battery status
class CheckBattery : public BT::ConditionNode {
private:
  float battery_ = 100.0f;
  float threshold_ = 20.0f;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_;

public:
  CheckBattery(const std::string& name, const BT::NodeConfig& cfg)
    : BT::ConditionNode(name, cfg) {}

  void init(rclcpp::Node::SharedPtr node) {
    node_ = node;
    sub_ = node_->create_subscription<std_msgs::msg::Float32>(
      "/battery_level", 10,
      [this](const std_msgs::msg::Float32::SharedPtr msg) {
        battery_ = msg->data;
      });
  }

  BT::NodeStatus tick() override {
    if (battery_ > threshold_) {
      return BT::NodeStatus::SUCCESS;
    }
    if (node_) {
      RCLCPP_WARN(node_->get_logger(), "Battery low: %.1f%%! Aborting mission.", battery_);
    }
    return BT::NodeStatus::FAILURE;
  }

  static BT::PortsList providedPorts() {
    return {};
  }
};

// Action Node: Navigate to waypoint (Asynchronous Stateful Node)
class NavigateToWaypoint : public BT::StatefulActionNode {
private:
  double x_ = 0.0;
  double y_ = 0.0;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Time start_time_;

public:
  NavigateToWaypoint(const std::string& name, const BT::NodeConfig& cfg)
    : BT::StatefulActionNode(name, cfg) {}

  void init(rclcpp::Node::SharedPtr node) {
    node_ = node;
  }

  BT::NodeStatus onStart() override {
    getInput("x", x_);
    getInput("y", y_);

    if (node_) {
      RCLCPP_INFO(node_->get_logger(), "Navigating to (%.1f, %.1f)", x_, y_);
      start_time_ = node_->get_clock()->now();
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {
    if (!node_) return BT::NodeStatus::FAILURE;

    double elapsed = (node_->get_clock()->now() - start_time_).seconds();

    // Simulate 3.0 second travel duration
    if (elapsed < 3.0) {
      return BT::NodeStatus::RUNNING;
    }

    RCLCPP_INFO(node_->get_logger(), "Reached (%.1f, %.1f)", x_, y_);
    return BT::NodeStatus::SUCCESS;
  }

  void onHalted() override {
    if (node_) {
      RCLCPP_WARN(node_->get_logger(), "Navigation to (%.1f, %.1f) halted!", x_, y_);
    }
  }

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("x", "X target coordinate"),
      BT::InputPort<double>("y", "Y target coordinate")
    };
  }
};