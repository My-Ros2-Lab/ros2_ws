#include <rclcpp/rclcpp.hpp>
#include <my_interfaces/msg/robot_status.hpp>
#include <builtin_interfaces/msg/time.hpp>   // ✅ ADD THIS

#include <chrono>

using RS = my_interfaces::msg::RobotStatus;

class StatusPublisher : public rclcpp::Node {
public:
  StatusPublisher() : rclcpp::Node("status_pub") {

    pub_ = this->create_publisher<RS>(
        "/robot/status", 10);

    timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        [this]() { this->publish_status(); }
    );
  }

private:
  void publish_status() {
    RS msg;

    // Header
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "base_link";

    // Data
    msg.robot_name = "Shehu-Bot";
    msg.robot_id = 1;
    msg.linear_velocity = 0.5f;
    msg.angular_velocity = 0.0f;
    msg.is_moving = true;
    msg.battery_percentage = 82.5f;
    msg.status_message = "Navigating";
    msg.error_code = RS::STATUS_OK;

    // Publish
    pub_->publish(msg);

    // Log
    RCLCPP_INFO(
        this->get_logger(),
        "%s batt=%.1f%%",
        msg.status_message.c_str(),
        msg.battery_percentage
    );
  }

  rclcpp::Publisher<RS>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  rclcpp::spin(std::make_shared<StatusPublisher>());

  rclcpp::shutdown();
  return 0;
}
