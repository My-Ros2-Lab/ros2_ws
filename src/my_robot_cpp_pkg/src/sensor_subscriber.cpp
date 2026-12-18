#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

const float OBSTACLE_THRESHOLD = 0.5;

class SensorSubscriber : public rclcpp::Node {
public:
    SensorSubscriber() : rclcpp::Node("sensor_sub") {

        sub_ = create_subscription<std_msgs::msg::Float32>(
            "/sensor/distance",
            10,
            [this](const std_msgs::msg::Float32::SharedPtr msg) {
                on_reading(msg);
            }
        );

        RCLCPP_INFO(get_logger(), "Sensor subscriber node has been started");
    }

private:
    void on_reading(const std_msgs::msg::Float32::SharedPtr msg) {
        float dist = msg->data;

        if (dist < OBSTACLE_THRESHOLD) {
            RCLCPP_WARN(
                get_logger(),
                "Obstacle detected at distance: %.2f meters! STOP!",
                dist
            );
        } else {
            RCLCPP_INFO(
                get_logger(),
                "Path clear. Distance: %.2f meters",
                dist
            );
        }
    }

    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorSubscriber>());
    rclcpp::shutdown();
    return 0;
}