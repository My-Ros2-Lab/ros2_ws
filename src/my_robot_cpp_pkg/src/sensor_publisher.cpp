#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <random>

using namespace std::chrono_literals;

class SensorPublisher : public rclcpp::Node {
public:
    SensorPublisher()
    : rclcpp::Node("sensor_pub"),
      rng_(std::random_device{}()),
      dist_(0.1f, 5.0f)
    {
        pub_ = create_publisher<std_msgs::msg::Float32>("/sensor/distance", 10);

        timer_ = create_wall_timer(
            500ms,
            [this]() { publish_distance(); }
        );

        RCLCPP_INFO(get_logger(), "Publisher ready");
    }

private:
    void publish_distance() {
        auto msg = std_msgs::msg::Float32();
        msg.data = dist_(rng_);

        pub_->publish(msg);

        RCLCPP_INFO(get_logger(), "Published distance: %.2f m", msg.data);
    }

    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::mt19937 rng_;
    std::uniform_real_distribution<float> dist_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorPublisher>());
    rclcpp::shutdown();
    return 0;
}