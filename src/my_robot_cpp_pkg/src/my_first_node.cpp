#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

class MyFirstNode : public rclcpp::Node {
public:
    MyFirstNode() : rclcpp::Node("my_first_node"), count_(0) {
        RCLCPP_INFO(get_logger(), "Node started successfully!");

        timer_ = create_wall_timer(1s, [this]() { this->tick(); });
    }

private:
    void tick() {
        count_++;
        RCLCPP_INFO(get_logger(), "Tick #%d", count_);
    }

    rclcpp::TimerBase::SharedPtr timer_;
    int count_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MyFirstNode>());
    rclcpp::shutdown();
    return 0;
}