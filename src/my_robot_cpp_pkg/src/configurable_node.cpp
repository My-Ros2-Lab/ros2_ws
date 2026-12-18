#include <rclcpp/rclcpp.hpp>

class ConfigurableNode : public rclcpp::Node {
public:
    ConfigurableNode() : rclcpp::Node("config_node") {

        // Declare parameters
        this->declare_parameter("max_speed", 1.5);
        this->declare_parameter("threshold", 0.5);
        this->declare_parameter("robot_name", std::string("my_robot"));
        this->declare_parameter("publish_rate", 10.0);

        // Read parameters
        double max_speed = this->get_parameter("max_speed").as_double();
        double threshold = this->get_parameter("threshold").as_double();
        std::string name = this->get_parameter("robot_name").as_string();
        double rate = this->get_parameter("publish_rate").as_double();

        // Log values
        RCLCPP_INFO(
            this->get_logger(),
            "Started: %s | max=%.2f | thresh=%.2f | rate=%.2f",
            name.c_str(),
            max_speed,
            threshold,
            rate
        );
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<ConfigurableNode>());

    rclcpp::shutdown();
    return 0;
}