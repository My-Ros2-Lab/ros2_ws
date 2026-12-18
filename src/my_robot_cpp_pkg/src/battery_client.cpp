#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <memory>

class BatteryClient : public rclcpp::Node {
public:
    BatteryClient()
    : rclcpp::Node("battery_client")
    {
        client_ = create_client<std_srvs::srv::Trigger>("/battery/check");

        while (!client_->wait_for_service(std::chrono::seconds(1))) {
            if (!rclcpp::ok()) {
                RCLCPP_WARN(get_logger(), "Interrupted while waiting for the service. Exiting.");
                return;
            }
            RCLCPP_INFO(get_logger(), "Service not available, waiting again...");
        }
    }

    void check_battery() {
        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();

        auto future = client_->async_send_request(
            req,
            [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
                auto res = f.get();

                RCLCPP_INFO(
                    get_logger(),
                    "Result: %s | success=%s",
                    res->message.c_str(),
                    res->success ? "true" : "false"
                );
            }
        );
    }

private:
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<BatteryClient>();
    node->check_battery();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}