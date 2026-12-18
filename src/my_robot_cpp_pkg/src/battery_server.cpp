#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <memory>

class BatteryServer : public rclcpp::Node {
public:
    BatteryServer()
    : rclcpp::Node("battery_server"),
      battery_level_(78.5)
    {
        srv_ = create_service<std_srvs::srv::Trigger>(
            "/battery/check",
            [this](
                const std_srvs::srv::Trigger::Request::SharedPtr req,
                std_srvs::srv::Trigger::Response::SharedPtr res
            ) {
                handle_check(req, res);
            }
        );

        RCLCPP_INFO(get_logger(), "Battery service ready at /battery/check");
    }

private:
    void handle_check(
        const std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
        std_srvs::srv::Trigger::Response::SharedPtr res
    ) {
        res->success = battery_level_ > 20.0;

        std::string lvl = res->success ? "OK" : "LOW";

        res->message =
            "Battery level: " + std::to_string(battery_level_) +
            "% (" + lvl + ")";

        RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
    }

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_;
    double battery_level_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BatteryServer>());
    rclcpp::shutdown();
    return 0;
}