
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <action_tutorials_interfaces/action/fibonacci.hpp>
#include <thread>
#include <chrono>

using Fib = action_tutorials_interfaces::action::Fibonacci;
using GoalHandle = rclcpp_action::ServerGoalHandle<Fib>;

class FibServer : public rclcpp::Node {
public:
    FibServer() : Node("fib_server") {
        server_ = rclcpp_action::create_server<Fib>(
            this,
            "fibonacci",

            // Goal callback
            [](auto, auto) {
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },

            // Cancel callback
            [](auto) {
                return rclcpp_action::CancelResponse::ACCEPT;
            },

            // Execute callback
            [this](std::shared_ptr<GoalHandle> gh) {
                execute(gh);
            }
        );

        RCLCPP_INFO(get_logger(), "Action server ready");
    }

private:
    void execute(std::shared_ptr<GoalHandle> gh) {
        int order = gh->get_goal()->order;

        auto fb = std::make_shared<Fib::Feedback>();
        std::vector<int32_t> seq{0, 1};

        for (int i = 1; i < order; ++i) {
            seq.push_back(seq.back() + seq[seq.size() - 2]);

            fb->partial_sequence = seq;
            gh->publish_feedback(fb);

            std::this_thread::sleep_for(
                std::chrono::milliseconds(300)
            );
        }

        auto res = std::make_shared<Fib::Result>();
        res->sequence = seq;

        gh->succeed(res);

        RCLCPP_INFO(get_logger(), "Goal succeeded");
    }

    rclcpp_action::Server<Fib>::SharedPtr server_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FibServer>());
    rclcpp::shutdown();
    return 0;
}
