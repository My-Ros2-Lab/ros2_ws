#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

class ObstacleAvoider : public rclcpp::Node {
public:
    ObstacleAvoider() : Node("avoider") {
        declare_parameter("front_threshold", 0.6);
        declare_parameter("forward_speed", 0.3);
        declare_parameter("turn_speed", 0.8);

        front_th_ = get_parameter("front_threshold").as_double();
        fwd_ = get_parameter("forward_speed").as_double();
        turn_ = get_parameter("turn_speed").as_double();

        sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
                on_scan(msg);
            }
        );

        pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        RCLCPP_INFO(get_logger(), "Avoider ready. th=%.2f", front_th_);
    }

private:
    double min_sector(const std::vector<float>& r, int s, int e) {
        double m = 999.0;
        for (int i = s; i < e && i < (int)r.size(); ++i) {
            if (r[i] > 0.1f && !std::isinf(r[i]) && !std::isnan(r[i])) {
                m = std::min(m, (double)r[i]);
            }
        }
        return m;
    }

    void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        const auto& r = msg->ranges;
        int n = r.size();

        double mf = std::min(min_sector(r, 0, 30), min_sector(r, n - 30, n));
        double ml = min_sector(r, 30, 90);
        double mr = min_sector(r, n - 90, n - 30);

        geometry_msgs::msg::Twist cmd;

        if (mf < front_th_) {
            cmd.linear.x = 0.0;
            cmd.angular.z = (ml > mr) ? turn_ : -turn_;
            RCLCPP_WARN(get_logger(), "OBSTACLE %.2f m", mf);
        } else {
            cmd.linear.x = fwd_;
            cmd.angular.z = 0.0;
        }

        pub_->publish(cmd);
    }

    double front_th_, fwd_, turn_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleAvoider>());
    rclcpp::shutdown();
    return 0;
}