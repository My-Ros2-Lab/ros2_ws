#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

using namespace std::chrono_literals;

class TFBroadcaster : public rclcpp::Node {
public:
    TFBroadcaster() : Node("tf_broadcaster"), x_(0.0) {
        br_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        timer_ = create_wall_timer(50ms, [this]() { broadcaster(); });
    }

private:
    void broadcaster() {
        x_ += 0.001;

        geometry_msgs::msg::TransformStamped t;

        t.header.stamp = get_clock()->now();
        t.header.frame_id = "odom";
        t.child_frame_id = "base_link";

        t.transform.translation.x = x_;
        t.transform.translation.y = 0.0;
        t.transform.translation.z = 0.0;

        // No rotation
        t.transform.rotation.w = 1.0;
        t.transform.rotation.x = 0.0;
        t.transform.rotation.y = 0.0;
        t.transform.rotation.z = 0.0;

        br_->sendTransform(t);
    }

    std::shared_ptr<tf2_ros::TransformBroadcaster> br_;
    rclcpp::TimerBase::SharedPtr timer_;
    double x_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TFBroadcaster>());
    rclcpp::shutdown();
    return 0;
}