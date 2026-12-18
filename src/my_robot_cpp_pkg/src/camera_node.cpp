// camera_node.cpp
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

class CameraNode : public rclcpp::Node {
public:
  CameraNode() : Node("camera_node") {
    sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/image_raw", 10,
        std::bind(&CameraNode::on_image, this, std::placeholders::_1));

    pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/processed", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/camera/status", 10);

    RCLCPP_INFO(get_logger(), "Camera node ready. Waiting for images...");
  }

private:
  void on_image(const sensor_msgs::msg::Image::SharedPtr msg) {
    // Step 1: Convert ROS Image to OpenCV BGR format
    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    // Step 2: Process image
    cv::Mat processed = process(cv_ptr->image);

    // Step 3: Convert back to ROS Image and publish
    auto out_msg = cv_bridge::CvImage(msg->header, "bgr8", processed).toImageMsg();
    pub_->publish(*out_msg);
  }

  cv::Mat process(const cv::Mat &img) {
    int h = img.rows;
    int w = img.cols;
    cv::Mat gray, blurred, edges, result;

    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, blurred, cv::Size(5, 5), 0);
    cv::Canny(blurred, edges, 50, 150);
    cv::cvtColor(edges, result, cv::COLOR_GRAY2BGR);

    // Draw info overlay on image
    cv::putText(result, "Size: " + std::to_string(w) + "x" + std::to_string(h),
                cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                cv::Scalar(0, 255, 0), 2);

    // Publish status
    auto status = std_msgs::msg::String();
    status.data = "Processing " + std::to_string(w) + "x" + std::to_string(h);
    status_pub_->publish(status);

    return result;
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraNode>());
  rclcpp::shutdown();
  return 0;
}