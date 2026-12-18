// colour_detector.cpp
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
#include <algorithm>

class ColourDetector : public rclcpp::Node {
public:
  ColourDetector()
    : Node("colour_detector") {

    declare_parameter("target_colour", std::string("red"));
    colour_ = get_parameter("target_colour").as_string();

    sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/image_raw", 10,
        [this](const sensor_msgs::msg::Image::SharedPtr msg) {
          on_image(msg);
        });

    img_pub_ = create_publisher<sensor_msgs::msg::Image>(
        "/detection/image", 10);

    pt_pub_ = create_publisher<geometry_msgs::msg::Point>(
        "/detection/centroid", 10);

    RCLCPP_INFO(get_logger(), "Detecting: %s", colour_.c_str());
  }

private:
  void on_image(const sensor_msgs::msg::Image::SharedPtr msg) {
    try {
      auto cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
      cv::Mat hsv, mask;
      cv::cvtColor(cv_ptr->image, hsv, cv::COLOR_BGR2HSV);

      // HSV range for red (default). Expand this map for other colours.
      cv::Scalar lo(0, 100, 100);
      cv::Scalar hi(10, 255, 255);

      if (colour_ == "green") {
        lo = cv::Scalar(35, 40, 40);
        hi = cv::Scalar(85, 255, 255);
      } else if (colour_ == "blue") {
        lo = cv::Scalar(90, 50, 50);
        hi = cv::Scalar(130, 255, 255);
      } else if (colour_ == "yellow") {
        lo = cv::Scalar(20, 100, 100);
        hi = cv::Scalar(35, 255, 255);
      }

      cv::inRange(hsv, lo, hi, mask);

      // Morphology to clean mask
      cv::Mat kernel = cv::getStructuringElement(
          cv::MORPH_RECT, cv::Size(5, 5));
      cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(mask, contours, cv::RETR_EXTERNAL,
                       cv::CHAIN_APPROX_SIMPLE);

      cv::Mat annotated = cv_ptr->image.clone();

      if (!contours.empty()) {
        auto& largest = *std::max_element(
            contours.begin(), contours.end(),
            [](const auto& a, const auto& b) {
              return cv::contourArea(a) < cv::contourArea(b);
            });

        double area = cv::contourArea(largest);
        if (area > 500.0) {
          auto rect = cv::boundingRect(largest);
          cv::rectangle(annotated, rect, cv::Scalar(0, 255, 0), 2);

          int cx = rect.x + rect.width / 2;
          int cy = rect.y + rect.height / 2;

          auto pt = geometry_msgs::msg::Point();
          pt.x = static_cast<double>(cx);
          pt.y = static_cast<double>(cy);
          pt.z = area;

          pt_pub_->publish(pt);

          RCLCPP_INFO(get_logger(), "Detected %s at (%d,%d) area=%.0f",
                      colour_.c_str(), cx, cy, area);
        }
      }

      auto out = cv_bridge::CvImage(
          msg->header, "bgr8", annotated).toImageMsg();
      img_pub_->publish(*out);

    } catch (const cv_bridge::Exception& e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", e.what());
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Exception: %s", e.what());
    }
  }

  std::string colour_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pt_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ColourDetector>());
  rclcpp::shutdown();
  return 0;
}