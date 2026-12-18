// colour_detector.cpp  (Phase 2, Sections 6 + 10) - C++ twin of colour_detector.py
//
// Subscribes:  /camera/image_raw     (sensor_msgs/Image)
// Publishes:   /detection/image      (sensor_msgs/Image)   annotated, every frame
//              /detection/centroid   (geometry_msgs/Point) only when found: x=col, y=row, z=area
// Parameters:  target_colour (red|green|blue|yellow), min_area (px), image_topic, reliable_qos

#include <algorithm>
#include <cctype>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

using HsvRange = std::pair<cv::Scalar, cv::Scalar>;

class ColourDetector : public rclcpp::Node
{
public:
  ColourDetector()
  : rclcpp::Node("colour_detector")
  {
    // Same HSV table as the Python version. Red wraps around H=0 -> two ranges.
    const std::map<std::string, std::vector<HsvRange>> table = {
      {"red", {{cv::Scalar(0, 120, 50), cv::Scalar(10, 255, 255)},
        {cv::Scalar(170, 120, 50), cv::Scalar(180, 255, 255)}}},
      {"green", {{cv::Scalar(35, 80, 50), cv::Scalar(85, 255, 255)}}},
      {"blue", {{cv::Scalar(100, 120, 50), cv::Scalar(130, 255, 255)}}},
      {"yellow", {{cv::Scalar(20, 100, 80), cv::Scalar(35, 255, 255)}}},
    };

    colour_ = declare_parameter<std::string>("target_colour", "red");
    min_area_ = declare_parameter<double>("min_area", 300.0);
    const auto image_topic = declare_parameter<std::string>("image_topic", "/camera/image_raw");

    std::transform(colour_.begin(), colour_.end(), colour_.begin(), ::tolower);
    auto it = table.find(colour_);
    if (it == table.end()) {
      RCLCPP_WARN(get_logger(), "Unknown colour '%s'. Using 'red'.", colour_.c_str());
      colour_ = "red";
      it = table.find(colour_);
    }
    ranges_ = it->second;
    kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));

    // The Gazebo camera publishes RELIABLE; best effort loses most large frames
    // on a busy PC. reliable_qos:=false only for best-effort cameras.
    const bool reliable = declare_parameter<bool>("reliable_qos", true);
    rclcpp::QoS qos = rclcpp::SensorDataQoS();
    if (reliable) {
      qos = rclcpp::QoS(rclcpp::KeepLast(2)).reliable();
    }
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic, qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_image(msg);});
    img_pub_ = create_publisher<sensor_msgs::msg::Image>("/detection/image", 10);
    pt_pub_ = create_publisher<geometry_msgs::msg::Point>("/detection/centroid", 10);

    RCLCPP_INFO(
      get_logger(), "Colour detector ready: target=%s, min_area=%.0fpx, listening on %s",
      colour_.c_str(), min_area_, image_topic.c_str());
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge error: %s", e.what());
      return;
    }
    const cv::Mat & img = cv_ptr->image;

    cv::Mat hsv, part;
    cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);
    cv::Mat mask = cv::Mat::zeros(hsv.size(), CV_8UC1);
    for (const auto & r : ranges_) {
      cv::inRange(hsv, r.first, r.second, part);
      cv::bitwise_or(mask, part, mask);
    }
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel_);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel_);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    cv::Mat annotated = img.clone();
    if (!contours.empty()) {
      const auto largest = std::max_element(
        contours.begin(), contours.end(),
        [](const std::vector<cv::Point> & a, const std::vector<cv::Point> & b) {
          return cv::contourArea(a) < cv::contourArea(b);
        });
      const double area = cv::contourArea(*largest);
      if (area >= min_area_) {
        const cv::Rect rect = cv::boundingRect(*largest);
        const int cx = rect.x + rect.width / 2;
        const int cy = rect.y + rect.height / 2;

        cv::rectangle(annotated, rect, cv::Scalar(0, 255, 0), 2);
        cv::circle(annotated, cv::Point(cx, cy), 5, cv::Scalar(255, 0, 0), -1);
        cv::putText(
          annotated, colour_ + " (" + std::to_string(static_cast<int>(area)) + "px)",
          cv::Point(rect.x, std::max(rect.y - 10, 15)), cv::FONT_HERSHEY_SIMPLEX,
          0.6, cv::Scalar(0, 255, 0), 2);

        geometry_msgs::msg::Point pt;
        pt.x = cx;
        pt.y = cy;
        pt.z = area;
        pt_pub_->publish(pt);
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000, "Detected %s: centre=(%d,%d) area=%.0fpx",
          colour_.c_str(), cx, cy, area);
      }
    }

    auto out = cv_bridge::CvImage(msg->header, "bgr8", annotated).toImageMsg();
    img_pub_->publish(*out);
  }

  std::string colour_;
  double min_area_{300.0};
  std::vector<HsvRange> ranges_;
  cv::Mat kernel_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pt_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ColourDetector>());
  rclcpp::shutdown();
  return 0;
}
