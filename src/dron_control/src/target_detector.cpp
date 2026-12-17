// Hədəf dronun kamera görüntüsündə deteksiyası və kilidlənməsi (lock).
// Hədəf cyan rəngdədir (dünyada unikal) — HSV seqmentasiyası ilə tapılır,
// bbox + crosshair + "LOCKED" overlay çəkilir. Nəticələr:
//   /dron/camera/detections   (annotated görüntü, RViz)
//   /dron/target_detection    (vision_msgs/Detection2DArray)
// Kilid məntiqi: lock_frames ardıcıl deteksiya -> LOCKED,
// unlock_frames itki -> SEARCHING. Məsafə bbox enindən təxmin edilir.

#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

namespace dron_control
{

class TargetDetector : public rclcpp::Node
{
public:
  TargetDetector()
  : rclcpp::Node("target_detector")
  {
    snapshot_path_ = declare_parameter<std::string>("snapshot_path", "");
    lock_frames_ = declare_parameter<int>("lock_frames", 5);
    unlock_frames_ = declare_parameter<int>("unlock_frames", 10);
    min_area_ = declare_parameter<double>("min_area", 60.0);
    target_width_ = declare_parameter<double>("target_body_width", 0.24);

    if (!snapshot_path_.empty()) {
      std::filesystem::create_directories(snapshot_path_);
    }

    det_pub_ = create_publisher<vision_msgs::msg::Detection2DArray>(
      "/dron/target_detection", 10);
    img_pub_ = create_publisher<sensor_msgs::msg::Image>("/dron/camera/detections", 10);

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/dron/camera/camera_info", 10,
      [this](sensor_msgs::msg::CameraInfo::SharedPtr msg) {fx_ = msg->k[0];});
    img_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/dron/camera/image", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::SharedPtr msg) {on_image(*msg);});

    const auto hud_status_topic = declare_parameter<std::string>("hud_status_topic", "");
    const auto hud_stats_topic = declare_parameter<std::string>("hud_stats_topic", "");
    if (!hud_status_topic.empty()) {
      hud_status_sub_ = create_subscription<std_msgs::msg::String>(
        hud_status_topic, 10,
        [this](std_msgs::msg::String::SharedPtr msg) {hud_status_ = msg->data;});
    }
    if (!hud_stats_topic.empty()) {
      hud_stats_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        hud_stats_topic, 10,
        [this](std_msgs::msg::Float64MultiArray::SharedPtr msg) {hud_stats_ = msg->data;});
    }

    RCLCPP_INFO(get_logger(), "Target detector ready (HSV cyan segmentation)");
  }

private:
  void on_image(const sensor_msgs::msg::Image & msg)
  {
    if (msg.encoding != "rgb8" || msg.data.empty()) {
      return;
    }
    const cv::Mat rgb(
      static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC3,
      const_cast<uint8_t *>(msg.data.data()));
    cv::Mat hsv;
    cv::cvtColor(rgb, hsv, cv::COLOR_RGB2HSV);
    cv::Mat mask;
    cv::inRange(hsv, cv::Scalar(78, 70, 70), cv::Scalar(102, 255, 255), mask);
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    bool found = false;
    cv::Rect best;
    double best_area = 0.0;
    for (const auto & c : contours) {
      const double area = cv::contourArea(c);
      if (area < min_area_ || area < best_area) {
        continue;
      }
      const cv::Rect r = cv::boundingRect(c);
      const double aspect = static_cast<double>(r.width) / std::max(1, r.height);
      if (aspect < 0.3 || aspect > 3.0) {
        continue;
      }
      best = r;
      best_area = area;
      found = true;
    }

    if (found) {
      hits_++;
      misses_ = 0;
      if (!locked_ && hits_ >= lock_frames_) {
        locked_ = true;
        RCLCPP_INFO(get_logger(), "TARGET LOCKED");
      }
    } else {
      misses_++;
      hits_ = 0;
      if (locked_ && misses_ >= unlock_frames_) {
        locked_ = false;
        RCLCPP_INFO(get_logger(), "Target lost, SEARCHING");
      }
    }

    cv::Mat out;
    cv::cvtColor(rgb, out, cv::COLOR_RGB2BGR);
    const cv::Point center(static_cast<int>(msg.width) / 2, static_cast<int>(msg.height) / 2);
    cv::drawMarker(out, center, cv::Scalar(200, 200, 200), cv::MARKER_CROSS, 20, 1);

    double range = -1.0;
    if (found) {
      const cv::Point tl(best.x, best.y);
      const cv::Point br(best.x + best.width, best.y + best.height);
      const cv::Scalar color = locked_ ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
      cv::rectangle(out, tl, br, color, 2);
      const cv::Point c(best.x + best.width / 2, best.y + best.height / 2);
      cv::drawMarker(out, c, color, cv::MARKER_CROSS, 24, 2);
      cv::line(out, center, c, color, 1);
      if (fx_ > 0.0 && best.width > 0) {
        range = fx_ * target_width_ / best.width;
      }
      char label[96];
      std::snprintf(
        label, sizeof(label), "%s  ~%.1fm", locked_ ? "TARGET LOCKED" : "DETECTED",
        range > 0 ? range : 0.0);
      cv::putText(
        out, label, cv::Point(best.x, std::max(20, best.y - 8)),
        cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);

      vision_msgs::msg::Detection2DArray arr;
      arr.header = msg.header;
      vision_msgs::msg::Detection2D det;
      det.header = msg.header;
      det.results.resize(1);
      det.results[0].hypothesis.class_id = "target";
      det.results[0].hypothesis.score = 1.0;
      det.bbox.center.position.x = c.x;
      det.bbox.center.position.y = c.y;
      det.bbox.size_x = best.width;
      det.bbox.size_y = best.height;
      arr.detections.push_back(det);
      det_pub_->publish(arr);
    } else {
      cv::putText(
        out, "SEARCHING...", cv::Point(12, 28),
        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 200, 255), 2);
      vision_msgs::msg::Detection2DArray arr;
      arr.header = msg.header;
      det_pub_->publish(arr);
    }

    cv::putText(
      out, locked_ ? "LOCK" : "----", cv::Point(static_cast<int>(msg.width) - 90, 28),
      cv::FONT_HERSHEY_SIMPLEX, 0.7,
      locked_ ? cv::Scalar(0, 255, 0) : cv::Scalar(120, 120, 120), 2);

    // HUD: status + telemetriya (parametrlə topic verilibsə)
    if (!hud_status_.empty() || hud_stats_.size() >= 5) {
      const int bw = 330, bh = 64;
      const int bx = 8, by = static_cast<int>(msg.height) - bh - 8;
      cv::rectangle(out, cv::Point(bx, by), cv::Point(bx + bw, by + bh), cv::Scalar(0, 0, 0), -1);
      cv::rectangle(out, cv::Point(bx, by), cv::Point(bx + bw, by + bh), cv::Scalar(0, 255, 0), 1);
      cv::putText(
        out, hud_status_, cv::Point(bx + 8, by + 24),
        cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 0), 1);
      char line[128];
      std::snprintf(
        line, sizeof(line), "d=%.1fm v=%.1fm/s alt=%.0fm alive=%.0f",
        hud_stats_.size() >= 5 ? hud_stats_[0] : 0.0,
        hud_stats_.size() >= 5 ? hud_stats_[2] : 0.0,
        hud_stats_.size() >= 5 ? hud_stats_[3] : 0.0,
        hud_stats_.size() >= 5 ? hud_stats_[4] : 0.0);
      cv::putText(
        out, line, cv::Point(bx + 8, by + 50),
        cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 255), 1);
    }

    sensor_msgs::msg::Image out_msg;
    out_msg.header = msg.header;
    out_msg.height = msg.height;
    out_msg.width = msg.width;
    out_msg.encoding = "bgr8";
    out_msg.is_bigendian = 0;
    out_msg.step = static_cast<sensor_msgs::msg::Image::_step_type>(out.cols * 3);
    out_msg.data.assign(out.data, out.data + out.total() * 3);
    img_pub_->publish(out_msg);

    frame_++;
    if (!snapshot_path_.empty()) {
      if (frame_ % 30 == 0) {
        cv::imwrite(snapshot_path_ + "/latest.png", out);
      }
      if (frame_ % 150 == 0) {
        char name[64];
        std::snprintf(name, sizeof(name), "/frame_%04ld.png", frame_ / 150);
        cv::imwrite(snapshot_path_ + name, out);
      }
    }
  }

  std::string snapshot_path_;
  int lock_frames_{5};
  int unlock_frames_{10};
  double min_area_{60.0};
  double target_width_{0.24};
  double fx_{0.0};
  int hits_{0}, misses_{0};
  bool locked_{false};
  long frame_{0};
  std::string hud_status_{"NO HUD"};
  std::vector<double> hud_stats_;

  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr det_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr hud_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr hud_stats_sub_;
};

}  // namespace dron_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dron_control::TargetDetector>());
  rclcpp::shutdown();
  return 0;
}