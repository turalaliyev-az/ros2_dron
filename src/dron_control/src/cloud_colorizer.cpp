// Depth buludunu RGB kamera görüntüsü ilə rəngləyir (sensor fusion).
// gz depth_camera-nun öz "rgb" sahəsi boz tonlardır (depth kodlanmış);
// həqiqi rəng üçün hər depth nöqtəsi RGB kameranın pikselinə proyeksiya
// olunub rəngi oradan götürülür. Nəticə: /dron/depth_camera/points_rgb.

#include <cstring>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace dron_control
{

class CloudColorizer : public rclcpp::Node
{
public:
  CloudColorizer()
  : rclcpp::Node("cloud_colorizer")
  {
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/dron/depth_camera/points_rgb", 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/dron/camera/camera_info", 10,
      [this](sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        fx_ = msg->k[0];
        fy_ = msg->k[4];
        cx_ = msg->k[2];
        cy_ = msg->k[5];
        rgb_w_ = static_cast<int>(msg->width);
        rgb_h_ = static_cast<int>(msg->height);
      });
    img_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/dron/camera/image", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::SharedPtr msg) {
        if (msg->encoding == "rgb8") {
          img_ = *msg;
          have_img_ = true;
        }
      });
    depth_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/dron/depth_camera/points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {on_depth(*msg);});
    RCLCPP_INFO(get_logger(), "Cloud colorizer ready (depth + RGB fusion)");
  }

private:
  void on_depth(const sensor_msgs::msg::PointCloud2 & msg)
  {
    if (!have_img_ || fx_ <= 0.0 || img_.encoding != "rgb8") {
      return;
    }
    int xo = -1, yo = -1, zo = -1, ro = -1;
    for (const auto & f : msg.fields) {
      if (f.name == "x") {xo = static_cast<int>(f.offset);}
      else if (f.name == "y") {yo = static_cast<int>(f.offset);}
      else if (f.name == "z") {zo = static_cast<int>(f.offset);}
      else if (f.name == "rgb") {ro = static_cast<int>(f.offset);}
    }
    if (xo < 0 || yo < 0 || zo < 0 || ro < 0) {
      return;
    }
    const double scale = static_cast<double>(rgb_w_) / static_cast<double>(msg.width);
    const double fx_d = fx_ / scale, fy_d = fy_ / scale;
    const double cx_d = cx_ / scale, cy_d = cy_ / scale;

    auto out = msg;
    const std::size_t n = static_cast<std::size_t>(msg.width) * msg.height;
    const uint8_t * src = msg.data.data();
    uint8_t * dst = out.data.data();
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t b = i * msg.point_step;
      float x, y, z;
      std::memcpy(&x, src + b + xo, 4);
      std::memcpy(&y, src + b + yo, 4);
      std::memcpy(&z, src + b + zo, 4);
      uint32_t packed = 0;
      // sensor frame (x irəli, y sol, z yuxarı) -> optik (x sağ, y aşağı, z irəli)
      const double zo_opt = x;
      if (zo_opt > 0.1) {
        const double u = fx_d * (-y) / zo_opt + cx_d;
        const double v = fy_d * (-z) / zo_opt + cy_d;
        const int ui = static_cast<int>(u * scale);
        const int vi = static_cast<int>(v * scale);
        if (ui >= 0 && ui < rgb_w_ && vi >= 0 && vi < rgb_h_) {
          const std::size_t p = (static_cast<std::size_t>(vi) * img_.step) + ui * 3;
          packed = (static_cast<uint32_t>(img_.data[p]) << 16) |
            (static_cast<uint32_t>(img_.data[p + 1]) << 8) |
            static_cast<uint32_t>(img_.data[p + 2]);
        }
      }
      float f;
      std::memcpy(&f, &packed, 4);
      std::memcpy(dst + b + ro, &f, 4);
    }
    pub_->publish(out);
  }

  bool have_img_{false};
  double fx_{0.0}, fy_{0.0}, cx_{0.0}, cy_{0.0};
  int rgb_w_{0}, rgb_h_{0};
  sensor_msgs::msg::Image img_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr depth_sub_;
};

}  // namespace dron_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dron_control::CloudColorizer>());
  rclcpp::shutdown();
  return 0;
}