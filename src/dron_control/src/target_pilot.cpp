// Hədəf dron pilotu: avtonom dairəvi marşrut (mərkəz/radius/sürət parametrləri).
// Maneə mövqeləri dünyadan məlum olduğu üçün potensial sahə ilə qaçır.
// İzləyici (follow_controller) bu dronu izləyir.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace dron_control
{

struct Vec3
{
  double x{0.0}, y{0.0}, z{0.0};
};

double wrap_pi(double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}

class TargetPilot : public rclcpp::Node
{
public:
  TargetPilot()
  : rclcpp::Node("target_pilot")
  {
    center_x_ = declare_parameter<double>("center_x", 2.0);
    center_y_ = declare_parameter<double>("center_y", 2.0);
    radius_ = declare_parameter<double>("radius", 3.0);
    altitude_ = declare_parameter<double>("altitude", 2.2);
    speed_ = declare_parameter<double>("speed", 1.2);
    alt_amplitude_ = declare_parameter<double>("altitude_amplitude", 0.4);
    kp_ = declare_parameter<double>("kp", 1.5);
    avoid_gain_ = declare_parameter<double>("avoid_gain", 1.2);
    avoid_margin_ = declare_parameter<double>("avoid_margin", 1.2);
    climb_speed_ = declare_parameter<double>("climb_speed", 1.5);
    publish_markers_ = declare_parameter<bool>("publish_markers", true);
    const double rate = declare_parameter<double>("control_rate", 50.0);
    const auto obs = declare_parameter<std::vector<double>>(
      "obstacles", std::vector<double>{5.0, 2.0, 0.2, 2.0, 5.0, 0.2, -1.0, 2.0, 0.2,
        2.0, -1.0, 0.2, 3.2, 3.2, 0.2});
    for (std::size_t i = 0; i + 2 < obs.size(); i += 3) {
      obstacles_.push_back({obs[i], obs[i + 1], obs[i + 2]});
    }

    // Nisbi topic adları: node namespace-i (dron_target, dron_target2, ...)
    // ilə çoxinstansiyalı işləyir
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    enable_pub_ = create_publisher<std_msgs::msg::Bool>("enable", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("status", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/world/obstacle_markers", rclcpp::QoS(1).transient_local());
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {on_odom(*msg);});
    kill_sub_ = create_subscription<std_msgs::msg::Bool>(
      "kill", 10,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data && !killed_) {
          killed_ = true;
          publish_enable();
          RCLCPP_WARN(get_logger(), "KILL received: motors off, falling");
        }
      });

    control_timer_ = create_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {control_loop();});
    aux_timer_ = create_timer(std::chrono::seconds(1), [this]() {publish_aux();});

    RCLCPP_INFO(
      get_logger(), "Target pilot: circle center (%.1f, %.1f) r=%.1f h=%.1f v=%.1f m/s",
      center_x_, center_y_, radius_, altitude_, speed_);
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    pose_ = msg.pose.pose;
    last_odom_ = now();
    have_odom_ = true;
    if (!started_) {
      started_ = true;
      takeoff_xy_ = {pose_.position.x, pose_.position.y};
      state_ = State::TAKEOFF;
      publish_enable();
      RCLCPP_INFO(get_logger(), "Target takeoff to %.1f m", altitude_);
    }
  }

  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;
    if (killed_) {
      cmd_pub_->publish(cmd);
      return;
    }
    if (!have_odom_ || (now() - last_odom_).seconds() > 0.5) {
      cmd_pub_->publish(cmd);
      return;
    }
    const Vec3 pos{pose_.position.x, pose_.position.y, pose_.position.z};
    Vec3 target{};
    Vec3 v_ff{};
    double yaw_set = 0.0;

    if (state_ == State::TAKEOFF) {
      target = {takeoff_xy_.x, takeoff_xy_.y, altitude_};
      yaw_set = yaw();
      if (std::abs(pos.z - altitude_) < 0.15) {
        state_ = State::CIRCLE;
        circle_start_ = now();
        RCLCPP_INFO(get_logger(), "Target airborne, starting circle");
      }
    } else {
      const double t = (now() - circle_start_).seconds();
      const double omega = speed_ / radius_;
      const double theta = omega * t;
      target = {
        center_x_ + radius_ * std::cos(theta),
        center_y_ + radius_ * std::sin(theta),
        altitude_ + alt_amplitude_ * std::sin(0.25 * t)};
      v_ff = {
        -speed_ * std::sin(theta),
        speed_ * std::cos(theta),
        0.25 * alt_amplitude_ * std::cos(0.25 * t)};
      yaw_set = theta + M_PI / 2.0;
    }

    double vx = v_ff.x + kp_ * (target.x - pos.x);
    double vy = v_ff.y + kp_ * (target.y - pos.y);
    // sqrt əyləcləmə profili: yüksək sürətlə dırmaşmada təcillənmə
    // limitinə görə overshoot/ossilyasiya olmasın
    const double dz = target.z - pos.z;
    const double vz = std::copysign(
      std::min({std::abs(kp_ * dz), std::sqrt(2.4 * std::abs(dz)), climb_speed_}), dz);

    for (const auto & o : obstacles_) {
      const double dx = pos.x - o.x;
      const double dy = pos.y - o.y;
      const double d = std::hypot(dx, dy);
      const double reach = o.r + avoid_margin_;
      if (d < reach && d > 1e-3) {
        const double push = avoid_gain_ * (reach - d) / reach;
        vx += push * dx / d * speed_;
        vy += push * dy / d * speed_;
      }
    }

    const double h = std::hypot(vx, vy);
    const double h_max = 2.0 * speed_;
    if (h > h_max) {
      vx *= h_max / h;
      vy *= h_max / h;
    }

    tf2::Quaternion q;
    tf2::fromMsg(pose_.orientation, q);
    const tf2::Vector3 v_body = tf2::quatRotate(q.inverse(), tf2::Vector3(vx, vy, vz));
    cmd.linear.x = v_body.x();
    cmd.linear.y = v_body.y();
    cmd.linear.z = v_body.z();
    cmd.angular.z = std::clamp(1.5 * wrap_pi(yaw_set - yaw()), -1.5, 1.5);
    cmd_pub_->publish(cmd);
  }

  double yaw() const
  {
    tf2::Quaternion q;
    tf2::fromMsg(pose_.orientation, q);
    double r{0.0}, p{0.0}, y{0.0};
    tf2::Matrix3x3(q).getRPY(r, p, y);
    return y;
  }

  void publish_enable()
  {
    std_msgs::msg::Bool msg;
    msg.data = started_ && !killed_;
    enable_pub_->publish(msg);
  }

  void publish_aux()
  {
    publish_enable();
    std_msgs::msg::String msg;
    msg.data = state_ == State::TAKEOFF ? "TAKEOFF" : "CIRCLE";
    status_pub_->publish(msg);
    if (publish_markers_) {
      publish_obstacle_markers();
    }
  }

  void publish_obstacle_markers()
  {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);
    for (std::size_t i = 0; i < obstacles_.size(); ++i) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "odom";
      m.header.stamp = now();
      m.ns = "obstacles";
      m.id = static_cast<int>(i);
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = obstacles_[i].x;
      m.pose.position.y = obstacles_[i].y;
      m.pose.position.z = 1.5;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = 2.0 * obstacles_[i].r;
      m.scale.z = 3.0;
      m.color.r = 0.7F;
      m.color.g = 0.3F;
      m.color.b = 0.2F;
      m.color.a = 0.5F;
      array.markers.push_back(m);
    }
    marker_pub_->publish(array);
  }

  enum class State { TAKEOFF, CIRCLE };
  struct Obstacle
  {
    double x, y, r;
  };

  State state_{State::TAKEOFF};
  bool started_{false};
  bool killed_{false};
  bool have_odom_{false};
  double center_x_{2.0}, center_y_{2.0}, radius_{3.0}, altitude_{2.2}, speed_{1.2};
  double alt_amplitude_{0.4}, kp_{1.5}, avoid_gain_{1.2}, avoid_margin_{1.2};
  double climb_speed_{1.5};
  bool publish_markers_{true};
  std::vector<Obstacle> obstacles_;
  Vec3 takeoff_xy_;
  geometry_msgs::msg::Pose pose_;
  rclcpp::Time last_odom_{0, 0, RCL_ROS_TIME};
  rclcpp::Time circle_start_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr kill_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr aux_timer_;
};

}  // namespace dron_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dron_control::TargetPilot>());
  rclcpp::shutdown();
  return 0;
}