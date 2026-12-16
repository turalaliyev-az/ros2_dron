// Avtonom missiya autopilotu: IDLE -> TAKEOFF -> MISSION -> LAND -> LANDED.
// Gazebo MulticopterVelocityControl body-frame sürət əmri qəbul edir;
// bu node xarici mövqe döngəsini (P) və missiya məntiqini icra edir.

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace dron_control
{

enum class State { IDLE, TAKEOFF, MISSION, LAND, LANDED };

const char * state_name(State s)
{
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::TAKEOFF: return "TAKEOFF";
    case State::MISSION: return "MISSION";
    case State::LAND: return "LAND";
    case State::LANDED: return "LANDED";
  }
  return "?";
}

struct Vec3
{
  double x{0.0}, y{0.0}, z{0.0};
};

double dist(const Vec3 & a, const Vec3 & b)
{
  return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) +
         (a.z - b.z) * (a.z - b.z));
}

double wrap_pi(double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}

class MissionController : public rclcpp::Node
{
public:
  MissionController()
  : rclcpp::Node("mission_controller")
  {
    auto_start_ = declare_parameter<bool>("auto_start", false);
    takeoff_alt_ = declare_parameter<double>("takeoff_altitude", 2.0);
    cruise_speed_ = declare_parameter<double>("cruise_speed", 1.0);
    descent_speed_ = declare_parameter<double>("descent_speed", 0.5);
    tolerance_ = declare_parameter<double>("position_tolerance", 0.15);
    kp_xy_ = declare_parameter<double>("kp_xy", 1.2);
    kp_z_ = declare_parameter<double>("kp_z", 1.0);
    kp_yaw_ = declare_parameter<double>("kp_yaw", 1.5);
    yaw_setpoint_ = declare_parameter<double>("yaw_setpoint", 0.0);
    geofence_radius_ = declare_parameter<double>("geofence_radius", 12.0);
    max_altitude_ = declare_parameter<double>("max_altitude", 6.0);
    const double rate = declare_parameter<double>("control_rate", 50.0);
    const auto flat = declare_parameter<std::vector<double>>(
      "waypoints", std::vector<double>{0.0, 0.0, 2.0});
    if (flat.empty() || flat.size() % 3 != 0) {
      throw std::runtime_error("waypoints must be a flat [x,y,z,...] array");
    }
    for (std::size_t i = 0; i < flat.size(); i += 3) {
      waypoints_.push_back({flat[i], flat[i + 1], flat[i + 2]});
    }

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/dron/cmd_vel", 10);
    enable_pub_ = create_publisher<std_msgs::msg::Bool>("/dron/enable", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/dron/status", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/dron/path", 10);
    path_.header.frame_id = "odom";
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/dron/waypoint_markers", rclcpp::QoS(1).transient_local());

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/dron/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {on_odom(*msg);});

    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/start",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res)
      {
        if (state_ == State::IDLE || state_ == State::LANDED) {
          begin_mission();
          res->success = true;
          res->message = "mission started";
        } else {
          res->success = false;
          res->message = std::string("already active: ") + state_name(state_);
        }
      });
    land_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/land",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res)
      {
        if (state_ == State::TAKEOFF || state_ == State::MISSION) {
          state_ = State::LAND;
          land_xy_ = position();
          publish_enable();
          publish_status();
          res->success = true;
          res->message = "landing";
        } else {
          res->success = false;
          res->message = std::string("not flying: ") + state_name(state_);
        }
      });

    control_timer_ = create_timer(
      std::chrono::duration<double>(1.0 / rate),
      [this]() {control_loop();});
    aux_timer_ = create_timer(
      std::chrono::seconds(1),
      [this]() {
        publish_enable();
        publish_status();
        publish_markers();
      });

    RCLCPP_INFO(
      get_logger(), "Autopilot ready: %zu waypoints, takeoff %.1f m (%s)",
      waypoints_.size(), takeoff_alt_,
      auto_start_ ? "auto-start" : "waiting for ~/start");
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    pose_ = msg.pose.pose;
    last_odom_ = now();
    have_odom_ = true;
    if (auto_start_ && state_ == State::IDLE && !auto_started_) {
      auto_started_ = true;
      begin_mission();
    }
  }

  void begin_mission()
  {
    home_ = position();
    wp_index_ = 0;
    state_ = State::TAKEOFF;
    publish_enable();
    publish_status();
    RCLCPP_INFO(
      get_logger(), "Mission started from (%.2f, %.2f), takeoff to %.1f m",
      home_.x, home_.y, takeoff_alt_);
  }

  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;
    if (!have_odom_) {
      cmd_pub_->publish(cmd);
      return;
    }
    if ((now() - last_odom_).seconds() > 0.5) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Odometry timeout: zero command");
      cmd_pub_->publish(cmd);
      return;
    }

    const Vec3 pos = position();
    Vec3 target{};

    switch (state_) {
      case State::IDLE:
      case State::LANDED:
        cmd_pub_->publish(cmd);
        return;
      case State::TAKEOFF:
        target = {home_.x, home_.y, takeoff_alt_};
        if (dist(pos, target) < tolerance_) {
          state_ = State::MISSION;
          wp_index_ = 0;
          RCLCPP_INFO(get_logger(), "Takeoff complete at %.2f m, starting route", pos.z);
          publish_status();
        }
        break;
      case State::MISSION:
        target = waypoints_[wp_index_];
        if (dist(pos, target) < tolerance_) {
          RCLCPP_INFO(
            get_logger(), "Waypoint %zu/%zu reached (%.2f, %.2f, %.2f)",
            wp_index_ + 1, waypoints_.size(), target.x, target.y, target.z);
          wp_index_++;
          if (wp_index_ >= waypoints_.size()) {
            state_ = State::LAND;
            land_xy_ = pos;
            RCLCPP_INFO(get_logger(), "Route complete, landing");
          } else {
            target = waypoints_[wp_index_];
          }
          publish_status();
        }
        break;
      case State::LAND:
        target = {land_xy_.x, land_xy_.y, 0.07};
        if (pos.z < 0.09) {
          state_ = State::LANDED;
          publish_enable();
          cmd_pub_->publish(cmd);
          RCLCPP_INFO(get_logger(), "Landed at (%.2f, %.2f)", pos.x, pos.y);
          publish_status();
          return;
        }
        break;
    }

    const double radius = std::hypot(pos.x - home_.x, pos.y - home_.y);
    if (radius > geofence_radius_ || pos.z > max_altitude_) {
      target = {home_.x, home_.y, std::min(pos.z, takeoff_alt_)};
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Geofence exceeded: returning home");
    }

    double vx = kp_xy_ * (target.x - pos.x);
    double vy = kp_xy_ * (target.y - pos.y);
    double vz = kp_z_ * (target.z - pos.z);
    const double h_norm = std::hypot(vx, vy);
    if (h_norm > cruise_speed_) {
      vx *= cruise_speed_ / h_norm;
      vy *= cruise_speed_ / h_norm;
    }
    const double v_max = (state_ == State::LAND) ? descent_speed_ : cruise_speed_;
    vz = std::clamp(vz, -v_max, v_max);

    const double yaw_err = wrap_pi(yaw_setpoint_ - yaw());
    const double wz = std::clamp(kp_yaw_ * yaw_err, -1.5, 1.5);

    tf2::Quaternion q;
    tf2::fromMsg(pose_.orientation, q);
    const tf2::Vector3 v_body = tf2::quatRotate(q.inverse(), tf2::Vector3(vx, vy, vz));
    cmd.linear.x = v_body.x();
    cmd.linear.y = v_body.y();
    cmd.linear.z = v_body.z();
    cmd.angular.z = wz;
    cmd_pub_->publish(cmd);

    if ((now() - last_path_point_).seconds() > 0.1) {
      last_path_point_ = now();
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "odom";
      ps.header.stamp = now();
      ps.pose = pose_;
      path_.poses.push_back(ps);
      if (path_.poses.size() > 10000) {
        path_.poses.erase(path_.poses.begin());
      }
      path_.header.stamp = now();
      path_pub_->publish(path_);
    }
  }

  Vec3 position() const
  {
    return {pose_.position.x, pose_.position.y, pose_.position.z};
  }

  double yaw() const
  {
    tf2::Quaternion q;
    tf2::fromMsg(pose_.orientation, q);
    double roll{0.0}, pitch{0.0}, yaw{0.0};
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw;
  }

  void publish_enable()
  {
    std_msgs::msg::Bool msg;
    msg.data = state_ == State::TAKEOFF || state_ == State::MISSION || state_ == State::LAND;
    enable_pub_->publish(msg);
  }

  void publish_status()
  {
    const Vec3 pos = position();
    std_msgs::msg::String msg;
    msg.data = std::string(state_name(state_)) +
      " pos=(" + std::to_string(pos.x).substr(0, 5) + ", " +
      std::to_string(pos.y).substr(0, 5) + ", " +
      std::to_string(pos.z).substr(0, 5) + ") wp=" +
      std::to_string(std::min(wp_index_ + 1, waypoints_.size())) + "/" +
      std::to_string(waypoints_.size());
    status_pub_->publish(msg);
  }

  void publish_markers()
  {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    for (std::size_t i = 0; i < waypoints_.size(); ++i) {
      const bool active = state_ == State::MISSION && i == wp_index_;
      visualization_msgs::msg::Marker sphere;
      sphere.header.frame_id = "odom";
      sphere.header.stamp = now();
      sphere.ns = "waypoints";
      sphere.id = static_cast<int>(i);
      sphere.type = visualization_msgs::msg::Marker::SPHERE;
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose.position.x = waypoints_[i].x;
      sphere.pose.position.y = waypoints_[i].y;
      sphere.pose.position.z = waypoints_[i].z;
      sphere.pose.orientation.w = 1.0;
      sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.25;
      sphere.color.r = active ? 1.0F : 0.1F;
      sphere.color.g = active ? 0.5F : 0.9F;
      sphere.color.b = 0.1F;
      sphere.color.a = 0.9F;
      array.markers.push_back(sphere);

      visualization_msgs::msg::Marker label = sphere;
      label.id = static_cast<int>(100 + i);
      label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      label.pose.position.z += 0.35;
      label.scale.z = 0.3;
      label.color.r = label.color.g = label.color.b = 1.0F;
      label.text = "WP " + std::to_string(i + 1);
      array.markers.push_back(label);
    }
    marker_pub_->publish(array);
  }

  State state_{State::IDLE};
  bool auto_start_{false};
  bool auto_started_{false};
  bool have_odom_{false};
  double takeoff_alt_{2.0};
  double cruise_speed_{1.0};
  double descent_speed_{0.5};
  double tolerance_{0.15};
  double kp_xy_{1.2};
  double kp_z_{1.0};
  double kp_yaw_{1.5};
  double yaw_setpoint_{0.0};
  double geofence_radius_{12.0};
  double max_altitude_{6.0};
  std::vector<Vec3> waypoints_;
  std::size_t wp_index_{0};
  Vec3 home_;
  Vec3 land_xy_;
  geometry_msgs::msg::Pose pose_;
  rclcpp::Time last_odom_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_path_point_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::Path path_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_srv_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr aux_timer_;
};

}  // namespace dron_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dron_control::MissionController>());
  rclcpp::shutdown();
  return 0;
}