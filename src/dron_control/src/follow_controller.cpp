// İzləyici autopilot: hədəf dronu izləyir (feedforward + P mövqe döngəsi),
// 3D lidar və dərinlik kamerası nöqtə buludları ilə maneədən qaçır
// (body-frame potensial sahə). Tam avtonom: auto_start ilə işə düşür.
// Effektivlik statistikası: /dron/follow_stats və /dron/follow_status.

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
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

double norm(const Vec3 & v)
{
  return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

double wrap_pi(double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}

enum class State { IDLE, TAKEOFF, FOLLOW, LAND, LANDED };

const char * state_name(State s)
{
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::TAKEOFF: return "TAKEOFF";
    case State::FOLLOW: return "FOLLOW";
    case State::LAND: return "LAND";
    case State::LANDED: return "LANDED";
  }
  return "?";
}

class FollowController : public rclcpp::Node
{
public:
  FollowController()
  : rclcpp::Node("follow_controller")
  {
    auto_start_ = declare_parameter<bool>("auto_start", true);
    follow_distance_ = declare_parameter<double>("follow_distance", 2.5);
    follow_height_ = declare_parameter<double>("follow_height", 0.5);
    takeoff_alt_ = declare_parameter<double>("takeoff_altitude", 2.0);
    kp_ = declare_parameter<double>("kp", 1.2);
    kp_yaw_ = declare_parameter<double>("kp_yaw", 1.5);
    max_speed_ = declare_parameter<double>("max_speed", 2.5);
    influence_ = declare_parameter<double>("avoid_influence_radius", 3.0);
    rep_gain_ = declare_parameter<double>("avoid_repulsion_gain", 0.8);
    max_avoid_ = declare_parameter<double>("avoid_max_speed", 2.0);
    stop_dist_ = declare_parameter<double>("avoid_stop_distance", 0.9);
    geofence_radius_ = declare_parameter<double>("geofence_radius", 15.0);
    max_alt_ = declare_parameter<double>("max_altitude", 6.0);
    descent_speed_ = declare_parameter<double>("descent_speed", 0.5);
    tolerance_ = declare_parameter<double>("position_tolerance", 0.15);
    const double rate = declare_parameter<double>("control_rate", 50.0);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/dron/cmd_vel", 10);
    enable_pub_ = create_publisher<std_msgs::msg::Bool>("/dron/enable", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/dron/follow_status", 10);
    stats_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/dron/follow_stats", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/dron/path", 10);
    path_.header.frame_id = "odom";
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/dron/follow_markers", rclcpp::QoS(1).transient_local());

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/dron/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {on_odom(*msg);});
    target_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/dron_target/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {on_target(*msg);});
    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/dron/lidar/points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {on_cloud(*msg, false);});
    depth_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/dron/depth_camera/points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {on_cloud(*msg, true);});

    land_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/land",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res)
      {
        if (state_ == State::TAKEOFF || state_ == State::FOLLOW) {
          state_ = State::LAND;
          land_xy_ = position();
          publish_enable();
          res->success = true;
          res->message = "landing";
        } else {
          res->success = false;
          res->message = std::string("not flying: ") + state_name(state_);
        }
      });
    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/start",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res)
      {
        if (state_ == State::IDLE || state_ == State::LANDED) {
          begin();
          res->success = true;
          res->message = "follow started";
        } else {
          res->success = false;
          res->message = std::string("already active: ") + state_name(state_);
        }
      });

    control_timer_ = create_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {control_loop();});
    aux_timer_ = create_timer(std::chrono::seconds(1), [this]() {publish_aux();});
    log_timer_ = create_timer(std::chrono::seconds(5), [this]() {log_stats();});

    RCLCPP_INFO(
      get_logger(),
      "Follow controller: dist=%.1f m, height=+%.1f m, max %.1f m/s, "
      "avoid radius %.1f m (lidar+depth)",
      follow_distance_, follow_height_, max_speed_, influence_);
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    pose_ = msg.pose.pose;
    speed_ = std::hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y);
    last_odom_ = now();
    have_odom_ = true;
    if (auto_start_ && state_ == State::IDLE && !auto_started_) {
      auto_started_ = true;
      begin();
    }
  }

  void on_target(const nav_msgs::msg::Odometry & msg)
  {
    target_pose_ = msg.pose.pose;
    target_vel_ = {msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z};
    last_target_ = now();
    have_target_ = true;
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2 & msg, bool is_depth)
  {
    int xo = -1, yo = -1, zo = -1;
    for (const auto & f : msg.fields) {
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {
        continue;
      }
      if (f.name == "x") {xo = static_cast<int>(f.offset);}
      else if (f.name == "y") {yo = static_cast<int>(f.offset);}
      else if (f.name == "z") {zo = static_cast<int>(f.offset);}
    }
    if (xo < 0 || yo < 0 || zo < 0) {
      return;
    }
    std::vector<Vec3> pts;
    const std::size_t n = static_cast<std::size_t>(msg.width) * msg.height;
    pts.reserve(n / 4);
    const uint8_t * base = msg.data.data();
    const double ct = std::cos(depth_pitch_), st = std::sin(depth_pitch_);
    for (std::size_t i = 0; i < n; ++i) {
      const uint8_t * p = base + i * msg.point_step;
      float x, y, z;
      std::memcpy(&x, p + xo, 4);
      std::memcpy(&y, p + yo, 4);
      std::memcpy(&z, p + zo, 4);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      Vec3 b;
      if (is_depth) {
        // Depth buludu sensor çərçivəsindədir (x irəli, y sol, yuxarı z);
        // montaj: pitch 0.17 rad aşağı, x 0.12 m irəli
        b.x = ct * x + st * z + depth_mount_x_;
        b.y = y;
        b.z = -st * x + ct * z;
      } else {
        b.x = x;
        b.y = y;
        b.z = z - lidar_mount_z_;
      }
      const double d = norm(b);
      // 0.45 m-dən yaxın nöqtələr dronun öz konstruksiya hissələridir
      // (rotor kənarları ~0.37 m) — maneə sayılmır
      if (d < 0.45 || d > 6.0 || std::abs(b.z) > 1.5) {
        continue;
      }
      pts.push_back(b);
    }
    if (is_depth) {
      depth_pts_ = std::move(pts);
    } else {
      lidar_pts_ = std::move(pts);
    }
  }

  void begin()
  {
    home_ = position();
    state_ = State::TAKEOFF;
    err_sum_ = 0.0;
    err_count_ = 0;
    err_max_ = 0.0;
    publish_enable();
    RCLCPP_INFO(get_logger(), "Follow mission started, takeoff to %.1f m", takeoff_alt_);
  }

  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;
    if (!have_odom_ || (now() - last_odom_).seconds() > 0.5) {
      cmd_pub_->publish(cmd);
      return;
    }
    const Vec3 pos = position();
    Vec3 target{};
    Vec3 v_ff{};
    double yaw_set = yaw();

    switch (state_) {
      case State::IDLE:
      case State::LANDED:
        cmd_pub_->publish(cmd);
        return;
      case State::TAKEOFF:
        target = {home_.x, home_.y, takeoff_alt_};
        if (std::abs(pos.z - takeoff_alt_) < 0.2) {
          state_ = State::FOLLOW;
          RCLCPP_INFO(get_logger(), "Airborne, following target");
        }
        break;
      case State::FOLLOW:
        {
          if (!have_target_ || (now() - last_target_).seconds() > 0.5) {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000, "Target odometry lost: hovering");
            target = pos;
            break;
          }
          const Vec3 tp{target_pose_.position.x, target_pose_.position.y, target_pose_.position.z};
          const double ty = target_yaw();
          target = {
            tp.x - follow_distance_ * std::cos(ty),
            tp.y - follow_distance_ * std::sin(ty),
            std::clamp(tp.z + follow_height_, 0.6, max_alt_)};
          v_ff = target_vel_;
          yaw_set = std::atan2(tp.y - pos.y, tp.x - pos.x);
          break;
        }
      case State::LAND:
        target = {land_xy_.x, land_xy_.y, 0.07};
        if (pos.z < 0.09) {
          state_ = State::LANDED;
          publish_enable();
          cmd_pub_->publish(cmd);
          RCLCPP_INFO(get_logger(), "Landed at (%.2f, %.2f)", pos.x, pos.y);
          return;
        }
        break;
    }

    if (std::hypot(pos.x - home_.x, pos.y - home_.y) > geofence_radius_ || pos.z > max_alt_) {
      target = {home_.x, home_.y, std::min(pos.z, takeoff_alt_)};
      v_ff = {};
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Geofence: returning home");
    }

    double vx = v_ff.x + kp_ * (target.x - pos.x);
    double vy = v_ff.y + kp_ * (target.y - pos.y);
    double vz = kp_ * (target.z - pos.z);
    const double h = std::hypot(vx, vy);
    if (h > max_speed_) {
      vx *= max_speed_ / h;
      vy *= max_speed_ / h;
    }
    const double v_z_max = (state_ == State::LAND) ? descent_speed_ : 1.5;
    vz = std::clamp(vz, -v_z_max, v_z_max);
    if (pos.z > max_alt_) {
      vz = std::min(vz, -0.5);
    }

    // Maneədən qaçma: body-frame potensial sahə (lidar + depth)
    Vec3 rep{};
    double d_min = 1e9;
    double d_fwd_min = 1e9;
    auto accumulate = [&](const std::vector<Vec3> & pts) {
        for (const auto & p : pts) {
          const double d = norm(p);
          if (d < d_min) {d_min = d;}
          if (p.x > 0.0 && std::abs(p.y) < 1.0 && d < d_fwd_min) {d_fwd_min = d;}
          if (d < influence_) {
            const double s = rep_gain_ * (1.0 / d - 1.0 / influence_) / (d * d);
            rep.x -= s * p.x;
            rep.y -= s * p.y;
            rep.z -= s * p.z;
          }
        }
      };
    accumulate(lidar_pts_);
    accumulate(depth_pts_);
    const double rep_norm = norm(rep);
    if (rep_norm > max_avoid_) {
      rep.x *= max_avoid_ / rep_norm;
      rep.y *= max_avoid_ / rep_norm;
      rep.z *= max_avoid_ / rep_norm;
    }
    rep.z = std::clamp(rep.z, -1.0, 1.0);
    d_min_ = d_min;
    d_fwd_min_ = d_fwd_min;

    tf2::Quaternion q;
    tf2::fromMsg(pose_.orientation, q);
    tf2::Vector3 v_body = tf2::quatRotate(q.inverse(), tf2::Vector3(vx, vy, vz));
    v_body += tf2::Vector3(rep.x, rep.y, rep.z);
    if (d_fwd_min < stop_dist_ && v_body.x() > 0.0) {
      v_body.setX(0.0);
    }
    const double vb_norm = v_body.length();
    if (vb_norm > max_speed_) {
      v_body *= max_speed_ / vb_norm;
    }
    cmd.linear.x = v_body.x();
    cmd.linear.y = v_body.y();
    cmd.linear.z = v_body.z();
    cmd.angular.z = std::clamp(kp_yaw_ * wrap_pi(yaw_set - yaw()), -1.5, 1.5);
    cmd_pub_->publish(cmd);

    if (state_ == State::FOLLOW) {
      const double err = std::sqrt(
        (target.x - pos.x) * (target.x - pos.x) +
        (target.y - pos.y) * (target.y - pos.y) +
        (target.z - pos.z) * (target.z - pos.z));
      err_sum_ += err;
      err_count_++;
      err_max_ = std::max(err_max_, err);
      err_last_ = err;
      desired_ = target;
    }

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
    double r{0.0}, p{0.0}, y{0.0};
    tf2::Matrix3x3(q).getRPY(r, p, y);
    return y;
  }

  double target_yaw() const
  {
    tf2::Quaternion q;
    tf2::fromMsg(target_pose_.orientation, q);
    double r{0.0}, p{0.0}, y{0.0};
    tf2::Matrix3x3(q).getRPY(r, p, y);
    return y;
  }

  void publish_enable()
  {
    std_msgs::msg::Bool msg;
    msg.data = state_ == State::TAKEOFF || state_ == State::FOLLOW || state_ == State::LAND;
    enable_pub_->publish(msg);
  }

  void publish_aux()
  {
    publish_enable();

    std_msgs::msg::String st;
    st.data = std::string(state_name(state_)) + " err=" +
      std::to_string(err_last_).substr(0, 5) + " obst=" +
      (d_min_ < 1e8 ? std::to_string(d_min_).substr(0, 5) : "-");
    status_pub_->publish(st);

    std_msgs::msg::Float64MultiArray stats;
    stats.data = {
      err_last_,
      err_count_ > 0 ? err_sum_ / static_cast<double>(err_count_) : 0.0,
      err_max_,
      norm(target_vel_),
      speed_,
      d_min_ < 1e8 ? d_min_ : -1.0};
    stats_pub_->publish(stats);

    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);
    if (have_target_ && state_ == State::FOLLOW) {
      visualization_msgs::msg::Marker line;
      line.header.frame_id = "odom";
      line.header.stamp = now();
      line.ns = "follow";
      line.id = 0;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.action = visualization_msgs::msg::Marker::ADD;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.03;
      line.color.b = 1.0F;
      line.color.a = 0.8F;
      line.points.push_back(pose_.position);
      line.points.push_back(target_pose_.position);
      array.markers.push_back(line);

      visualization_msgs::msg::Marker goal;
      goal.header = line.header;
      goal.ns = "follow";
      goal.id = 1;
      goal.type = visualization_msgs::msg::Marker::SPHERE;
      goal.pose.position.x = desired_.x;
      goal.pose.position.y = desired_.y;
      goal.pose.position.z = desired_.z;
      goal.pose.orientation.w = 1.0;
      goal.scale.x = goal.scale.y = goal.scale.z = 0.2;
      goal.color.g = 1.0F;
      goal.color.a = 0.6F;
      array.markers.push_back(goal);
    }
    marker_pub_->publish(array);
  }

  void log_stats()
  {
    if (state_ != State::FOLLOW || err_count_ == 0) {
      return;
    }
    RCLCPP_INFO(
      get_logger(),
      "Follow stats: err=%.2f m (mean %.2f, max %.2f) | v_target=%.1f v_follower=%.1f m/s | "
      "obstacle_min=%.2f m",
      err_last_, err_sum_ / static_cast<double>(err_count_), err_max_,
      norm(target_vel_), speed_, d_min_ < 1e8 ? d_min_ : -1.0);
  }

  State state_{State::IDLE};
  bool auto_start_{true};
  bool auto_started_{false};
  bool have_odom_{false};
  bool have_target_{false};
  double follow_distance_{2.5}, follow_height_{0.5}, takeoff_alt_{2.0};
  double kp_{1.2}, kp_yaw_{1.5}, max_speed_{2.5};
  double influence_{3.0}, rep_gain_{0.8}, max_avoid_{2.0}, stop_dist_{0.9};
  double geofence_radius_{15.0}, max_alt_{6.0}, descent_speed_{0.5}, tolerance_{0.15};
  const double depth_pitch_{0.17};
  const double depth_mount_x_{0.12};
  const double lidar_mount_z_{0.09};
  Vec3 home_, land_xy_, desired_;
  geometry_msgs::msg::Pose pose_, target_pose_;
  Vec3 target_vel_;
  double speed_{0.0};
  double err_sum_{0.0}, err_max_{0.0}, err_last_{0.0};
  std::size_t err_count_{0};
  double d_min_{1e9}, d_fwd_min_{1e9};
  std::vector<Vec3> lidar_pts_, depth_pts_;
  rclcpp::Time last_odom_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_target_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_path_point_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::Path path_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr stats_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr target_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr depth_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr aux_timer_;
  rclcpp::TimerBase::SharedPtr log_timer_;
};

}  // namespace dron_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dron_control::FollowController>());
  rclcpp::shutdown();
  return 0;
}