// FPV interseptor: bir və ya BİR NEÇƏ hədəf drona qarşı.
// Hər döngədə ən yaxın CANLI hədəf seçilir, lead-guidance ilə yüksək
// sürətlə üzərinə gedilir; 0.45 m-də HIT -> hədəfin motorları sönür.
// kamikaze=true: HIT-də interseptor da sönür (tək hədəf ssenarisi).
// kamikaze=false: növbəti hədəfə keçir, hamısı bitəndə havada qalır.
// Tam avtonom: auto_start. Hündürlük takeoff_altitude ilə (məs. 1000 m).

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

double wrap_pi(double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

enum class State { IDLE, TAKEOFF, PURSUE, DONE };

const char * state_name(State s)
{
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::TAKEOFF: return "TAKEOFF";
    case State::PURSUE: return "PURSUE";
    case State::DONE: return "DONE";
  }
  return "?";
}

struct TargetState
{
  geometry_msgs::msg::Pose pose;
  Vec3 vel;
  rclcpp::Time last{0, 0, RCL_ROS_TIME};
  bool have{false};
  bool killed{false};
};

class InterceptorController : public rclcpp::Node
{
public:
  InterceptorController()
  : rclcpp::Node("interceptor_controller")
  {
    const auto namespaces = declare_parameter<std::vector<std::string>>(
      "target_namespaces", std::vector<std::string>{"dron_target"});
    kamikaze_ = declare_parameter<bool>("kamikaze", true);
    max_speed_ = declare_parameter<double>("max_speed", 8.0);
    takeoff_alt_ = declare_parameter<double>("takeoff_altitude", 2.5);
    climb_speed_ = declare_parameter<double>("climb_speed", 1.5);
    lead_factor_ = declare_parameter<double>("lead_factor", 1.0);
    hit_distance_ = declare_parameter<double>("hit_distance", 0.45);
    avoid_radius_ = declare_parameter<double>("avoid_radius", 1.6);
    avoid_gain_ = declare_parameter<double>("avoid_gain", 2.0);
    const double rate = declare_parameter<double>("control_rate", 100.0);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/dron_interceptor/cmd_vel", 10);
    enable_pub_ = create_publisher<std_msgs::msg::Bool>("/dron_interceptor/enable", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/dron_interceptor/status", 10);
    stats_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/dron_interceptor/stats", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/dron_interceptor/path", 10);
    path_.header.frame_id = "odom";
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/dron_interceptor/markers", rclcpp::QoS(1).transient_local());

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/dron_interceptor/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {on_odom(*msg);});
    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/dron_interceptor/lidar/points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {on_lidar(*msg);});

    for (const auto & ns : namespaces) {
      const std::size_t i = targets_.size();
      targets_.emplace_back();
      kill_pubs_.push_back(create_publisher<std_msgs::msg::Bool>("/" + ns + "/kill", 10));
      target_subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
        "/" + ns + "/odom", rclcpp::SensorDataQoS(),
        [this, i](nav_msgs::msg::Odometry::SharedPtr msg) {
          auto & t = targets_[i];
          t.pose = msg->pose.pose;
          t.vel = {msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z};
          t.last = now();
          t.have = true;
        }));
    }

    control_timer_ = create_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {control_loop();});
    aux_timer_ = create_timer(std::chrono::seconds(1), [this]() {publish_aux();});

    RCLCPP_INFO(
      get_logger(), "Interceptor ready: %zu targets, max %.1f m/s, climb to %.0f m, kamikaze=%s",
      targets_.size(), max_speed_, takeoff_alt_, kamikaze_ ? "true" : "false");
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    pose_ = msg.pose.pose;
    speed_ = norm({msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z});
    last_odom_ = now();
    have_odom_ = true;
    if (state_ == State::IDLE && !started_) {
      started_ = true;
      home_ = {pose_.position.x, pose_.position.y, pose_.position.z};
      state_ = State::TAKEOFF;
      publish_enable();
      RCLCPP_INFO(get_logger(), "Interceptor climbing to %.0f m", takeoff_alt_);
    }
  }

  void on_lidar(const sensor_msgs::msg::PointCloud2 & msg)
  {
    int xo = -1, yo = -1, zo = -1;
    for (const auto & f : msg.fields) {
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {continue;}
      if (f.name == "x") {xo = static_cast<int>(f.offset);}
      else if (f.name == "y") {yo = static_cast<int>(f.offset);}
      else if (f.name == "z") {zo = static_cast<int>(f.offset);}
    }
    if (xo < 0 || yo < 0 || zo < 0) {return;}
    std::vector<Vec3> pts;
    const std::size_t n = static_cast<std::size_t>(msg.width) * msg.height;
    const uint8_t * base = msg.data.data();
    for (std::size_t i = 0; i < n; ++i) {
      const uint8_t * p = base + i * msg.point_step;
      float x, y, z;
      std::memcpy(&x, p + xo, 4);
      std::memcpy(&y, p + yo, 4);
      std::memcpy(&z, p + zo, 4);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {continue;}
      const Vec3 b{x, y, z - 0.09};
      const double d = norm(b);
      if (d < 0.45 || d > 5.0 || std::abs(b.z) > 1.5) {continue;}
      pts.push_back(b);
    }
    lidar_pts_ = std::move(pts);
  }

  int select_target(const Vec3 & pos)
  {
    int best = -1;
    double best_d = 1e18;
    for (std::size_t i = 0; i < targets_.size(); ++i) {
      const auto & t = targets_[i];
      if (t.killed || !t.have || (now() - t.last).seconds() > 0.5) {continue;}
      const double d = std::sqrt(
        (t.pose.position.x - pos.x) * (t.pose.position.x - pos.x) +
        (t.pose.position.y - pos.y) * (t.pose.position.y - pos.y) +
        (t.pose.position.z - pos.z) * (t.pose.position.z - pos.z));
      if (d < best_d) {
        best_d = d;
        best = static_cast<int>(i);
      }
    }
    return best;
  }

  std::size_t alive_count() const
  {
    std::size_t n = 0;
    for (const auto & t : targets_) {
      if (!t.killed) {n++;}
    }
    return n;
  }

  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;
    if (!have_odom_ || (now() - last_odom_).seconds() > 0.5) {
      cmd_pub_->publish(cmd);
      return;
    }
    const Vec3 pos{pose_.position.x, pose_.position.y, pose_.position.z};

    if (state_ == State::DONE) {
      cmd_pub_->publish(cmd);
      return;
    }
    if (state_ == State::TAKEOFF) {
      const double dz = takeoff_alt_ - pos.z;
      const double vz = std::copysign(
        std::min({2.0 * std::abs(dz), std::sqrt(8.0 * std::abs(dz)), climb_speed_}), dz);
      tf2::Quaternion q;
      tf2::fromMsg(pose_.orientation, q);
      const tf2::Vector3 vb = tf2::quatRotate(q.inverse(), tf2::Vector3(0.0, 0.0, vz));
      cmd.linear.x = vb.x();
      cmd.linear.y = vb.y();
      cmd.linear.z = vb.z();
      cmd_pub_->publish(cmd);
      if (std::abs(pos.z - takeoff_alt_) < 2.0) {
        state_ = State::PURSUE;
        pursue_start_ = now();
        prev_dist_ = -1.0;
        RCLCPP_INFO(get_logger(), "At altitude %.0f m, engaging targets", pos.z);
      }
      return;
    }

    // PURSUE: ən yaxın canlı hədəf
    const int sel = select_target(pos);
    if (sel < 0) {
      if (alive_count() == 0) {
        state_ = State::DONE;
        publish_enable();
        RCLCPP_WARN(get_logger(), "ALL TARGETS DESTROYED");
        publish_aux();
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No target odometry: hovering");
      }
      cmd_pub_->publish(cmd);
      return;
    }
    const auto & t = targets_[sel];
    const Vec3 tp{t.pose.position.x, t.pose.position.y, t.pose.position.z};
    const double dist = std::sqrt(
      (tp.x - pos.x) * (tp.x - pos.x) + (tp.y - pos.y) * (tp.y - pos.y) +
      (tp.z - pos.z) * (tp.z - pos.z));
    dist_ = dist;
    sel_ = sel;

    if (dist < hit_distance_) {
      std_msgs::msg::Bool kill;
      kill.data = true;
      kill_pubs_[sel]->publish(kill);
      targets_[sel].killed = true;
      const double dt_p = (now() - pursue_start_).seconds();
      RCLCPP_WARN(
        get_logger(), "HIT target %d! destroyed in %.1f s, closing %.1f m/s, %zu left",
        sel, dt_p, closing_, alive_count());
      if (kamikaze_ || alive_count() == 0) {
        state_ = State::DONE;
        if (alive_count() == 0) {
          RCLCPP_WARN(get_logger(), "ALL TARGETS DESTROYED");
        }
        publish_enable();
        cmd_pub_->publish(cmd);
        publish_aux();
      } else {
        prev_dist_ = -1.0;
        pursue_start_ = now();
      }
      return;
    }

    // Lead guidance; terminal mərhələdə birbaşa hədəf + sürət miqyası
    const bool terminal = dist < 2.5;
    const double t_go = dist / std::max(1.0, max_speed_);
    Vec3 aim{tp.x, tp.y, tp.z};
    if (!terminal) {
      aim.x += lead_factor_ * t.vel.x * t_go;
      aim.y += lead_factor_ * t.vel.y * t_go;
      aim.z += lead_factor_ * t.vel.z * t_go;
    }
    Vec3 dir{aim.x - pos.x, aim.y - pos.y, aim.z - pos.z};
    const double dn = norm(dir);
    if (dn > 1e-6) {
      dir.x /= dn; dir.y /= dn; dir.z /= dn;
    }
    const double speed_cmd = terminal ?
      std::clamp(6.0 * dist, 1.0, max_speed_) :
      std::clamp(max_speed_ * (dist / 6.0), 2.5, max_speed_);
    double vx = dir.x * speed_cmd;
    double vy = dir.y * speed_cmd;
    double vz = dir.z * speed_cmd;

    Vec3 rep{};
    if (!terminal) {
      for (const auto & p : lidar_pts_) {
        const double d = norm(p);
        if (d < avoid_radius_) {
          const double s = avoid_gain_ * (avoid_radius_ - d) / avoid_radius_ / d;
          rep.x -= s * p.x;
          rep.y -= s * p.y;
          rep.z -= s * p.z;
        }
      }
      const double rn = norm(rep);
      if (rn > 3.0) {
        rep.x *= 3.0 / rn; rep.y *= 3.0 / rn; rep.z *= 3.0 / rn;
      }
    }

    tf2::Quaternion q;
    tf2::fromMsg(pose_.orientation, q);
    tf2::Vector3 v_body = tf2::quatRotate(q.inverse(), tf2::Vector3(vx, vy, vz));
    v_body += tf2::Vector3(rep.x, rep.y, rep.z);
    const double vn = v_body.length();
    if (vn > max_speed_) {v_body *= max_speed_ / vn;}
    cmd.linear.x = v_body.x();
    cmd.linear.y = v_body.y();
    cmd.linear.z = v_body.z();
    const double yaw_set = std::atan2(aim.y - pos.y, aim.x - pos.x);
    cmd.angular.z = std::clamp(3.0 * wrap_pi(yaw_set - yaw()), -4.0, 4.0);
    cmd_pub_->publish(cmd);

    if (prev_dist_ < 0.0) {
      prev_dist_ = dist;
      prev_time_ = now();
    } else {
      const double dt = (now() - prev_time_).seconds();
      if (dt >= 0.05) {
        closing_ = (prev_dist_ - dist) / dt;
        prev_dist_ = dist;
        prev_time_ = now();
      }
    }

    if ((now() - last_path_point_).seconds() > 0.05) {
      last_path_point_ = now();
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "odom";
      ps.header.stamp = now();
      ps.pose = pose_;
      path_.poses.push_back(ps);
      if (path_.poses.size() > 20000) {path_.poses.erase(path_.poses.begin());}
      path_.header.stamp = now();
      path_pub_->publish(path_);
    }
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
    msg.data = state_ == State::TAKEOFF || state_ == State::PURSUE ||
      (state_ == State::DONE && !kamikaze_);
    enable_pub_->publish(msg);
  }

  void publish_aux()
  {
    publish_enable();
    if (state_ == State::PURSUE) {
      RCLCPP_INFO(
        get_logger(), "PURSUE target=%d dist=%.1f m closing=%.1f m/s speed=%.1f m/s alt=%.0f m",
        sel_, dist_, closing_, speed_, pose_.position.z);
    }
    std_msgs::msg::String st;
    st.data = std::string(state_name(state_)) + " alive=" + std::to_string(alive_count()) +
      " dist=" + std::to_string(dist_).substr(0, 6);
    status_pub_->publish(st);
    std_msgs::msg::Float64MultiArray stats;
    stats.data = {dist_, closing_, speed_, pose_.position.z, static_cast<double>(alive_count())};
    stats_pub_->publish(stats);

    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    const auto stamp = now();
    auto make_sphere = [&](int id, const geometry_msgs::msg::Point & p, float r, float g,
      float b, double size) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "odom";
        m.header.stamp = stamp;
        m.ns = "labels";
        m.id = id;
        m.type = visualization_msgs::msg::Marker::SPHERE;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position = p;
        m.pose.orientation.w = 1.0;
        m.scale.x = m.scale.y = m.scale.z = size;
        m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 0.6F;
        return m;
      };
    auto make_text = [&](int id, const geometry_msgs::msg::Point & p, const std::string & text,
      float r, float g, float b, double size) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "odom";
        m.header.stamp = stamp;
        m.ns = "labels";
        m.id = id;
        m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position = p;
        m.pose.position.z += 2.5;
        m.pose.orientation.w = 1.0;
        m.scale.z = size;
        m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0F;
        m.text = text;
        return m;
      };

    for (std::size_t i = 0; i < targets_.size(); ++i) {
      if (!targets_[i].have) {continue;}
      const auto & p = targets_[i].pose.position;
      if (targets_[i].killed) {
        array.markers.push_back(make_sphere(100 + static_cast<int>(i), p, 0.9F, 0.1F, 0.1F, 2.0));
        array.markers.push_back(
          make_text(200 + static_cast<int>(i), p, "DESTROYED " + std::to_string(i + 1),
            1.0F, 0.2F, 0.2F, 1.6));
      } else {
        array.markers.push_back(make_sphere(100 + static_cast<int>(i), p, 0.1F, 0.9F, 0.9F, 2.0));
        array.markers.push_back(
          make_text(200 + static_cast<int>(i), p, "TARGET " + std::to_string(i + 1),
            0.2F, 1.0F, 1.0F, 1.6));
      }
    }
    array.markers.push_back(make_sphere(300, pose_.position, 1.0F, 0.2F, 0.1F, 2.0));
    array.markers.push_back(make_text(301, pose_.position, "INTERCEPTOR", 1.0F, 0.4F, 0.2F, 1.6));
    char buf[160];
    std::snprintf(
      buf, sizeof(buf), "%s  d=%.0fm v=%.0fm/s\nalt=%.0fm alive=%zu",
      state_name(state_), dist_, speed_, pose_.position.z, alive_count());
    visualization_msgs::msg::Marker hud = make_text(302, pose_.position, buf, 1.0F, 1.0F, 0.3F, 1.4);
    hud.pose.position.z += 2.0;
    array.markers.push_back(hud);

    if (sel_ >= 0 && sel_ < static_cast<int>(targets_.size()) && targets_[sel_].have) {
      visualization_msgs::msg::Marker line;
      line.header.frame_id = "odom";
      line.header.stamp = stamp;
      line.ns = "intercept";
      line.id = 0;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.action = visualization_msgs::msg::Marker::ADD;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.5;
      line.color.r = 1.0F;
      line.color.a = 0.8F;
      line.points.push_back(pose_.position);
      line.points.push_back(targets_[sel_].pose.position);
      array.markers.push_back(line);
    }
    marker_pub_->publish(array);
  }

  State state_{State::IDLE};
  bool started_{false};
  bool have_odom_{false};
  bool kamikaze_{true};
  double max_speed_{8.0}, takeoff_alt_{2.5}, climb_speed_{1.5}, lead_factor_{1.0};
  double hit_distance_{0.45}, avoid_radius_{1.6}, avoid_gain_{2.0};
  double dist_{0.0}, closing_{0.0}, speed_{0.0}, prev_dist_{-1.0};
  int sel_{-1};
  Vec3 home_;
  geometry_msgs::msg::Pose pose_;
  std::vector<TargetState> targets_;
  std::vector<Vec3> lidar_pts_;
  rclcpp::Time last_odom_{0, 0, RCL_ROS_TIME};
  rclcpp::Time pursue_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time prev_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_path_point_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::Path path_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr stats_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> target_subs_;
  std::vector<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr> kill_pubs_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr aux_timer_;
};

}  // namespace dron_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dron_control::InterceptorController>());
  rclcpp::shutdown();
  return 0;
}