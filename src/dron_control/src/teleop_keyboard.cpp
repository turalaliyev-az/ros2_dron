// Klaviatura teleop: body-frame sürət əmrləri (/dron/cmd_vel).
// İnteraktiv terminal tələb olunur (termios raw mode).
//   w/s: irəli/geri (x)   a/d: sol/sağ (y)
//   r/f: yuxarı/aşağı (z) q/e: yaw sola/sağa
//   space: dayan          Esc: çıxış

#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <stdexcept>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

namespace dron_control
{

class TeleopKeyboard : public rclcpp::Node
{
public:
  TeleopKeyboard()
  : rclcpp::Node("teleop_keyboard")
  {
    max_linear_ = declare_parameter<double>("max_linear", 2.0);
    max_angular_ = declare_parameter<double>("max_angular", 1.5);

    if (!isatty(STDIN_FILENO)) {
      throw std::runtime_error(
              "stdin is not a terminal. Run in an interactive terminal "
              "(ros2 run dron_control teleop_keyboard) or launch with "
              "teleop:=true, which opens an xterm window.");
    }
    tcgetattr(STDIN_FILENO, &orig_termios_);
    termios raw = orig_termios_;
    raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    terminal_set_ = true;

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/dron/cmd_vel", 10);
    enable_pub_ = create_publisher<std_msgs::msg::Bool>("/dron/enable", 10);
    std_msgs::msg::Bool enable;
    enable.data = true;
    enable_pub_->publish(enable);

    std::printf(
      "\nDron teleop (body frame):\n"
      "  w/s: irəli/geri    a/d: sol/sağ\n"
      "  r/f: yuxarı/aşağı  q/e: yaw\n"
      "  space: dayan       Esc: çıxış\n"
      "Sürət limiti: %.1f m/s, %.1f rad/s\n\n",
      max_linear_, max_angular_);

    timer_ = create_timer(std::chrono::milliseconds(50), [this]() {tick();});
  }

  ~TeleopKeyboard() override
  {
    if (terminal_set_) {
      tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios_);
      if (rclcpp::ok()) {
        cmd_pub_->publish(geometry_msgs::msg::Twist{});
      }
      std::printf("\nTeleop dayandı, terminal bərpa olundu.\n");
    }
  }

private:
  void tick()
  {
    char buf[32];
    const ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
    for (ssize_t i = 0; i < n; ++i) {
      switch (buf[i]) {
        case 'w': vx_ = max_linear_; break;
        case 's': vx_ = -max_linear_; break;
        case 'a': vy_ = max_linear_; break;
        case 'd': vy_ = -max_linear_; break;
        case 'r': vz_ = max_linear_; break;
        case 'f': vz_ = -max_linear_; break;
        case 'q': wz_ = max_angular_; break;
        case 'e': wz_ = -max_angular_; break;
        case ' ': vx_ = vy_ = vz_ = wz_ = 0.0; break;
        case 27:
          rclcpp::shutdown();
          return;
        default: break;
      }
    }

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = vx_;
    cmd.linear.y = vy_;
    cmd.linear.z = vz_;
    cmd.angular.z = wz_;
    cmd_pub_->publish(cmd);

    if (++tick_count_ % 20 == 0) {
      std_msgs::msg::Bool enable;
      enable.data = true;
      enable_pub_->publish(enable);
    }
  }

  double max_linear_{2.0};
  double max_angular_{1.5};
  double vx_{0.0}, vy_{0.0}, vz_{0.0}, wz_{0.0};
  int tick_count_{0};
  bool terminal_set_{false};
  termios orig_termios_{};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dron_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<dron_control::TeleopKeyboard>());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "teleop_keyboard: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}