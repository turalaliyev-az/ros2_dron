// Gazebo GUI kamerasını drona izlətdirir (chase-cam).
// gz-gui Scene3D plagininin /gui/track topic-inə CameraTrack yayımlayır:
// FOLLOW_LOOK_AT + offset = dronun arxasından/yuxarısından baxış.
// 1000 m hündürlükdə belə GUI-də dron aydın görünür.

#include <memory>
#include <string>

#include <gz/transport/Node.hh>
#include <gz/msgs/cameratrack.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/vector3d.pb.h>

#include <rclcpp/rclcpp.hpp>

namespace dron_control
{

class GuiTrack : public rclcpp::Node
{
public:
  GuiTrack()
  : rclcpp::Node("gui_track")
  {
    entity_ = declare_parameter<std::string>("entity", "dron_interceptor");
    off_x_ = declare_parameter<double>("offset_x", -10.0);
    off_y_ = declare_parameter<double>("offset_y", 0.0);
    off_z_ = declare_parameter<double>("offset_z", 5.0);

    pub_ = node_.Advertise<gz::msgs::CameraTrack>("/gui/track");
    timer_ = create_timer(std::chrono::seconds(1), [this]() {publish();});
    publish();
    RCLCPP_INFO(get_logger(), "GUI chase-cam tracking '%s'", entity_.c_str());
  }

private:
  void publish()
  {
    gz::msgs::CameraTrack msg;
    msg.set_track_mode(gz::msgs::CameraTrack::FOLLOW_LOOK_AT);
    auto * target = msg.mutable_follow_target();
    target->set_name(entity_);
    target->set_type(gz::msgs::Entity::MODEL);
    auto * off = msg.mutable_follow_offset();
    off->set_x(off_x_);
    off->set_y(off_y_);
    off->set_z(off_z_);
    msg.set_follow_pgain(1.0);
    pub_.Publish(msg);
  }

  std::string entity_;
  double off_x_{-10.0}, off_y_{0.0}, off_z_{5.0};
  gz::transport::Node node_;
  gz::transport::Node::Publisher pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dron_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dron_control::GuiTrack>());
  rclcpp::shutdown();
  return 0;
}