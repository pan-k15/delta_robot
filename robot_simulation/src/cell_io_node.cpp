// Belt drive, belt encoder and guard door of the simulated cell. Also repeats the clock at 100 Hz, because
// reading all 1000 messages per second of /clock takes a Python node a third of a processor core.
#include <gz/msgs/double.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/odometry.pb.h>

#include <atomic>
#include <chrono>
#include <gz/transport/Node.hh>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "robot_interfaces/msg/conveyor_state.hpp"
#include "robot_interfaces/srv/set_conveyor_speed.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"

class CellIo : public rclcpp::Node
{
public:
  CellIo()
  : Node("cell_io"),
    speed_(declare_parameter<double>("belt_speed", 0.0)),
    open_angle_(declare_parameter<double>("door_open_angle", 0.02)),
    swing_(declare_parameter<double>("door_swing", -1.5))
  {
    using robot_interfaces::srv::SetConveyorSpeed;
    using std_srvs::srv::SetBool;
    encoder_ = create_publisher<robot_interfaces::msg::ConveyorState>(
      "conveyor/state", rclcpp::QoS(50));
    door_ = create_publisher<std_msgs::msg::Bool>("cell/door_open", rclcpp::QoS(1).transient_local());
    set_speed_ = create_service<SetConveyorSpeed>(
      "conveyor/set_speed",
      [this](const SetConveyorSpeed::Request::SharedPtr request,
      SetConveyorSpeed::Response::SharedPtr response) {
        response->success = request->speed >= 0.0 && request->speed <= 0.5;
        if (response->success) {
          speed_ = request->speed;
        } else {
          response->message = "speed must be 0 to 0.5 m/s";
        }
      });
    move_door_ = create_service<SetBool>(
      "cell/open_door",
      [this](const SetBool::Request::SharedPtr request, SetBool::Response::SharedPtr response) {
        door_target_ = request->data ? swing_ : 0.0;
        send();
        response->success = true;
      });
    stop_ = create_subscription<std_msgs::msg::Bool>(
      "safety/stop", rclcpp::QoS(1).transient_local(), [this](const std_msgs::msg::Bool & m) {
        stopped_ = m.data;
        send();
      });
    belt_command_ = gz_.Advertise<gz::msgs::Double>("/cell/conveyor/command");
    door_command_ = gz_.Advertise<gz::msgs::Double>("/cell/door/command");
    gz_.Subscribe("/cell/conveyor/odometry", &CellIo::onOdometry, this);
    gz_.Subscribe("/cell/door/state", &CellIo::onDoor, this);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {send();});
    clock_ = create_publisher<rosgraph_msgs::msg::Clock>("cell/clock", rclcpp::ClockQoS());
    tick_ = create_wall_timer(
      std::chrono::milliseconds(10), [this] {
        rosgraph_msgs::msg::Clock msg;
        msg.clock = now();
        clock_->publish(msg);
      });
  }

private:
  void send()
  {
    gz::msgs::Double msg;
    msg.set_data(stopped_ ? 0.0 : speed_.load());
    belt_command_.Publish(msg);
    msg.set_data(door_target_);
    door_command_.Publish(msg);
  }

  void onOdometry(const gz::msgs::Odometry & odometry)
  {
    robot_interfaces::msg::ConveyorState msg;
    msg.header.stamp.sec = static_cast<int32_t>(odometry.header().stamp().sec());
    msg.header.stamp.nanosec = static_cast<uint32_t>(odometry.header().stamp().nsec());
    msg.header.frame_id = "base_link";
    msg.position = odometry.pose().position().x();
    msg.speed = odometry.twist().linear().x();
    encoder_->publish(msg);
  }

  void onDoor(const gz::msgs::Model & model)
  {
    if (model.joint_size() == 0) {return;}
    const bool open = std::abs(model.joint(0).axis1().position()) > open_angle_;
    // Report a change at once, and repeat the state so that a dead sensor can be noticed.
    if (open != was_open_ || ++since_ >= 50) {
      std_msgs::msg::Bool msg;
      msg.data = open;
      door_->publish(msg);
      was_open_ = open;
      since_ = 0;
    }
  }

  std::atomic<double> speed_;
  std::atomic<bool> stopped_{false};
  double open_angle_;
  double swing_;
  std::atomic<double> door_target_{0.0};
  bool was_open_{false};
  int since_{0};
  gz::transport::Node::Publisher belt_command_, door_command_;
  rclcpp::Publisher<robot_interfaces::msg::ConveyorState>::SharedPtr encoder_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr door_;
  rclcpp::Service<robot_interfaces::srv::SetConveyorSpeed>::SharedPtr set_speed_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr move_door_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::TimerBase::SharedPtr timer_, tick_;
  gz::transport::Node gz_;  // last: its callbacks use everything above
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CellIo>());
  rclcpp::shutdown();
  return 0;
}
