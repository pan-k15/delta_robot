// Runs the standard controllers on the exact time of the simulation step.
//
// controller_manager 4.42 gives controllers the time of the /clock topic, not the time of the step it
// is called in. The topic arrives some ms late now and then, and the trajectory then stands still and
// jumps. StepTime notes the time of every step; the two controllers below are the standard ones,
// called with that time.
#include <atomic>
#include <chrono>
#include <cstdint>

#include "controller_interface/controller_interface.hpp"
#include "gz/plugin/Register.hh"
#include "gz/sim/System.hh"
#include "joint_state_broadcaster/joint_state_broadcaster.hpp"
#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robot_simulation
{
namespace
{
std::atomic<int64_t> step_time{0};  // ns
}

/// Notes the time before every step; the controllers run at the end of the same step.
class StepTime : public gz::sim::System, public gz::sim::ISystemPreUpdate
{
public:
  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override
  {
    step_time = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
  }
};

template<typename Controller>
class ExactTime : public Controller
{
public:
  controller_interface::return_type update(
    const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    const rclcpp::Time now(step_time.load(), RCL_ROS_TIME);
    const auto elapsed = last_.nanoseconds() > 0 && now > last_ ? now - last_ : period;
    last_ = now;
    return Controller::update(now, elapsed);
  }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & s) override
  {
    last_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    return Controller::on_activate(s);
  }

private:
  rclcpp::Time last_{0, 0, RCL_ROS_TIME};
};

using SimTrajectoryController = ExactTime<joint_trajectory_controller::JointTrajectoryController>;
using SimJointStateBroadcaster = ExactTime<joint_state_broadcaster::JointStateBroadcaster>;
}  // namespace robot_simulation

GZ_ADD_PLUGIN(
  robot_simulation::StepTime, gz::sim::System, robot_simulation::StepTime::ISystemPreUpdate)
PLUGINLIB_EXPORT_CLASS(
  robot_simulation::SimTrajectoryController, controller_interface::ControllerInterface)
PLUGINLIB_EXPORT_CLASS(
  robot_simulation::SimJointStateBroadcaster, controller_interface::ControllerInterface)
