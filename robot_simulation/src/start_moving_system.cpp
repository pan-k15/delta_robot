// Gazebo system for an item: gives it a speed when it appears. Items come from another conveyor, so they
// arrive at belt speed; put down at rest, tall ones would fall over when the belt pulls them along.
//
//   <plugin filename="start_moving" name="robot_simulation::StartMoving"><velocity>0.5 0 0</velocity></plugin>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>

#include <memory>

namespace robot_simulation
{
class StartMoving : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    link_ = gz::sim::Model(entity).LinkByName(ecm, "link");
    velocity_ = sdf->Get<gz::math::Vector3d>("velocity", {}).first;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    using gz::sim::components::LinearVelocityCmd;
    if (info.paused || step_ > 1 || link_ == gz::sim::kNullEntity) {return;}
    if (step_++ == 0) {
      const auto turn = gz::sim::worldPose(link_, ecm).Rot();
      ecm.SetComponentData<LinearVelocityCmd>(link_, turn.RotateVectorReverse(velocity_));
    } else {
      ecm.RemoveComponent<LinearVelocityCmd>(link_);  // from now on only physics moves it
    }
  }

private:
  gz::sim::Entity link_{gz::sim::kNullEntity};
  gz::math::Vector3d velocity_;
  int step_{0};
};
}  // namespace robot_simulation

GZ_ADD_PLUGIN(
  robot_simulation::StartMoving, gz::sim::System,
  robot_simulation::StartMoving::ISystemConfigure, robot_simulation::StartMoving::ISystemPreUpdate)
