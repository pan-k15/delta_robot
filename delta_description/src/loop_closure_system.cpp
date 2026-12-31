// Gazebo system that closes kinematic loops by fixing pairs of links together at the first step.
//
// DART builds tree-shaped models only: an SDF joint whose child already has a parent is refused. A
// fixed joint added at run time is accepted and solved as a weld constraint, which is what this uses.
//
// DART removes only 1 % of a weld's position error per step by default, which lets the loop open by
// millimetres in fast moves. <error_reduction> raises that share. The setting is global in DART, so
// it applies to every run-time fixed joint in the world.
//
//   <plugin filename="delta_loop_closure" name="delta_description::LoopClosure">
//     <error_reduction>0.5</error_reduction>
//     <weld><parent>effector</parent><child>stud_1b</child></weld>
//   </plugin>
#include <dart/constraint/DynamicJointConstraint.hpp>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <sdf/Element.hh>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace delta_description
{
class LoopClosure : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    if (sdf->HasElement("error_reduction")) {
      dart::constraint::DynamicJointConstraint::setErrorReductionParameter(
        sdf->Get<double>("error_reduction"));
    }
    const gz::sim::Model model(entity);
    for (auto weld = sdf->FindElement("weld"); weld; weld = weld->GetNextElement("weld")) {
      const auto parent = weld->Get<std::string>("parent");
      const auto child = weld->Get<std::string>("child");
      const auto a = model.LinkByName(ecm, parent);
      const auto b = model.LinkByName(ecm, child);
      if (a == gz::sim::kNullEntity || b == gz::sim::kNullEntity) {
        gzerr << "LoopClosure: no link [" << parent << "] or [" << child << "]\n";
        continue;
      }
      welds_.emplace_back(a, b);
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager & ecm) override
  {
    for (const auto & [parent, child] : welds_) {
      const auto joint = ecm.CreateEntity();
      ecm.CreateComponent(joint, gz::sim::components::DetachableJoint({parent, child, "fixed"}));
    }
    welds_.clear();
  }

private:
  std::vector<std::pair<gz::sim::Entity, gz::sim::Entity>> welds_;
};
}  // namespace delta_description

GZ_ADD_PLUGIN(
  delta_description::LoopClosure, gz::sim::System,
  delta_description::LoopClosure::ISystemConfigure,
  delta_description::LoopClosure::ISystemPreUpdate)
