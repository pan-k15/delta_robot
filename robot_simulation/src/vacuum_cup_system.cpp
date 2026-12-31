// Gazebo system: a vacuum cup that holds whatever item it seals on.
//
// An item is held when the vacuum is on and the whole sealing lip lies on a flat, upward face of the
// item within <reach> for <build_up_time>. The item is then fixed to the cup link. It is lost again
// when the vacuum goes off or the motion needs more force than the cup has.
//
//   <plugin filename="vacuum_cup" name="robot_simulation::VacuumCup">
//     <link>tool_link</link> <tip>0 0 -0.055</tip> <seal_radius>0.013</seal_radius>
//     <reach>0.002</reach> <force>42.4</force> <friction>0.5</friction>
//     <build_up_time>0.01</build_up_time>
//   </plugin>
#include <gz/msgs/boolean.pb.h>

#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>

namespace robot_simulation
{
using gz::math::Vector3d;

class VacuumCup : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    model_ = entity;
    link_ = gz::sim::Link(
      gz::sim::Model(entity).LinkByName(ecm, sdf->Get<std::string>("link", "tool_link").first));
    if (!link_.Valid(ecm)) {
      gzerr << "VacuumCup: link not found\n";
      return;
    }
    link_.EnableVelocityChecks(ecm);
    tip_ = sdf->Get<Vector3d>("tip", Vector3d(0, 0, -0.055)).first;
    seal_radius_ = sdf->Get<double>("seal_radius", 0.013).first;
    reach_ = sdf->Get<double>("reach", 0.002).first;
    force_ = sdf->Get<double>("force", 42.4).first;
    friction_ = sdf->Get<double>("friction", 0.5).first;
    build_up_ = sdf->Get<double>("build_up_time", 0.01).first;
    held_ = node_.Advertise<gz::msgs::Boolean>("/vacuum/part_held");
    node_.Subscribe("/vacuum/command", &VacuumCup::OnCommand, this);
    ready_ = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!ready_ || info.paused) {return;}
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (joint_ != gz::sim::kNullEntity) {
      if (!on_ || !ecm.HasEntity(item_)) {
        Release(ecm);
      } else if (Overloaded(ecm, dt)) {
        gzwarn << "VacuumCup: item pulled off, force needed [" << load_ << "] N\n";
        Release(ecm);
        blocked_ = true;  // a lost item is not caught again before the vacuum is switched
      }
    } else if (!on_) {
      blocked_ = false;
      sealed_for_ = 0.0;
    } else if (!blocked_) {
      const auto item = Sealed(ecm);
      sealed_for_ = item ? sealed_for_ + dt : 0.0;
      if (item && sealed_for_ >= build_up_) {
        item_ = *item;
        joint_ = ecm.CreateEntity();
        ecm.CreateComponent(
          joint_, gz::sim::components::DetachableJoint({link_.Entity(), item_, "fixed"}));
        last_velocity_.reset();
        load_ = Vector3d::Zero;
        Publish(true);
      }
    }
    if (info.iterations % 20 == 0) {Publish(joint_ != gz::sim::kNullEntity);}
  }

private:
  void OnCommand(const gz::msgs::Boolean & msg) {on_ = msg.data();}

  void Publish(bool held)
  {
    gz::msgs::Boolean msg;
    msg.set_data(held);
    held_.Publish(msg);
  }

  void Release(gz::sim::EntityComponentManager & ecm)
  {
    ecm.RequestRemoveEntity(joint_);
    joint_ = item_ = gz::sim::kNullEntity;
    sealed_for_ = 0.0;
    Publish(false);
  }

  /// Link of the item whose top face the lip lies on completely.
  std::optional<gz::sim::Entity> Sealed(const gz::sim::EntityComponentManager & ecm) const
  {
    const auto cup = gz::sim::worldPose(link_.Entity(), ecm);
    const Vector3d tip = cup.CoordPositionAdd(tip_);
    std::optional<gz::sim::Entity> found;
    ecm.Each<gz::sim::components::CollisionElement, gz::sim::components::ParentEntity>(
      [&](const gz::sim::Entity & e, const gz::sim::components::CollisionElement * collision,
      const gz::sim::components::ParentEntity * parent) {
        const auto model = gz::sim::topLevelModel(e, ecm);
        const auto fixed = ecm.Component<gz::sim::components::Static>(model);
        if (model == model_ || (fixed && fixed->Data())) {return true;}
        const auto pose = gz::sim::worldPose(e, ecm);
        const Vector3d p = pose.Rot().RotateVectorReverse(tip - pose.Pos());
        const Vector3d up = pose.Rot().RotateVectorReverse(cup.Rot().ZAxis());
        const auto * shape = collision->Data().Geom();
        double height = 0.0;
        bool covered = false;
        constexpr double kFlat = 0.985;  // within 10 degrees
        if (const auto * box = shape->BoxShape()) {
          const Vector3d half = box->Size() * 0.5;
          for (int i = 0; i < 3; ++i) {
            if (std::abs(up[i]) < kFlat) {continue;}
            const int j = (i + 1) % 3, k = (i + 2) % 3;
            height = std::copysign(1.0, up[i]) * p[i] - half[i];
            covered = std::abs(p[j]) + seal_radius_ <= half[j] &&
              std::abs(p[k]) + seal_radius_ <= half[k];
          }
        } else if (const auto * cylinder = shape->CylinderShape()) {
          if (std::abs(up.Z()) >= kFlat) {
            height = std::copysign(1.0, up.Z()) * p.Z() - cylinder->Length() * 0.5;
            covered = std::hypot(p.X(), p.Y()) + seal_radius_ <= cylinder->Radius();
          }
        }
        if (covered && std::abs(height) <= reach_) {
          found = parent->Data();
          return false;
        }
        return true;
      });
    return found;
  }

  bool Overloaded(const gz::sim::EntityComponentManager & ecm, double dt)
  {
    const auto velocity = link_.WorldLinearVelocity(ecm);
    const auto inertial = ecm.Component<gz::sim::components::Inertial>(item_);
    if (!velocity || !inertial) {return false;}
    if (last_velocity_) {
      const Vector3d need = ((*velocity - *last_velocity_) / dt + Vector3d(0, 0, 9.81)) *
        inertial->Data().MassMatrix().Mass();
      load_ += (need - load_) * std::min(1.0, dt / 0.005);  // ignores single-step solver spikes
    }
    last_velocity_ = velocity;
    return std::max(0.0, load_.Z()) + std::hypot(load_.X(), load_.Y()) / friction_ > force_;
  }

  gz::transport::Node node_;
  gz::transport::Node::Publisher held_;
  std::atomic<bool> on_{false};
  gz::sim::Entity model_{gz::sim::kNullEntity};
  gz::sim::Link link_;
  gz::sim::Entity item_{gz::sim::kNullEntity};
  gz::sim::Entity joint_{gz::sim::kNullEntity};
  Vector3d tip_, load_;
  std::optional<Vector3d> last_velocity_;
  double seal_radius_{}, reach_{}, force_{}, friction_{}, build_up_{};
  double sealed_for_{0.0};
  bool blocked_{false};
  bool ready_{false};
};
}  // namespace robot_simulation

GZ_ADD_PLUGIN(
  robot_simulation::VacuumCup, gz::sim::System,
  robot_simulation::VacuumCup::ISystemConfigure, robot_simulation::VacuumCup::ISystemPreUpdate)
