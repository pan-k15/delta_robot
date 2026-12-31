#include <algorithm>
#include <cmath>

#include "robot_arm_hardware/delta_drive.hpp"

namespace robot_arm_hardware
{
namespace
{
constexpr double kStiffness = 200.0;   // Nm per rad of position error, when blocked
constexpr double kMaxSpeed = 45.0;     // rad/s
}

MockBus::MockBus(const Config & config, const delta_motion::Geometry & geometry, double cycle)
: angle(config.mock_start), cfg_(config), geometry_(geometry), cycle_(cycle)
{
  state_.fill(DriveState::Disabled);
  // Incremental encoders wake up with an arbitrary count.
  encoder_zero_ << 1234567.0, -7654321.0, 424242.0, cfg_.axes[3].zero_counts;
}

bool MockBus::exchange(const Outputs & out, Inputs & in)
{
  if (offline) {return false;}
  for (std::size_t i = 0; i < kAxes; ++i) {
    const auto k = static_cast<Eigen::Index>(i);
    const auto & axis = cfg_.axes[i];
    const auto & o = out.axes[i];
    auto & state = state_[i];
    // CiA 402 transitions, one per cycle.
    if (fault && i == 0) {
      state = DriveState::Fault;
    } else if (state == DriveState::Fault) {
      if (o.controlword & 0x80) {state = DriveState::Disabled;}
    } else if ((o.controlword & 0x06) != 0x06) {
      state = DriveState::Disabled;
    } else if (state == DriveState::Disabled) {
      state = DriveState::Ready;
    } else if (state == DriveState::Ready && (o.controlword & 0x0F) == 0x07) {
      state = DriveState::SwitchedOn;
    } else if (state == DriveState::SwitchedOn && (o.controlword & 0x0F) == 0x0F) {
      state = DriveState::Enabled;
    }

    const double before = angle[k];
    double torque = 0.0;
    highest_torque[k] = std::max(highest_torque[k], o.max_torque);
    brake_open[i] = o.release_brake;
    if (state == DriveState::Enabled) {
      const double target = (o.target_position - encoder_zero_[k]) / axis.counts_per_rad;
      double next = before + std::clamp(target - before, -kMaxSpeed * cycle_, kMaxSpeed * cycle_);
      if (i < 3) {next = std::clamp(next, geometry_.arm_lower, geometry_.arm_upper);}
      if (!o.release_brake || (jammed && i == 0)) {next = before;}
      angle[k] = next;
      torque = std::clamp((target - next) * kStiffness, -o.max_torque, o.max_torque);
    }
    // One index pulse per motor turn.
    const double turn = 2.0 * M_PI / axis.gear_ratio;
    const double a = (before - axis.index_angle) / turn, b = (angle[k] - axis.index_angle) / turn;
    if (!o.arm_index) {
      seen_[i] = false;
    } else if (!seen_[i] && std::floor(a) != std::floor(b) && !(no_index && i == 0)) {
      seen_[i] = true;
      const double pulse = axis.index_angle + turn * std::max(std::floor(a), std::floor(b));
      latched_[i] = static_cast<int32_t>(
        std::lround(pulse * axis.counts_per_rad + encoder_zero_[k]));
    }

    auto & r = in.axes[i];
    switch (state) {
      case DriveState::Fault: r.statusword = 0x08; break;
      case DriveState::Ready: r.statusword = 0x21; break;
      case DriveState::SwitchedOn: r.statusword = 0x23; break;
      case DriveState::Enabled: r.statusword = 0x27; break;
      default: r.statusword = 0x40;
    }
    r.position = static_cast<int32_t>(
      std::lround(angle[k] * axis.counts_per_rad + encoder_zero_[k]));
    r.torque = torque;
    r.index_seen = seen_[i];
    r.index_position = latched_[i];
  }
  in.part_held = out.vacuum;
  return true;
}

}  // namespace robot_arm_hardware
