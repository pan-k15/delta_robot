// Homing, brakes and command guard of the delta. Plain C++: no ROS dependency.
#pragma once

#include <Eigen/Core>

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "delta_motion/kinematics.hpp"
#include "robot_arm_hardware/drive_bus.hpp"

namespace robot_arm_hardware
{
using Joints = Eigen::Vector4d;

struct AxisConfig
{
  int address{};
  double counts_per_rad{};         // at the joint, with the sign of the direction
  double counts_per_motor_rev{};
  double gear_ratio{};
  bool absolute{};
  double index_angle{};
  double zero_counts{};
  double zero_offset{};
};

struct Config
{
  std::array<AxisConfig, kAxes> axes;
  double homing_speed{}, homing_torque{}, stop_time{}, stop_tolerance{}, park_speed{};
  Joints park;
  double zone_tolerance{}, max_following_error{}, brake_delay{}, brake_release_time{};
  Joints mock_start;
};

/// Read delta.yaml. Throws std::runtime_error naming a missing key.
Config loadConfig(const std::string & path, const delta_motion::Geometry & geometry);

/// Lets a joint command through only if delta_motion's workspace check accepts it and it continues
/// from the last one. A refused command brings the arms to a stop instead.
class CommandGuard
{
public:
  CommandGuard(
    delta_motion::Geometry geometry, const delta_motion::Limits & limits, double zone_tolerance);
  void reset(const Joints & position);
  /// The command to send to the drives.
  Joints filter(const Joints & command, double dt);
  /// Ignore commands and come to a stop.
  Joints halt(double dt);
  bool refusing() const {return refusing_;}
  bool moving() const {return velocity_.cwiseAbs().maxCoeff() > 1e-3;}
  const std::string & reason() const {return reason_;}

private:
  std::string check(const Joints & command, double dt) const;
  delta_motion::Kinematics kin_;
  delta_motion::Limits limits_;
  Joints last_{Joints::Zero()};
  Joints velocity_{Joints::Zero()};
  bool refusing_{false};
  std::string reason_;
};

/// Runs the axes: switch on, home, park, then follow guarded commands.
class DeltaDrive
{
public:
  enum class Phase {Off, SwitchOn, SeekStop, SeekIndex, Park, Ready, Fault};

  DeltaDrive(
    const Config & config, const delta_motion::Geometry & geometry,
    const delta_motion::Limits & limits);

  /// Begin switching on and homing.
  void start();
  /// One cycle. `command` is only followed in phase Ready, `stop` is the safety stop.
  Outputs update(const Inputs & inputs, const Joints & command, bool stop, double dt);
  /// Drives off, brakes on.
  void switchOff() {phase_ = Phase::Off; homed_ = false;}

  Phase phase() const {return phase_;}
  bool homed() const {return homed_;}
  bool brakesOn() const {return !released_;}
  bool refusing() const {return guard_.refusing();}
  /// Why the drive is in Fault, or why a command was refused.
  const std::string & message() const {return phase_ == Phase::Fault ? fault_ : guard_.reason();}
  Joints position(const Inputs & inputs) const;
  Joints torque(const Inputs & inputs) const;

private:
  Joints counts(const Inputs & inputs) const;  // as joint angles with unknown zero
  void fail(const std::string & why);

  Config cfg_;
  delta_motion::Geometry geometry_;
  delta_motion::Limits limits_;
  CommandGuard guard_;
  Phase phase_{Phase::Off};
  bool homed_{false};
  bool released_{false};
  std::string fault_;
  Joints target_{Joints::Zero()};     // joint angles, before homing with unknown zero
  Joints offset_{Joints::Zero()};     // true angle = raw angle + offset
  Joints begin_{Joints::Zero()};      // raw angle at the start of a phase
  Joints previous_{Joints::Zero()};
  std::array<double, 3> still_{};     // s against the stop
  std::array<bool, 3> done_{};
  double time_{0.0};                  // s in this phase
  double stop_time_{0.0};             // s since the safety stop
  double release_time_{0.0};          // s since the brakes were released
};

const char * name(DeltaDrive::Phase phase);

/// Simulated drives: hard stops, index pulses, brakes, unknown encoder zero, torque limit.
class MockBus : public DriveBus
{
public:
  MockBus(const Config & config, const delta_motion::Geometry & geometry, double cycle);
  std::string open() override {return {};}
  bool exchange(const Outputs & outputs, Inputs & inputs) override;
  void close() override {}

  // For tests.
  Joints angle;                       // true joint angles
  Joints highest_torque{Joints::Zero()};  // torque limit received
  bool jammed{false};                 // arm 1 does not move
  bool no_index{false};               // arm 1 has no index pulse
  bool fault{false};                  // drive 1 trips
  bool offline{false};
  std::array<bool, kAxes> brake_open{};

private:
  Config cfg_;
  delta_motion::Geometry geometry_;
  double cycle_;
  Joints encoder_zero_;
  std::array<DriveState, kAxes> state_{};
  std::array<bool, kAxes> seen_{};
  std::array<int32_t, kAxes> latched_{};
};

}  // namespace robot_arm_hardware
