#include "robot_arm_hardware/delta_drive.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_arm_hardware
{
namespace
{
constexpr double kIndexTravel = 1.1;     // motor turns to search for the index pulse
constexpr double kSwitchOnTimeout = 5.0;  // s
constexpr double kHomingTimeout = 30.0;   // s per phase

template<typename T>
T get(const YAML::Node & node, const std::string & where, const char * key)
{
  if (!node || !node[key]) {
    throw std::runtime_error("drive file: missing " + where + "." + key);
  }
  return node[key].as<T>();
}

Joints toJoints(const std::array<double, 4> & v) {return {v[0], v[1], v[2], v[3]};}
}  // namespace

Config loadConfig(const std::string & path, const delta_motion::Geometry & g)
{
  const auto y = YAML::LoadFile(path);
  Config c;
  const std::array<std::string, kAxes> names{
    g.arm_names[0], g.arm_names[1], g.arm_names[2], g.tool_name};
  for (std::size_t i = 0; i < kAxes; ++i) {
    const auto n = y["axes"] ? y["axes"][names[i]] : YAML::Node(YAML::NodeType::Undefined);
    auto & a = c.axes[i];
    a.address = get<int>(n, names[i], "address");
    a.gear_ratio = get<double>(n, names[i], "gear_ratio");
    a.counts_per_motor_rev = get<double>(n, names[i], "counts_per_rev");
    const int direction = get<int>(n, names[i], "direction");
    if (std::abs(direction) != 1 || a.gear_ratio <= 0.0 || a.counts_per_motor_rev <= 0.0) {
      throw std::runtime_error("drive file: invalid direction, ratio or counts of " + names[i]);
    }
    a.counts_per_rad = direction * a.gear_ratio * a.counts_per_motor_rev / (2.0 * M_PI);
    const auto homing = get<std::string>(n, names[i], "homing");
    a.absolute = homing == "absolute";
    if (a.absolute != (i == 3) || (!a.absolute && homing != "stop_and_index")) {
      throw std::runtime_error("drive file: unsupported homing for " + names[i]);
    }
    if (a.absolute) {
      a.zero_counts = get<double>(n, names[i], "zero_counts");
    } else {
      a.index_angle = get<double>(n, names[i], "index_angle");
    }
    a.zero_offset = get<double>(n, names[i], "zero_offset");
  }
  const auto h = y["homing"];
  c.homing_speed = get<double>(h, "homing", "speed");
  c.homing_torque = get<double>(h, "homing", "torque");
  c.stop_time = get<double>(h, "homing", "stop_time");
  c.stop_tolerance = get<double>(h, "homing", "stop_tolerance");
  c.park = toJoints(get<std::array<double, 4>>(h, "homing", "park"));
  c.park_speed = get<double>(h, "homing", "park_speed");
  const auto s = y["safety"];
  c.zone_tolerance = get<double>(s, "safety", "zone_tolerance");
  c.max_following_error = get<double>(s, "safety", "max_following_error");
  c.brake_delay = get<double>(s, "safety", "brake_delay");
  c.brake_release_time = get<double>(s, "safety", "brake_release_time");
  c.mock_start = toJoints(get<std::array<double, 4>>(y["mock"], "mock", "start"));
  if (delta_motion::Kinematics(g).checkArms(c.park.head<3>()) != delta_motion::Check::Ok) {
    throw std::runtime_error("drive file: homing.park is outside the work zone");
  }
  return c;
}

CommandGuard::CommandGuard(
  delta_motion::Geometry g, const delta_motion::Limits & limits, double zone_tolerance)
: kin_([&] {
      g.zone_radius += zone_tolerance;
      g.zone_top += zone_tolerance;
      g.zone_bottom -= zone_tolerance;
      return g;
    }()), limits_(limits) {}

void CommandGuard::reset(const Joints & position)
{
  last_ = position;
  velocity_.setZero();
  refusing_ = false;
  reason_.clear();
}

std::string CommandGuard::check(const Joints & q, double dt) const
{
  using delta_motion::Check;
  if (!q.allFinite()) {return "command is not a number";}
  switch (kin_.checkArms(q.head<3>())) {
    case Check::OutOfZone: return "outside the work zone";
    case Check::JointLimit: return "joint limit";
    case Check::BallJointLimit: return "ball-joint limit";
    default: break;
  }
  if (q[3] < kin_.geometry().tool_lower || q[3] > kin_.geometry().tool_upper) {
    return "tool axis limit";
  }
  if (((q - last_).cwiseAbs().array() > 1.1 * dt * limits_.velocity.array()).any()) {
    return "jump in the command";
  }
  return {};
}

Joints CommandGuard::filter(const Joints & command, double dt)
{
  const std::string problem = check(command, dt);
  refusing_ = !problem.empty();
  if (refusing_) {
    reason_ = problem;
    return halt(dt);
  }
  velocity_ = (command - last_) / dt;
  last_ = command;
  return last_;
}

Joints CommandGuard::halt(double dt)
{
  const auto & g = kin_.geometry();
  for (int i = 0; i < 4; ++i) {
    const double change = limits_.acceleration[i] * dt;
    velocity_[i] -= std::clamp(velocity_[i], -change, change);
    const double low = i < 3 ? g.arm_lower : g.tool_lower;
    const double high = i < 3 ? g.arm_upper : g.tool_upper;
    last_[i] = std::clamp(last_[i] + velocity_[i] * dt, low, high);
  }
  return last_;
}

const char * name(DeltaDrive::Phase phase)
{
  switch (phase) {
    case DeltaDrive::Phase::Off: return "off";
    case DeltaDrive::Phase::SwitchOn: return "switching on";
    case DeltaDrive::Phase::SeekStop: return "homing: to the stop";
    case DeltaDrive::Phase::SeekIndex: return "homing: to the index";
    case DeltaDrive::Phase::Park: return "parking";
    case DeltaDrive::Phase::Ready: return "ready";
    default: return "fault";
  }
}

DeltaDrive::DeltaDrive(
  const Config & config, const delta_motion::Geometry & geometry,
  const delta_motion::Limits & limits)
: cfg_(config), geometry_(geometry), limits_(limits),
  guard_(geometry, limits, config.zone_tolerance) {}

Joints DeltaDrive::counts(const Inputs & in) const
{
  Joints q;
  for (std::size_t i = 0; i < kAxes; ++i) {
    q[static_cast<Eigen::Index>(i)] = in.axes[i].position / cfg_.axes[i].counts_per_rad;
  }
  return q;
}

Joints DeltaDrive::position(const Inputs & in) const {return counts(in) + offset_;}

Joints DeltaDrive::torque(const Inputs & in) const
{
  return {in.axes[0].torque, in.axes[1].torque, in.axes[2].torque, in.axes[3].torque};
}

void DeltaDrive::fail(const std::string & why)
{
  phase_ = Phase::Fault;
  fault_ = why;
  homed_ = false;
}

void DeltaDrive::start()
{
  phase_ = Phase::SwitchOn;
  homed_ = false;
  offset_.setZero();
  offset_[3] = -cfg_.axes[3].zero_counts / cfg_.axes[3].counts_per_rad + cfg_.axes[3].zero_offset;
  time_ = stop_time_ = release_time_ = 0.0;
}

Outputs DeltaDrive::update(const Inputs & in, const Joints & command, bool stop, double dt)
{
  Outputs out;
  const Joints raw = counts(in);
  time_ += dt;
  bool all_enabled = true;
  bool any_fault = false;
  for (const auto & axis : in.axes) {
    all_enabled = all_enabled && driveState(axis.statusword) == DriveState::Enabled;
    any_fault = any_fault || driveState(axis.statusword) == DriveState::Fault;
  }
  const bool running = phase_ != Phase::Off && phase_ != Phase::Fault && phase_ != Phase::SwitchOn;
  if (running && any_fault) {
    fail("a drive reports a fault");
  } else if (running && !all_enabled) {
    fail("a drive switched off");
  } else if (running && phase_ != Phase::Ready && stop) {
    fail("safety stop during homing");
  }
  const auto enter = [&](Phase next) {
      phase_ = next;
      time_ = 0.0;
      begin_ = raw;
      still_.fill(0.0);
      done_.fill(false);
    };
  const double step = cfg_.homing_speed * dt;
  bool homing_torque = false;
  bool arm_index = false;

  switch (phase_) {
    case Phase::SwitchOn:
      target_ = raw;  // hold where it hangs
      if (all_enabled) {
        released_ = true;
        release_time_ += dt;
        if (release_time_ >= cfg_.brake_release_time) {enter(Phase::SeekStop);}
      } else if (time_ > kSwitchOnTimeout) {
        fail("the drives do not switch on");
      }
      break;

    case Phase::SeekStop: {
        // All arms go up together, so that the effector stays about level.
        homing_torque = true;
        for (int i = 0; i < 3; ++i) {
          const auto k = static_cast<std::size_t>(i);
          // Never wind up further than what gives the homing torque.
          if (!done_[k]) {target_[i] = std::max(target_[i] - step, raw[i] - 0.05);}
          const bool pushing = std::abs(in.axes[k].torque) > 0.9 * cfg_.homing_torque;
          const bool still = std::abs(raw[i] - previous_[i]) < 0.1 * step;
          still_[k] = pushing && still ? still_[k] + dt : 0.0;
          if (!done_[k] && still_[k] > cfg_.stop_time) {
            done_[k] = true;
            begin_[i] = raw[i];
            target_[i] = raw[i];  // stop pushing
          }
        }
        if (done_[0] && done_[1] && done_[2]) {
          const Joints stops = begin_;
          enter(Phase::SeekIndex);
          begin_ = stops;
        } else if (time_ > kHomingTimeout) {
          fail("an arm did not reach its upper stop");
        }
        break;
      }

    case Phase::SeekIndex: {
        homing_torque = true;
        arm_index = true;
        for (int i = 0; i < 3; ++i) {
          const auto k = static_cast<std::size_t>(i);
          const auto & axis = cfg_.axes[k];
          if (done_[k]) {continue;}
          if (time_ > 2.0 * dt && in.axes[k].index_seen) {
            done_[k] = true;
            offset_[i] = axis.index_angle + axis.zero_offset -
              in.axes[k].index_position / axis.counts_per_rad;
            const double stop_angle = begin_[i] + offset_[i];
            if (std::abs(stop_angle - geometry_.arm_lower) > cfg_.stop_tolerance) {
              fail(
                "arm " + std::to_string(i + 1) + ": stop found at " +
                std::to_string(stop_angle) + " rad, not at the expected angle");
              break;
            }
          } else if (raw[i] - begin_[i] > kIndexTravel * 2.0 * M_PI / axis.gear_ratio) {
            fail("arm " + std::to_string(i + 1) + ": no index pulse within one motor turn");
            break;
          } else if (time_ > kHomingTimeout) {
            fail("an arm did not move to its index pulse");
            break;
          } else {
            target_[i] = std::min(target_[i] + step, raw[i] + 0.05);
          }
        }
        if (phase_ == Phase::SeekIndex && done_[0] && done_[1] && done_[2]) {
          enter(Phase::Park);
          begin_ = target_ = raw + offset_;  // true angles from here on
        }
        break;
      }

    case Phase::Park: {
        const double duration =
          std::max(0.1, 1.5 * (cfg_.park - begin_).cwiseAbs().maxCoeff() / cfg_.park_speed);
        const double x = std::min(1.0, time_ / duration);
        target_ = begin_ + (cfg_.park - begin_) * x * x * (3.0 - 2.0 * x);
        if (x >= 1.0) {
          phase_ = Phase::Ready;
          homed_ = true;
          guard_.reset(cfg_.park);
        }
        break;
      }

    case Phase::Ready:
      if (stop) {
        // The motion node slows down on the planned path; the brakes close at standstill.
        stop_time_ += dt;
        if (!released_) {
          target_ = raw + offset_;
          guard_.reset(target_);
        } else if (stop_time_ < cfg_.brake_delay) {
          target_ = guard_.filter(command, dt);
          if (stop_time_ > 0.02 && !guard_.moving()) {released_ = false;}
        } else {
          target_ = guard_.halt(dt);
          if (!guard_.moving()) {released_ = false;}
        }
        release_time_ = 0.0;
      } else {
        stop_time_ = 0.0;
        if (!released_ || release_time_ < cfg_.brake_release_time) {
          released_ = true;
          release_time_ += dt;
          target_ = raw + offset_;
          guard_.reset(target_);
        } else {
          target_ = guard_.filter(command, dt);
        }
      }
      break;

    default:
      break;
  }
  // The drive sees a target one cycle later, so compare with what is allowed on top of that.
  if (phase_ == Phase::Ready && released_ &&
    (target_ - raw - offset_).cwiseAbs().maxCoeff() > cfg_.max_following_error)
  {
    fail("the arms do not follow the command");
  }
  previous_ = raw;

  const bool on = phase_ != Phase::Off && phase_ != Phase::Fault;
  if (!on) {released_ = false;}
  const bool absolute = phase_ == Phase::Park || phase_ == Phase::Ready;
  for (std::size_t i = 0; i < kAxes; ++i) {
    const auto k = static_cast<Eigen::Index>(i);
    auto & o = out.axes[i];
    o.controlword = on ? controlTowardsEnabled(driveState(in.axes[i].statusword)) : 0x00;
    o.release_brake = released_;
    o.arm_index = arm_index && i < 3;
    o.max_torque = homing_torque && i < 3 ? cfg_.homing_torque : limits_.torque_peak[k];
    const double angle = !on ? raw[k] : absolute ? target_[k] - offset_[k] : target_[k];
    o.target_position = static_cast<int32_t>(std::lround(angle * cfg_.axes[i].counts_per_rad));
  }
  return out;
}

}  // namespace robot_arm_hardware
