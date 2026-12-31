// Pick and place trajectories. Plain C++: no ROS dependency.
//
// A gate (up, over, down) is built from jerk-limited Ruckig profiles for height, sideways motion and
// tool angle that overlap at the corners. The sideways profile is solved in the frame of the target:
// an item on the belt stands still there, so its end is the earliest intercept and matches the belt
// speed. The result is sampled, converted to joint motion and slowed down until every limit holds.
#pragma once

#include <Eigen/Core>

#include <optional>
#include <ruckig/ruckig.hpp>
#include <string>
#include <vector>

#include "delta_motion/kinematics.hpp"

namespace delta_motion
{

struct Settings
{
  double max_speed{5.0};
  double max_acceleration{50.0};
  double max_jerk{7500.0};
  double lift{0.025};
  double blend{0.5};
  double pick_dwell{0.020};
  double place_dwell{0.015};
  double zone_margin{0.003};
  double min_loaded_acceleration{1.0};
  double loaded_tool_acceleration{150.0};
};

enum class Failure
{
  None, OutOfWorkspace, JointLimit, BallJointLimit, LeftZone, PayloadTooHigh, ItemTooSmall, NoSolution
};

/// Cup tip motion and tool angle at one instant.
struct State
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tool{Eigen::Vector3d::Zero()};  // angle, rate, acceleration
};

struct JointState
{
  Eigen::Vector4d position;
  Eigen::Vector4d velocity;
  Eigen::Vector4d acceleration;
};

/// A planned motion over absolute time [s]. Holds or drifts outside its profiles.
class Motion
{
public:
  Motion() = default;
  Motion(const State & start, double time)
  : start_(start), begin_(time), end_(time) {}

  State sample(double t) const;
  double begin() const {return begin_;}
  double end() const {return end_;}
  /// Where to check limits between two times, so that no short peak is missed: the middle of every
  /// phase of constant jerk, and its ends, where the acceleration peaks.
  struct Phases {std::vector<double> middles; std::vector<double> ends;};
  Phases phases(double from, double to) const;

private:
  friend class Planner;
  template<std::size_t N>
  struct Profile
  {
    double start;
    ruckig::Trajectory<N> trajectory;
    Eigen::Vector2d frame_velocity{Eigen::Vector2d::Zero()};  // sideways profiles only
  };
  State start_;
  double begin_{};
  double end_{};
  std::vector<Profile<2>> lateral_;
  std::vector<Profile<1>> vertical_;
  std::vector<Profile<1>> tool_;
};

struct PickPlan
{
  Failure failure{Failure::None};
  Motion motion;             // approach, pick, then straight up to a stop in case nothing is held
  double move_start{};       // start of motion, after waiting for the item to come into the zone
  double descent_start{};
  double contact{};          // cup on the item, moving with it
  double leave{};            // end of the dwell
};

struct PlacePlan
{
  Failure failure{Failure::None};
  Motion motion;
  double descent_start{};
  double contact{};
  double leave{};
};

/// Highest use of each limit along a motion; 1 = at the limit.
struct Usage
{
  double speed{};
  double acceleration{};
  double joint_velocity{};
  double joint_acceleration{};
  double joint_jerk{};
  double torque{};
  double grip{};
  double worst() const;
};

class Planner
{
public:
  Planner(const Kinematics & kinematics, const Limits & limits, const Settings & settings);

  /// Can the cup hold this item at all? A width of 0 is not checked.
  Failure checkItem(double payload, double width) const;
  /// Largest payload checkItem accepts [kg].
  double maxPayload() const;

  /// Pick an item that is at `item` at time `now` and moves with `belt`.
  /// `mid_move` continues a move that is already under way instead of starting with a lift.
  PickPlan planPick(
    const State & start, double now, const Eigen::Vector3d & item, const Eigen::Vector2d & belt,
    double tool_angle, double lift, bool mid_move) const;

  /// Carry the item held at time `leave` of the pick motion to `target`, release it and retreat up.
  PlacePlan planPlace(
    const State & start, double leave, const Eigen::Vector3d & target, double tool_angle,
    double lift, double payload) const;

  std::optional<JointState> toJoints(const State & state) const;
  /// Arm torques for a state while carrying a payload [Nm]. Without rotor and gearbox inertia.
  Eigen::Vector3d armTorque(const State & state, double payload) const;
  /// With `until_exceeded`, returns early once a limit is passed.
  Usage usage(
    const Motion & motion, double from, double to, double payload, double step,
    bool until_exceeded = false) const;

private:
  struct Scale {double speed; double acceleration; double jerk;};
  Eigen::Vector3d armTorque(const State & state, const JointState & joints, double payload) const;
  struct Gate
  {
    Eigen::Vector3d target;     // at time `start`
    Eigen::Vector2d belt;
    double tool_angle;
    double travel_height;
    double payload;
    bool mid_move;
    double min_lateral{0.0};
  };
  struct GateTimes
  {
    double matched;  // the cup starts to follow the target exactly
    double descent;
    double end;
  };

  std::optional<GateTimes> appendGate(
    Motion & motion, double start, const Gate & gate, const Scale & scale) const;
  std::optional<GateTimes> bestGate(Motion & motion, double start, const Gate & gate) const;
  bool appendRetreat(Motion & motion, double start, double height, double payload) const;
  std::optional<ruckig::Trajectory<1>> profile(
    const Eigen::Vector3d & from, double to, double v, double a, double j) const;
  /// `margin` keeps curved paths off the zone edge between the checked points.
  Failure checkPath(const Motion & motion, double from, double to, double margin = 0.0) const;
  double horizontalLimit(double payload) const;
  double verticalLimit(double payload) const;

  Kinematics kin_;
  Limits limits_;
  Settings set_;
};

/// Samples of a stop along the planned path. Keeps to the joint acceleration limits when that stops
/// the robot within 60 ms, otherwise uses up to the peak drive torque.
struct Stop
{
  double step{};
  std::vector<State> states;
  double duration() const {return step * static_cast<double>(states.size() - 1);}
};
Stop planStop(
  const Planner & planner, const Limits & limits, const Motion & motion, double now, double payload);

/// Encoder history: belt travel at any time, interpolated or extrapolated at the measured speed.
class Belt
{
public:
  void add(double stamp, double position, double speed);
  bool ready(double now, double max_age) const;
  double speed() const {return samples_.empty() ? 0.0 : samples_.back().speed;}
  /// Travel between two times [m]; empty when `from` is older than the history.
  std::optional<double> travel(double from, double to) const;

private:
  struct Sample {double stamp; double position; double speed;};
  double at(double t) const;
  std::vector<Sample> samples_;
};

}  // namespace delta_motion
