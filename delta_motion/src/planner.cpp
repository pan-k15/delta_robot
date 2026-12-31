#include "delta_motion/planner.hpp"

#include <Eigen/LU>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace delta_motion
{
namespace
{
constexpr double kGravity = 9.81;
constexpr double kPlanStep = 0.004;   // s between limit checks while planning
constexpr double kMargin = 0.97;      // share of each limit the planner may use

Failure toFailure(Check c)
{
  switch (c) {
    case Check::Ok: return Failure::None;
    case Check::OutOfZone: return Failure::OutOfWorkspace;
    case Check::JointLimit: return Failure::JointLimit;
    default: return Failure::BallJointLimit;
  }
}

/// First time a monotonic profile reaches `value`.
double timeAt(const ruckig::Trajectory<1> & profile, double value)
{
  const auto position = [&](double t) {
      std::array<double, 1> p{}, v{}, a{};
      profile.at_time(t, p, v, a);
      return p[0];
    };
  double lo = 0.0;
  double hi = profile.get_duration();
  const bool rising = position(hi) > position(lo);
  for (int i = 0; i < 30; ++i) {
    const double mid = 0.5 * (lo + hi);
    ((position(mid) < value) == rising ? lo : hi) = mid;
  }
  return hi;
}
}  // namespace

double Usage::worst() const
{
  return std::max({speed, acceleration, joint_velocity, joint_acceleration, joint_jerk, torque, grip});
}

State Motion::sample(double t) const
{
  State s = start_;
  const double drift = t - begin_;
  s.position += s.velocity * drift;
  s.tool[0] += s.tool[1] * drift;
  const auto active = [t](const auto & profiles) {
      auto it = std::find_if(
        profiles.rbegin(), profiles.rend(), [t](const auto & p) {return p.start <= t;});
      return it == profiles.rend() ? nullptr : &*it;
    };
  if (const auto * p = active(lateral_)) {
    std::array<double, 2> x, v, a;
    p->trajectory.at_time(t - p->start, x, v, a);
    for (int i : {0, 1}) {
      const auto k = static_cast<std::size_t>(i);
      s.position[i] = x[k] + p->frame_velocity[i] * (t - p->start);
      s.velocity[i] = v[k] + p->frame_velocity[i];
      s.acceleration[i] = a[k];
    }
  }
  std::array<double, 1> x, v, a;
  if (const auto * p = active(vertical_)) {
    p->trajectory.at_time(t - p->start, x, v, a);
    s.position.z() = x[0];
    s.velocity.z() = v[0];
    s.acceleration.z() = a[0];
  }
  if (const auto * p = active(tool_)) {
    p->trajectory.at_time(t - p->start, x, v, a);
    s.tool = {x[0], v[0], a[0]};
  }
  return s;
}

Motion::Phases Motion::phases(double from, double to) const
{
  std::vector<double> edges{from, to};
  const auto collect = [&](const auto & profiles) {
      for (const auto & p : profiles) {
        const auto sections = p.trajectory.get_profiles();  // returned by value
        for (const auto & axis : sections.front()) {
          double t = p.start;
          edges.push_back(t);
          const auto step = [&](double duration) {edges.push_back(t += duration);};
          if (axis.brake.duration > 0.0) {
            for (const double d : axis.brake.t) {step(d);}
          }
          for (const double d : axis.t) {step(d);}
        }
      }
    };
  collect(lateral_);
  collect(vertical_);
  collect(tool_);
  std::sort(edges.begin(), edges.end());
  Phases out;
  for (std::size_t i = 1; i < edges.size(); ++i) {
    const double middle = 0.5 * (edges[i - 1] + edges[i]);
    if (edges[i] - edges[i - 1] > 1e-6 && middle > from && middle < to) {
      out.middles.push_back(middle);
      out.ends.push_back(std::min(edges[i], to));
    }
  }
  return out;
}

Planner::Planner(const Kinematics & kinematics, const Limits & limits, const Settings & settings)
: kin_(kinematics), limits_(limits), set_(settings) {}

double Planner::verticalLimit(double payload) const
{
  return payload <= 0.0 ? set_.max_acceleration :
         std::min(set_.max_acceleration, limits_.grip_force / payload - kGravity);
}

double Planner::horizontalLimit(double payload) const
{
  return payload <= 0.0 ? set_.max_acceleration :
         std::min(set_.max_acceleration,
           limits_.friction * (limits_.grip_force / payload - kGravity));
}

double Planner::maxPayload() const
{
  return limits_.grip_force / (kGravity + set_.min_loaded_acceleration / limits_.friction);
}

Failure Planner::checkItem(double payload, double width) const
{
  if (!(payload >= 0.0 && payload <= maxPayload())) {
    return Failure::PayloadTooHigh;
  }
  return width > 0.0 && width < limits_.cup_diameter ? Failure::ItemTooSmall : Failure::None;
}

std::optional<JointState> Planner::toJoints(const State & s) const
{
  const auto arms = kin_.inverse(s.position);
  if (!arms) {
    return std::nullopt;
  }
  JointState j;
  j.position << *arms, s.tool[0];
  const Eigen::Vector3d rate = kin_.inverseJacobian(s.position, *arms) * s.velocity;
  j.velocity << rate, s.tool[1];
  // Acceleration from the exact rates a moment either side.
  constexpr double h = 1e-5;
  const auto rate_at = [&](double d) -> Eigen::Vector3d {
      const Eigen::Vector3d p = s.position + s.velocity * d + 0.5 * s.acceleration * d * d;
      const auto q = kin_.inverse(p);
      return q ? Eigen::Vector3d(
        kin_.inverseJacobian(p, *q) * (s.velocity + s.acceleration * d)) : rate;
    };
  j.acceleration << (rate_at(h) - rate_at(-h)) / (2.0 * h), s.tool[2];
  return j;
}

Eigen::Vector3d Planner::armTorque(const State & s, double payload) const
{
  const auto j = toJoints(s);
  if (!j) {
    return Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
  }
  return armTorque(s, *j, payload);
}

Eigen::Vector3d Planner::armTorque(const State & s, const JointState & j, double payload) const
{
  const Eigen::Vector3d force =
    (limits_.moving_mass + payload) * (s.acceleration + kGravity * Eigen::Vector3d::UnitZ());
  const Eigen::Vector3d arms = j.position.head<3>();
  const Eigen::Matrix3d jacobian = kin_.inverseJacobian(s.position, arms).inverse();
  return limits_.arm_inertia * j.acceleration.head<3>() -
         limits_.arm_moment * kGravity * arms.array().cos().matrix() +
         jacobian.transpose() * force;
}

Usage Planner::usage(
  const Motion & motion, double from, double to, double payload, double step,
  bool until_exceeded) const
{
  Usage u;
  const double inf = std::numeric_limits<double>::infinity();
  const int n = std::max(1, static_cast<int>(std::ceil((to - from) / step)));
  const auto phases = motion.phases(from, to);
  std::vector<double> times = phases.middles;
  const std::size_t in_phase = times.size();
  times.insert(times.end(), phases.ends.begin(), phases.ends.end());
  for (int i = 0; i <= n; ++i) {
    times.push_back(from + (to - from) * i / n);
  }
  for (std::size_t i = 0; i < times.size(); ++i) {
    const State s = motion.sample(times[i]);
    const auto j = toJoints(s);
    if (!j) {
      u.joint_velocity = inf;
      return u;
    }
    const auto raise = [](double & value, double other) {value = std::max(value, other);};
    raise(u.speed, s.velocity.norm() / set_.max_speed);
    raise(u.acceleration, s.acceleration.norm() / set_.max_acceleration);
    raise(u.joint_velocity, (j->velocity.cwiseQuotient(limits_.velocity)).cwiseAbs().maxCoeff());
    raise(
      u.joint_acceleration,
      (j->acceleration.cwiseQuotient(limits_.acceleration)).cwiseAbs().maxCoeff());
    if (i < in_phase) {
      constexpr double h = 1e-6;  // stays inside the phase
      const auto next = toJoints(motion.sample(times[i] + h));
      const Eigen::Vector4d jerk = next ?
        Eigen::Vector4d((next->acceleration - j->acceleration) / h) :
        Eigen::Vector4d::Constant(inf);
      raise(u.joint_jerk, jerk.cwiseQuotient(limits_.jerk).cwiseAbs().maxCoeff());
    }
    raise(
      u.torque, armTorque(s, *j, payload).cwiseQuotient(limits_.torque_peak.head<3>())
      .cwiseAbs().maxCoeff());
    if (payload > 0.0) {
      const double pull = std::max(0.0, kGravity + s.acceleration.z());
      raise(
        u.grip, payload * (pull + s.acceleration.head<2>().norm() / limits_.friction) /
        limits_.grip_force);
    }
    if (until_exceeded && u.worst() > 1.0) {
      return u;
    }
  }
  return u;
}

std::optional<ruckig::Trajectory<1>> Planner::profile(
  const Eigen::Vector3d & from, double to, double v, double a, double j) const
{
  ruckig::Ruckig<1> otg;
  ruckig::InputParameter<1> in;
  in.current_position = {from[0]};
  in.current_velocity = {from[1]};
  in.current_acceleration = {from[2]};
  in.target_position = {to};
  in.max_velocity = {v};
  in.max_acceleration = {a};
  in.max_jerk = {j};
  ruckig::Trajectory<1> out;
  if (otg.calculate(in, out) < 0) {
    return std::nullopt;
  }
  return out;
}

std::optional<Planner::GateTimes> Planner::appendGate(
  Motion & motion, double start, const Gate & gate, const Scale & scale) const
{
  const State s = motion.sample(start);
  const double speed = set_.max_speed * scale.speed;
  const double jerk = set_.max_jerk * scale.jerk;
  const double az = verticalLimit(gate.payload) * scale.acceleration;
  const double ah = horizontalLimit(gate.payload) * scale.acceleration;

  const auto up = profile(
    {s.position.z(), s.velocity.z(), s.acceleration.z()}, gate.travel_height, speed, az, jerk);
  if (!up) {
    return std::nullopt;
  }
  const double rise = gate.travel_height - s.position.z();
  const double over = gate.mid_move || rise < 1e-6 ? start :
    start + timeAt(*up, s.position.z() + set_.blend * rise);

  // Sideways, in the frame that moves with the target and coincides with the base frame at `over`.
  const State side = motion.sample(over);
  const Eigen::Vector2d goal = gate.target.head<2>() + gate.belt * (over - start);
  const Eigen::Vector2d travel = goal - side.position.head<2>();
  const Eigen::Vector2d relative = side.velocity.head<2>() - gate.belt;
  ruckig::Ruckig<2> otg;
  ruckig::InputParameter<2> in;
  for (int i : {0, 1}) {
    const auto k = static_cast<std::size_t>(i);
    in.current_position[k] = side.position[i];
    in.current_velocity[k] = relative[i];
    in.current_acceleration[k] = side.acceleration[i];
    in.target_position[k] = goal[i];
    in.target_velocity[k] = 0.0;
    in.target_acceleration[k] = 0.0;
    // Split the limits by direction, so that a straight move uses the full limit.
    const double share = travel.norm() > 1e-6 ?
      std::max(0.2, std::abs(travel[i]) / travel.norm()) : M_SQRT1_2;
    in.max_velocity[k] = speed * share;
    in.max_acceleration[k] = ah * share;
    in.max_jerk[k] = jerk * share;
  }
  if (gate.min_lateral > 0.0) {
    in.minimum_duration = gate.min_lateral;
  }
  ruckig::Trajectory<2> lateral;
  if (otg.calculate(in, lateral) < 0) {
    return std::nullopt;
  }
  const double tool_acceleration = gate.payload > 0.0 ?
    std::min(limits_.acceleration[3], set_.loaded_tool_acceleration) : limits_.acceleration[3];
  const auto tool = profile(
    side.tool, gate.tool_angle, kMargin * limits_.velocity[3], kMargin * tool_acceleration,
    kMargin * limits_.jerk[3]);
  const auto down = profile(
    {gate.travel_height, 0.0, 0.0}, gate.target.z(), speed, az, jerk);
  if (!tool || !down) {
    return std::nullopt;
  }
  const double side_end = over + std::max(lateral.get_duration(), tool->get_duration());
  const double drop = gate.target.z() - gate.travel_height;
  const double early = std::abs(drop) < 1e-6 ? 0.0 :
    timeAt(*down, gate.travel_height + (1.0 - set_.blend) * drop);
  const double descent = std::max(start + up->get_duration(), side_end - early);

  motion.vertical_.push_back({start, *up});
  motion.lateral_.push_back({over, lateral, gate.belt});
  motion.tool_.push_back({over, *tool});
  motion.vertical_.push_back({descent, *down});
  motion.end_ = descent + down->get_duration();
  return GateTimes{over + lateral.get_duration(), descent, motion.end_};
}

std::optional<Planner::GateTimes> Planner::bestGate(
  Motion & motion, double start, const Gate & gate) const
{
  // Lower speeds cut the acceleration from the arms' curvature, lower jerk the peaks where the
  // height and sideways profiles overlap, lower accelerations the rest. Try pairs of speed and jerk,
  // and for each find the highest acceleration that keeps every limit.
  std::optional<GateTimes> best;
  Motion best_motion;
  const auto attempt = [&](const Scale & scale) {
      Motion m = motion;
      const auto times = appendGate(m, start, gate, scale);
      const double soonest = best ? best->end : std::numeric_limits<double>::infinity();
      if (!times) {
        return false;
      }
      if (times->end >= soonest) {
        return true;  // cannot improve: no need to check it
      }
      if (usage(m, start, times->end, gate.payload, kPlanStep, true).worst() > 1.0) {
        return false;
      }
      best = times;
      best_motion = m;
      return true;
    };
  for (const double speed : {0.97, 0.6, 0.4, 0.25}) {
    for (const double jerk : {0.97, 0.7, 0.45}) {
      if (attempt({speed, kMargin, jerk})) {
        break;  // a lower jerk would only be slower
      }
      double lo = 0.0;
      double hi = kMargin;
      for (int i = 0; i < 5; ++i) {
        const double mid = 0.5 * (lo + hi);
        (attempt({speed, mid, jerk}) ? lo : hi) = mid;
      }
    }
  }
  if (best) {
    motion = best_motion;
  }
  return best;
}

bool Planner::appendRetreat(
  Motion & motion, double start, double height, double payload) const
{
  const Motion before = motion;
  for (double scale = kMargin; scale > 0.02; scale *= 0.8) {
    motion = before;
    const State s = motion.sample(start);
    const double jerk = set_.max_jerk * scale;
    const auto up = profile(
      {s.position.z(), s.velocity.z(), s.acceleration.z()}, height, set_.max_speed * scale,
      verticalLimit(payload) * scale, jerk);
    if (!up) {
      continue;
    }
    motion.vertical_.push_back({start, *up});
    motion.end_ = start + up->get_duration();
    if (s.velocity.head<2>().norm() > 1e-9) {  // still following the belt: stop once clear
      const double clear = start + timeAt(
        *up, s.position.z() + set_.blend * (height - s.position.z()));
      const State side = motion.sample(clear);
      ruckig::Ruckig<2> otg;
      ruckig::InputParameter<2> in;
      in.control_interface = ruckig::ControlInterface::Velocity;
      for (int i : {0, 1}) {
        const auto k = static_cast<std::size_t>(i);
        in.current_position[k] = side.position[i];
        in.current_velocity[k] = side.velocity[i];
        in.current_acceleration[k] = side.acceleration[i];
        in.target_velocity[k] = 0.0;
        in.target_acceleration[k] = 0.0;
        in.max_velocity[k] = set_.max_speed;
        in.max_acceleration[k] = horizontalLimit(payload) * scale * M_SQRT1_2;
        in.max_jerk[k] = jerk;
      }
      ruckig::Trajectory<2> stop;
      if (otg.calculate(in, stop) < 0) {
        continue;
      }
      motion.lateral_.push_back({clear, stop});
      motion.end_ = std::max(motion.end_, clear + stop.get_duration());
    }
    if (usage(motion, start, motion.end_, payload, kPlanStep, true).worst() <= 1.0) {
      return true;
    }
  }
  return false;
}

Failure Planner::checkPath(
  const Motion & motion, double from, double to, double margin) const
{
  // A move may start on the edge itself, for example after a place there.
  const double radius = std::max(
    kin_.geometry().zone_radius - margin, motion.sample(from).position.head<2>().norm() + 1e-9);
  const int n = std::max(1, static_cast<int>(std::ceil((to - from) / kPlanStep)));
  for (int i = 0; i <= n; ++i) {
    const State s = motion.sample(from + (to - from) * i / n);
    if (margin > 0.0 && s.position.head<2>().norm() > radius) {
      return Failure::OutOfWorkspace;
    }
    const auto result = kin_.checkTip(s.position);
    if (result != Check::Ok) {
      return toFailure(result);
    }
    if (s.tool[0] < kin_.geometry().tool_lower || s.tool[0] > kin_.geometry().tool_upper) {
      return Failure::JointLimit;
    }
  }
  return Failure::None;
}

PickPlan Planner::planPick(
  const State & start, double now, const Eigen::Vector3d & item, const Eigen::Vector2d & belt,
  double tool_angle, double lift, bool mid_move) const
{
  PickPlan plan;
  const auto fail = [&plan](Failure f) {plan.failure = f; return plan;};
  const auto & g = kin_.geometry();
  const double height = std::min(
    g.zone_top, mid_move ? std::max(start.position.z(), item.z() + lift) :
    std::max(start.position.z(), item.z()) + lift);

  // When is the item inside the zone (seconds from now)?
  double enter = 0.0;
  double exit = std::numeric_limits<double>::infinity();
  const double speed = belt.norm();
  if (speed > 1e-6) {
    const double r = g.zone_radius - set_.zone_margin;
    const double along = item.head<2>().dot(belt) / speed;
    const double half2 = r * r - (item.head<2>().squaredNorm() - along * along);
    if (half2 <= 0.0) {
      return fail(Failure::OutOfWorkspace);
    }
    enter = (-std::sqrt(half2) - along) / speed;
    exit = (std::sqrt(half2) - along) / speed;
    if (exit <= 0.0) {
      return fail(Failure::LeftZone);
    }
  } else if (kin_.checkTip(item) != Check::Ok) {
    return fail(toFailure(kin_.checkTip(item)));
  }

  // The arms may still be moving away from the last place: come to rest while waiting for the item.
  Motion rest(start, now);
  if (!mid_move && (start.velocity.norm() > 1e-6 || start.acceleration.norm() > 1e-6) &&
    !appendRetreat(rest, now, height, 0.0))
  {
    return fail(Failure::NoSolution);
  }

  double wait = 0.0;
  double stretch = 0.0;
  std::optional<GateTimes> times;
  // First guess, ignoring joint limits: an item far upstream is out of the arms' reach.
  for (int i = 0; i < 5 && enter > 0.0 && !mid_move; ++i) {
    Motion quick = rest;
    Eigen::Vector3d target = item;
    target.head<2>() += belt * wait;
    const auto t = appendGate(
      quick, now + wait, {target, belt, tool_angle, height, 0.0, false},
      {kMargin, kMargin, kMargin});
    if (!t || std::abs(now + enter - t->matched) < 1e-3) {
      break;
    }
    wait = std::max(0.0, wait + now + enter - t->matched);
  }
  bool nudged = false;
  for (int i = 0; i < 15; ++i) {
    plan.motion = rest;
    plan.move_start = now + wait;
    Eigen::Vector3d target = item;
    target.head<2>() += belt * wait;
    times = bestGate(
      plan.motion, plan.move_start,
      {target, belt, tool_angle, height, 0.0, mid_move, stretch});
    if (!times) {
      // Too late for this item, or a real planning failure? A gentle move shows which.
      Motion gentle = rest;
      const auto slow = appendGate(
        gentle, plan.move_start, {target, belt, tool_angle, height, 0.0, mid_move, stretch},
        {0.2, 0.2, 0.2});
      return fail(
        slow && slow->end > now + exit ? Failure::LeftZone : Failure::NoSolution);
    }
    // Following the belt must start inside the zone. Meeting the item near the entry can still swing
    // the cup out by a few millimetres; then meet it slightly later.
    double early = now + enter - times->matched;
    if (wait > 0.0 && early < -0.003 && !nudged) {
      wait = std::max(0.0, wait + early + 0.001);  // the real move is slower: leave sooner
      nudged = i > 5;
      continue;
    }
    if (early <= 1e-6) {
      plan.descent_start = times->descent;
      plan.contact = times->end;
      plan.leave = plan.contact + set_.pick_dwell;
      if (!appendRetreat(plan.motion, plan.leave, height, 0.0)) {
        return fail(Failure::NoSolution);
      }
      if (plan.motion.end() > now + exit) {
        return fail(Failure::LeftZone);
      }
      plan.failure = checkPath(
        plan.motion, now, plan.motion.end(), speed > 1e-6 ? 5e-4 : 0.0);
      if (speed <= 1e-6 || plan.failure != Failure::OutOfWorkspace) {
        return plan;
      }
      early = 0.004;
      nudged = true;
    }
    if (mid_move) {
      stretch = std::max(stretch, times->end - now) + early;
    } else {
      wait += early + 1e-4;
    }
  }
  return fail(Failure::OutOfWorkspace);
}

PlacePlan Planner::planPlace(
  const State & start, double leave, const Eigen::Vector3d & target, double tool_angle,
  double lift, double payload) const
{
  PlacePlan plan;
  const auto fail = [&plan](Failure f) {plan.failure = f; return plan;};
  if (const auto f = toFailure(kin_.checkTip(target)); f != Failure::None) {
    return fail(f);
  }
  const double height =
    std::min(kin_.geometry().zone_top, std::max(start.position.z(), target.z()) + lift);
  plan.motion = Motion(start, leave);
  const auto times = bestGate(
    plan.motion, leave, {target, Eigen::Vector2d::Zero(), tool_angle, height, payload, false, 0.0});
  if (!times) {
    return fail(Failure::NoSolution);
  }
  plan.descent_start = times->descent;
  plan.contact = times->end;
  plan.leave = plan.contact + set_.place_dwell;
  if (!appendRetreat(plan.motion, plan.leave, height, 0.0)) {
    return fail(Failure::NoSolution);
  }
  plan.failure = checkPath(plan.motion, leave, plan.motion.end());
  return plan;
}

Stop planStop(
  const Planner & planner, const Limits & limits, const Motion & motion, double now, double payload)
{
  // Follow the same path while its clock slows down smoothly to a standstill.
  Stop stop;
  for (double duration = 0.02; ; duration += 0.01) {
    const int n = static_cast<int>(std::lround(duration / 0.002));
    stop.step = duration / n;
    stop.states.clear();
    bool smooth = true;
    bool possible = true;
    for (int i = 0; i <= n; ++i) {
      const double x = static_cast<double>(i) / n;
      const double rate = 1.0 - x * x * (3.0 - 2.0 * x);
      const double slope = -6.0 * x * (1.0 - x) / duration;
      const double t = now + duration * (x - x * x * x + 0.5 * x * x * x * x);
      State s = motion.sample(t);
      s.acceleration = s.acceleration * rate * rate + s.velocity * slope;
      s.velocity *= rate;
      s.tool[2] = s.tool[2] * rate * rate + s.tool[1] * slope;
      s.tool[1] *= rate;
      const auto j = planner.toJoints(s);
      smooth = smooth && j &&
        (j->acceleration.cwiseAbs().array() <= limits.acceleration.array()).all();
      possible = possible && j && (planner.armTorque(s, payload).cwiseAbs().array() <=
        limits.torque_peak.head<3>().array()).all();
      stop.states.push_back(s);
    }
    if (smooth || (possible && duration > 0.059) || duration > 0.25) {
      return stop;
    }
  }
}

void Belt::add(double stamp, double position, double speed)
{
  if (!samples_.empty() && stamp <= samples_.back().stamp) {
    if (stamp < samples_.back().stamp - 1.0) {
      samples_.clear();  // the clock was reset
    } else {
      return;
    }
  }
  samples_.push_back({stamp, position, speed});
  if (samples_.size() > 20000) {
    samples_.erase(samples_.begin(), samples_.begin() + 10000);
  }
}

bool Belt::ready(double now, double max_age) const
{
  return !samples_.empty() && now - samples_.back().stamp <= max_age;
}

double Belt::at(double t) const
{
  const auto & last = samples_.back();
  if (t >= last.stamp) {
    return last.position + last.speed * (t - last.stamp);
  }
  const auto next = std::lower_bound(
    samples_.begin(), samples_.end(), t, [](const Sample & s, double v) {return s.stamp < v;});
  if (next == samples_.begin()) {
    return next->position;
  }
  const auto & b = *next;
  const auto & a = *(next - 1);
  return a.position + (b.position - a.position) * (t - a.stamp) / (b.stamp - a.stamp);
}

std::optional<double> Belt::travel(double from, double to) const
{
  if (samples_.empty() || from < samples_.front().stamp - 1e-9) {
    return std::nullopt;
  }
  return at(to) - at(from);
}

}  // namespace delta_motion
