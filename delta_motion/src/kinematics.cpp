#include "delta_motion/kinematics.hpp"

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>

#include <cmath>
#include <stdexcept>

namespace delta_motion
{
namespace
{
constexpr double kZoneTolerance = 1e-9;  // m, so points computed on the boundary are accepted

template<typename T>
T get(const YAML::Node & root, const char * section, const char * key)
{
  const auto node = root[section] ? root[section][key] : YAML::Node(YAML::NodeType::Undefined);
  if (!node) {
    throw std::runtime_error(std::string("geometry file: missing ") + section + "." + key);
  }
  return node.as<T>();
}
}  // namespace

Geometry loadGeometry(const std::string & path)
{
  const auto y = YAML::LoadFile(path);
  Geometry g;
  g.arm_names = get<std::array<std::string, 3>>(y, "joints", "arm_names");
  g.tool_name = get<std::string>(y, "joints", "tool_name");
  g.base_radius = get<double>(y, "geometry", "base_radius");
  g.effector_radius = get<double>(y, "geometry", "effector_radius");
  g.upper_arm = get<double>(y, "geometry", "upper_arm_length");
  g.forearm = get<double>(y, "geometry", "forearm_length");
  g.rod_spacing = get<double>(y, "geometry", "rod_spacing");
  g.axis_height = get<double>(y, "geometry", "motor_axis_height");
  g.tool_length = get<double>(y, "geometry", "tool_length");
  g.azimuth = get<std::array<double, 3>>(y, "geometry", "arm_azimuths");
  g.arm_lower = get<double>(y, "joints", "arm_lower");
  g.arm_upper = get<double>(y, "joints", "arm_upper");
  g.tool_lower = get<double>(y, "joints", "tool_lower");
  g.tool_upper = get<double>(y, "joints", "tool_upper");
  g.ball_max = get<double>(y, "joints", "ball_joint_max");
  g.zone_radius = get<double>(y, "work_zone", "radius");
  g.zone_top = get<double>(y, "work_zone", "top");
  g.zone_bottom = get<double>(y, "work_zone", "bottom");
  return g;
}

Limits loadLimits(const std::string & path)
{
  const auto y = YAML::LoadFile(path);
  const auto drive = [&y](const char * key) {
      const auto read = [&](const char * axis) {
          if (!y["drive_limits"] || !y["drive_limits"][axis] || !y["drive_limits"][axis][key]) {
            throw std::runtime_error(
                    std::string("geometry file: missing drive_limits.") + axis + "." + key);
          }
          return y["drive_limits"][axis][key].as<double>();
        };
      const double arm = read("arm");
      return Eigen::Vector4d(arm, arm, arm, read("tool"));
    };
  Limits l;
  l.velocity = drive("velocity");
  l.acceleration = drive("acceleration");
  l.jerk = drive("jerk");
  l.torque_rated = drive("torque_rated");
  l.torque_peak = drive("torque_peak");
  const auto mass = [&y](const char * part) {
      return get<YAML::Node>(y, "masses", part)["mass"].as<double>();
    };
  const auto arm = get<YAML::Node>(y, "masses", "upper_arm");
  const double com = arm["com"][0].as<double>();
  const double length = get<double>(y, "geometry", "upper_arm_length");
  const double rod = mass("forearm_rod");  // two half rods per arm end = one rod
  l.arm_inertia = arm["inertia"][1].as<double>() + mass("upper_arm") * com * com +
    rod * length * length;
  l.arm_moment = mass("upper_arm") * com + rod * length;
  l.moving_mass = mass("effector") + mass("tool") + 3.0 * rod;
  l.cup_diameter = get<double>(y, "vacuum", "cup_diameter");
  l.grip_force = get<double>(y, "vacuum", "pressure") * M_PI / 4.0 * l.cup_diameter *
    l.cup_diameter / get<double>(y, "vacuum", "safety_factor");
  l.friction = get<double>(y, "vacuum", "friction");
  return l;
}

Kinematics::Kinematics(const Geometry & geometry)
: g_(geometry) {}

Eigen::Vector3d Kinematics::radial(std::size_t arm) const
{
  return {std::cos(g_.azimuth[arm]), std::sin(g_.azimuth[arm]), 0.0};
}

Eigen::Vector3d Kinematics::tangent(std::size_t arm) const
{
  return {-std::sin(g_.azimuth[arm]), std::cos(g_.azimuth[arm]), 0.0};
}

Eigen::Vector3d Kinematics::elbow(std::size_t arm, double angle) const
{
  return radial(arm) * (g_.base_radius + g_.upper_arm * std::cos(angle)) +
         Eigen::Vector3d::UnitZ() * (g_.axis_height - g_.upper_arm * std::sin(angle));
}

Eigen::Vector3d Kinematics::effectorJoint(std::size_t arm, const Eigen::Vector3d & tip) const
{
  return tip + radial(arm) * g_.effector_radius + Eigen::Vector3d::UnitZ() * g_.tool_length;
}

std::optional<Angles> Kinematics::inverse(const Eigen::Vector3d & tip) const
{
  Angles out;
  for (std::size_t i = 0; i < 3; ++i) {
    // In the arm's plane: a circle (upper arm) meets the forearm sphere's cross-section.
    const Eigen::Vector3d p = effectorJoint(i, tip);
    const double x = p.dot(radial(i)) - g_.base_radius;
    const double y = p.dot(tangent(i));
    const double down = g_.axis_height - p.z();
    const double reach = std::hypot(x, down);
    const double c = (reach * reach + g_.upper_arm * g_.upper_arm + y * y -
      g_.forearm * g_.forearm) / (2.0 * g_.upper_arm * reach);
    if (!(std::abs(c) <= 1.0)) {
      return std::nullopt;
    }
    out[static_cast<Eigen::Index>(i)] = std::atan2(down, x) - std::acos(c);  // elbow outward
  }
  return out;
}

std::optional<Eigen::Vector3d> Kinematics::forward(const Angles & arms) const
{
  // The effector does not rotate, so shifting each elbow inwards by the effector radius makes the
  // effector centre the common point of three spheres of forearm radius.
  std::array<Eigen::Vector3d, 3> c;
  for (std::size_t i = 0; i < 3; ++i) {
    c[i] = elbow(i, arms[static_cast<Eigen::Index>(i)]) - radial(i) * g_.effector_radius;
  }
  const Eigen::Vector3d ab = c[1] - c[0];
  const Eigen::Vector3d ac = c[2] - c[0];
  const Eigen::Vector3d n = ab.cross(ac);
  const double n2 = n.squaredNorm();
  if (n2 < 1e-12) {
    return std::nullopt;
  }
  const Eigen::Vector3d to_centre =
    (ab.squaredNorm() * ac.cross(n) + ac.squaredNorm() * n.cross(ab)) / (2.0 * n2);
  const double h2 = g_.forearm * g_.forearm - to_centre.squaredNorm();
  if (!(h2 >= 0.0)) {
    return std::nullopt;
  }
  const Eigen::Vector3d up = n.z() > 0.0 ? n : Eigen::Vector3d(-n);
  return c[0] + to_centre - up.normalized() * std::sqrt(h2) -
         Eigen::Vector3d::UnitZ() * g_.tool_length;
}

Eigen::Matrix3d Kinematics::inverseJacobian(
  const Eigen::Vector3d & tip, const Angles & arms) const
{
  // The rod length is constant: rod . (tip velocity - elbow velocity) = 0.
  Eigen::Matrix3d out;
  for (std::size_t i = 0; i < 3; ++i) {
    const auto k = static_cast<Eigen::Index>(i);
    const Eigen::Vector3d rod = effectorJoint(i, tip) - elbow(i, arms[k]);
    const Eigen::Vector3d elbow_rate = g_.upper_arm *
      (-std::sin(arms[k]) * radial(i) - std::cos(arms[k]) * Eigen::Vector3d::UnitZ());
    out.row(k) = rod.transpose() / rod.dot(elbow_rate);
  }
  return out;
}

Angles Kinematics::ballAngles(const Eigen::Vector3d & tip) const
{
  Angles out;
  for (std::size_t i = 0; i < 3; ++i) {
    out[static_cast<Eigen::Index>(i)] =
      std::asin(std::min(1.0, std::abs(tip.dot(tangent(i))) / g_.forearm));
  }
  return out;
}

Check Kinematics::checkTip(const Eigen::Vector3d & tip) const
{
  const bool in_zone = std::hypot(tip.x(), tip.y()) <= g_.zone_radius + kZoneTolerance &&
    tip.z() <= g_.zone_top + kZoneTolerance && tip.z() >= g_.zone_bottom - kZoneTolerance;
  if (!in_zone) {  // also catches NaN
    return Check::OutOfZone;
  }
  const auto arms = inverse(tip);
  if (!arms || arms->minCoeff() < g_.arm_lower || arms->maxCoeff() > g_.arm_upper) {
    return Check::JointLimit;
  }
  return ballAngles(tip).maxCoeff() > g_.ball_max ? Check::BallJointLimit : Check::Ok;
}

Check Kinematics::checkArms(const Angles & arms) const
{
  if (!(arms.minCoeff() >= g_.arm_lower && arms.maxCoeff() <= g_.arm_upper)) {
    return Check::JointLimit;
  }
  const auto tip = forward(arms);
  return tip ? checkTip(*tip) : Check::JointLimit;
}

}  // namespace delta_motion
