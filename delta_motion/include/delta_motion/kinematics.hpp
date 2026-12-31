// Delta kinematics and workspace check. Plain C++: no ROS dependency, so the hardware layer can link it.
#pragma once

#include <Eigen/Core>

#include <array>
#include <optional>
#include <string>

namespace delta_motion
{

/// Geometry of config/delta_geometry.yaml. SI units, base plate frame (Z up).
struct Geometry
{
  std::array<std::string, 3> arm_names;
  std::string tool_name;
  double base_radius{};
  double effector_radius{};
  double upper_arm{};
  double forearm{};
  double rod_spacing{};
  double axis_height{};
  double tool_length{};
  std::array<double, 3> azimuth{};
  double arm_lower{};
  double arm_upper{};
  double tool_lower{};
  double tool_upper{};
  double ball_max{};
  double zone_radius{};
  double zone_top{};
  double zone_bottom{};
};

/// Drive, dynamics and grip values of the same file.
struct Limits
{
  Eigen::Vector4d velocity;      // three arms, then the tool axis
  Eigen::Vector4d acceleration;
  Eigen::Vector4d jerk;
  Eigen::Vector4d torque_rated;
  Eigen::Vector4d torque_peak;
  double arm_inertia{};          // upper arm + half of its two rods, about the motor axis [kg m2]
  double arm_moment{};           // the same parts' mass times distance from the axis [kg m]
  double moving_mass{};          // effector, tool and the other half of the rods [kg]
  double cup_diameter{};
  double grip_force{};           // suction force divided by the safety factor [N]
  double friction{};
};

/// Read the drive, mass and vacuum sections. Throws like loadGeometry.
Limits loadLimits(const std::string & path);

/// Read the geometry file. Throws std::runtime_error naming the key when one is missing.
Geometry loadGeometry(const std::string & path);

using Angles = Eigen::Vector3d;

enum class Check { Ok, OutOfZone, JointLimit, BallJointLimit };

class Kinematics
{
public:
  explicit Kinematics(const Geometry & geometry);

  const Geometry & geometry() const {return g_;}

  /// Arm angles for a cup tip position; empty when an arm cannot reach it.
  std::optional<Angles> inverse(const Eigen::Vector3d & tip) const;
  /// Cup tip position for arm angles; empty when the chain cannot close.
  std::optional<Eigen::Vector3d> forward(const Angles & arms) const;

  /// Arm rates per unit tip velocity at a pose (inverse Jacobian); infinite at a singularity.
  Eigen::Matrix3d inverseJacobian(const Eigen::Vector3d & tip, const Angles & arms) const;

  /// Midpoint between the two elbow balls of an arm.
  Eigen::Vector3d elbow(std::size_t arm, double angle) const;
  /// Midpoint between the two effector balls of an arm, for a cup tip position.
  Eigen::Vector3d effectorJoint(std::size_t arm, const Eigen::Vector3d & tip) const;
  /// Unit vector along the elbow cross bar of an arm.
  Eigen::Vector3d tangent(std::size_t arm) const;
  /// Angle of each forearm out of its arm's plane, which is the ball-joint angle.
  Angles ballAngles(const Eigen::Vector3d & tip) const;

  /// Is the cup tip inside the work zone, with every joint and ball joint within its limits?
  Check checkTip(const Eigen::Vector3d & tip) const;
  /// The same check for a joint command.
  Check checkArms(const Angles & arms) const;

private:
  Eigen::Vector3d radial(std::size_t arm) const;
  Geometry g_;
};

}  // namespace delta_motion
