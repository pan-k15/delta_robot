#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include "delta_motion/kinematics.hpp"

using delta_motion::Check;
using delta_motion::Kinematics;

const Kinematics & kin()
{
  static const Kinematics k(delta_motion::loadGeometry(GEOMETRY_FILE));
  return k;
}

TEST(Kinematics, RoundTripOver10000PointsInTheZone)
{
  const auto & g = kin().geometry();
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  double worst = 0.0;
  for (int n = 0; n < 10000; ++n) {
    const double r = g.zone_radius * std::sqrt(u(rng));
    const double a = 2.0 * M_PI * u(rng);
    const Eigen::Vector3d tip(
      r * std::cos(a), r * std::sin(a), g.zone_bottom + (g.zone_top - g.zone_bottom) * u(rng));
    ASSERT_EQ(kin().checkTip(tip), Check::Ok) << tip.transpose();
    const auto arms = kin().inverse(tip);
    ASSERT_TRUE(arms);
    worst = std::max(worst, (*kin().forward(*arms) - tip).norm());
    for (std::size_t i = 0; i < 3; ++i) {  // the forearms really have their length
      const Eigen::Vector3d rod = kin().elbow(i, (*arms)[static_cast<Eigen::Index>(i)]) -
        kin().effectorJoint(i, tip);
      ASSERT_NEAR(rod.norm(), g.forearm, 1e-12);
    }
  }
  std::cout << "worst round-trip error: " << worst * 1e3 << " mm\n";
  EXPECT_LT(worst, 1e-5);
}

TEST(Kinematics, KnownCadPose)
{
  const auto arms = kin().inverse({0.0, 0.0, -0.370 - kin().geometry().tool_length});
  ASSERT_TRUE(arms);
  EXPECT_NEAR((*arms)[0] * 180.0 / M_PI, 18.706098846, 1e-6);
}

TEST(Kinematics, RejectsBadTargets)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(kin().checkTip(Eigen::Vector3d(0.32, 0.0, -0.4)), Check::OutOfZone);
  EXPECT_EQ(kin().checkTip(Eigen::Vector3d(0.0, 0.0, -0.29)), Check::OutOfZone);
  EXPECT_EQ(kin().checkTip(Eigen::Vector3d(0.0, 0.0, -0.56)), Check::OutOfZone);
  EXPECT_EQ(kin().checkTip(Eigen::Vector3d(nan, 0.0, -0.4)), Check::OutOfZone);
  EXPECT_EQ(kin().checkArms(delta_motion::Angles(-0.8, 0.3, 0.3)), Check::JointLimit);
  EXPECT_EQ(kin().checkArms(delta_motion::Angles(nan, 0.3, 0.3)), Check::JointLimit);
  EXPECT_FALSE(kin().inverse({2.0, 0.0, -0.4}));
  auto g = kin().geometry();
  g.zone_radius = 0.40;
  EXPECT_EQ(Kinematics(g).checkTip(Eigen::Vector3d(0.0, 0.39, -0.35)), Check::BallJointLimit);
  EXPECT_THROW(delta_motion::loadGeometry("/nonexistent.yaml"), std::exception);
}
