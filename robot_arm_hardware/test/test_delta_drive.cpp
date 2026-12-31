#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>

#include "robot_arm_hardware/delta_drive.hpp"

using namespace robot_arm_hardware;  // NOLINT
using Phase = DeltaDrive::Phase;

constexpr double kCycle = 0.001;

struct Rig : ::testing::Test
{
  delta_motion::Geometry geometry = delta_motion::loadGeometry(GEOMETRY_FILE);
  delta_motion::Limits limits = delta_motion::loadLimits(GEOMETRY_FILE);
  delta_motion::Kinematics kin{geometry};
  Config config = loadConfig(DRIVE_FILE, geometry);
  MockBus bus{config, geometry, kCycle};
  DeltaDrive drive{config, geometry, limits};
  Inputs in;
  Joints command = Joints::Zero();
  double fastest = 0.0;

  bool cycle(bool stop = false)
  {
    const Joints before = bus.angle;
    const bool ok = bus.exchange(drive.update(in, command, stop, kCycle), in);
    fastest = std::max(fastest, (bus.angle - before).cwiseAbs().maxCoeff() / kCycle);
    return ok;
  }
  bool home()
  {
    bus.exchange({}, in);
    drive.start();
    for (int i = 0; i < 100000 && drive.phase() != Phase::Ready; ++i) {
      cycle();
      if (drive.phase() == Phase::Fault) {return false;}
    }
    return drive.phase() == Phase::Ready;
  }
  Joints jointsAt(double x, double y, double z)
  {
    Joints q;
    q << *kin.inverse({x, y, z}), 0.0;
    return q;
  }
  /// Follow a straight tip line; returns after `n` cycles.
  void line(const Eigen::Vector3d & a, const Eigen::Vector3d & b, int n)
  {
    for (int i = 1; i <= n; ++i) {
      const Eigen::Vector3d p = a + (b - a) * i / n;
      command = jointsAt(p.x(), p.y(), p.z());
      cycle();
    }
  }
};

TEST_F(Rig, BrakesStayOnUntilTheDrivesHoldTheArms)
{
  for (int i = 0; i < 100; ++i) {
    cycle();
    for (const bool open : bus.brake_open) {ASSERT_FALSE(open);}
  }
  EXPECT_NEAR((bus.angle - config.mock_start).norm(), 0.0, 1e-12);
  drive.start();
  int released = -1;
  for (int i = 0; i < 200 && released < 0; ++i) {
    cycle();
    if (bus.brake_open[0]) {
      released = i;
      for (const auto & a : in.axes) {EXPECT_EQ(driveState(a.statusword), DriveState::Enabled);}
    }
  }
  EXPECT_GE(released, 0);
}

TEST_F(Rig, HomesFromAnyPoseWithTheRightZero)
{
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  double worst = 0.0;
  for (int n = 0; n < 40; ++n) {
    const double r = 0.31 * std::sqrt(u(rng)), a = 2 * M_PI * u(rng);
    config.mock_start << jointsAt(r * std::cos(a), r * std::sin(a), -0.55 + 0.25 * u(rng)).head<3>(),
      3.0 * (2 * u(rng) - 1);
    for (auto & axis : config.axes) {
      if (n % 2 && !axis.absolute) {axis.counts_per_rad *= -1.0;}  // reversed motors
    }
    bus = MockBus(config, geometry, kCycle);
    drive = DeltaDrive(config, geometry, limits);
    fastest = 0.0;
    ASSERT_TRUE(home()) << drive.message();
    EXPECT_TRUE(drive.homed());
    worst = std::max(worst, (bus.angle - config.park).cwiseAbs().maxCoeff());
    worst = std::max(worst, (drive.position(in) - bus.angle).cwiseAbs().maxCoeff());
    EXPECT_LE(fastest, config.park_speed * 1.01);
  }
  std::cout << "worst angle error after homing: " << worst << " rad\n";
  EXPECT_LT(worst, 1e-5);
}

TEST_F(Rig, HomingPosesAreMechanicallyPossible)
{
  // The arms are tied together by the effector. Can they all go up together from any zone pose, and
  // from the stops down to any index position, without passing the ball-joint limit?
  double worst = 0.0;
  int open = 0;
  const auto look = [&](const delta_motion::Angles & q) {
      const auto tip = kin.forward(q);
      if (!tip) {++open; return;}
      worst = std::max(worst, kin.ballAngles(*tip).maxCoeff());
    };
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  for (int n = 0; n < 3000; ++n) {
    const double r = 0.315 * std::sqrt(u(rng)), a = 2 * M_PI * u(rng);
    delta_motion::Angles q =
      *kin.inverse({r * std::cos(a), r * std::sin(a), -0.55 + 0.25 * u(rng)});
    for (; q.maxCoeff() > geometry.arm_lower + 1e-6; q = (q.array() - 0.02).max(geometry.arm_lower)) {
      look(q);
    }
  }
  const double low = geometry.arm_lower, turn = 2 * M_PI / 10;
  for (int i = 0; i < 1000; ++i) {
    look({low + turn * (i % 10) / 9, low + turn * (i / 10 % 10) / 9, low + turn * (i / 100) / 9});
  }
  std::cout << "largest ball-joint angle while homing: " << worst * 180 / M_PI
            << " deg (limit 35), impossible poses: " << open << "\n";
  EXPECT_EQ(open, 0);
  EXPECT_LE(worst, geometry.ball_max);
}

TEST_F(Rig, HomingFailuresEndWithBrakesOn)
{
  const auto expect_fault = [&](const std::string & text) {
      EXPECT_FALSE(home());
      EXPECT_NE(drive.message().find(text), std::string::npos) << drive.message();
      cycle();
      EXPECT_FALSE(bus.brake_open[0]);
      EXPECT_FALSE(drive.homed());
      bus = MockBus(config, geometry, kCycle);
      drive = DeltaDrive(config, geometry, limits);
      in = {};
    };
  bus.jammed = true;       // stands still at the homing torque far from the stop
  expect_fault("");
  bus.no_index = true;
  expect_fault("no index pulse");
  bus.fault = true;
  expect_fault("do not switch on");
  auto shifted = geometry;  // the index was measured wrongly, or the arm hit an obstacle
  shifted.arm_lower += 0.1;
  bus = MockBus(config, shifted, kCycle);
  expect_fault("not at the expected angle");
}

TEST_F(Rig, FollowsValidCommandsAndLimitsTorque)
{
  ASSERT_TRUE(home());
  const double top = kin.forward(delta_motion::Angles::Zero())->z();
  line({0, 0, top}, {0.2, 0.1, -0.5}, 400);
  cycle();
  EXPECT_FALSE(drive.refusing());
  EXPECT_LT((bus.angle - command).cwiseAbs().maxCoeff(), 1e-6);
  EXPECT_TRUE(bus.highest_torque.isApprox(limits.torque_peak));
}

TEST_F(Rig, RefusesCommandsOutsideTheWorkspace)
{
  const double top = kin.forward(delta_motion::Angles::Zero())->z();
  struct {Eigen::Vector3d from, to; const char * why;} cases[] = {
    {{0.2, 0, -0.45}, {0.36, 0, -0.45}, "sideways"},
    {{0.0, 0, -0.50}, {0.0, 0, -0.60}, "into the belt"},
    {{0.0, 0, -0.33}, {0.0, 0, -0.26}, "too high"}};
  for (const auto & c : cases) {
    bus = MockBus(config, geometry, kCycle);
    drive = DeltaDrive(config, geometry, limits);
    ASSERT_TRUE(home());
    line({0, 0, top}, c.from, 400);
    ASSERT_FALSE(drive.refusing()) << drive.message();
    double outside = 0.0;
    for (int i = 1; i <= 200; ++i) {
      line(c.from + (c.to - c.from) * (i - 1) / 200, c.from + (c.to - c.from) * i / 200, 1);
      const auto tip = *kin.forward(bus.angle.head<3>());
      outside = std::max({outside, tip.head<2>().norm() - geometry.zone_radius,
          tip.z() - geometry.zone_top, geometry.zone_bottom - tip.z()});
    }
    std::cout << c.why << ": refused (" << drive.message() << "), went " << outside * 1e3
              << " mm past the edge while stopping\n";
    EXPECT_TRUE(drive.refusing());
    EXPECT_EQ(drive.phase(), Phase::Ready);
    EXPECT_LT(outside, 0.003);
    // Accepts commands again once they continue from where it stands.
    command = drive.position(in);
    Joints back = command;
    if (kin.checkArms(back.head<3>()) != delta_motion::Check::Ok) {
      const auto tip = *kin.forward(back.head<3>());
      const Eigen::Vector3d inside = tip + (c.from - tip).normalized() * 0.003;
      back = jointsAt(inside.x(), inside.y(), inside.z());
    }
    command = back;
    cycle();
    cycle();
    EXPECT_FALSE(drive.refusing()) << drive.message();
  }
}

TEST_F(Rig, RefusesJumpsAndNan)
{
  ASSERT_TRUE(home());
  const Joints before = bus.angle;
  command = jointsAt(0.2, 0.1, -0.5);
  for (int i = 0; i < 50; ++i) {cycle();}
  EXPECT_TRUE(drive.refusing());
  EXPECT_LT((bus.angle - before).cwiseAbs().maxCoeff(), 1e-6);
  command.setConstant(std::nan(""));
  cycle();
  EXPECT_TRUE(drive.refusing());
  EXPECT_LT((bus.angle - before).cwiseAbs().maxCoeff(), 1e-6);
}

TEST_F(Rig, SafetyStopClosesTheBrakes)
{
  ASSERT_TRUE(home());
  const double top = kin.forward(delta_motion::Angles::Zero())->z();
  // The commands keep running at 2 m/s: the drive must stop by itself.
  const Eigen::Vector3d a(-0.25, 0, -0.45), b(0.25, 0, -0.45);
  line({0, 0, top}, a, 400);
  line(a, a + (b - a) * 0.2, 50);
  int moving = 0, braked = 0;
  for (int i = 1; i <= 250; ++i) {
    const Eigen::Vector3d p = a + (b - a) * std::min(1.0, 0.2 + i * 0.004);
    command = jointsAt(p.x(), p.y(), p.z());
    const Joints before = bus.angle;
    cycle(true);
    if ((bus.angle - before).cwiseAbs().maxCoeff() > 1e-6) {moving = i;}
    if (!braked && !bus.brake_open[0]) {braked = i;}
  }
  std::cout << "commands ignoring the stop: still after " << moving << " ms, brakes closed after "
            << braked << " ms\n";
  EXPECT_LT(moving, 100);
  ASSERT_GT(braked, 0);
  EXPECT_LE(moving, braked);
  // Released again: stays put until a command continues from here.
  const Joints held = bus.angle;
  for (int i = 0; i < 100; ++i) {cycle();}
  EXPECT_TRUE(bus.brake_open[0]);
  EXPECT_LT((bus.angle - held).cwiseAbs().maxCoeff(), 1e-6);
}

TEST_F(Rig, DriveFaultClosesTheBrakes)
{
  ASSERT_TRUE(home());
  command = config.park;
  cycle();
  bus.fault = true;
  cycle();
  cycle();
  EXPECT_EQ(drive.phase(), Phase::Fault);
  EXPECT_FALSE(bus.brake_open[0]);
  EXPECT_FALSE(drive.homed());
}

TEST_F(Rig, BlockedArmIsAFault)
{
  ASSERT_TRUE(home());
  bus.jammed = true;
  const double top = kin.forward(delta_motion::Angles::Zero())->z();
  line({0, 0, top}, {0.2, 0.1, -0.5}, 400);
  EXPECT_EQ(drive.phase(), Phase::Fault);
  EXPECT_FALSE(bus.brake_open[0]);
}
