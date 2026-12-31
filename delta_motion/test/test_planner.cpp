#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>

#include "delta_motion/planner.hpp"

using namespace delta_motion;  // NOLINT
using Eigen::Vector2d;
using Eigen::Vector3d;

struct PlannerTest : ::testing::Test
{
  Kinematics kin{loadGeometry(GEOMETRY_FILE)};
  Limits limits = loadLimits(GEOMETRY_FILE);
  Settings set;
  Planner planner{kin, limits, set};

  // Independent check: joint rates by differencing the IK, at a finer step than the planner uses.
  void expectWithinLimits(const Motion & m, double payload_from, double payload_to, double payload)
  {
    constexpr double h = 2.5e-4;
    const auto q = [&](double t) {
        const auto s = m.sample(t);
        Eigen::Vector4d out;
        out << *kin.inverse(s.position), s.tool[0];
        return out;
      };
    Eigen::Vector4d v = Eigen::Vector4d::Zero(), a = v, jerk = v;
    for (double t = m.begin() + h; t < m.end() - 2 * h; t += h) {
      const Eigen::Vector4d now = q(t);
      v = v.cwiseMax(((q(t + h) - q(t - h)) / (2 * h)).cwiseAbs());
      a = a.cwiseMax(((q(t + h) - 2 * now + q(t - h)) / (h * h)).cwiseAbs());
      jerk = jerk.cwiseMax(
        ((q(t + 2 * h) - 3 * q(t + h) + 3 * now - q(t - h)) / (h * h * h)).cwiseAbs());
      const auto s = m.sample(t);
      ASSERT_EQ(kin.checkTip(s.position), Check::Ok) << t << ": " << s.position.transpose();
      ASSERT_LE(s.velocity.norm(), set.max_speed);
      ASSERT_LE(s.acceleration.norm(), set.max_acceleration * 1.001);
      if (t >= payload_from && t <= payload_to) {  // the cup keeps hold of the item
        ASSERT_LE(
          payload * (std::max(0.0, 9.81 + s.acceleration.z()) +
          s.acceleration.head<2>().norm() / limits.friction), limits.grip_force * 1.02);
      }
    }
    for (int i = 0; i < 4; ++i) {
      EXPECT_LE(v[i], limits.velocity[i]) << "axis " << i;
      EXPECT_LE(a[i], limits.acceleration[i] * 1.02) << "axis " << i;
      EXPECT_LE(jerk[i], limits.jerk[i] * 1.05) << "axis " << i;
    }
  }
};

TEST_F(PlannerTest, JacobianMatchesFiniteDifference)
{
  const Vector3d p(0.12, -0.2, -0.45), d(0.3, 0.5, -0.2);
  const Vector3d fd = (*kin.inverse(p + 1e-6 * d) - *kin.inverse(p - 1e-6 * d)) / 2e-6;
  EXPECT_LT((kin.inverseJacobian(p, *kin.inverse(p)) * d - fd).norm(), 1e-6);
}

TEST_F(PlannerTest, StaticTorqueMatchesPotentialEnergy)
{
  State s;
  s.position = {0.1, 0.05, -0.45};
  const Vector3d q = *kin.inverse(s.position);
  const auto energy = [&](const Vector3d & a) {
      double e = (limits.moving_mass + 1.0) * 9.81 * kin.forward(a)->z();
      for (int i = 0; i < 3; ++i) {e -= limits.arm_moment * 9.81 * std::sin(a[i]);}
      return e;
    };
  const Vector3d torque = planner.armTorque(s, 1.0);
  for (int i = 0; i < 3; ++i) {
    const Vector3d d = 1e-6 * Vector3d::Unit(i);
    EXPECT_NEAR(torque[i], (energy(q + d) - energy(q - d)) / 2e-6, 1e-4);
  }
}

TEST_F(PlannerTest, GateCycle)
{
  // 25 / 305 / 25 mm there with the item, and back empty.
  const double z = -0.500;
  std::cout << "largest payload accepted: " << planner.maxPayload() << " kg\n";
  for (const double payload : {0.0, 0.1, 0.5, 1.0, 2.0}) {
    State s;
    s.position = {-0.1525, 0.0, z};
    const auto there = planner.planPlace(s, 0.0, {0.1525, 0.0, z}, 0.0, 0.025, payload);
    ASSERT_EQ(there.failure, Failure::None);
    const auto back = planner.planPick(
      there.motion.sample(there.leave), there.leave, {-0.1525, 0.0, z}, {0, 0}, 0.0, 0.025, false);
    ASSERT_EQ(back.failure, Failure::None);
    expectWithinLimits(there.motion, 0.0, there.contact, payload);
    expectWithinLimits(back.motion, 0.0, 0.0, 0.0);
    const auto use = planner.usage(there.motion, 0.0, there.contact, payload, 5e-4);
    double sum = 0.0;
    Vector3d rms = Vector3d::Zero();
    for (double t = 0.0; t < there.contact; t += 1e-3) {
      rms += planner.armTorque(there.motion.sample(t), payload).cwiseAbs2();
      sum += 1.0;
    }
    rms = (rms / sum).cwiseSqrt();
    const double cycle = back.leave;
    std::cout << payload << " kg: loaded " << there.contact * 1e3 << " ms, empty return "
              << (back.contact - there.leave) * 1e3 << " ms, cycle with dwells " << cycle * 1e3
              << " ms = " << 60.0 / cycle << " picks/min; peak torque "
              << use.torque * limits.torque_peak[0] << " Nm, rms " << rms.maxCoeff() << " Nm\n    limit use loaded: speed " << use.speed
              << " accel " << use.acceleration << " joint v " << use.joint_velocity << " a "
              << use.joint_acceleration << " jerk " << use.joint_jerk << " grip " << use.grip << "\n";
    EXPECT_NEAR((there.motion.sample(there.contact).position - Vector3d(0.1525, 0, z)).norm(), 0, 1e-9);
    EXPECT_LT(there.motion.sample(there.contact).velocity.norm(), 1e-6);
  }
}

TEST_F(PlannerTest, RandomStaticMovesStayWithinLimits)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const auto point = [&](double h) {
      const double r = 0.31 * std::sqrt(u(rng)), a = 2 * M_PI * u(rng);
      return Vector3d(r * std::cos(a), r * std::sin(a), -0.55 + h * u(rng));
    };
  for (int i = 0; i < 150; ++i) {
    State s;
    s.position = point(0.2);
    const double payload = 2.0 * u(rng), yaw = M_PI_2 * (2 * u(rng) - 1);
    const Vector3d target = point(0.2);
    const auto plan = planner.planPlace(s, 1.0, target, yaw, 0.025, payload);
    ASSERT_EQ(plan.failure, Failure::None) << s.position.transpose() << " -> " << target.transpose();
    expectWithinLimits(plan.motion, 1.0, plan.contact, payload);
    if (HasFatalFailure()) {return;}
  }
}

TEST_F(PlannerTest, BeltIntercept)
{
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  int planned = 0, left = 0;
  double worst = 0.0, slowest = 0.0, total = 0.0;
  for (int i = 0; i < 300; ++i) {
    const Vector2d belt(std::array{0.1, 0.25, 0.5}[i % 3], 0.0);
    State s;
    s.position = {0.21 * (2 * u(rng) - 1), 0.21 * (2 * u(rng) - 1), -0.42};
    const Vector3d item(-0.6 + 0.85 * u(rng), 0.12 * (2 * u(rng) - 1), -0.53 + 0.06 * u(rng));
    const double lift = 0.03;
    const auto begin = std::chrono::steady_clock::now();
    auto plan = planner.planPick(s, 10.0, item, belt, 0.4, lift, false);
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - begin).count();
    slowest = std::max(slowest, ms);
    total += ms;
    const auto at = [&](double t) {
        return Vector3d(item + Vector3d(belt.x(), belt.y(), 0) * (t - 10.0));
      };
    if (plan.failure == Failure::LeftZone) {
      // Only items close to the exit may be given up.
      ASSERT_GT(at(10.6).x(), std::sqrt(0.315 * 0.315 - item.y() * item.y()) - 0.05);
      ++left;
      continue;
    }
    ASSERT_EQ(plan.failure, Failure::None) << i;
    expectWithinLimits(plan.motion, 0, 0, 0);
    if (HasFatalFailure()) {return;}
    for (double t = plan.contact; t <= plan.leave; t += 0.005) {
      worst = std::max(worst, (plan.motion.sample(t).position - at(t)).norm());
      EXPECT_NEAR(plan.motion.sample(t).velocity.x(), belt.x(), 1e-6);
    }
    if (plan.move_start > 10.0) {  // waited for the item: then it is met right after the entry
      const double entry = -std::sqrt(0.312 * 0.312 - item.y() * item.y());
      EXPECT_LT(at(plan.contact).x(), entry + belt.x() * 0.1) << i;
    }
    // Belt speed changes by 5 %: re-plan half way and still meet the item.
    const double mid = 0.5 * (plan.move_start + plan.descent_start);
    const Vector2d faster = belt * 1.05;
    const auto again = planner.planPick(
      plan.motion.sample(mid), mid, at(mid), faster, 0.4, lift, true);
    if (again.failure == Failure::LeftZone) {++left; continue;}
    ASSERT_EQ(again.failure, Failure::None) << i;
    expectWithinLimits(again.motion, 0, 0, 0);
    if (HasFatalFailure()) {return;}
    const Vector3d goal = at(mid) + Vector3d(faster.x(), 0, 0) * (again.contact - mid);
    worst = std::max(worst, (again.motion.sample(again.contact).position - goal).norm());
    ++planned;
  }
  std::cout << planned << " intercepts planned and re-planned, " << left
            << " items given up near the exit; worst position error " << worst * 1e6
            << " um; planning time mean " << total / 300 << " ms, max " << slowest << " ms\n";
  EXPECT_LT(worst, 1e-6);
  EXPECT_GT(planned, 200);
}

TEST_F(PlannerTest, RejectsWithReason)
{
  EXPECT_EQ(planner.checkItem(3.0, 0.05), Failure::PayloadTooHigh);
  EXPECT_EQ(planner.checkItem(std::nan(""), 0.05), Failure::PayloadTooHigh);
  EXPECT_EQ(planner.checkItem(0.5, 0.02), Failure::ItemTooSmall);
  EXPECT_EQ(planner.checkItem(1.0, 0.05), Failure::None);
  State s;
  s.position = {0, 0, -0.42};
  EXPECT_EQ(
    planner.planPick(s, 0, {0.30, 0, -0.5}, {0.5, 0}, 0, 0.025, false).failure, Failure::LeftZone);
  EXPECT_EQ(
    planner.planPick(s, 0, {-0.5, 0.4, -0.5}, {0.5, 0}, 0, 0.025, false).failure,
    Failure::OutOfWorkspace);
  EXPECT_EQ(planner.planPlace(s, 0, {0, 0.33, -0.5}, 0, 0.025, 0.1).failure, Failure::OutOfWorkspace);
  EXPECT_EQ(planner.planPlace(s, 0, {0, 0.2, -0.56}, 0, 0.025, 0.1).failure, Failure::OutOfWorkspace);
}

TEST_F(PlannerTest, StopsWithinATenthOfASecond)
{
  double longest = 0.0;
  for (const double dy : {-0.29, 0.0, 0.29}) {
    State s;
    s.position = {-0.1, -dy, -0.5};
    const auto plan = planner.planPick(s, 0.0, {0.1, dy, -0.5}, {0, 0}, 1.0, 0.025, false);
    ASSERT_EQ(plan.failure, Failure::None);
    for (double t = 0.0; t < plan.contact; t += 0.01) {
      const auto stop = planStop(planner, limits, plan.motion, t, 1.0);
      longest = std::max(longest, stop.duration());
      EXPECT_LT((stop.states.front().position - plan.motion.sample(t).position).norm(), 1e-12);
      EXPECT_LT(stop.states.back().velocity.norm(), 1e-9);
      for (const auto & p : stop.states) {ASSERT_EQ(kin.checkTip(p.position), Check::Ok);}
    }
  }
  std::cout << "longest planned stop: " << longest * 1e3 << " ms\n";
  EXPECT_LT(longest, 0.08);  // leaves 20 ms for the signal and the controller
}

TEST_F(PlannerTest, NextPickStartsDuringTheRetreat)
{
  // Items far upstream: the arms must come to rest and wait, without drifting on.
  std::mt19937 gen(3);
  const auto random = [&](double lo, double hi) {
      return std::uniform_real_distribution<double>(lo, hi)(gen);
    };
  State s;
  s.position = {0.0, 0.0, -0.45};
  double t = 1.0;
  for (int i = 0; i < 60; ++i) {
    const Vector2d belt(std::array{0.1, 0.25, 0.5}[static_cast<std::size_t>(i % 3)], 0.0);
    const double height = random(0.02, 0.08);
    const Vector3d item(random(-1.0, -0.1), random(-0.09, 0.09), -0.55 + height);
    const auto pick = planner.planPick(s, t, item, belt, random(-1.5, 1.5), 0.05, false);
    ASSERT_EQ(pick.failure, Failure::None) << i << ": " << item.transpose();
    expectWithinLimits(pick.motion, 0.0, 0.0, 0.0);
    const auto place = planner.planPlace(
      pick.motion.sample(pick.leave), pick.leave, {0.105, 0.235, -0.545 + height}, 0.0, 0.05, 0.3);
    ASSERT_EQ(place.failure, Failure::None) << i;
    t = place.leave + random(0.0, 0.05);
    s = place.motion.sample(t);
  }
}

TEST(Belt, InterpolatesAndPredicts)
{
  Belt b;
  EXPECT_FALSE(b.ready(0.0, 0.1));
  for (int i = 0; i <= 10; ++i) {b.add(i * 0.1, 0.05 * i, 0.5);}
  EXPECT_NEAR(*b.travel(0.25, 0.75), 0.25, 1e-12);
  EXPECT_NEAR(*b.travel(0.5, 1.2), 0.35, 1e-12);
  EXPECT_FALSE(b.travel(-1.0, 1.0));
  EXPECT_TRUE(b.ready(1.05, 0.1));
  EXPECT_FALSE(b.ready(2.0, 0.1));
}
