// Is the closed delta chain solved stably at a 1 kHz physics step?
// Drives the three arms along a fast path and measures how far the loop comes apart.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <gz/math/Pose3.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "delta_motion/kinematics.hpp"

using delta_motion::Angles;
using Eigen::Vector3d;

namespace
{
constexpr double kStep = 0.001;

std::string world(double payload)
{
  std::ifstream file(SDF_FILE);
  std::stringstream sdf;
  sdf << file.rdbuf();
  std::string model = sdf.str();
  model = model.substr(model.find("<model"));
  model = model.substr(0, model.rfind("</sdf>"));
  for (auto a = model.find("<visual"); a != std::string::npos; a = model.find("<visual")) {
    model.erase(a, model.find("</visual>") + 9 - a);
  }
  const auto tool = model.find("<mass>", model.find("<link name=\"tool_link\"")) + 6;
  model.replace(tool, model.find('<', tool) - tool,
    std::to_string(std::stod(model.substr(tool)) + payload));
  if (const char * value = std::getenv("LOOP_ERROR_REDUCTION")) {  // for tuning by hand
    const std::string tag = "<error_reduction>";
    const auto a = model.find(tag) + tag.size();
    model.replace(a, model.find('<', a) - a, value);
  }
  return "<sdf version='1.11'><world name='w'>"
         "<physics name='p' type='dart'><max_step_size>0.001</max_step_size>"
         "<real_time_factor>0</real_time_factor></physics>"
         "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>" +
         model + "</world></sdf>";
}

double blend(double u)  // minimum jerk 0 -> 1
{
  u = std::clamp(u, 0.0, 1.0);
  return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

// Cup tip path: hold, circle at 1.6 m/s, 305 mm shuttles peaking at 50 m/s2, hold.
constexpr double kEnd = 9.0;
Vector3d path(double t)
{
  const Vector3d start(0.0, 0.0, -0.40);
  const Vector3d a(-0.1525, 0.0, -0.50);
  const Vector3d b(0.1525, 0.0, -0.50);
  if (t < 2.0) {return start + (Vector3d(0.25, 0, -0.42) - start) * blend(t - 1.0);}
  if (t < 4.0) {
    const double s = 2.0 * M_PI * 2.0 * blend((t - 2.0) / 2.0);
    return {0.25 * std::cos(s), 0.25 * std::sin(s), -0.42};
  }
  if (t < 5.0) {return Vector3d(0.25, 0, -0.42) + (a - Vector3d(0.25, 0, -0.42)) * blend(t - 4.0);}
  if (t < 7.0) {
    constexpr double move = 0.1877;  // s, peak acceleration 5.77 * 0.305 / T^2 = 50 m/s2
    const int n = static_cast<int>((t - 5.0) / 0.25);
    const double s = blend((t - 5.0 - 0.25 * n) / move);
    return n % 2 == 0 ? Vector3d(a + (b - a) * s) : Vector3d(b + (a - b) * s);
  }
  return a;
}
}  // namespace

class ClosedChain : public ::testing::TestWithParam<double> {};

TEST_P(ClosedChain, StaysClosedAndSmooth)
{
  const delta_motion::Kinematics kin(delta_motion::loadGeometry(GEOMETRY_FILE));
  const auto & g = kin.geometry();
  gz::common::Console::SetVerbosity(2);
  gz::sim::ServerConfig config;
  config.SetSdfString(world(GetParam()));
  gz::sim::TestFixture fixture(config);

  std::vector<gz::sim::Joint> arms;
  gz::sim::Joint tool;
  gz::sim::Link effector;
  std::vector<gz::sim::Link> rods, uppers;
  const auto reference = [&](double t) {
      if (t >= 1.0) {return *kin.inverse(path(t));}
      return Angles(*kin.inverse(path(1.0)) * blend(t));
    };
  double t = 0.0, gap = 0.0, tilt = 0.0, fk = 0.0, track = 0.0, hold_max = 0.0;
  double landing = 0.0;  // tip error 10 ms after each fast shuttle ends
  double spin = 0.0;  // rod turn about its own axis while the arms hold still
  std::vector<gz::math::Quaterniond> hold_rot;
  bool finite = true;
  Vector3d hold_ref;

  fixture.OnConfigure([&](const gz::sim::Entity & w, const auto &, auto & ecm, auto &) {
      const gz::sim::Model model(gz::sim::World(w).ModelByName(ecm, "delta"));
      for (int i = 1; i <= 3; ++i) {
        const auto n = std::to_string(i);
        arms.emplace_back(model.JointByName(ecm, "arm_" + n + "_joint"));
        arms.back().EnablePositionCheck(ecm);
        uppers.emplace_back(model.LinkByName(ecm, "arm_" + n));
        for (const char * side : {"a", "b"}) {
          rods.emplace_back(model.LinkByName(ecm, "rod_" + n + side));
        }
      }
      tool = gz::sim::Joint(model.JointByName(ecm, "tool_joint"));
      effector = gz::sim::Link(model.LinkByName(ecm, "effector"));
    });
  fixture.OnPreUpdate([&](const gz::sim::UpdateInfo &, auto & ecm) {
      const Angles now = reference(t);
      const Angles next = reference(t + kStep);
      for (std::size_t i = 0; i < 3; ++i) {
        const auto k = static_cast<Eigen::Index>(i);
        const auto q = arms[i].Position(ecm);
        const double error = q && !q->empty() ? now[k] - q->front() : 0.0;
        arms[i].SetVelocity(ecm, {(next[k] - now[k]) / kStep + 100.0 * error});
      }
      tool.SetVelocity(ecm, {0.0});
    });
  fixture.OnPostUpdate([&](const gz::sim::UpdateInfo & info, const auto & ecm) {
      t = std::chrono::duration<double>(info.simTime).count();
      const auto pose = gz::sim::worldPose(effector.Entity(), ecm);
      finite = finite && pose.IsFinite();
      Angles q;
      for (std::size_t i = 0; i < 3; ++i) {
        const auto p = arms[i].Position(ecm);
        if (!p || p->empty()) {return;}
        q[static_cast<Eigen::Index>(i)] = p->front();
        const auto upper = gz::sim::worldPose(uppers[i].Entity(), ecm);
        const double az = g.azimuth[i];
        for (int side : {0, 1}) {
          const double y = (side == 0 ? 0.5 : -0.5) * g.rod_spacing;
          const auto rod = gz::sim::worldPose(rods[2 * i + side].Entity(), ecm);
          const auto elbow = upper.CoordPositionAdd({g.upper_arm, y, 0});
          const auto wrist = pose.CoordPositionAdd(
            {g.effector_radius * std::cos(az) - y * std::sin(az),
              g.effector_radius * std::sin(az) + y * std::cos(az), 0});
          gap = std::max({gap, elbow.Distance(rod.Pos()),
              wrist.Distance(rod.CoordPositionAdd({0, 0, -g.forearm}))});
        }
      }
      const Vector3d tip(pose.X(), pose.Y(), pose.Z() - g.tool_length);
      tilt = std::max(tilt, std::acos(std::clamp(pose.Rot().ZAxis().Z(), -1.0, 1.0)));
      const auto expected = kin.forward(q);
      fk = std::max(fk, expected ? (*expected - tip).norm() : 1.0);
      if (t > 1.0) {track = std::max(track, (path(t) - tip).norm());}
      const double phase = std::fmod(t - 5.0, 0.25);
      if (t > 5.0 && t < 7.0 && phase > 0.198) {
        landing = std::max(landing, (path(t) - tip).norm());
      }
      if (std::abs(t - 8.0) < kStep / 2) {hold_ref = tip;}
      if (hold_rot.empty() && t > 8.0) {
        for (const auto & r : rods) {hold_rot.push_back(gz::sim::worldPose(r.Entity(), ecm).Rot());}
      }
      for (std::size_t i = 0; i < hold_rot.size(); ++i) {
        const auto turn = hold_rot[i].Inverse() * gz::sim::worldPose(rods[i].Entity(), ecm).Rot();
        spin = std::max(spin, 2.0 * std::acos(std::min(1.0, std::abs(turn.W()))));
      }
      if (t > 8.0) {hold_max = std::max(hold_max, (tip - hold_ref).norm());}
    });
  fixture.Finalize();

  const auto begin = std::chrono::steady_clock::now();
  fixture.Server()->Run(true, static_cast<uint64_t>(kEnd / kStep), false);
  const double wall =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  std::cout << "payload " << GetParam() << " kg\n"
            << "simulated " << t << " s in " << wall << " s\n"
            << "largest joint gap      " << gap * 1e3 << " mm\n"
            << "effector vs FK         " << fk * 1e3 << " mm\n"
            << "effector tilt          " << tilt * 180.0 / M_PI << " deg\n"
            << "path tracking error    " << track * 1e3 << " mm\n"
            << "error after a fast move " << landing * 1e3 << " mm\n"
            << "movement while holding " << hold_max * 1e3 << " mm\n"
            << "rod turn while holding " << spin * 180.0 / M_PI << " deg\n";
  ASSERT_NEAR(t, kEnd, 2 * kStep);
  EXPECT_TRUE(finite);
  EXPECT_LT(gap, 0.5e-3);
  EXPECT_LT(fk, 0.5e-3);
  EXPECT_LT(tilt, 0.5 * M_PI / 180.0);
  EXPECT_LT(landing, 0.05e-3);
  EXPECT_LT(hold_max, 0.05e-3);
  EXPECT_LT(spin, 1.0 * M_PI / 180.0);
}

INSTANTIATE_TEST_SUITE_P(Payload, ClosedChain, ::testing::Values(0.0, 1.0));
