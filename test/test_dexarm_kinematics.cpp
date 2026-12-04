#include "dexarm_moveit_config/dexarm_kinematics.hpp"

#include <cmath>
#include <numbers>
#include <random>

#include <gtest/gtest.h>

using dexarm_kinematics::Geometry;
using dexarm_kinematics::forward_kinematics;
using dexarm_kinematics::interior_elbow_angle;
using dexarm_kinematics::inverse_kinematics;

TEST(DexArmKinematics, RoundTripAcrossWorkspace)
{
  const Geometry g{};
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> d0(g.lower[0] + 0.01, g.upper[0] - 0.01);
  std::uniform_real_distribution<double> d1(g.lower[1] + 0.01, g.upper[1] - 0.01);
  std::uniform_real_distribution<double> d2(g.lower[2] + 0.01, g.upper[2] - 0.01);

  int tested = 0;
  for (int i = 0; i < 2000; ++i) {
    const std::array<double, 3> q{d0(rng), d1(rng), d2(rng)};
    const double gamma = interior_elbow_angle(g, q[1], q[2]);
    if (gamma < g.elbow_min_angle + 1e-3 || gamma > g.elbow_max_angle - 1e-3) {
      continue;
    }
    const auto pose = forward_kinematics(g, q);
    if (pose.z < g.min_ee_z + 1e-3 || std::hypot(pose.x, pose.y) < 0.01) {
      continue;
    }
    const auto solved = inverse_kinematics(g, pose.x, pose.y, pose.z);
    ASSERT_TRUE(solved.has_value());
    EXPECT_NEAR((*solved)[0], q[0], 1e-9);
    EXPECT_NEAR((*solved)[1], q[1], 1e-9);
    EXPECT_NEAR((*solved)[2], q[2], 1e-9);
    ++tested;
  }
  EXPECT_GT(tested, 500);
}

TEST(DexArmKinematics, RejectsUnreachableAndUnsafePoses)
{
  const Geometry g{};
  // Out of reach
  EXPECT_FALSE(inverse_kinematics(g, 0.0, -0.50, 0.20).has_value());
  // Below table floor (min_ee_z = 0.02)
  EXPECT_FALSE(inverse_kinematics(g, 0.0, -0.20, 0.005).has_value());
  // Folded elbow (< 35 deg): (q1=0.0, q2=1.2) -> elbow_angle ~ 2.7 deg
  const auto folded = forward_kinematics(g, {0.0, 0.0, 1.2});
  EXPECT_FALSE(inverse_kinematics(g, folded.x, folded.y, folded.z).has_value());
  // Hyperextended elbow (> 155 deg): (q1=1.50, q2=-0.60) -> elbow_angle ~ 192 deg
  const auto hyper = forward_kinematics(g, {0.0, 1.50, -0.60});
  EXPECT_FALSE(inverse_kinematics(g, hyper.x, hyper.y, hyper.z).has_value());
  // Calibration M889 back-stop pose (q1=-0.3405, q2=-0.5654) is valid and solvable
  const auto cal_pose = forward_kinematics(g, {0.0, -0.34051655, -0.56542597});
  const auto cal_sol = inverse_kinematics(g, cal_pose.x, cal_pose.y, cal_pose.z);
  ASSERT_TRUE(cal_sol.has_value());
  EXPECT_NEAR((*cal_sol)[1], -0.34051655, 1e-6);
  EXPECT_NEAR((*cal_sol)[2], -0.56542597, 1e-6);
}
