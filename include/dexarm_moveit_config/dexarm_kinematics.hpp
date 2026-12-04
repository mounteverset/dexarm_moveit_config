#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

namespace dexarm_kinematics
{

struct Geometry
{
  // Origin of B_Rot-In_1 in B_Rot frame
  double sh_x = 0.0;
  double sh_y = -0.02;
  double sh_z = 0.13;

  // Origin of In_1-Join in In_1 frame
  double v1_x = 0.0;
  double v1_y = -0.0112;
  double v1_z = 0.15;

  // Origin of Join-In_2 in Join frame
  double el_x = 0.0;
  double el_y = -0.0003;
  double el_z = -0.0003;

  // Origin of In_2-EE in In_2 frame
  double v2_x = 0.0;
  double v2_y = -0.138;
  double v2_z = -0.058;

  // Optional fixed offset from EE to tip link in EE frame (which stays aligned with B_Rot)
  double tip_x = 0.0;
  double tip_y = 0.0;
  double tip_z = 0.0;

  // Optional fixed base offset of `bases` joint in base frame
  double base_x = 0.0;
  double base_y = 0.0;
  double base_z = 0.0;

  // Active joint limits [bases, B_Rot-In_1, Join-In_2]
  std::array<double, 3> lower{-1.91986, -0.36, -0.60};
  std::array<double, 3> upper{1.91986, 1.50, 1.20};

  // Coupled 4-bar parallelogram interior elbow angle bounds (rad)
  double elbow_min_angle = 35.0 * std::numbers::pi / 180.0;
  double elbow_max_angle = 155.0 * std::numbers::pi / 180.0;

  // Minimum allowable tip height above base frame (m) to prevent desk collisions
  double min_ee_z = 0.02;
};

struct Pose3D
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;  // EE stays level (roll=0, pitch=0) with yaw = q0
};

inline double wrap_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline double lower_arm_zero_angle(const Geometry & g)
{
  return std::atan2(g.v1_z, -g.v1_y);
}

inline double upper_arm_zero_angle(const Geometry & g)
{
  return std::atan2(g.v2_z, -g.v2_y);
}

inline double interior_elbow_angle(const Geometry & g, double q1, double q2)
{
  const double theta1 = lower_arm_zero_angle(g) - q1;
  const double theta2 = upper_arm_zero_angle(g) - q2;
  return std::numbers::pi - (theta1 - theta2);
}

inline bool within_coupled_limits(
  const Geometry & g, const std::array<double, 3> & q, double margin = 0.0)
{
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(q[i]) || q[i] < g.lower[i] - margin || q[i] > g.upper[i] + margin) {
      return false;
    }
  }
  const double gamma = interior_elbow_angle(g, q[1], q[2]);
  if (!std::isfinite(gamma) || gamma < g.elbow_min_angle - margin ||
    gamma > g.elbow_max_angle + margin)
  {
    return false;
  }
  return true;
}

inline Pose3D forward_kinematics(const Geometry & g, const std::array<double, 3> & q)
{
  const double c1 = std::cos(q[1]);
  const double s1 = std::sin(q[1]);
  const double dy1 = g.v1_y * c1 - g.v1_z * s1;
  const double dz1 = g.v1_y * s1 + g.v1_z * c1;

  const double c2 = std::cos(q[2]);
  const double s2 = std::sin(q[2]);
  const double dy2 = g.v2_y * c2 - g.v2_z * s2;
  const double dz2 = g.v2_y * s2 + g.v2_z * c2;

  const double x_rot = g.sh_x + g.v1_x + g.el_x + g.v2_x + g.tip_x;
  const double y_rot = g.sh_y + g.el_y + g.tip_y + dy1 + dy2;
  const double z_rot = g.sh_z + g.el_z + g.tip_z + dz1 + dz2;

  const double c0 = std::cos(q[0]);
  const double s0 = std::sin(q[0]);
  Pose3D pose;
  pose.x = g.base_x + x_rot * c0 - y_rot * s0;
  pose.y = g.base_y + x_rot * s0 + y_rot * c0;
  pose.z = g.base_z + z_rot;
  pose.yaw = q[0];
  return pose;
}

inline std::optional<std::array<double, 3>> inverse_kinematics(
  const Geometry & g, double x, double y, double z, double seed_q0 = 0.0)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return std::nullopt;
  }
  const double px = x - g.base_x;
  const double py = y - g.base_y;
  const double pz = z - g.base_z;
  if (pz < g.min_ee_z) {
    return std::nullopt;
  }

  const double x_rot = g.sh_x + g.v1_x + g.el_x + g.v2_x + g.tip_x;
  const double r_sq = px * px + py * py;
  if (r_sq + 1e-12 < x_rot * x_rot) {
    return std::nullopt;
  }
  // DexArm extends forward along -Y in B_Rot, so y_rot = -u < 0.
  const double u = std::sqrt(std::max(0.0, r_sq - x_rot * x_rot));
  const double y_rot = -u;

  double q0 = seed_q0;
  if (r_sq > 1e-12) {
    // px = x_rot * cos(q0) - y_rot * sin(q0), py = x_rot * sin(q0) + y_rot * cos(q0)
    const double s0 = (py * x_rot - px * y_rot) / r_sq;
    const double c0 = (px * x_rot + py * y_rot) / r_sq;
    q0 = std::atan2(s0, c0);
  } else {
    q0 = std::clamp(seed_q0, g.lower[0], g.upper[0]);
  }

  const double u0 = -(g.sh_y + g.el_y + g.tip_y);
  const double w0 = g.sh_z + g.el_z + g.tip_z;
  const double du = u - u0;
  const double dw = pz - w0;
  const double d = std::hypot(du, dw);

  const double l1 = std::hypot(-g.v1_y, g.v1_z);
  const double l2 = std::hypot(-g.v2_y, g.v2_z);
  if (d < 1e-9 || d < std::abs(l1 - l2) - 1e-9 || d > l1 + l2 + 1e-9) {
    return std::nullopt;
  }

  const double cos_beta = std::clamp((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d), -1.0, 1.0);
  const double beta = std::acos(cos_beta);
  const double phi = std::atan2(dw, du);

  // Unique parallelogram branch: elbow above/behind the shoulder-to-EE chord.
  const double theta1 = phi + beta;
  const double ue = l1 * std::cos(theta1);
  const double we = l1 * std::sin(theta1);
  const double theta2 = std::atan2(dw - we, du - ue);

  const double q1 = wrap_angle(lower_arm_zero_angle(g) - theta1);
  const double q2 = wrap_angle(upper_arm_zero_angle(g) - theta2);

  const std::array<double, 3> solution{q0, q1, q2};
  if (!within_coupled_limits(g, solution, 1e-9)) {
    return std::nullopt;
  }
  return solution;
}

}  // namespace dexarm_kinematics
