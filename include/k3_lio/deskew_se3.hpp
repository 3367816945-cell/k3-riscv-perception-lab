#pragma once

// Exact SE(3) rigid-body point-cloud undistortion (FAST-LIO2 kinematics)
// with explicit LiDAR-IMU lever-arm extrinsic compensation.
//
// Convention:
//   p_I = R_lidar_to_imu * p_L + t_lidar_in_imu
//   When manufacturer datasheets give IMU position in LiDAR frame (t_imu_in_lidar)
//   and R_imu_to_lidar, use extrinsic_from_imu_in_lidar() which computes:
//     R_lidar_to_imu = R_imu_to_lidar^T
//     t_lidar_in_imu = -R_lidar_to_imu * t_imu_in_lidar
//
// Undistortion equation from measurement time t_j to reference time t_ref:
//   p_L(t_ref) = R_IL^T * ( R_ref^T * ( R(t_j) * (R_IL * p_L(t_j) + t_IL)
//                                       + p(t_j) - p_ref ) - t_IL )

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "k3_lio/math_types.hpp"

namespace k3_lio {

struct LidarImuExtrinsic {
  Mat3 R_lidar_to_imu{identity3()};
  Vec3 t_lidar_in_imu{};
};

inline LidarImuExtrinsic extrinsic_from_imu_in_lidar(
    const Mat3& R_imu_to_lidar, const Vec3& t_imu_in_lidar) {
  LidarImuExtrinsic ext;
  ext.R_lidar_to_imu = transpose(R_imu_to_lidar);
  ext.t_lidar_in_imu = scale(mat3_vec(ext.R_lidar_to_imu, t_imu_in_lidar), -1.0);
  return ext;
}

struct Se3PoseSample {
  std::uint64_t timestamp_ns{0};
  Quaternion R{};
  Vec3 p{};
  Vec3 v{};
  Vec3 a_world{};
  Vec3 omega_body{};
};

// Propagates SE(3) IMU trajectory across [t_start_ns, t_end_ns] using midpoint
// integration of gyro and specific force, storing every IMU knot for quadratic
// point-wise interpolation.
inline void propagate_imu_trajectory_se3(
    std::uint64_t t_start_ns, std::uint64_t t_end_ns,
    const Quaternion& R0, const Vec3& p0, const Vec3& v0,
    const Vec3& bg, const Vec3& ba, const Vec3& g_world, double accel_scale,
    const std::vector<ImuSample>& imu_samples,
    std::vector<Se3PoseSample>& out_traj,
    const Vec3& lever_arm_imu_in_lidar = {}) {
  out_traj.clear();
  if (t_end_ns <= t_start_ns) {
    out_traj.push_back({t_start_ns, R0, p0, v0, Vec3{}, Vec3{}});
    return;
  }

  auto it = std::lower_bound(
      imu_samples.begin(), imu_samples.end(), t_start_ns,
      [](const ImuSample& s, std::uint64_t v) { return s.timestamp_ns < v; });
  if (it != imu_samples.begin()) --it;

  Quaternion R = R0;
  Vec3 p = p0;
  Vec3 v = v0;
  std::uint64_t prev_t = t_start_ns;
  Vec3 prev_g = (it != imu_samples.end()) ? it->gyro : bg;
  Vec3 prev_a = (it != imu_samples.end()) ? scale(it->accel, accel_scale)
                                          : scale(g_world, -1.0);

  const Vec3 init_omega = subtract(prev_g, bg);
  const Vec3 init_acc = add(rotate(R, subtract(prev_a, ba)), g_world);
  out_traj.push_back({t_start_ns, R, p, v, init_acc, init_omega});

  for (; it != imu_samples.end() && it->timestamp_ns <= t_end_ns; ++it) {
    if (it->timestamp_ns <= prev_t) {
      prev_g = it->gyro;
      prev_a = scale(it->accel, accel_scale);
      continue;
    }
    const double dt = static_cast<double>(it->timestamp_ns - prev_t) * 1.0e-9;
    if (dt > 0.0 && dt < 0.1) {
      const Vec3 curr_g = it->gyro;
      const Vec3 curr_a = scale(it->accel, accel_scale);
      const Vec3 omega = subtract(scale(add(prev_g, curr_g), 0.5), bg);
      const Quaternion R_next =
          normalized(multiply(R, rotation_from_vector(scale(omega, dt))));
      const Vec3 centripetal = cross(omega, cross(omega, lever_arm_imu_in_lidar));
      const Vec3 a0 = rotate(R, subtract(subtract(prev_a, ba), centripetal));
      const Vec3 a1 = rotate(R_next, subtract(subtract(curr_a, ba), centripetal));
      const Vec3 a_world = add(scale(add(a0, a1), 0.5), g_world);

      // Update knot's forward segment acceleration & omega so interpolation
      // on [prev_t, curr_t] matches the exact integration step.
      out_traj.back().a_world = a_world;
      out_traj.back().omega_body = omega;

      p = add(p, add(scale(v, dt), scale(a_world, 0.5 * dt * dt)));
      v = add(v, scale(a_world, dt));
      R = R_next;
      out_traj.push_back({it->timestamp_ns, R, p, v, a_world, omega});
      prev_g = curr_g;
      prev_a = curr_a;
      prev_t = it->timestamp_ns;
    }
  }

  if (t_end_ns > prev_t) {
    const double dt = static_cast<double>(t_end_ns - prev_t) * 1.0e-9;
    if (dt > 0.0 && dt < 0.1) {
      const Vec3 omega = subtract(prev_g, bg);
      const Quaternion R_next =
          normalized(multiply(R, rotation_from_vector(scale(omega, dt))));
      const Vec3 a_world = add(rotate(R, subtract(prev_a, ba)), g_world);
      out_traj.back().a_world = a_world;
      out_traj.back().omega_body = omega;
      p = add(p, add(scale(v, dt), scale(a_world, 0.5 * dt * dt)));
      v = add(v, scale(a_world, dt));
      R = R_next;
      out_traj.push_back({t_end_ns, R, p, v, a_world, omega});
    }
  }
}

// Evaluates interpolated IMU pose (R_j, p_j) at arbitrary timestamp pt_ts_ns
// from the propagated SE(3) trajectory knots.
inline void interpolate_se3_pose(const std::vector<Se3PoseSample>& traj,
                                 std::uint64_t pt_ts_ns,
                                 Quaternion& out_R, Vec3& out_p) {
  if (traj.empty()) {
    out_R = {};
    out_p = {};
    return;
  }
  if (pt_ts_ns <= traj.front().timestamp_ns) {
    out_R = traj.front().R;
    out_p = traj.front().p;
    return;
  }
  if (pt_ts_ns >= traj.back().timestamp_ns) {
    out_R = traj.back().R;
    out_p = traj.back().p;
    return;
  }
  auto it = std::upper_bound(
      traj.begin(), traj.end(), pt_ts_ns,
      [](std::uint64_t t, const Se3PoseSample& s) { return t < s.timestamp_ns; });
  const Se3PoseSample& head = *(it - 1);
  const double dt = static_cast<double>(pt_ts_ns - head.timestamp_ns) * 1.0e-9;
  out_R = normalized(
      multiply(head.R, rotation_from_vector(scale(head.omega_body, dt))));
  out_p = add(head.p,
              add(scale(head.v, dt), scale(head.a_world, 0.5 * dt * dt)));
}

// Undistorts a single point measured in LiDAR frame at pt_ts_ns into the
// LiDAR frame at reference pose (R_ref, p_ref), with exact lever-arm handling.
inline Vec3 deskew_point_se3(const Vec3& p_lidar, std::uint64_t pt_ts_ns,
                             const std::vector<Se3PoseSample>& traj,
                             const Quaternion& R_ref, const Vec3& p_ref,
                             const LidarImuExtrinsic& ext) {
  Quaternion R_j{};
  Vec3 p_j{};
  interpolate_se3_pose(traj, pt_ts_ns, R_j, p_j);

  const Mat3 R_IL = ext.R_lidar_to_imu;
  const Mat3 R_LI = transpose(R_IL);
  const Vec3 p_in_imu_j = add(mat3_vec(R_IL, p_lidar), ext.t_lidar_in_imu);
  const Vec3 p_world = add(rotate(R_j, p_in_imu_j), p_j);
  const Vec3 p_in_imu_ref = rotate(conjugate(R_ref), subtract(p_world, p_ref));
  return mat3_vec(R_LI, subtract(p_in_imu_ref, ext.t_lidar_in_imu));
}

}  // namespace k3_lio
