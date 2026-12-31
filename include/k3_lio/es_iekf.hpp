#pragma once

// Zero-dependency 18-DoF Error-State Iterated Extended Kalman Filter (ES-IEKF)
// State: [0..2] rot (world), [3..5] pos, [6..8] vel,
//        [9..11] bg, [12..14] ba, [15..17] g

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "k3_lio/math_types.hpp"

namespace k3_lio {

class LioIekf {
 public:
  void initialize(const std::vector<ImuSample>& imu_samples,
                  double static_window_s, double default_accel_scale,
                  bool align_gravity = false, bool enable_zupt = false) {
    align_gravity_ = align_gravity;
    zupt_enabled_ = enable_zupt;
    zupt_triggers_ = 0U;
    R_ = {};
    p_ = {};
    v_ = {};
    ba_ = {};
    bg_ = {};
    g_ = {0.0, 0.0, -9.80665};
    g_mag_ = 9.80665;
    if (!imu_samples.empty()) {
      const std::uint64_t t0 = imu_samples.front().timestamp_ns;
      const std::uint64_t t_end =
          t0 + static_cast<std::uint64_t>(std::max(static_window_s, 0.2) * 1.0e9);
      Vec3 g_sum{};
      Vec3 a_sum{};
      std::size_t count = 0;
      for (const auto& s : imu_samples) {
        if (s.timestamp_ns > t_end && count >= 10U) break;
        g_sum = add(g_sum, s.gyro);
        a_sum = add(a_sum, s.accel);
        ++count;
      }
      if (count > 0U) {
        bg_ = scale(g_sum, 1.0 / static_cast<double>(count));
        const Vec3 a_mean = scale(a_sum, 1.0 / static_cast<double>(count));
        const double an = norm(a_mean);
        if (an > 0.1) {
          accel_scale_ = (an < 3.0) ? default_accel_scale : 1.0;
          g_mag_ = an * accel_scale_;
          if (align_gravity_) {
            // Rotate measured body-up vector u_body onto world +Z (0, 0, 1)
            // using minimal-arc roll/pitch rotation (yaw stays 0).
            const Vec3 u_body = scale(a_mean, 1.0 / an);
            const Vec3 z_world{0.0, 0.0, 1.0};
            const double c = std::clamp(dot(u_body, z_world), -1.0, 1.0);
            if (c < -0.999999) {
              R_ = {0.0, 1.0, 0.0, 0.0};  // 180 deg about X
            } else {
              const Vec3 axis = cross(u_body, z_world);
              R_ = normalized({1.0 + c, axis.x, axis.y, axis.z});
            }
            g_ = {0.0, 0.0, -g_mag_};
          } else {
            g_ = scale(a_mean, -accel_scale_);
          }
        }
      }
    }
    P_ = {};
    for (std::size_t i = 0; i < 3; ++i) {
      P_[i][i] = 1.0e-5;
      P_[3 + i][3 + i] = 1.0e-5;
      P_[6 + i][6 + i] = 1.0e-4;
      P_[9 + i][9 + i] = 1.0e-5;
      P_[12 + i][12 + i] = 1.0e-3;
      P_[15 + i][15 + i] = 1.0e-3;
    }
    initialized_ = true;
  }

  Pose initial_pose() const { return {R_, p_}; }
  Vec3 velocity() const { return v_; }
  Vec3 gravity() const { return g_; }
  Vec3 gyro_bias() const { return bg_; }
  Vec3 accel_bias() const { return ba_; }
  double accel_scale() const { return accel_scale_; }
  std::size_t zupt_triggers() const { return zupt_triggers_; }
  bool is_stationary() const { return is_stationary_; }
  void set_lever_arm(const Vec3& t_imu_in_lidar) { lever_arm_ = t_imu_in_lidar; }
  Vec3 lever_arm() const { return lever_arm_; }
  void set_velocity_for_test(const Vec3& v) { v_ = v; }

  Pose propagate(std::uint64_t from_ns, std::uint64_t to_ns,
                 const std::vector<ImuSample>& imu_samples) {
    if (!initialized_ || to_ns <= from_ns) return {R_, p_};
    const Quaternion R_before = R_;
    const Vec3 p_before = p_;
    auto it = std::lower_bound(
        imu_samples.begin(), imu_samples.end(), from_ns,
        [](const ImuSample& s, std::uint64_t v) { return s.timestamp_ns < v; });
    if (it != imu_samples.begin()) --it;
    std::uint64_t prev_t = from_ns;
    Vec3 prev_g = (it != imu_samples.end()) ? it->gyro : bg_;
    Vec3 prev_a = (it != imu_samples.end()) ? scale(it->accel, accel_scale_)
                                            : scale(g_, -1.0);
    double max_gyro_norm = 0.0;
    double max_acc_dev = 0.0;
    std::size_t imu_steps = 0U;
    for (; it != imu_samples.end() && it->timestamp_ns <= to_ns; ++it) {
      if (it->timestamp_ns <= prev_t) {
        prev_g = it->gyro;
        prev_a = scale(it->accel, accel_scale_);
        continue;
      }
      const double dt = static_cast<double>(it->timestamp_ns - prev_t) * 1.0e-9;
      if (dt > 0.0 && dt < 0.1) {
        const Vec3 curr_g = it->gyro;
        const Vec3 curr_a = scale(it->accel, accel_scale_);
        const Vec3 omega = subtract(scale(add(prev_g, curr_g), 0.5), bg_);
        max_gyro_norm = std::max(max_gyro_norm, norm(omega));
        max_acc_dev = std::max(
            max_acc_dev, std::abs(norm(subtract(curr_a, ba_)) - g_mag_));
        ++imu_steps;
        const Quaternion R_next =
            normalized(multiply(R_, rotation_from_vector(scale(omega, dt))));
        // Subtract centripetal acceleration w x (w x r) to express specific
        // force at the LiDAR optical center L when IMU sits at r = t_imu_in_lidar.
        const Vec3 centripetal = cross(omega, cross(omega, lever_arm_));
        const Vec3 a0 = rotate(R_, subtract(subtract(prev_a, ba_), centripetal));
        const Vec3 a1 = rotate(R_next, subtract(subtract(curr_a, ba_), centripetal));
        const Vec3 acc_w = add(scale(add(a0, a1), 0.5), g_);
        p_ = add(p_, add(scale(v_, dt), scale(acc_w, 0.5 * dt * dt)));
        v_ = add(v_, scale(acc_w, dt));
        propagate_covariance(R_, subtract(scale(add(prev_a, curr_a), 0.5), ba_),
                             dt);
        R_ = R_next;
        prev_g = curr_g;
        prev_a = curr_a;
      }
      prev_t = it->timestamp_ns;
    }
    // Zero-Velocity & Zero-Displacement Update (ZUPT): when IMU confirms
    // physical standstill, zero velocity and hold pose at pre-step anchor
    // so residual accelerometer/LiDAR noise cannot cause standstill creep.
    is_stationary_ = false;
    if (zupt_enabled_ && imu_steps >= 5U && max_gyro_norm < 0.03 &&
        max_acc_dev < 0.25) {
      apply_zupt(0.015);
      R_ = R_before;
      p_ = p_before;
      v_ = {};
      ++zupt_triggers_;
      is_stationary_ = true;
    }
    pred_R_ = R_;
    pred_p_ = p_;
    std::array<std::array<double, 6>, 6> p66{};
    for (std::size_t r = 0; r < 6; ++r) {
      for (std::size_t c = 0; c < 6; ++c) p66[r][c] = P_[r][c];
      p66[r][r] += 1.0e-9;
    }
    has_prior_ = invert6x6(p66, p66_inv_);
    return {R_, p_};
  }

  void add_prior_to_system(
      const Pose& pose,
      std::array<std::array<double, 6>, 6>& hessian,
      std::array<double, 6>& gradient) const {
    if (!has_prior_) return;
    const Vec3 er =
        vector_from_rotation(multiply(pose.rotation, conjugate(pred_R_)));
    const Vec3 ep = subtract(pose.translation, pred_p_);
    const double err[6] = {er.x, er.y, er.z, ep.x, ep.y, ep.z};
    for (std::size_t r = 0; r < 6; ++r) {
      for (std::size_t c = 0; c < 6; ++c) {
        hessian[r][c] += p66_inv_[r][c];
        gradient[r] += p66_inv_[r][c] * err[c];
      }
      if (is_stationary_) {
        // Standstill zero-motion prior (sigma = 1 mm / 1 mrad) applied ONLY
        // to the ICP pose solve, keeping P_[0:6,0:6] consistent in finish_update().
        constexpr double kStaticInfo = 1.0e6;
        hessian[r][r] += kStaticInfo;
        gradient[r] += kStaticInfo * err[r];
      }
    }
  }

  void finish_update(const Pose& converged_pose,
                     const std::array<std::array<double, 6>, 6>& h_lidar) {
    if (!has_prior_) {
      R_ = converged_pose.rotation;
      p_ = converged_pose.translation;
      return;
    }
    const Vec3 er = vector_from_rotation(
        multiply(converged_pose.rotation, conjugate(pred_R_)));
    const Vec3 ep = subtract(converged_pose.translation, pred_p_);
    const double dx6[6] = {er.x, er.y, er.z, ep.x, ep.y, ep.z};

    double alpha[6]{};
    for (std::size_t r = 0; r < 6; ++r) {
      for (std::size_t c = 0; c < 6; ++c) alpha[r] += p66_inv_[r][c] * dx6[c];
    }
    double dx18[18]{};
    for (std::size_t r = 6; r < 18; ++r) {
      for (std::size_t c = 0; c < 6; ++c) dx18[r] += P_[r][c] * alpha[c];
    }
    R_ = converged_pose.rotation;
    p_ = converged_pose.translation;
    v_ = add(v_, {dx18[6], dx18[7], dx18[8]});
    bg_ = add(bg_, {dx18[9], dx18[10], dx18[11]});
    ba_ = add(ba_, {dx18[12], dx18[13], dx18[14]});
    g_ = add(g_, {dx18[15], dx18[16], dx18[17]});

    std::array<std::array<double, 6>, 6> info_sum{};
    for (std::size_t r = 0; r < 6; ++r) {
      for (std::size_t c = 0; c < 6; ++c) {
        info_sum[r][c] = p66_inv_[r][c] + h_lidar[r][c];
      }
    }
    std::array<std::array<double, 6>, 6> M{};
    if (!invert6x6(info_sum, M)) return;

    std::array<std::array<double, 6>, 6> tmp6{};
    for (std::size_t r = 0; r < 6; ++r) {
      for (std::size_t c = 0; c < 6; ++c) {
        double s = 0.0;
        for (std::size_t k = 0; k < 6; ++k) s += p66_inv_[r][k] * M[k][c];
        tmp6[r][c] = s;
      }
    }
    std::array<std::array<double, 6>, 6> S{};
    for (std::size_t r = 0; r < 6; ++r) {
      for (std::size_t c = 0; c < 6; ++c) {
        double s = 0.0;
        for (std::size_t k = 0; k < 6; ++k) s += tmp6[r][k] * p66_inv_[k][c];
        S[r][c] = p66_inv_[r][c] - s;
      }
    }
    std::array<std::array<double, 6>, 18> PS{};
    for (std::size_t r = 0; r < 18; ++r) {
      for (std::size_t c = 0; c < 6; ++c) {
        double s = 0.0;
        for (std::size_t k = 0; k < 6; ++k) s += P_[r][k] * S[k][c];
        PS[r][c] = s;
      }
    }
    std::array<std::array<double, 18>, 18> P_new = P_;
    for (std::size_t r = 0; r < 18; ++r) {
      for (std::size_t c = r; c < 18; ++c) {
        double s = 0.0;
        for (std::size_t k = 0; k < 6; ++k) s += PS[r][k] * P_[k][c];
        const double val = P_[r][c] - s;
        P_new[r][c] = val;
        P_new[c][r] = val;
      }
    }
    for (std::size_t i = 0; i < 18; ++i) {
      if (P_new[i][i] < 1.0e-9) P_new[i][i] = 1.0e-9;
    }
    P_ = P_new;
  }

  bool initialized() const { return initialized_; }

 private:
  void apply_zupt(double sigma_v) {
    // Measurement H = [0_{3x6}, I_3, 0_{3x9}], z = 0, residual = -v_
    const double r_var = sigma_v * sigma_v;
    double s[3][3];
    for (std::size_t r = 0; r < 3; ++r) {
      for (std::size_t c = 0; c < 3; ++c) {
        s[r][c] = P_[6 + r][6 + c] + (r == c ? r_var : 0.0);
      }
    }
    const double det =
        s[0][0] * (s[1][1] * s[2][2] - s[1][2] * s[2][1]) -
        s[0][1] * (s[1][0] * s[2][2] - s[1][2] * s[2][0]) +
        s[0][2] * (s[1][0] * s[2][1] - s[1][1] * s[2][0]);
    if (std::abs(det) < 1.0e-18) return;
    const double inv_det = 1.0 / det;
    double sinv[3][3] = {
        {(s[1][1] * s[2][2] - s[1][2] * s[2][1]) * inv_det,
         (s[0][2] * s[2][1] - s[0][1] * s[2][2]) * inv_det,
         (s[0][1] * s[1][2] - s[0][2] * s[1][1]) * inv_det},
        {(s[1][2] * s[2][0] - s[1][0] * s[2][2]) * inv_det,
         (s[0][0] * s[2][2] - s[0][2] * s[2][0]) * inv_det,
         (s[0][2] * s[1][0] - s[0][0] * s[1][2]) * inv_det},
        {(s[1][0] * s[2][1] - s[1][1] * s[2][0]) * inv_det,
         (s[0][1] * s[2][0] - s[0][0] * s[2][1]) * inv_det,
         (s[0][0] * s[1][1] - s[0][1] * s[1][0]) * inv_det}};
    double K[18][3]{};
    for (std::size_t r = 0; r < 18; ++r) {
      for (std::size_t c = 0; c < 3; ++c) {
        K[r][c] = P_[r][6] * sinv[0][c] + P_[r][7] * sinv[1][c] +
                  P_[r][8] * sinv[2][c];
      }
    }
    const double res[3] = {-v_.x, -v_.y, -v_.z};
    double dx[18]{};
    for (std::size_t r = 0; r < 18; ++r) {
      dx[r] = K[r][0] * res[0] + K[r][1] * res[1] + K[r][2] * res[2];
    }
    R_ = normalized(multiply(rotation_from_vector({dx[0], dx[1], dx[2]}), R_));
    p_ = add(p_, {dx[3], dx[4], dx[5]});
    v_ = add(v_, {dx[6], dx[7], dx[8]});
    bg_ = add(bg_, {dx[9], dx[10], dx[11]});
    ba_ = add(ba_, {dx[12], dx[13], dx[14]});
    g_ = add(g_, {dx[15], dx[16], dx[17]});

    std::array<std::array<double, 18>, 18> P_new = P_;
    for (std::size_t r = 0; r < 18; ++r) {
      for (std::size_t c = r; c < 18; ++c) {
        const double sub = K[r][0] * P_[6][c] + K[r][1] * P_[7][c] +
                           K[r][2] * P_[8][c];
        const double val = P_[r][c] - sub;
        P_new[r][c] = val;
        P_new[c][r] = val;
      }
    }
    for (std::size_t i = 0; i < 18; ++i) {
      if (P_new[i][i] < 1.0e-9) P_new[i][i] = 1.0e-9;
    }
    P_ = P_new;
  }

  void propagate_covariance(const Quaternion& rot, const Vec3& a_body,
                            double dt) {
    std::array<std::array<double, 18>, 18> F{};
    for (std::size_t i = 0; i < 18; ++i) F[i][i] = 1.0;
    const Mat3 R = rotation_matrix(rot);
    const Vec3 aw = mat3_vec(R, a_body);
    for (std::size_t r = 0; r < 3; ++r) {
      for (std::size_t c = 0; c < 3; ++c) {
        F[r][9 + c] = -R.value[r][c] * dt;
        F[6 + r][12 + c] = -R.value[r][c] * dt;
      }
      F[3 + r][6 + r] = dt;
      F[6 + r][15 + r] = dt;
    }
    F[6][1] = aw.z * dt;
    F[6][2] = -aw.y * dt;
    F[7][0] = -aw.z * dt;
    F[7][2] = aw.x * dt;
    F[8][0] = aw.y * dt;
    F[8][1] = -aw.x * dt;

    std::array<std::array<double, 18>, 18> FP{};
    for (std::size_t r = 0; r < 18; ++r) {
      for (std::size_t c = 0; c < 18; ++c) {
        double s = 0.0;
        for (std::size_t k = 0; k < 18; ++k) s += F[r][k] * P_[k][c];
        FP[r][c] = s;
      }
    }
    std::array<std::array<double, 18>, 18> P_next{};
    for (std::size_t r = 0; r < 18; ++r) {
      for (std::size_t c = r; c < 18; ++c) {
        double s = 0.0;
        for (std::size_t k = 0; k < 18; ++k) s += FP[r][k] * F[c][k];
        P_next[r][c] = s;
        P_next[c][r] = s;
      }
    }
    const double q_rot = (0.005 * 0.005) * dt;
    const double q_vel = (0.08 * 0.08) * dt;
    const double q_pos = q_vel * dt * dt * 0.25;
    const double q_bg = (1.0e-4 * 1.0e-4) * dt;
    const double q_ba = (1.0e-3 * 1.0e-3) * dt;
    for (std::size_t i = 0; i < 3; ++i) {
      P_next[i][i] += q_rot;
      P_next[3 + i][3 + i] += q_pos;
      P_next[6 + i][6 + i] += q_vel;
      P_next[9 + i][9 + i] += q_bg;
      P_next[12 + i][12 + i] += q_ba;
    }
    P_ = P_next;
  }

  bool initialized_{false};
  bool has_prior_{false};
  bool align_gravity_{false};
  bool zupt_enabled_{false};
  bool is_stationary_{false};
  std::size_t zupt_triggers_{0U};
  double accel_scale_{9.80665};
  double g_mag_{9.80665};
  Quaternion R_{};
  Vec3 p_{};
  Vec3 v_{};
  Vec3 bg_{};
  Vec3 ba_{};
  Vec3 g_{0.0, 0.0, -9.80665};
  Vec3 lever_arm_{};
  Quaternion pred_R_{};
  Vec3 pred_p_{};
  std::array<std::array<double, 18>, 18> P_{};
  std::array<std::array<double, 6>, 6> p66_inv_{};
};

}  // namespace k3_lio
