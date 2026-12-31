#pragma once

// Core 3D geometry, SO(3)/SE(3) Lie helpers, voxel key primitives, and
// trig-free 3x3 symmetric Jacobi eigendecomposition for K3 LIO.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

namespace k3_lio {

constexpr double kPi = 3.14159265358979323846;

struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Mat3 {
  std::array<std::array<double, 3>, 3> value{};
};

struct Quaternion {
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Pose {
  Quaternion rotation{};
  Vec3 translation{};
};

struct ImuSample {
  std::uint64_t timestamp_ns{0};
  Vec3 gyro{};
  Vec3 accel{};
};

struct ImuCalibration {
  Mat3 r_imu_to_lidar{{{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}}};
  Vec3 t_imu_in_lidar{};
  Vec3 gyro_bias{};
  double accel_scale{9.80665};
  double time_offset_s{0.0};
  bool loaded{false};
};

struct VoxelKey {
  std::int32_t x{0};
  std::int32_t y{0};
  std::int32_t z{0};

  bool operator==(const VoxelKey& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelHash {
  std::size_t operator()(const VoxelKey& key) const {
    std::uint64_t hash = static_cast<std::uint32_t>(key.x);
    hash = hash * 0x9E3779B185EBCA87ULL ^ static_cast<std::uint32_t>(key.y);
    hash = hash * 0x9E3779B185EBCA87ULL ^ static_cast<std::uint32_t>(key.z);
    return static_cast<std::size_t>(hash ^ (hash >> 32U));
  }
};

struct TargetAggregate {
  bool valid{false};
  Vec3 mean{};
  Mat3 covariance{};
  std::uint32_t candidates{0};
  std::uint32_t selected{0};
};

inline Vec3 add(const Vec3& left, const Vec3& right) {
  return {left.x + right.x, left.y + right.y, left.z + right.z};
}

inline Vec3 subtract(const Vec3& left, const Vec3& right) {
  return {left.x - right.x, left.y - right.y, left.z - right.z};
}

inline Vec3 scale(const Vec3& value, double factor) {
  return {value.x * factor, value.y * factor, value.z * factor};
}

inline double dot(const Vec3& left, const Vec3& right) {
  return left.x * right.x + left.y * right.y + left.z * right.z;
}

inline double norm(const Vec3& value) { return std::sqrt(dot(value, value)); }

inline Vec3 cross(const Vec3& left, const Vec3& right) {
  return {left.y * right.z - left.z * right.y,
          left.z * right.x - left.x * right.z,
          left.x * right.y - left.y * right.x};
}

inline Vec3 mat3_vec(const Mat3& m, const Vec3& v) {
  return {
      m.value[0][0] * v.x + m.value[0][1] * v.y + m.value[0][2] * v.z,
      m.value[1][0] * v.x + m.value[1][1] * v.y + m.value[1][2] * v.z,
      m.value[2][0] * v.x + m.value[2][1] * v.y + m.value[2][2] * v.z,
  };
}

inline Quaternion normalized(const Quaternion& value) {
  const double magnitude =
      std::sqrt(value.w * value.w + value.x * value.x + value.y * value.y +
                value.z * value.z);
  if (magnitude <= 1.0e-12) return {};
  return {value.w / magnitude, value.x / magnitude, value.y / magnitude,
          value.z / magnitude};
}

inline Quaternion multiply(const Quaternion& left, const Quaternion& right) {
  return {
      left.w * right.w - left.x * right.x - left.y * right.y -
          left.z * right.z,
      left.w * right.x + left.x * right.w + left.y * right.z -
          left.z * right.y,
      left.w * right.y - left.x * right.z + left.y * right.w +
          left.z * right.x,
      left.w * right.z + left.x * right.y - left.y * right.x +
          left.z * right.w,
  };
}

inline Quaternion conjugate(const Quaternion& value) {
  return {value.w, -value.x, -value.y, -value.z};
}

inline Quaternion slerp(const Quaternion& left, const Quaternion& right,
                        double fraction) {
  double cosine = left.w * right.w + left.x * right.x + left.y * right.y +
                  left.z * right.z;
  Quaternion adjusted = right;
  if (cosine < 0.0) {
    cosine = -cosine;
    adjusted = {-right.w, -right.x, -right.y, -right.z};
  }
  cosine = std::clamp(cosine, -1.0, 1.0);
  if (cosine > 0.9995) {
    return normalized(
        {left.w + fraction * (adjusted.w - left.w),
         left.x + fraction * (adjusted.x - left.x),
         left.y + fraction * (adjusted.y - left.y),
         left.z + fraction * (adjusted.z - left.z)});
  }
  const double angle = std::acos(cosine);
  const double sine = std::sin(angle);
  const double left_weight = std::sin((1.0 - fraction) * angle) / sine;
  const double right_weight = std::sin(fraction * angle) / sine;
  return normalized(
      {left.w * left_weight + adjusted.w * right_weight,
       left.x * left_weight + adjusted.x * right_weight,
       left.y * left_weight + adjusted.y * right_weight,
       left.z * left_weight + adjusted.z * right_weight});
}

inline Quaternion rotation_from_vector(const Vec3& rotation_vector) {
  const double angle = norm(rotation_vector);
  if (angle <= 1.0e-12) return {};
  const double half = 0.5 * angle;
  const double scale_value = std::sin(half) / angle;
  return {std::cos(half), rotation_vector.x * scale_value,
          rotation_vector.y * scale_value,
          rotation_vector.z * scale_value};
}

inline Vec3 vector_from_rotation(const Quaternion& q_in) {
  Quaternion q = normalized(q_in);
  if (q.w < 0.0) {
    q = {-q.w, -q.x, -q.y, -q.z};
  }
  const Vec3 v{q.x, q.y, q.z};
  const double v_norm = norm(v);
  if (v_norm <= 1.0e-12) return scale(v, 2.0);
  const double angle = 2.0 * std::atan2(v_norm, q.w);
  return scale(v, angle / v_norm);
}

inline Vec3 rotate(const Quaternion& rotation, const Vec3& point) {
  const Vec3 q{rotation.x, rotation.y, rotation.z};
  const Vec3 first = cross(q, point);
  const Vec3 second = cross(q, first);
  return add(point, add(scale(first, 2.0 * rotation.w), scale(second, 2.0)));
}

inline Mat3 rotation_matrix(const Quaternion& rotation) {
  const double ww = rotation.w * rotation.w;
  const double xx = rotation.x * rotation.x;
  const double yy = rotation.y * rotation.y;
  const double zz = rotation.z * rotation.z;
  Mat3 result{};
  result.value[0][0] = ww + xx - yy - zz;
  result.value[0][1] = 2.0 * (rotation.x * rotation.y - rotation.w * rotation.z);
  result.value[0][2] = 2.0 * (rotation.x * rotation.z + rotation.w * rotation.y);
  result.value[1][0] = 2.0 * (rotation.x * rotation.y + rotation.w * rotation.z);
  result.value[1][1] = ww - xx + yy - zz;
  result.value[1][2] = 2.0 * (rotation.y * rotation.z - rotation.w * rotation.x);
  result.value[2][0] = 2.0 * (rotation.x * rotation.z - rotation.w * rotation.y);
  result.value[2][1] = 2.0 * (rotation.y * rotation.z + rotation.w * rotation.x);
  result.value[2][2] = ww - xx - yy + zz;
  return result;
}

inline Vec3 transform(const Pose& pose, const Vec3& point) {
  return add(rotate(pose.rotation, point), pose.translation);
}

inline Mat3 add_matrix(const Mat3& left, const Mat3& right) {
  Mat3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      result.value[row][column] =
          left.value[row][column] + right.value[row][column];
    }
  }
  return result;
}

inline Mat3 multiply_matrix(const Mat3& left, const Mat3& right) {
  Mat3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      for (std::size_t inner = 0; inner < 3; ++inner) {
        result.value[row][column] +=
            left.value[row][inner] * right.value[inner][column];
      }
    }
  }
  return result;
}

inline Mat3 identity3() {
  Mat3 m{};
  m.value[0][0] = 1.0;
  m.value[1][1] = 1.0;
  m.value[2][2] = 1.0;
  return m;
}

inline Mat3 transpose(const Mat3& input) {
  Mat3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      result.value[row][column] = input.value[column][row];
    }
  }
  return result;
}

inline Mat3 rotate_covariance(const Quaternion& rotation,
                              const Mat3& covariance) {
  const Mat3 r = rotation_matrix(rotation);
  return multiply_matrix(multiply_matrix(r, covariance), transpose(r));
}

inline Mat3 regularize(Mat3 covariance, double value) {
  for (std::size_t axis = 0; axis < 3; ++axis) {
    covariance.value[axis][axis] += value;
  }
  return covariance;
}

inline std::int32_t fast_floor_i32(double x) {
#if defined(__riscv_zfa)
  return static_cast<std::int32_t>(std::floor(x));
#else
  const std::int32_t i = static_cast<std::int32_t>(x);
  return i - static_cast<std::int32_t>(x < static_cast<double>(i));
#endif
}

inline VoxelKey voxel_key(const Vec3& point, double leaf) {
  return {fast_floor_i32(point.x / leaf),
          fast_floor_i32(point.y / leaf),
          fast_floor_i32(point.z / leaf)};
}

inline VoxelKey voxel_key_inv(const Vec3& point, double inv_leaf) {
  return {fast_floor_i32(point.x * inv_leaf),
          fast_floor_i32(point.y * inv_leaf),
          fast_floor_i32(point.z * inv_leaf)};
}

inline Vec3 voxel_center(const VoxelKey& key, double leaf) {
  return {(static_cast<double>(key.x) + 0.5) * leaf,
          (static_cast<double>(key.y) + 0.5) * leaf,
          (static_cast<double>(key.z) + 0.5) * leaf};
}

// Trig-free 6-sweep Rutishauser symmetric 3x3 Jacobi eigendecomposition
inline bool extract_plane_normal(const Mat3& covariance,
                                 double max_plane_ratio, Vec3& normal,
                                 double& lambda3,
                                 double max_plane_rms = 0.055) {
  double a00 = covariance.value[0][0];
  double a01 = covariance.value[0][1];
  double a02 = covariance.value[0][2];
  double a11 = covariance.value[1][1];
  double a12 = covariance.value[1][2];
  double a22 = covariance.value[2][2];
  double v[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};

  const auto jacobi_step = [&](int p, int q, double& app, double& aqq,
                               double& apq, double& arp, double& arq) {
    if (std::abs(apq) < 1.0e-15) return;
    const double tau = (aqq - app) / (2.0 * apq);
    const double t =
        (tau >= 0.0 ? 1.0 : -1.0) /
        (std::abs(tau) + std::sqrt(1.0 + tau * tau));
    const double c = 1.0 / std::sqrt(1.0 + t * t);
    const double s = t * c;
    const double new_app = app - t * apq;
    const double new_aqq = aqq + t * apq;
    const double new_arp = c * arp - s * arq;
    const double new_arq = s * arp + c * arq;
    app = new_app;
    aqq = new_aqq;
    apq = 0.0;
    arp = new_arp;
    arq = new_arq;
    for (int i = 0; i < 3; ++i) {
      const double vip = v[i][p];
      const double viq = v[i][q];
      v[i][p] = c * vip - s * viq;
      v[i][q] = s * vip + c * viq;
    }
  };

  for (int sweep = 0; sweep < 6; ++sweep) {
    if (a01 * a01 + a02 * a02 + a12 * a12 < 1.0e-22) break;
    jacobi_step(0, 1, a00, a11, a01, a02, a12);
    jacobi_step(0, 2, a00, a22, a02, a01, a12);
    jacobi_step(1, 2, a11, a22, a12, a01, a02);
  }

  const double d[3] = {std::max(a00, 0.0), std::max(a11, 0.0),
                       std::max(a22, 0.0)};
  int i0 = 0, i1 = 1, i2 = 2;
  if (d[i0] < d[i1]) std::swap(i0, i1);
  if (d[i1] < d[i2]) std::swap(i1, i2);
  if (d[i0] < d[i1]) std::swap(i0, i1);

  const double l2 = d[i1];
  const double l3 = d[i2];
  if (l2 <= 1.0e-4 || l3 >= max_plane_ratio * l2) return false;
  if (max_plane_rms > 0.0 && l3 > max_plane_rms * max_plane_rms) return false;
  normal = {v[0][i2], v[1][i2], v[2][i2]};
  const double n_norm = norm(normal);
  if (n_norm <= 1.0e-12) return false;
  normal = scale(normal, 1.0 / n_norm);
  lambda3 = l3;
  return true;
}

inline bool invert6x6(const std::array<std::array<double, 6>, 6>& input,
                      std::array<std::array<double, 6>, 6>& output) {
  std::array<std::array<double, 12>, 6> aug{};
  for (std::size_t r = 0; r < 6; ++r) {
    for (std::size_t c = 0; c < 6; ++c) aug[r][c] = input[r][c];
    aug[r][6 + r] = 1.0;
  }
  for (std::size_t pivot = 0; pivot < 6; ++pivot) {
    std::size_t best = pivot;
    for (std::size_t r = pivot + 1; r < 6; ++r) {
      if (std::abs(aug[r][pivot]) > std::abs(aug[best][pivot])) best = r;
    }
    if (std::abs(aug[best][pivot]) < 1.0e-15) return false;
    std::swap(aug[pivot], aug[best]);
    const double div = aug[pivot][pivot];
    for (std::size_t c = pivot; c < 12; ++c) aug[pivot][c] /= div;
    for (std::size_t r = 0; r < 6; ++r) {
      if (r == pivot) continue;
      const double f = aug[r][pivot];
      for (std::size_t c = pivot; c < 12; ++c) aug[r][c] -= f * aug[pivot][c];
    }
  }
  for (std::size_t r = 0; r < 6; ++r) {
    for (std::size_t c = 0; c < 6; ++c) output[r][c] = aug[r][6 + c];
  }
  return true;
}

}  // namespace k3_lio
