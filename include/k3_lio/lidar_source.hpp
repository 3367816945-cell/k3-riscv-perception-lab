#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "k3_lio/math_types.hpp"

namespace k3_lio {

// Sensor-agnostic point and IMU sample types consumed by the LIO front-end.
struct GenericPoint {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  float intensity{0.0f};
  std::uint32_t offset_ns{0};
};

struct GenericImu {
  std::uint64_t timestamp_ns{0};
  Vec3 gyro_rad_s{};
  Vec3 acc_m_s2{};
};

enum class LidarProfile {
  SkylandX_C01,
  Livox_Mid360,
  Generic_UDP,
};

struct LidarProfileSpec {
  LidarProfile profile{LidarProfile::SkylandX_C01};
  const char* name{"skylandx_c01"};
  std::uint16_t default_point_port{56301};
  std::uint16_t default_imu_port{56401};
  bool use_64bit_timestamp{false};
  double accel_scale{9.80665};
  std::uint64_t packet_span_ns{240000ULL};
};

inline LidarProfileSpec parse_lidar_profile(std::string_view name) {
  if (name == "skylandx_c01" || name == "c01" || name == "robolidar_v65" ||
      name == "skylandx") {
    return {LidarProfile::SkylandX_C01, "skylandx_c01", 56301, 56401, false,
            9.80665, 240000ULL};
  }
  if (name == "mid360" || name == "livox_mid360" || name == "livox") {
    return {LidarProfile::Livox_Mid360, "mid360", 56301, 56401, true, 9.80665,
            480000ULL};
  }
  if (name == "generic" || name == "generic_udp") {
    return {LidarProfile::Generic_UDP, "generic", 56301, 56401, true, 1.0,
            200000ULL};
  }
  throw std::runtime_error("unknown --lidar profile: " + std::string(name) +
                           " (expected: skylandx_c01, mid360, generic)");
}

// 32-bit nanosecond timestamp unwrapper (used by SkylandX C01 / V65).
class Clock32Unwrapper {
 public:
  std::uint64_t unwrap(std::uint32_t raw) {
    if (!initialized_) {
      initialized_ = true;
      last_raw_ = raw;
      return static_cast<std::uint64_t>(raw);
    }
    if (raw < last_raw_ && (last_raw_ - raw) > 0x80000000U) {
      high_ += (1ULL << 32);
    }
    last_raw_ = raw;
    return high_ | static_cast<std::uint64_t>(raw);
  }

 private:
  bool initialized_{false};
  std::uint32_t last_raw_{0};
  std::uint64_t high_{0};
};

// Abstract zero-allocation packet decoder interface for arbitrary 3D LiDARs.
class ILidarPacketDecoder {
 public:
  virtual ~ILidarPacketDecoder() = default;

  virtual const LidarProfileSpec& spec() const = 0;

  // Decodes one UDP IMU packet into GenericImu. Returns false if packet is
  // malformed or not an IMU packet.
  virtual bool decode_imu(const std::uint8_t* data, std::size_t len,
                          GenericImu& out) = 0;

  // Decodes one UDP point-cloud packet into caller-provided buffer.
  // Returns the number of decoded points (0 if malformed/non-point packet).
  virtual std::size_t decode_points(const std::uint8_t* data, std::size_t len,
                                    std::uint64_t& pkt_timestamp_ns,
                                    GenericPoint* out_buf,
                                    std::size_t max_points) = 0;
};

// Pure C++17 decoder for Livox Mid-360 and SkylandX C01/V65 UDP packets.
// Requires zero external SDK headers.
// Wire layout (36-byte header):
//   [10]    data_type (0 = IMU, 1 = CartesianHigh 96x14B, 2 = CartesianLow 96x8B)
//   [28:36] timestamp (64-bit ns on Livox Mid-360; 32-bit ns at [28:32] on C01)
//   [36:]   payload (6x float32 for IMU; 96x {int32 x,y,z_mm; u8 refl; u8 tag} for High)
class LivoxCompatibleUdpDecoder final : public ILidarPacketDecoder {
 public:
  static constexpr std::size_t kHeaderBytes = 36;
  static constexpr std::size_t kHighPointBytes = 14;
  static constexpr std::size_t kLowPointBytes = 8;
  static constexpr std::size_t kImuPayloadBytes = 24;
  static constexpr std::size_t kPointsPerPkt = 96;

  explicit LivoxCompatibleUdpDecoder(LidarProfileSpec spec) : spec_(spec) {}

  const LidarProfileSpec& spec() const override { return spec_; }

  bool decode_imu(const std::uint8_t* data, std::size_t len,
                  GenericImu& out) override {
    if (len < kHeaderBytes + kImuPayloadBytes) return false;
    if (spec_.use_64bit_timestamp && data[10] != 0U) return false;
    out.timestamp_ns = read_timestamp_ns(data);
    float vals[6]{};
    std::memcpy(vals, data + kHeaderBytes, sizeof(vals));
    out.gyro_rad_s = Vec3{vals[0], vals[1], vals[2]};
    out.acc_m_s2 = Vec3{vals[3] * spec_.accel_scale,
                        vals[4] * spec_.accel_scale,
                        vals[5] * spec_.accel_scale};
    return true;
  }

  std::size_t decode_points(const std::uint8_t* data, std::size_t len,
                            std::uint64_t& pkt_timestamp_ns,
                            GenericPoint* out_buf,
                            std::size_t max_points) override {
    if (len < kHeaderBytes + kLowPointBytes) return 0;
    const std::uint8_t data_type = data[10];
    if (len >= kHeaderBytes + kPointsPerPkt * kHighPointBytes &&
        (!spec_.use_64bit_timestamp || data_type == 1U)) {
      pkt_timestamp_ns = read_timestamp_ns(data);
      std::uint16_t time_interval_01us = 0;
      std::memcpy(&time_interval_01us, data + 3, sizeof(time_interval_01us));
      const std::uint64_t span_ns =
          time_interval_01us > 0U
              ? static_cast<std::uint64_t>(time_interval_01us) * 100ULL
              : spec_.packet_span_ns;
      const std::size_t n = std::min(kPointsPerPkt, max_points);
      const std::uint64_t denom = (n > 1U) ? static_cast<std::uint64_t>(n - 1U) : 1ULL;
      const std::uint8_t* ptr = data + kHeaderBytes;
      for (std::size_t i = 0; i < n; ++i) {
        std::int32_t xyz[3]{};
        std::memcpy(xyz, ptr + i * kHighPointBytes, sizeof(xyz));
        const std::uint8_t refl = ptr[i * kHighPointBytes + 12];
        out_buf[i].x = static_cast<double>(xyz[0]) * 0.001;
        out_buf[i].y = static_cast<double>(xyz[1]) * 0.001;
        out_buf[i].z = static_cast<double>(xyz[2]) * 0.001;
        out_buf[i].intensity = static_cast<float>(refl);
        out_buf[i].offset_ns = static_cast<std::uint32_t>(
            (static_cast<std::uint64_t>(i) * span_ns) / denom);
      }
      return n;
    }
    if (spec_.use_64bit_timestamp && data_type == 2U &&
        len >= kHeaderBytes + kPointsPerPkt * kLowPointBytes) {
      pkt_timestamp_ns = read_timestamp_ns(data);
      const std::size_t n = std::min(kPointsPerPkt, max_points);
      const std::uint8_t* ptr = data + kHeaderBytes;
      for (std::size_t i = 0; i < n; ++i) {
        std::int16_t xyz[3]{};
        std::memcpy(xyz, ptr + i * kLowPointBytes, sizeof(xyz));
        const std::uint8_t refl = ptr[i * kLowPointBytes + 6];
        out_buf[i].x = static_cast<double>(xyz[0]) * 0.01;
        out_buf[i].y = static_cast<double>(xyz[1]) * 0.01;
        out_buf[i].z = static_cast<double>(xyz[2]) * 0.01;
        out_buf[i].intensity = static_cast<float>(refl);
        out_buf[i].offset_ns = 0;
      }
      return n;
    }
    return 0;
  }

 private:
  std::uint64_t read_timestamp_ns(const std::uint8_t* data) {
    if (spec_.use_64bit_timestamp) {
      std::uint64_t ts = 0;
      std::memcpy(&ts, data + 28, sizeof(ts));
      return ts;
    }
    std::uint32_t raw_ts = 0;
    std::memcpy(&raw_ts, data + 28, sizeof(raw_ts));
    return clock32_.unwrap(raw_ts);
  }

  LidarProfileSpec spec_;
  Clock32Unwrapper clock32_{};
};

// Generic sensor-agnostic UDP packet decoder ("K3LI" wire format).
// Allows any 3D LiDAR (Velodyne, Hesai, Ouster, Robosense, or ROS 2 bridge)
// to stream points and IMU into k3_lio without SDK coupling.
//
// Header (16 bytes, little-endian):
//   [0:4]   uint32 magic = 0x494C334B ("K3LI")
//   [4:6]   uint16 packet_type (1 = points, 2 = imu)
//   [6:8]   uint16 count (number of points; 1 for imu)
//   [8:16]  uint64 timestamp_ns
// Payload:
//   type 1: count * float32[4] {x_m, y_m, z_m, intensity}
//   type 2: float32[6] {gx_rad_s, gy_rad_s, gz_rad_s, ax_m_s2, ay_m_s2, az_m_s2}
class GenericBinaryUdpDecoder final : public ILidarPacketDecoder {
 public:
  static constexpr std::uint32_t kMagic = 0x494C334BU;
  static constexpr std::uint16_t kTypePoints = 1;
  static constexpr std::uint16_t kTypeImu = 2;
  static constexpr std::size_t kHeaderBytes = 16;

  explicit GenericBinaryUdpDecoder(LidarProfileSpec spec) : spec_(spec) {}

  const LidarProfileSpec& spec() const override { return spec_; }

  bool decode_imu(const std::uint8_t* data, std::size_t len,
                  GenericImu& out) override {
    if (len < kHeaderBytes + 24) return false;
    std::uint32_t magic = 0;
    std::uint16_t type = 0;
    std::uint64_t ts = 0;
    std::memcpy(&magic, data, 4);
    std::memcpy(&type, data + 4, 2);
    std::memcpy(&ts, data + 8, 8);
    if (magic != kMagic || type != kTypeImu) return false;
    float v[6]{};
    std::memcpy(v, data + kHeaderBytes, sizeof(v));
    out.timestamp_ns = ts;
    out.gyro_rad_s = Vec3{v[0], v[1], v[2]};
    out.acc_m_s2 = Vec3{v[3], v[4], v[5]};
    return true;
  }

  std::size_t decode_points(const std::uint8_t* data, std::size_t len,
                            std::uint64_t& pkt_timestamp_ns,
                            GenericPoint* out_buf,
                            std::size_t max_points) override {
    if (len < kHeaderBytes) return 0;
    std::uint32_t magic = 0;
    std::uint16_t type = 0;
    std::uint16_t count = 0;
    std::uint64_t ts = 0;
    std::memcpy(&magic, data, 4);
    std::memcpy(&type, data + 4, 2);
    std::memcpy(&count, data + 6, 2);
    std::memcpy(&ts, data + 8, 8);
    if (magic != kMagic || type != kTypePoints) return 0;
    const std::size_t avail = (len - kHeaderBytes) / 16;
    const std::size_t n =
        std::min({static_cast<std::size_t>(count), avail, max_points});
    pkt_timestamp_ns = ts;
    const std::uint8_t* ptr = data + kHeaderBytes;
    for (std::size_t i = 0; i < n; ++i) {
      float xyzi[4]{};
      std::memcpy(xyzi, ptr + i * 16, sizeof(xyzi));
      out_buf[i].x = static_cast<double>(xyzi[0]);
      out_buf[i].y = static_cast<double>(xyzi[1]);
      out_buf[i].z = static_cast<double>(xyzi[2]);
      out_buf[i].intensity = xyzi[3];
      out_buf[i].offset_ns = 0;
    }
    return n;
  }

 private:
  LidarProfileSpec spec_;
};

inline std::unique_ptr<ILidarPacketDecoder> make_udp_decoder(
    const LidarProfileSpec& spec) {
  if (spec.profile == LidarProfile::Generic_UDP) {
    return std::make_unique<GenericBinaryUdpDecoder>(spec);
  }
  return std::make_unique<LivoxCompatibleUdpDecoder>(spec);
}

}  // namespace k3_lio
