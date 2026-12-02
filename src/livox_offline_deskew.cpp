#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "livox_lidar_def.h"
#include "livox_record_format.h"

namespace {

using Record = livox_record::PacketRecordHeader;

struct Vec3 {
  double x;
  double y;
  double z;
};

struct Quaternion {
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct ImuSample {
  std::uint64_t timestamp_ns{0};
  Vec3 gyro{};
};

struct OutputPoint {
  float x;
  float y;
  float z;
  float intensity;
};

struct FrameStats {
  std::size_t index{0};
  std::uint64_t start_ns{0};
  std::uint64_t end_ns{0};
  std::uint64_t packets{0};
  std::uint64_t points{0};
  double max_rotation_deg{0.0};
  std::string file;
};

struct Arguments {
  std::filesystem::path points;
  std::filesystem::path imu;
  std::filesystem::path output;
  double frame_ms{100.0};
  std::size_t max_frames{0};
  bool deskew{true};
};

Arguments parse_arguments(int argc, char** argv) {
  Arguments args;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    const auto value = [&]() -> std::string {
      if (++index >= argc) throw std::runtime_error("missing argument value");
      return argv[index];
    };
    if (argument == "--points") {
      args.points = value();
    } else if (argument == "--imu") {
      args.imu = value();
    } else if (argument == "--output") {
      args.output = value();
    } else if (argument == "--frame-ms") {
      args.frame_ms = std::stod(value());
    } else if (argument == "--max-frames") {
      args.max_frames = static_cast<std::size_t>(std::stoull(value()));
    } else if (argument == "--no-deskew") {
      args.deskew = false;
    } else {
      throw std::runtime_error("unknown argument: " + argument);
    }
  }
  if (args.points.empty() || args.imu.empty() || args.output.empty()) {
    throw std::runtime_error("--points, --imu and --output are required");
  }
  if (args.frame_ms <= 0.0) {
    throw std::runtime_error("--frame-ms must be positive");
  }
  return args;
}

Quaternion multiply(const Quaternion& left, const Quaternion& right) {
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

Quaternion conjugate(const Quaternion& value) {
  return {value.w, -value.x, -value.y, -value.z};
}

Quaternion normalized(const Quaternion& value) {
  const double norm = std::sqrt(value.w * value.w + value.x * value.x +
                                value.y * value.y + value.z * value.z);
  if (norm <= 1.0e-12) return {};
  return {value.w / norm, value.x / norm, value.y / norm, value.z / norm};
}

Quaternion slerp(const Quaternion& left, const Quaternion& right,
                 double fraction) {
  double dot = left.w * right.w + left.x * right.x + left.y * right.y +
               left.z * right.z;
  Quaternion adjusted = right;
  if (dot < 0.0) {
    dot = -dot;
    adjusted = {-right.w, -right.x, -right.y, -right.z};
  }
  dot = std::clamp(dot, -1.0, 1.0);
  if (dot > 0.9995) {
    return normalized(
        {left.w + fraction * (adjusted.w - left.w),
         left.x + fraction * (adjusted.x - left.x),
         left.y + fraction * (adjusted.y - left.y),
         left.z + fraction * (adjusted.z - left.z)});
  }
  const double theta = std::acos(dot);
  const double sine = std::sin(theta);
  const double left_weight = std::sin((1.0 - fraction) * theta) / sine;
  const double right_weight = std::sin(fraction * theta) / sine;
  return normalized(
      {left.w * left_weight + adjusted.w * right_weight,
       left.x * left_weight + adjusted.x * right_weight,
       left.y * left_weight + adjusted.y * right_weight,
       left.z * left_weight + adjusted.z * right_weight});
}

Quaternion rotation_from_angular_velocity(const Vec3& angular_velocity,
                                          double seconds) {
  const double x = angular_velocity.x * seconds;
  const double y = angular_velocity.y * seconds;
  const double z = angular_velocity.z * seconds;
  const double angle = std::sqrt(x * x + y * y + z * z);
  if (angle <= 1.0e-12) return {};
  const double half = 0.5 * angle;
  const double scale = std::sin(half) / angle;
  return {std::cos(half), x * scale, y * scale, z * scale};
}

Vec3 rotate(const Quaternion& rotation, const Vec3& point) {
  const Vec3 q{rotation.x, rotation.y, rotation.z};
  const Vec3 cross1{q.y * point.z - q.z * point.y,
                    q.z * point.x - q.x * point.z,
                    q.x * point.y - q.y * point.x};
  const Vec3 cross2{q.y * cross1.z - q.z * cross1.y,
                    q.z * cross1.x - q.x * cross1.z,
                    q.x * cross1.y - q.y * cross1.x};
  return {
      point.x + 2.0 * (rotation.w * cross1.x + cross2.x),
      point.y + 2.0 * (rotation.w * cross1.y + cross2.y),
      point.z + 2.0 * (rotation.w * cross1.z + cross2.z),
  };
}

double rotation_angle_degrees(const Quaternion& left, const Quaternion& right) {
  constexpr double kPi = 3.14159265358979323846;
  const double dot = std::abs(left.w * right.w + left.x * right.x +
                              left.y * right.y + left.z * right.z);
  return 2.0 * std::acos(std::clamp(dot, 0.0, 1.0)) * 180.0 / kPi;
}

std::vector<ImuSample> load_imu(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("could not open IMU stream");
  livox_record::StreamHeader stream{};
  input.read(reinterpret_cast<char*>(&stream), sizeof(stream));
  if (!input ||
      std::memcmp(stream.magic, livox_record::kStreamMagic,
                  sizeof(stream.magic)) != 0) {
    throw std::runtime_error("invalid IMU stream header");
  }

  std::vector<ImuSample> samples;
  samples.reserve(stream.record_count);
  std::vector<std::uint8_t> payload;
  while (true) {
    Record record{};
    input.read(reinterpret_cast<char*>(&record), sizeof(record));
    if (!input) break;
    if (std::memcmp(record.magic, livox_record::kRecordMagic,
                    sizeof(record.magic)) != 0) {
      throw std::runtime_error("invalid IMU record header");
    }
    payload.resize(record.payload_size);
    input.read(reinterpret_cast<char*>(payload.data()), payload.size());
    if (!input) throw std::runtime_error("truncated IMU payload");
    if (record.data_type != kLivoxLidarImuData ||
        payload.size() < sizeof(LivoxLidarImuRawPoint)) {
      continue;
    }
    LivoxLidarImuRawPoint raw{};
    std::memcpy(&raw, payload.data(), sizeof(raw));
    samples.push_back(
        {record.sensor_timestamp_ns,
         {static_cast<double>(raw.gyro_x), static_cast<double>(raw.gyro_y),
          static_cast<double>(raw.gyro_z)}});
  }
  std::sort(samples.begin(), samples.end(),
            [](const ImuSample& left, const ImuSample& right) {
              return left.timestamp_ns < right.timestamp_ns;
            });
  return samples;
}

std::vector<Quaternion> build_orientation(
    const std::vector<ImuSample>& samples) {
  std::vector<Quaternion> orientations;
  orientations.resize(samples.size());
  if (samples.empty()) return orientations;
  for (std::size_t index = 1; index < samples.size(); ++index) {
    const double seconds =
        static_cast<double>(samples[index].timestamp_ns -
                            samples[index - 1].timestamp_ns) /
        1.0e9;
    const Vec3 average{
        0.5 * (samples[index].gyro.x + samples[index - 1].gyro.x),
        0.5 * (samples[index].gyro.y + samples[index - 1].gyro.y),
        0.5 * (samples[index].gyro.z + samples[index - 1].gyro.z),
    };
    orientations[index] = normalized(multiply(
        orientations[index - 1],
        rotation_from_angular_velocity(average, seconds)));
  }
  return orientations;
}

Quaternion orientation_at(const std::vector<ImuSample>& samples,
                          const std::vector<Quaternion>& orientations,
                          std::uint64_t timestamp_ns) {
  if (samples.empty()) return {};
  if (timestamp_ns <= samples.front().timestamp_ns) return orientations.front();
  if (timestamp_ns >= samples.back().timestamp_ns) return orientations.back();
  const auto upper = std::lower_bound(
      samples.begin(), samples.end(), timestamp_ns,
      [](const ImuSample& sample, std::uint64_t value) {
        return sample.timestamp_ns < value;
      });
  const auto lower = upper - 1;
  const std::size_t lower_index =
      static_cast<std::size_t>(std::distance(samples.begin(), lower));
  const double denominator =
      static_cast<double>(upper->timestamp_ns - lower->timestamp_ns);
  const double fraction =
      denominator > 0.0
          ? static_cast<double>(timestamp_ns - lower->timestamp_ns) / denominator
          : 0.0;
  return slerp(orientations[lower_index], orientations[lower_index + 1],
               fraction);
}

void write_pcd(const std::filesystem::path& path,
               const std::vector<OutputPoint>& points) {
  std::ofstream output(path, std::ios::binary);
  if (!output) throw std::runtime_error("could not create " + path.string());
  output << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\n"
         << "FIELDS x y z intensity\n"
         << "SIZE 4 4 4 4\n"
         << "TYPE F F F F\n"
         << "COUNT 1 1 1 1\n"
         << "WIDTH " << points.size() << "\n"
         << "HEIGHT 1\n"
         << "VIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << points.size() << "\n"
         << "DATA binary\n";
  output.write(reinterpret_cast<const char*>(points.data()),
               static_cast<std::streamsize>(points.size() *
                                            sizeof(OutputPoint)));
}

void write_frame(const Arguments& args,
                 std::size_t frame_index, std::uint64_t frame_start_ns,
                 std::uint64_t frame_end_ns, std::uint64_t packets,
                 const std::vector<OutputPoint>& points,
                 double max_rotation_deg,
                 std::vector<FrameStats>& frames) {
  std::ostringstream filename;
  filename << "frame_" << std::setw(6) << std::setfill('0') << frame_index
           << ".pcd";
  const auto path = args.output / filename.str();
  write_pcd(path, points);
  frames.push_back(
      {frame_index, frame_start_ns, frame_end_ns, packets, points.size(),
       max_rotation_deg, filename.str()});
  std::cout << "frame=" << frame_index << " packets=" << packets
            << " points=" << points.size()
            << " max_rotation_deg=" << std::fixed << std::setprecision(3)
            << max_rotation_deg << " file=" << path.string() << '\n';
}

int run(const Arguments& args) {
  std::error_code error;
  std::filesystem::create_directories(args.output, error);
  if (error) throw std::runtime_error("could not create output directory");

  const auto imu_samples = load_imu(args.imu);
  if (imu_samples.empty()) throw std::runtime_error("IMU stream is empty");
  const auto orientations = build_orientation(imu_samples);

  std::ifstream points_input(args.points, std::ios::binary);
  if (!points_input) throw std::runtime_error("could not open points stream");
  livox_record::StreamHeader stream{};
  points_input.read(reinterpret_cast<char*>(&stream), sizeof(stream));
  if (!points_input ||
      std::memcmp(stream.magic, livox_record::kStreamMagic,
                  sizeof(stream.magic)) != 0) {
    throw std::runtime_error("invalid points stream header");
  }

  const std::uint64_t frame_duration_ns =
      static_cast<std::uint64_t>(args.frame_ms * 1.0e6);
  std::vector<std::uint8_t> payload;
  std::vector<OutputPoint> frame_points;
  std::vector<FrameStats> frames;
  std::size_t current_frame = std::numeric_limits<std::size_t>::max();
  std::uint64_t current_frame_start = 0;
  std::uint64_t current_frame_end = 0;
  std::uint64_t current_packets = 0;
  double current_max_rotation_deg = 0.0;
  std::uint64_t base_timestamp_ns = 0;
  Quaternion frame_reference{};

  const auto flush_frame = [&]() {
    if (current_frame == std::numeric_limits<std::size_t>::max() ||
        frame_points.empty()) {
      return;
    }
    write_frame(args, current_frame, current_frame_start, current_frame_end,
                current_packets, frame_points, current_max_rotation_deg,
                frames);
    frame_points.clear();
    current_packets = 0;
    current_max_rotation_deg = 0.0;
  };

  while (true) {
    Record record{};
    points_input.read(reinterpret_cast<char*>(&record), sizeof(record));
    if (!points_input) break;
    if (std::memcmp(record.magic, livox_record::kRecordMagic,
                    sizeof(record.magic)) != 0) {
      throw std::runtime_error("invalid point record header");
    }
    payload.resize(record.payload_size);
    points_input.read(reinterpret_cast<char*>(payload.data()), payload.size());
    if (!points_input) throw std::runtime_error("truncated point payload");
    if (record.data_type != kLivoxLidarCartesianCoordinateHighData ||
        payload.size() < record.dot_num *
                             sizeof(LivoxLidarCartesianHighRawPoint)) {
      continue;
    }
    if (base_timestamp_ns == 0U) base_timestamp_ns = record.sensor_timestamp_ns;
    const std::size_t frame_index =
        static_cast<std::size_t>((record.sensor_timestamp_ns - base_timestamp_ns) /
                                 frame_duration_ns);
    if (frame_index != current_frame) {
      flush_frame();
      if (args.max_frames != 0U && frame_index >= args.max_frames) break;
      current_frame = frame_index;
      current_frame_start = base_timestamp_ns + frame_index * frame_duration_ns;
      current_frame_end = current_frame_start;
      frame_reference =
          orientation_at(imu_samples, orientations, current_frame_start);
    }

    const double point_interval_ns =
        record.dot_num == 0U
            ? 0.0
            : static_cast<double>(record.time_interval) * 100.0 /
                  static_cast<double>(record.dot_num);
    const std::uint64_t packet_span_ns =
        record.dot_num > 1U
            ? static_cast<std::uint64_t>(
                  point_interval_ns * (record.dot_num - 1U))
            : 0U;
    const Quaternion packet_start_orientation =
        orientation_at(imu_samples, orientations, record.sensor_timestamp_ns);
    const Quaternion packet_end_orientation = orientation_at(
        imu_samples, orientations, record.sensor_timestamp_ns + packet_span_ns);

    const auto* raw = reinterpret_cast<const LivoxLidarCartesianHighRawPoint*>(
        payload.data());
    for (std::uint32_t index = 0; index < record.dot_num; ++index) {
      const double fraction =
          record.dot_num > 1U
              ? static_cast<double>(index) /
                    static_cast<double>(record.dot_num - 1U)
              : 0.0;
      const Quaternion point_orientation =
          args.deskew
              ? slerp(packet_start_orientation, packet_end_orientation,
                      fraction)
              : frame_reference;
      const Quaternion relative =
          normalized(multiply(conjugate(frame_reference), point_orientation));
      const Vec3 source{raw[index].x / 1000.0, raw[index].y / 1000.0,
                        raw[index].z / 1000.0};
      const Vec3 transformed = rotate(relative, source);
      frame_points.push_back(
          {static_cast<float>(transformed.x), static_cast<float>(transformed.y),
           static_cast<float>(transformed.z),
           static_cast<float>(raw[index].reflectivity)});
      current_max_rotation_deg =
          std::max(current_max_rotation_deg,
                   rotation_angle_degrees(frame_reference, point_orientation));
    }
    ++current_packets;
    const std::uint64_t packet_end_ns =
        record.sensor_timestamp_ns + packet_span_ns;
    current_frame_end = std::max(current_frame_end, packet_end_ns);
  }
  flush_frame();

  std::ofstream csv(args.output / "frames.csv");
  csv << "frame,start_ns,end_ns,packets,points,max_rotation_deg,file\n";
  for (const auto& frame : frames) {
    csv << frame.index << ',' << frame.start_ns << ',' << frame.end_ns << ','
        << frame.packets << ',' << frame.points << ','
        << std::setprecision(9) << frame.max_rotation_deg << ','
        << frame.file << '\n';
  }

  std::ofstream report(args.output / "deskew_summary.json");
  report << "{\n"
         << "  \"schema\": \"livox-offline-deskew-v1\",\n"
         << "  \"deskew\": " << (args.deskew ? "true" : "false") << ",\n"
         << "  \"method\": \"gyro-only-rotation\",\n"
         << "  \"frame_ms\": " << args.frame_ms << ",\n"
         << "  \"frames\": " << frames.size() << ",\n"
         << "  \"imu_samples\": " << imu_samples.size() << ",\n"
         << "  \"translation_compensation\": false\n"
         << "}\n";
  std::cout << "DESKEW_DONE frames=" << frames.size()
            << " method=gyro-only-rotation\n";
  return frames.empty() ? 4 : 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(parse_arguments(argc, argv));
  } catch (const std::exception& error) {
    std::cerr << "ERROR: " << error.what() << '\n';
    return 2;
  }
}
