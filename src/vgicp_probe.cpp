#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <time.h>
#include <unordered_map>
#include <utility>
#include <vector>

#if defined(__linux__)
#include <sched.h>
#endif

#include "livox_lidar_def.h"
#include "livox_record_format.h"

#if defined(__riscv_v)
#include <riscv_vector.h>
#endif

namespace {

using Record = livox_record::PacketRecordHeader;

constexpr std::size_t kStageCount = 10;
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
};

struct RawPoint {
  Vec3 position{};
  double intensity{0.0};
};

struct Frame {
  std::size_t index{0};
  std::uint64_t start_ns{0};
  std::uint64_t end_ns{0};
  std::uint64_t o0_ns{0};
  std::vector<RawPoint> points;
  Pose reference{};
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

struct Accumulator {
  Vec3 sum{};
  Mat3 second{};
  double intensity_sum{0.0};
  std::uint32_t count{0};
};

struct SourceVoxel {
  VoxelKey key{};
  Vec3 mean{};
  Mat3 covariance{};
  double intensity{0.0};
  double weight{0.0};
};

struct MapVoxel {
  Vec3 mean{};
  Mat3 covariance{};
  double intensity{0.0};
  double weight{0.0};
};

class VoxelMap {
 public:
  bool empty() const { return size_ == 0U; }
  std::size_t size() const { return size_; }

  const MapVoxel* find(const VoxelKey& key) const {
    if (slots_.empty()) return nullptr;
    const std::size_t mask = slots_.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots_[index].occupied != 0U) {
      if (slots_[index].key == key) return &slots_[index].value;
      index = (index + 1U) & mask;
    }
    return nullptr;
  }

  MapVoxel* find(const VoxelKey& key) {
    return const_cast<MapVoxel*>(
        static_cast<const VoxelMap&>(*this).find(key));
  }

  void insert(const VoxelKey& key, const MapVoxel& value) {
    if (slots_.empty() || (size_ + 1U) * 2U > slots_.size()) {
      rehash(slots_.empty() ? 64U : slots_.size() * 2U);
    }
    insert_into(slots_, key, value);
    ++size_;
  }

  template <typename Function>
  void for_each(Function&& function) const {
    for (const auto& entry : slots_) {
      if (entry.occupied != 0U) function(entry.key, entry.value);
    }
  }

 private:
  struct Entry {
    VoxelKey key{};
    MapVoxel value{};
    std::uint8_t occupied{0};
  };

  static void insert_into(std::vector<Entry>& slots, const VoxelKey& key,
                          const MapVoxel& value) {
    const std::size_t mask = slots.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots[index].occupied != 0U) {
      index = (index + 1U) & mask;
    }
    slots[index].key = key;
    slots[index].value = value;
    slots[index].occupied = 1U;
  }

  void rehash(std::size_t capacity) {
    std::vector<Entry> replacement(capacity);
    for (const auto& entry : slots_) {
      if (entry.occupied != 0U) {
        insert_into(replacement, entry.key, entry.value);
      }
    }
    slots_.swap(replacement);
  }

  std::vector<Entry> slots_;
  std::size_t size_{0};
};

struct TargetAggregate {
  bool valid{false};
  Vec3 mean{};
  Mat3 covariance{};
  std::uint32_t candidates{0};
  std::uint32_t selected{0};
};

struct MapCandidate {
  const MapVoxel* voxel{nullptr};
  double distance_squared{0.0};
};

struct CandidateSet {
  std::array<MapCandidate, 27> candidates{};
  std::size_t count{0};
};

struct Correspondence {
  Vec3 world_source{};
  Vec3 target_mean{};
  Vec3 residual{};
  Mat3 weight{};
  double robust_weight{0.0};
  std::uint32_t candidates{0};
  std::uint32_t selected{0};
};

struct SolveResult {
  bool valid{false};
  std::array<double, 6> dx{};
  double condition{std::numeric_limits<double>::infinity()};
  double residual_norm{0.0};
};

struct FrameMetrics {
  std::size_t index{0};
  std::uint64_t start_ns{0};
  std::uint64_t end_ns{0};
  std::size_t raw_points{0};
  std::size_t source_voxels{0};
  std::size_t target_voxels{0};
  std::size_t correspondences{0};
  double average_candidates{0.0};
  double average_selected{0.0};
  std::size_t iterations{0};
  bool converged{false};
  double initial_cost{0.0};
  double final_cost{0.0};
  double condition{std::numeric_limits<double>::infinity()};
  double translation_m{0.0};
  double rotation_deg{0.0};
  Pose pose{};
  std::array<std::uint64_t, kStageCount> stage_ns{};
  std::array<std::uint64_t, kStageCount> logical_bytes{};
};

struct IterationMetric {
  std::size_t frame{0};
  std::size_t iteration{0};
  std::size_t correspondences{0};
  double average_candidates{0.0};
  double average_selected{0.0};
  double cost{0.0};
  double condition{0.0};
  double translation_step_m{0.0};
  double rotation_step_deg{0.0};
  bool converged{false};
  std::array<std::uint64_t, kStageCount> stage_ns{};
};

struct Arguments {
  std::filesystem::path points;
  std::filesystem::path imu;
  std::filesystem::path output;
  double frame_ms{100.0};
  double source_leaf{0.15};
  double map_leaf{0.25};
  int max_iterations{5};
  int neighbors{7};
  int threads{0};
  std::size_t max_frames{0};
  double min_frame_fill{0.8};
  std::size_t print_every{10};
  bool deskew{true};
  bool filter_zero_points{false};
  bool rvv_o1{false};
  bool rvv_o6{true};
};

std::uint64_t now_ns() {
#if defined(_WIN32)
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
#else
  timespec value{};
  if (clock_gettime(CLOCK_MONOTONIC_RAW, &value) != 0) return 0U;
  return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(value.tv_nsec);
#endif
}

int available_cpu_count() {
#if defined(__linux__)
  cpu_set_t set;
  CPU_ZERO(&set);
  if (sched_getaffinity(0, sizeof(set), &set) == 0) {
    return std::max(CPU_COUNT(&set), 1);
  }
  return 1;
#else
  return std::max(static_cast<int>(std::thread::hardware_concurrency()), 1);
#endif
}

int current_cpu_id() {
#if defined(__linux__)
  return sched_getcpu();
#else
  return -1;
#endif
}

std::uint64_t current_affinity_mask() {
#if defined(__linux__)
  cpu_set_t set;
  CPU_ZERO(&set);
  if (sched_getaffinity(0, sizeof(set), &set) != 0) return 0U;
  std::uint64_t mask = 0U;
  for (int cpu = 0; cpu < CPU_SETSIZE && cpu < 64; ++cpu) {
    if (CPU_ISSET(cpu, &set)) mask |= (1ULL << cpu);
  }
  return mask;
#else
  return 0U;
#endif
}

unsigned long current_vlenb() {
#if defined(__riscv)
  unsigned long value = 0;
  asm volatile("csrr %0, 0xc22" : "=r"(value));
  return value;
#else
  return 0U;
#endif
}

const char* affinity_class(std::uint64_t mask) {
  constexpr std::uint64_t kX100 = 0xffULL;
  constexpr std::uint64_t kA100 = 0xff00ULL;
  if (mask != 0U && (mask & ~kX100) == 0U) return "x100";
  if (mask != 0U && (mask & ~kA100) == 0U) return "a100";
  if (mask == 0U) return "unknown";
  return "mixed";
}

class WorkerPool {
 public:
  explicit WorkerPool(int threads) : thread_count_(std::max(threads, 1)) {
    for (int index = 1; index < thread_count_; ++index) {
      workers_.emplace_back(&WorkerPool::worker_loop, this);
    }
  }

  ~WorkerPool() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    start_cv_.notify_all();
    for (auto& worker : workers_) {
      if (worker.joinable()) worker.join();
    }
  }

  int thread_count() const { return thread_count_; }

  void run(std::size_t count, const std::function<void(std::size_t)>& body,
           std::size_t grain = 1) {
    if (count == 0U) return;
    if (thread_count_ == 1) {
      for (std::size_t index = 0; index < count; ++index) body(index);
      return;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      body_ = &body;
      task_count_ = count;
      task_grain_ = std::max<std::size_t>(grain, 1U);
      next_.store(0U, std::memory_order_relaxed);
      completed_workers_ = 0U;
      ++generation_;
    }
    start_cv_.notify_all();

    while (true) {
      const std::size_t begin =
          next_.fetch_add(task_grain_, std::memory_order_relaxed);
      if (begin >= count) break;
      const std::size_t end = std::min(count, begin + task_grain_);
      for (std::size_t index = begin; index < end; ++index) body(index);
    }

    std::unique_lock<std::mutex> lock(mutex_);
    completed_cv_.wait(lock, [this] {
      return completed_workers_ == workers_.size();
    });
    body_ = nullptr;
  }

 private:
  void worker_loop() {
    std::uint64_t seen_generation = 0U;
    while (true) {
      {
        std::unique_lock<std::mutex> lock(mutex_);
        start_cv_.wait(lock, [this, seen_generation] {
          return stopping_ || generation_ != seen_generation;
        });
        if (stopping_) return;
        seen_generation = generation_;
      }

      while (true) {
        const std::size_t begin =
            next_.fetch_add(task_grain_, std::memory_order_relaxed);
        if (begin >= task_count_) break;
        const std::size_t end = std::min(task_count_, begin + task_grain_);
        for (std::size_t index = begin; index < end; ++index) {
          (*body_)(index);
        }
      }

      {
        std::lock_guard<std::mutex> lock(mutex_);
        ++completed_workers_;
      }
      completed_cv_.notify_one();
    }
  }

  int thread_count_{1};
  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable start_cv_;
  std::condition_variable completed_cv_;
  const std::function<void(std::size_t)>* body_{nullptr};
  std::size_t task_count_{0};
  std::size_t task_grain_{1};
  std::size_t completed_workers_{0};
  std::uint64_t generation_{0};
  bool stopping_{false};
  std::atomic<std::size_t> next_{0};
};

std::string implementation_name() {
#if defined(__riscv)
  return "rv64-vgicp-probe";
#elif defined(__x86_64__) || defined(_M_X64)
  return "x86_64-vgicp-probe";
#else
  return "native-vgicp-probe";
#endif
}

bool rvv_available() {
#if defined(__riscv_v)
  return true;
#else
  return false;
#endif
}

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
    } else if (argument == "--source-leaf") {
      args.source_leaf = std::stod(value());
    } else if (argument == "--map-leaf") {
      args.map_leaf = std::stod(value());
    } else if (argument == "--max-iterations") {
      args.max_iterations = std::stoi(value());
    } else if (argument == "--neighbors") {
      args.neighbors = std::stoi(value());
    } else if (argument == "--threads") {
      const std::string threads = value();
      args.threads = threads == "auto" ? 0 : std::stoi(threads);
    } else if (argument == "--max-frames") {
      args.max_frames = static_cast<std::size_t>(std::stoull(value()));
    } else if (argument == "--min-frame-fill") {
      args.min_frame_fill = std::stod(value());
    } else if (argument == "--print-every") {
      args.print_every = static_cast<std::size_t>(std::stoull(value()));
    } else if (argument == "--no-deskew") {
      args.deskew = false;
    } else if (argument == "--filter-zero-points") {
      args.filter_zero_points = true;
    } else if (argument == "--no-rvv") {
      args.rvv_o1 = false;
      args.rvv_o6 = false;
    } else if (argument == "--rvv-o1") {
      args.rvv_o1 = true;
    } else if (argument == "--no-rvv-o6") {
      args.rvv_o6 = false;
    } else {
      throw std::runtime_error("unknown argument: " + argument);
    }
  }
  if (args.points.empty() || args.imu.empty() || args.output.empty()) {
    throw std::runtime_error("--points, --imu and --output are required");
  }
  if (args.frame_ms <= 0.0 || args.source_leaf <= 0.0 ||
      args.map_leaf <= 0.0 || args.max_iterations <= 0 ||
      args.neighbors <= 0 || args.threads < 0 ||
      args.min_frame_fill <= 0.0 ||
      args.min_frame_fill > 1.0 || args.print_every == 0U) {
    throw std::runtime_error("invalid numeric argument");
  }
  if (args.threads == 0) {
    args.threads = std::min(available_cpu_count(), 8);
  }
  return args;
}

Vec3 add(const Vec3& left, const Vec3& right) {
  return {left.x + right.x, left.y + right.y, left.z + right.z};
}

Vec3 subtract(const Vec3& left, const Vec3& right) {
  return {left.x - right.x, left.y - right.y, left.z - right.z};
}

Vec3 scale(const Vec3& value, double factor) {
  return {value.x * factor, value.y * factor, value.z * factor};
}

double dot(const Vec3& left, const Vec3& right) {
  return left.x * right.x + left.y * right.y + left.z * right.z;
}

double norm(const Vec3& value) { return std::sqrt(dot(value, value)); }

Vec3 cross(const Vec3& left, const Vec3& right) {
  return {left.y * right.z - left.z * right.y,
          left.z * right.x - left.x * right.z,
          left.x * right.y - left.y * right.x};
}

Quaternion normalized(const Quaternion& value) {
  const double magnitude =
      std::sqrt(value.w * value.w + value.x * value.x + value.y * value.y +
                value.z * value.z);
  if (magnitude <= 1.0e-12) return {};
  return {value.w / magnitude, value.x / magnitude, value.y / magnitude,
          value.z / magnitude};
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

Quaternion slerp(const Quaternion& left, const Quaternion& right,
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

Quaternion rotation_from_vector(const Vec3& rotation_vector) {
  const double angle = norm(rotation_vector);
  if (angle <= 1.0e-12) return {};
  const double half = 0.5 * angle;
  const double scale_value = std::sin(half) / angle;
  return {std::cos(half), rotation_vector.x * scale_value,
          rotation_vector.y * scale_value,
          rotation_vector.z * scale_value};
}

Vec3 rotate(const Quaternion& rotation, const Vec3& point) {
  const Vec3 q{rotation.x, rotation.y, rotation.z};
  const Vec3 first = cross(q, point);
  const Vec3 second = cross(q, first);
  return add(point, add(scale(first, 2.0 * rotation.w), scale(second, 2.0)));
}

Mat3 rotation_matrix(const Quaternion& rotation) {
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

Vec3 transform(const Pose& pose, const Vec3& point) {
  return add(rotate(pose.rotation, point), pose.translation);
}

Mat3 add_matrix(const Mat3& left, const Mat3& right) {
  Mat3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      result.value[row][column] =
          left.value[row][column] + right.value[row][column];
    }
  }
  return result;
}

Mat3 multiply_matrix(const Mat3& left, const Mat3& right) {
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

Mat3 transpose(const Mat3& input) {
  Mat3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      result.value[row][column] = input.value[column][row];
    }
  }
  return result;
}

Mat3 rotate_covariance(const Quaternion& rotation, const Mat3& covariance) {
  const Mat3 r = rotation_matrix(rotation);
  return multiply_matrix(multiply_matrix(r, covariance), transpose(r));
}

Mat3 regularize(Mat3 covariance, double value) {
  for (std::size_t axis = 0; axis < 3; ++axis) {
    covariance.value[axis][axis] += value;
  }
  return covariance;
}

bool inverse3(const Mat3& input, Mat3& output, double& determinant) {
  const auto& m = input.value;
  determinant =
      m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
      m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
      m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  if (std::abs(determinant) < 1.0e-15) return false;
  const double inverse_determinant = 1.0 / determinant;
  output.value[0][0] =
      (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inverse_determinant;
  output.value[0][1] =
      (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inverse_determinant;
  output.value[0][2] =
      (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inverse_determinant;
  output.value[1][0] =
      (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inverse_determinant;
  output.value[1][1] =
      (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inverse_determinant;
  output.value[1][2] =
      (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inverse_determinant;
  output.value[2][0] =
      (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inverse_determinant;
  output.value[2][1] =
      (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inverse_determinant;
  output.value[2][2] =
      (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inverse_determinant;
  return true;
}

double quadratic(const Vec3& vector, const Mat3& matrix) {
  const Vec3 product{
      matrix.value[0][0] * vector.x + matrix.value[0][1] * vector.y +
          matrix.value[0][2] * vector.z,
      matrix.value[1][0] * vector.x + matrix.value[1][1] * vector.y +
          matrix.value[1][2] * vector.z,
      matrix.value[2][0] * vector.x + matrix.value[2][1] * vector.y +
          matrix.value[2][2] * vector.z,
  };
  return dot(vector, product);
}

double quaternion_angle_degrees(const Quaternion& value) {
  return 2.0 * std::acos(std::clamp(std::abs(value.w), 0.0, 1.0)) *
         180.0 / kPi;
}

VoxelKey voxel_key(const Vec3& point, double leaf) {
  return {static_cast<std::int32_t>(std::floor(point.x / leaf)),
          static_cast<std::int32_t>(std::floor(point.y / leaf)),
          static_cast<std::int32_t>(std::floor(point.z / leaf))};
}

Vec3 voxel_center(const VoxelKey& key, double leaf) {
  return {(static_cast<double>(key.x) + 0.5) * leaf,
          (static_cast<double>(key.y) + 0.5) * leaf,
          (static_cast<double>(key.z) + 0.5) * leaf};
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
      throw std::runtime_error("invalid IMU record");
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
  std::vector<Quaternion> orientations(samples.size());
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
    orientations[index] = normalized(
        multiply(orientations[index - 1], rotation_from_vector(
                                                scale(average, seconds))));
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

std::vector<SourceVoxel> voxelize(const Frame& frame, double leaf,
                                  bool use_rvv) {
  std::unordered_map<VoxelKey, Accumulator, VoxelHash> accumulators;
  accumulators.reserve(frame.points.size() / 2 + 1);

  std::size_t point_index = 0;
#if defined(__riscv_v)
  if (use_rvv) {
    std::array<double, 8> xs{};
    std::array<double, 8> ys{};
    std::array<double, 8> zs{};
    std::array<double, 8> xx{};
    std::array<double, 8> xy{};
    std::array<double, 8> xz{};
    std::array<double, 8> yy{};
    std::array<double, 8> yz{};
    std::array<double, 8> zz{};
    while (point_index < frame.points.size()) {
      const std::size_t limit =
          std::min<std::size_t>(8U, frame.points.size() - point_index);
      const std::size_t vl = __riscv_vsetvl_e64m2(limit);
      const auto* base = reinterpret_cast<const double*>(
          frame.points.data() + point_index);
      const std::ptrdiff_t stride = sizeof(RawPoint);
      const vfloat64m2_t vx = __riscv_vlse64_v_f64m2(base, stride, vl);
      const vfloat64m2_t vy =
          __riscv_vlse64_v_f64m2(base + 1, stride, vl);
      const vfloat64m2_t vz =
          __riscv_vlse64_v_f64m2(base + 2, stride, vl);
      __riscv_vse64_v_f64m2(xs.data(), vx, vl);
      __riscv_vse64_v_f64m2(ys.data(), vy, vl);
      __riscv_vse64_v_f64m2(zs.data(), vz, vl);
      __riscv_vse64_v_f64m2(xx.data(), __riscv_vfmul_vv_f64m2(vx, vx, vl),
                            vl);
      __riscv_vse64_v_f64m2(xy.data(), __riscv_vfmul_vv_f64m2(vx, vy, vl),
                            vl);
      __riscv_vse64_v_f64m2(xz.data(), __riscv_vfmul_vv_f64m2(vx, vz, vl),
                            vl);
      __riscv_vse64_v_f64m2(yy.data(), __riscv_vfmul_vv_f64m2(vy, vy, vl),
                            vl);
      __riscv_vse64_v_f64m2(yz.data(), __riscv_vfmul_vv_f64m2(vy, vz, vl),
                            vl);
      __riscv_vse64_v_f64m2(zz.data(), __riscv_vfmul_vv_f64m2(vz, vz, vl),
                            vl);

      for (std::size_t lane = 0; lane < vl; ++lane) {
        const auto& point = frame.points[point_index + lane];
        auto& accumulator =
            accumulators[voxel_key({xs[lane], ys[lane], zs[lane]}, leaf)];
        accumulator.sum.x += xs[lane];
        accumulator.sum.y += ys[lane];
        accumulator.sum.z += zs[lane];
        accumulator.second.value[0][0] += xx[lane];
        accumulator.second.value[0][1] += xy[lane];
        accumulator.second.value[0][2] += xz[lane];
        accumulator.second.value[1][1] += yy[lane];
        accumulator.second.value[1][2] += yz[lane];
        accumulator.second.value[2][2] += zz[lane];
        accumulator.intensity_sum += point.intensity;
        ++accumulator.count;
      }
      point_index += vl;
    }
  }
#endif

  for (; point_index < frame.points.size(); ++point_index) {
    const auto& point = frame.points[point_index];
    auto& accumulator = accumulators[voxel_key(point.position, leaf)];
    accumulator.sum = add(accumulator.sum, point.position);
    accumulator.second.value[0][0] += point.position.x * point.position.x;
    accumulator.second.value[0][1] += point.position.x * point.position.y;
    accumulator.second.value[0][2] += point.position.x * point.position.z;
    accumulator.second.value[1][1] += point.position.y * point.position.y;
    accumulator.second.value[1][2] += point.position.y * point.position.z;
    accumulator.second.value[2][2] += point.position.z * point.position.z;
    accumulator.intensity_sum += point.intensity;
    ++accumulator.count;
  }

  std::vector<SourceVoxel> voxels;
  voxels.reserve(accumulators.size());
  for (auto& item : accumulators) {
    const double inverse_count = 1.0 / item.second.count;
    const Vec3 mean = scale(item.second.sum, inverse_count);
    Mat3 covariance{};
    covariance.value[0][0] =
        item.second.second.value[0][0] * inverse_count - mean.x * mean.x;
    covariance.value[0][1] =
        item.second.second.value[0][1] * inverse_count - mean.x * mean.y;
    covariance.value[0][2] =
        item.second.second.value[0][2] * inverse_count - mean.x * mean.z;
    covariance.value[1][1] =
        item.second.second.value[1][1] * inverse_count - mean.y * mean.y;
    covariance.value[1][2] =
        item.second.second.value[1][2] * inverse_count - mean.y * mean.z;
    covariance.value[2][2] =
        item.second.second.value[2][2] * inverse_count - mean.z * mean.z;
    covariance.value[1][0] = covariance.value[0][1];
    covariance.value[2][0] = covariance.value[0][2];
    covariance.value[2][1] = covariance.value[1][2];
    voxels.push_back(
        {item.first, mean, regularize(covariance, 1.0e-5),
         item.second.intensity_sum * inverse_count,
         static_cast<double>(item.second.count)});
  }
  std::sort(voxels.begin(), voxels.end(),
            [](const SourceVoxel& left, const SourceVoxel& right) {
              if (left.key.x != right.key.x) return left.key.x < right.key.x;
              if (left.key.y != right.key.y) return left.key.y < right.key.y;
              return left.key.z < right.key.z;
            });
  return voxels;
}

CandidateSet query_candidates(const VoxelMap& map,
                              const Vec3& world_source, double leaf) {
  CandidateSet result;
  const VoxelKey base = voxel_key(world_source, leaf);
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        const VoxelKey key{base.x + dx, base.y + dy, base.z + dz};
        const MapVoxel* found = map.find(key);
        if (found == nullptr) continue;
        const Vec3 center = voxel_center(key, leaf);
        const Vec3 difference = subtract(center, world_source);
        result.candidates[result.count++] =
            {found, dot(difference, difference)};
      }
    }
  }
  return result;
}

TargetAggregate aggregate_candidates(const CandidateSet& candidates,
                                     int neighbors) {
  if (candidates.count == 0U) {
    return {{false}, {}, {}, 0U, 0U};
  }
  CandidateSet selected_candidates = candidates;
  const std::size_t selected = std::min<std::size_t>(
      static_cast<std::size_t>(neighbors), selected_candidates.count);
  const auto by_distance = [](const MapCandidate& left,
                              const MapCandidate& right) {
    return left.distance_squared < right.distance_squared;
  };
  std::partial_sort(selected_candidates.candidates.begin(),
                    selected_candidates.candidates.begin() + selected,
                    selected_candidates.candidates.begin() +
                        selected_candidates.count,
                    by_distance);
  double total_weight = 0.0;
  Vec3 mean{};
  for (std::size_t index = 0; index < selected; ++index) {
    const double weight = selected_candidates.candidates[index].voxel->weight;
    total_weight += weight;
    mean = add(mean,
               scale(selected_candidates.candidates[index].voxel->mean,
                     weight));
  }
  if (total_weight <= 0.0) return {{false}, {}, {}, 0U, 0U};
  mean = scale(mean, 1.0 / total_weight);
  Mat3 covariance{};
  for (std::size_t index = 0; index < selected; ++index) {
    const auto& voxel = *selected_candidates.candidates[index].voxel;
    const Vec3 difference = subtract(voxel.mean, mean);
    covariance.value[0][0] +=
        voxel.weight *
        (voxel.covariance.value[0][0] + difference.x * difference.x);
    covariance.value[0][1] +=
        voxel.weight *
        (voxel.covariance.value[0][1] + difference.x * difference.y);
    covariance.value[0][2] +=
        voxel.weight *
        (voxel.covariance.value[0][2] + difference.x * difference.z);
    covariance.value[1][1] +=
        voxel.weight *
        (voxel.covariance.value[1][1] + difference.y * difference.y);
    covariance.value[1][2] +=
        voxel.weight *
        (voxel.covariance.value[1][2] + difference.y * difference.z);
    covariance.value[2][2] +=
        voxel.weight *
        (voxel.covariance.value[2][2] + difference.z * difference.z);
  }
  const double inverse_weight = 1.0 / total_weight;
  covariance.value[0][0] *= inverse_weight;
  covariance.value[0][1] *= inverse_weight;
  covariance.value[0][2] *= inverse_weight;
  covariance.value[1][1] *= inverse_weight;
  covariance.value[1][2] *= inverse_weight;
  covariance.value[2][2] *= inverse_weight;
  covariance.value[1][0] = covariance.value[0][1];
  covariance.value[2][0] = covariance.value[0][2];
  covariance.value[2][1] = covariance.value[1][2];
  return {true, mean, regularize(covariance, 1.0e-5),
          static_cast<std::uint32_t>(candidates.count),
          static_cast<std::uint32_t>(selected)};
}

std::array<std::array<double, 6>, 3> jacobian(const Vec3& point) {
  return {{{0.0, -point.z, point.y, -1.0, 0.0, 0.0},
           {point.z, 0.0, -point.x, 0.0, -1.0, 0.0},
           {-point.y, point.x, 0.0, 0.0, 0.0, -1.0}}};
}

void accumulate_hessian(
    const std::vector<Correspondence>& correspondences,
    const std::vector<std::array<std::array<double, 6>, 3>>& jacobians,
    bool use_rvv,
    std::array<std::array<double, 6>, 6>& hessian,
    std::array<double, 6>& gradient) {
#if defined(__riscv_v)
  if (use_rvv) {
    const std::size_t vl = __riscv_vsetvl_e64m2(6);
    vfloat64m2_t vg = __riscv_vle64_v_f64m2(gradient.data(), vl);
    vfloat64m2_t h0 = __riscv_vle64_v_f64m2(hessian[0].data(), vl);
    vfloat64m2_t h1 = __riscv_vle64_v_f64m2(hessian[1].data(), vl);
    vfloat64m2_t h2 = __riscv_vle64_v_f64m2(hessian[2].data(), vl);
    vfloat64m2_t h3 = __riscv_vle64_v_f64m2(hessian[3].data(), vl);
    vfloat64m2_t h4 = __riscv_vle64_v_f64m2(hessian[4].data(), vl);
    vfloat64m2_t h5 = __riscv_vle64_v_f64m2(hessian[5].data(), vl);

    for (std::size_t index = 0; index < correspondences.size(); ++index) {
      const auto& correspondence = correspondences[index];
      const auto& jac = jacobians[index];
      const double residual[3] = {
          correspondence.residual.x, correspondence.residual.y,
          correspondence.residual.z};

      const vfloat64m2_t j0 =
          __riscv_vle64_v_f64m2(jac[0].data(), vl);
      const vfloat64m2_t j1 =
          __riscv_vle64_v_f64m2(jac[1].data(), vl);
      const vfloat64m2_t j2 =
          __riscv_vle64_v_f64m2(jac[2].data(), vl);

      for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
          const double coefficient =
              correspondence.robust_weight *
              correspondence.weight.value[row][column];
          const double gradient_scale = coefficient * residual[column];
          if (row == 0) {
            vg = __riscv_vfmacc_vf_f64m2(vg, gradient_scale, j0, vl);
          } else if (row == 1) {
            vg = __riscv_vfmacc_vf_f64m2(vg, gradient_scale, j1, vl);
          } else {
            vg = __riscv_vfmacc_vf_f64m2(vg, gradient_scale, j2, vl);
          }
          const vfloat64m2_t right =
              column == 0 ? j0 : (column == 1 ? j1 : j2);
#define ACCUMULATE_HESSIAN_ROW(target, row_index)                         \
  target = __riscv_vfmacc_vf_f64m2(                                       \
      target, coefficient * jac[row][row_index], right, vl)
          ACCUMULATE_HESSIAN_ROW(h0, 0);
          ACCUMULATE_HESSIAN_ROW(h1, 1);
          ACCUMULATE_HESSIAN_ROW(h2, 2);
          ACCUMULATE_HESSIAN_ROW(h3, 3);
          ACCUMULATE_HESSIAN_ROW(h4, 4);
          ACCUMULATE_HESSIAN_ROW(h5, 5);
#undef ACCUMULATE_HESSIAN_ROW
        }
      }
    }

    __riscv_vse64_v_f64m2(gradient.data(), vg, vl);
    __riscv_vse64_v_f64m2(hessian[0].data(), h0, vl);
    __riscv_vse64_v_f64m2(hessian[1].data(), h1, vl);
    __riscv_vse64_v_f64m2(hessian[2].data(), h2, vl);
    __riscv_vse64_v_f64m2(hessian[3].data(), h3, vl);
    __riscv_vse64_v_f64m2(hessian[4].data(), h4, vl);
    __riscv_vse64_v_f64m2(hessian[5].data(), h5, vl);
    return;
  }
#endif

  for (std::size_t index = 0; index < correspondences.size(); ++index) {
    const auto& correspondence = correspondences[index];
    const auto& correspondence_jacobian = jacobians[index];
    const double residual_components[3] = {
        correspondence.residual.x, correspondence.residual.y,
        correspondence.residual.z};
    for (std::size_t row = 0; row < 3; ++row) {
      for (std::size_t column = 0; column < 3; ++column) {
        const double coefficient =
            correspondence.robust_weight *
            correspondence.weight.value[row][column];
        for (std::size_t left = 0; left < 6; ++left) {
          gradient[left] += coefficient *
                            correspondence_jacobian[row][left] *
                            residual_components[column];
          for (std::size_t right = 0; right < 6; ++right) {
            hessian[left][right] +=
                coefficient * correspondence_jacobian[row][left] *
                correspondence_jacobian[column][right];
          }
        }
      }
    }
  }
}

std::vector<double> eigenvalues6(std::array<std::array<double, 6>, 6> matrix) {
  for (int sweep = 0; sweep < 40; ++sweep) {
    double off_diagonal = 0.0;
    for (std::size_t row = 0; row < 6; ++row) {
      for (std::size_t column = row + 1; column < 6; ++column) {
        off_diagonal += matrix[row][column] * matrix[row][column];
      }
    }
    if (off_diagonal < 1.0e-24) break;
    for (std::size_t left = 0; left < 5; ++left) {
      for (std::size_t right = left + 1; right < 6; ++right) {
        const double value = matrix[left][right];
        if (std::abs(value) < 1.0e-18) continue;
        const double angle =
            0.5 * std::atan2(2.0 * value,
                             matrix[right][right] - matrix[left][left]);
        const double cosine = std::cos(angle);
        const double sine = std::sin(angle);
        for (std::size_t index = 0; index < 6; ++index) {
          const double left_value = matrix[index][left];
          const double right_value = matrix[index][right];
          matrix[index][left] = cosine * left_value - sine * right_value;
          matrix[index][right] = sine * left_value + cosine * right_value;
        }
        for (std::size_t index = 0; index < 6; ++index) {
          const double left_value = matrix[left][index];
          const double right_value = matrix[right][index];
          matrix[left][index] = cosine * left_value - sine * right_value;
          matrix[right][index] = sine * left_value + cosine * right_value;
        }
      }
    }
  }
  std::vector<double> values;
  values.reserve(6);
  for (std::size_t index = 0; index < 6; ++index) {
    values.push_back(matrix[index][index]);
  }
  std::sort(values.begin(), values.end());
  return values;
}

SolveResult solve_normalized(
    const std::array<std::array<double, 6>, 6>& hessian,
    const std::array<double, 6>& gradient) {
  SolveResult result;
  std::array<double, 6> scale_values{};
  for (std::size_t index = 0; index < 6; ++index) {
    scale_values[index] = std::sqrt(std::max(hessian[index][index], 1.0e-12));
  }
  std::array<std::array<double, 6>, 6> matrix{};
  std::array<double, 6> rhs{};
  for (std::size_t row = 0; row < 6; ++row) {
    rhs[row] = gradient[row] / scale_values[row];
    for (std::size_t column = 0; column < 6; ++column) {
      matrix[row][column] =
          hessian[row][column] / (scale_values[row] * scale_values[column]);
    }
    matrix[row][row] += 1.0e-8;
  }
  const auto eigenvalues = eigenvalues6(matrix);
  const double smallest = std::max(eigenvalues.front(), 1.0e-15);
  const double largest = eigenvalues.back();
  result.condition =
      largest > 0.0 ? largest / smallest
                    : std::numeric_limits<double>::infinity();

  for (std::size_t pivot = 0; pivot < 6; ++pivot) {
    std::size_t best = pivot;
    for (std::size_t row = pivot + 1; row < 6; ++row) {
      if (std::abs(matrix[row][pivot]) >
          std::abs(matrix[best][pivot])) {
        best = row;
      }
    }
    if (std::abs(matrix[best][pivot]) < 1.0e-12) return result;
    std::swap(matrix[pivot], matrix[best]);
    std::swap(rhs[pivot], rhs[best]);
    const double divisor = matrix[pivot][pivot];
    for (std::size_t column = pivot; column < 6; ++column) {
      matrix[pivot][column] /= divisor;
    }
    rhs[pivot] /= divisor;
    for (std::size_t row = pivot + 1; row < 6; ++row) {
      const double factor = matrix[row][pivot];
      for (std::size_t column = pivot; column < 6; ++column) {
        matrix[row][column] -= factor * matrix[pivot][column];
      }
      rhs[row] -= factor * rhs[pivot];
    }
  }
  std::array<double, 6> normalized_dx{};
  for (int row = 5; row >= 0; --row) {
    normalized_dx[row] = rhs[row];
    for (std::size_t column = static_cast<std::size_t>(row + 1); column < 6;
         ++column) {
      normalized_dx[row] -= matrix[row][column] * normalized_dx[column];
    }
  }
  double residual_squared = 0.0;
  for (std::size_t row = 0; row < 6; ++row) {
    const double scaled =
        normalized_dx[row] / scale_values[row];
    result.dx[row] = scaled;
    residual_squared += scaled * scaled;
  }
  result.residual_norm = std::sqrt(residual_squared);
  result.valid = true;
  return result;
}

void apply_delta(Pose& pose, const std::array<double, 6>& dx) {
  const Quaternion delta_rotation =
      rotation_from_vector({dx[0], dx[1], dx[2]});
  pose.rotation = normalized(multiply(delta_rotation, pose.rotation));
  pose.translation =
      add(rotate(delta_rotation, pose.translation),
          Vec3{dx[3], dx[4], dx[5]});
}

void integrate_map(
    const std::vector<SourceVoxel>& voxels, const Pose& pose, double map_leaf,
    VoxelMap& map) {
  for (const auto& source : voxels) {
    const Vec3 world_mean = transform(pose, source.mean);
    const Mat3 world_covariance =
        rotate_covariance(pose.rotation, source.covariance);
    const VoxelKey key = voxel_key(world_mean, map_leaf);
    MapVoxel* target = map.find(key);
    if (target == nullptr) {
      map.insert(key, MapVoxel{world_mean, world_covariance, source.intensity,
                               source.weight});
      continue;
    }
    const double combined_weight = target->weight + source.weight;
    const Vec3 new_mean = scale(
        add(scale(target->mean, target->weight),
            scale(world_mean, source.weight)),
        1.0 / combined_weight);
    const Vec3 difference_target = subtract(target->mean, new_mean);
    const Vec3 difference_source = subtract(world_mean, new_mean);
    for (std::size_t row = 0; row < 3; ++row) {
      for (std::size_t column = 0; column < 3; ++column) {
        const double a = difference_target.x;
        const double b = difference_source.x;
        const std::array<double, 3> first{a, difference_target.y,
                                          difference_target.z};
        const std::array<double, 3> second{b, difference_source.y,
                                           difference_source.z};
        target->covariance.value[row][column] =
            (target->weight *
                 (target->covariance.value[row][column] +
                  first[row] * first[column]) +
             source.weight *
                 (world_covariance.value[row][column] +
                  second[row] * second[column])) /
            combined_weight;
      }
    }
    target->mean = new_mean;
    target->intensity =
        (target->intensity * target->weight +
         source.intensity * source.weight) /
        combined_weight;
    target->weight = combined_weight;
  }
}

struct OutputPoint {
  float x;
  float y;
  float z;
  float intensity;
};

void write_map_pcd(const std::filesystem::path& path, const VoxelMap& map) {
  std::vector<VoxelKey> keys;
  keys.reserve(map.size());
  map.for_each([&](const VoxelKey& key, const MapVoxel&) {
    keys.push_back(key);
  });
  std::sort(keys.begin(), keys.end(),
            [](const VoxelKey& left, const VoxelKey& right) {
              if (left.x != right.x) return left.x < right.x;
              if (left.y != right.y) return left.y < right.y;
              return left.z < right.z;
            });
  std::ofstream output(path, std::ios::binary);
  output << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
         << "TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH " << keys.size()
         << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << keys.size()
         << "\nDATA binary\n";
  for (const auto& key : keys) {
    const auto& voxel = *map.find(key);
    const OutputPoint point{
        static_cast<float>(voxel.mean.x), static_cast<float>(voxel.mean.y),
        static_cast<float>(voxel.mean.z), static_cast<float>(voxel.weight)};
    output.write(reinterpret_cast<const char*>(&point), sizeof(point));
  }
}

void serialize_pose(std::ostream& output, const Pose& pose) {
  output << pose.translation.x << ',' << pose.translation.y << ','
         << pose.translation.z << ',' << pose.rotation.x << ','
         << pose.rotation.y << ',' << pose.rotation.z << ','
         << pose.rotation.w;
}

class Probe {
 public:
  Probe(Arguments arguments, const std::vector<ImuSample>& imu_samples,
        const std::vector<Quaternion>& orientations)
      : arguments_(std::move(arguments)),
        pool_(arguments_.threads),
        imu_samples_(imu_samples),
        orientations_(orientations) {}

  FrameMetrics process(Frame& frame) {
    FrameMetrics metrics;
    metrics.index = frame.index;
    metrics.start_ns = frame.start_ns;
    metrics.end_ns = frame.end_ns;
    metrics.raw_points = frame.points.size();
    metrics.stage_ns[0] = frame.o0_ns;
    metrics.logical_bytes[0] = frame.points.size() * 16U;

    const auto o1_start = now_ns();
    const auto source =
        voxelize(frame, arguments_.source_leaf, arguments_.rvv_o1);
    metrics.source_voxels = source.size();
    metrics.stage_ns[1] = now_ns() - o1_start;
    metrics.logical_bytes[1] =
        frame.points.size() * 16U + source.size() * 40U;

    Pose pose{};
    if (has_previous_pose_) pose = previous_pose_;
    const Pose initial_pose = pose;
    double previous_cost = std::numeric_limits<double>::infinity();

    if (!map_.empty() && metrics.source_voxels >= 6U) {
      for (int iteration = 0; iteration < arguments_.max_iterations;
           ++iteration) {
        const auto stages_before = metrics.stage_ns;
        std::vector<TargetAggregate> targets(source.size());

        const auto o2_start = now_ns();
        std::vector<Vec3> transformed_sources(source.size());
        std::vector<CandidateSet> candidate_sets(source.size());
        pool_.run(source.size(), [&](std::size_t index) {
          transformed_sources[index] = transform(pose, source[index].mean);
          candidate_sets[index] = query_candidates(
              map_, transformed_sources[index], arguments_.map_leaf);
        }, 8U);
        std::uint64_t candidate_total = 0;
        for (const auto& candidates : candidate_sets) {
          candidate_total += candidates.count;
        }
        metrics.stage_ns[2] += now_ns() - o2_start;
        metrics.logical_bytes[2] +=
            source.size() * 40U + candidate_total * 40U;

        const auto o3_start = now_ns();
        pool_.run(source.size(), [&](std::size_t index) {
          targets[index] = aggregate_candidates(
              candidate_sets[index], arguments_.neighbors);
        }, 8U);
        metrics.stage_ns[3] += now_ns() - o3_start;
        metrics.logical_bytes[3] += source.size() * 40U;

        std::vector<Correspondence> correspondences;
        correspondences.resize(source.size());
        std::vector<std::uint8_t> correspondence_valid(source.size(), 0U);
        std::vector<double> correspondence_costs(source.size(), 0.0);
        const auto o4_start = now_ns();
        pool_.run(source.size(), [&](std::size_t index) {
          if (!targets[index].valid) return;
          Mat3 combined = add_matrix(
              targets[index].covariance,
              rotate_covariance(pose.rotation, source[index].covariance));
          combined = regularize(combined, 1.0e-5);
          Mat3 information{};
          double determinant = 0.0;
          if (!inverse3(combined, information, determinant)) return;
          const Vec3 residual =
              subtract(targets[index].mean, transformed_sources[index]);
          const double mahalanobis = quadratic(residual, information);
          if (!std::isfinite(mahalanobis)) return;
          const double threshold = 7.815;
          const double robust_weight =
              mahalanobis <= threshold ? 1.0 : threshold / mahalanobis;
          correspondence_costs[index] = mahalanobis * robust_weight;
          correspondences[index] =
              {transformed_sources[index], targets[index].mean, residual,
               information, robust_weight, targets[index].candidates,
               targets[index].selected};
          correspondence_valid[index] = 1U;
        }, 8U);
        std::size_t valid_correspondences = 0;
        double cost = 0.0;
        for (std::size_t index = 0; index < source.size(); ++index) {
          if (!correspondence_valid[index]) continue;
          if (valid_correspondences != index) {
            correspondences[valid_correspondences] =
                std::move(correspondences[index]);
          }
          cost += correspondence_costs[index];
          ++valid_correspondences;
        }
        correspondences.resize(valid_correspondences);
        metrics.stage_ns[4] += now_ns() - o4_start;
        metrics.logical_bytes[4] +=
            correspondences.size() * (40U + 24U + 36U);

        if (correspondences.size() < 6U) break;

        std::vector<std::array<std::array<double, 6>, 3>> jacobians(
            correspondences.size());
        const auto o5_start = now_ns();
        pool_.run(correspondences.size(), [&](std::size_t index) {
          jacobians[index] = jacobian(correspondences[index].world_source);
        }, 64U);
        metrics.stage_ns[5] += now_ns() - o5_start;
        metrics.logical_bytes[5] += correspondences.size() * (24U + 144U);

        std::array<std::array<double, 6>, 6> hessian{};
        std::array<double, 6> gradient{};
        const auto o6_start = now_ns();
        accumulate_hessian(correspondences, jacobians, arguments_.rvv_o6,
                           hessian, gradient);
        metrics.stage_ns[6] += now_ns() - o6_start;
        metrics.logical_bytes[6] +=
            correspondences.size() * (24U + 24U + 192U);

        for (double& value : gradient) value = -value;
        const auto o7_start = now_ns();
        const SolveResult solution = solve_normalized(hessian, gradient);
        metrics.stage_ns[7] += now_ns() - o7_start;
        metrics.logical_bytes[7] += 168U;
        if (!solution.valid) break;

        const auto o8_start = now_ns();
        apply_delta(pose, solution.dx);
        const double rotation_step = norm(Vec3{solution.dx[0], solution.dx[1],
                                               solution.dx[2]}) * 180.0 / kPi;
        const double translation_step =
            norm(Vec3{solution.dx[3], solution.dx[4], solution.dx[5]});
        metrics.stage_ns[8] += now_ns() - o8_start;
        metrics.logical_bytes[8] += 48U;

        metrics.iterations = static_cast<std::size_t>(iteration + 1);
        metrics.correspondences = correspondences.size();
        metrics.average_candidates =
            correspondence_candidates_sum(correspondences) /
            static_cast<double>(correspondences.size());
        metrics.average_selected =
            correspondence_selected_sum(correspondences) /
            static_cast<double>(correspondences.size());
        metrics.condition = solution.condition;
        metrics.final_cost = cost / static_cast<double>(correspondences.size());
        if (iteration == 0) metrics.initial_cost = metrics.final_cost;
        IterationMetric iteration_metric;
        iteration_metric.frame = frame.index;
        iteration_metric.iteration =
            static_cast<std::size_t>(iteration + 1);
        iteration_metric.correspondences = correspondences.size();
        iteration_metric.average_candidates = metrics.average_candidates;
        iteration_metric.average_selected = metrics.average_selected;
        iteration_metric.cost = metrics.final_cost;
        iteration_metric.condition = solution.condition;
        iteration_metric.translation_step_m = translation_step;
        iteration_metric.rotation_step_deg = rotation_step;
        iteration_metric.converged =
            rotation_step < 1.0e-3 && translation_step < 1.0e-4;
        for (std::size_t stage = 0; stage < kStageCount; ++stage) {
          iteration_metric.stage_ns[stage] =
              metrics.stage_ns[stage] - stages_before[stage];
        }
        iteration_metrics_.push_back(iteration_metric);
        if (rotation_step < 1.0e-3 && translation_step < 1.0e-4) {
          metrics.converged = true;
          break;
        }
        if (std::abs(previous_cost - metrics.final_cost) < 1.0e-6) {
          metrics.converged = true;
          break;
        }
        previous_cost = metrics.final_cost;
      }
    }

    const Vec3 delta = subtract(pose.translation, initial_pose.translation);
    metrics.translation_m = norm(delta);
    const Quaternion relative_rotation =
        normalized(multiply(conjugate(initial_pose.rotation), pose.rotation));
    metrics.rotation_deg = quaternion_angle_degrees(relative_rotation);
    metrics.pose = pose;
    metrics.target_voxels = map_.size();

    const auto o9_start = now_ns();
    integrate_map(source, pose, arguments_.map_leaf, map_);
    metrics.stage_ns[9] = now_ns() - o9_start;
    metrics.logical_bytes[9] += source.size() * 80U;
    metrics.target_voxels = map_.size();

    previous_pose_ = pose;
    has_previous_pose_ = true;
    return metrics;
  }

  const std::vector<IterationMetric>& iteration_metrics() const {
    return iteration_metrics_;
  }

  const VoxelMap& map() const {
    return map_;
  }

 private:
  static double correspondence_candidates_sum(
      const std::vector<Correspondence>& correspondences) {
    double sum = 0.0;
    for (const auto& correspondence : correspondences) {
      sum += correspondence.candidates;
    }
    return sum;
  }

  static double correspondence_selected_sum(
      const std::vector<Correspondence>& correspondences) {
    double sum = 0.0;
    for (const auto& correspondence : correspondences) {
      sum += correspondence.selected;
    }
    return sum;
  }

  Arguments arguments_;
  WorkerPool pool_;
  const std::vector<ImuSample>& imu_samples_;
  const std::vector<Quaternion>& orientations_;
  VoxelMap map_;
  Pose previous_pose_{};
  bool has_previous_pose_{false};
  std::vector<IterationMetric> iteration_metrics_;
};

void write_metrics(const std::filesystem::path& path,
                   const std::vector<FrameMetrics>& metrics) {
  std::ofstream output(path);
  output << "frame,start_ns,end_ns,nraw,ns,target_voxels,m,"
            "k_candidates_avg,k_selected_avg,iterations,"
            "converged,initial_cost,final_cost,condition,translation_m,"
            "rotation_deg";
  for (std::size_t stage = 0; stage < kStageCount; ++stage) {
    output << ",o" << stage << "_ms";
  }
  for (std::size_t stage = 0; stage < kStageCount; ++stage) {
    output << ",o" << stage << "_bytes";
  }
  output << '\n';
  for (const auto& item : metrics) {
    output << item.index << ',' << item.start_ns << ',' << item.end_ns << ','
           << item.raw_points << ',' << item.source_voxels << ','
           << item.target_voxels << ',' << item.correspondences << ','
           << item.average_candidates << ',' << item.average_selected << ','
           << item.iterations << ','
           << (item.converged ? 1 : 0) << ',' << item.initial_cost << ','
           << item.final_cost << ',' << item.condition << ','
           << item.translation_m << ',' << item.rotation_deg;
    for (const auto value : item.stage_ns) {
      output << ',' << static_cast<double>(value) / 1.0e6;
    }
    for (const auto value : item.logical_bytes) {
      output << ',' << value;
    }
    output << '\n';
  }
}

void write_iterations(const std::filesystem::path& path,
                      const std::vector<IterationMetric>& metrics) {
  std::ofstream output(path);
  output << "frame,iteration,correspondences,k_candidates_avg,"
            "k_selected_avg,cost,condition,"
            "translation_step_m,rotation_step_deg,converged\n";
  for (const auto& item : metrics) {
    output << item.frame << ',' << item.iteration << ','
           << item.correspondences << ',' << item.average_candidates << ','
           << item.average_selected << ',' << item.cost << ','
           << item.condition << ','
           << item.translation_step_m << ',' << item.rotation_step_deg << ','
           << (item.converged ? 1 : 0) << '\n';
  }
}

void write_iteration_timings(
    const std::filesystem::path& path,
    const std::vector<IterationMetric>& metrics) {
  std::ofstream output(path);
  output << "frame,iteration";
  for (std::size_t stage = 2; stage <= 8; ++stage) {
    output << ",o" << stage << "_ms";
  }
  output << '\n';
  for (const auto& item : metrics) {
    output << item.frame << ',' << item.iteration;
    for (std::size_t stage = 2; stage <= 8; ++stage) {
      output << ','
             << static_cast<double>(item.stage_ns[stage]) / 1.0e6;
    }
    output << '\n';
  }
}

void write_trajectory(const std::filesystem::path& path,
                      const std::vector<FrameMetrics>& metrics) {
  std::ofstream output(path);
  output << "frame,start_ns,tx,ty,tz,qx,qy,qz,qw\n";
  for (const auto& item : metrics) {
    output << item.index << ',' << item.start_ns << ',';
    serialize_pose(output, item.pose);
    output << '\n';
  }
}

double percentile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const std::size_t index = std::min<std::size_t>(
      values.size() - 1U,
      static_cast<std::size_t>(fraction * static_cast<double>(values.size())));
  return values[index];
}

void write_summary(const Arguments& args,
                   const std::vector<FrameMetrics>& metrics,
                   const std::vector<IterationMetric>& iterations,
                   std::size_t map_size, std::size_t skipped_partial_frames) {
  std::array<double, kStageCount> total_ms{};
  std::array<std::uint64_t, kStageCount> total_bytes{};
  std::array<std::vector<double>, kStageCount> stage_ms;
  std::array<std::vector<double>, kStageCount> iteration_stage_ms;
  std::vector<double> frame_ms;
  std::vector<double> compute_ms;
  std::vector<double> matching_ms;
  for (const auto& frame : metrics) {
    double frame_total_ms = 0.0;
    double compute_total_ms = 0.0;
    double matching_total_ms = 0.0;
    for (std::size_t stage = 0; stage < kStageCount; ++stage) {
      const double value = static_cast<double>(frame.stage_ns[stage]) / 1.0e6;
      total_ms[stage] += value;
      frame_total_ms += value;
      if (stage >= 1U) compute_total_ms += value;
      if (stage >= 2U) matching_total_ms += value;
      total_bytes[stage] += frame.logical_bytes[stage];
      if ((stage <= 1U || stage >= 9U) || frame.iterations != 0U) {
        stage_ms[stage].push_back(value);
      }
    }
    frame_ms.push_back(frame_total_ms);
    compute_ms.push_back(compute_total_ms);
    matching_ms.push_back(matching_total_ms);
  }
  for (const auto& iteration : iterations) {
    for (std::size_t stage = 2; stage <= 8; ++stage) {
      iteration_stage_ms[stage].push_back(
          static_cast<double>(iteration.stage_ns[stage]) / 1.0e6);
    }
  }
  std::ofstream output(args.output / "summary.json");
  output << "{\n"
         << "  \"schema\": \"vgicp-probe-v1\",\n"
         << "  \"implementation\": \"" << implementation_name() << "\",\n"
         << "  \"deskew\": \"" << (args.deskew ? "gyro-only-rotation" : "off")
         << "\",\n"
         << "  \"filter_zero_points\": "
         << (args.filter_zero_points ? "true" : "false") << ",\n"
         << "  \"frame_ms\": " << args.frame_ms << ",\n"
         << "  \"source_leaf_m\": " << args.source_leaf << ",\n"
         << "  \"map_leaf_m\": " << args.map_leaf << ",\n"
         << "  \"max_iterations\": " << args.max_iterations << ",\n"
         << "  \"neighbors\": " << args.neighbors << ",\n"
         << "  \"threads\": " << args.threads << ",\n"
         << "  \"process_cpu\": " << current_cpu_id() << ",\n"
         << "  \"process_affinity_mask\": \"0x" << std::hex
         << current_affinity_mask() << std::dec << "\",\n"
         << "  \"process_cpu_class\": \""
         << affinity_class(current_affinity_mask()) << "\",\n"
         << "  \"process_vlenb\": " << current_vlenb() << ",\n"
         << "  \"rvv_compiled\": "
         << (rvv_available() ? "true" : "false") << ",\n"
         << "  \"rvv_o1_requested\": "
         << (args.rvv_o1 ? "true" : "false") << ",\n"
         << "  \"rvv_o6_requested\": "
         << (args.rvv_o6 ? "true" : "false") << ",\n"
         << "  \"frames\": " << metrics.size() << ",\n"
         << "  \"skipped_partial_frames\": " << skipped_partial_frames
         << ",\n"
         << "  \"iterations\": " << iterations.size() << ",\n"
         << "  \"map_voxels\": " << map_size << ",\n"
         << "  \"stage_totals_ms\": {";
  for (std::size_t stage = 0; stage < kStageCount; ++stage) {
    if (stage != 0U) output << ", ";
    output << "\"O" << stage << "\": " << total_ms[stage];
  }
  output << "},\n  \"stage_logical_bytes\": {";
  for (std::size_t stage = 0; stage < kStageCount; ++stage) {
    if (stage != 0U) output << ", ";
    output << "\"O" << stage << "\": " << total_bytes[stage];
  }
  output << "},\n  \"frame_stage_sum_ms\": {"
         << "\"p50\": " << percentile(frame_ms, 0.50)
         << ", \"p95\": " << percentile(frame_ms, 0.95)
         << ", \"p99\": " << percentile(frame_ms, 0.99)
         << ", \"max\": "
         << (frame_ms.empty()
                 ? 0.0
                 : *std::max_element(frame_ms.begin(), frame_ms.end()))
         << "},\n  \"stage_ms\": {";
  for (std::size_t stage = 0; stage < kStageCount; ++stage) {
    if (stage != 0U) output << ", ";
    output << "\"O" << stage << "\": {"
           << "\"p50\": " << percentile(stage_ms[stage], 0.50)
           << ", \"p95\": " << percentile(stage_ms[stage], 0.95)
           << ", \"p99\": " << percentile(stage_ms[stage], 0.99)
           << ", \"max\": "
           << (stage_ms[stage].empty()
                   ? 0.0
                   : *std::max_element(stage_ms[stage].begin(),
                                       stage_ms[stage].end()))
           << "}";
  }
  output << "},\n  \"compute_o1_o9_ms\": {"
         << "\"p50\": " << percentile(compute_ms, 0.50)
         << ", \"p95\": " << percentile(compute_ms, 0.95)
         << ", \"p99\": " << percentile(compute_ms, 0.99)
         << ", \"max\": "
         << (compute_ms.empty()
                 ? 0.0
                 : *std::max_element(compute_ms.begin(), compute_ms.end()))
         << "},\n  \"matching_o2_o9_ms\": {"
         << "\"p50\": " << percentile(matching_ms, 0.50)
         << ", \"p95\": " << percentile(matching_ms, 0.95)
         << ", \"p99\": " << percentile(matching_ms, 0.99)
         << ", \"max\": "
         << (matching_ms.empty()
                 ? 0.0
                 : *std::max_element(matching_ms.begin(), matching_ms.end()))
         << "},\n  \"iteration_stage_ms\": {";
  for (std::size_t stage = 2; stage <= 8; ++stage) {
    if (stage != 2U) output << ", ";
    output << "\"O" << stage << "\": {"
           << "\"p50\": " << percentile(iteration_stage_ms[stage], 0.50)
           << ", \"p95\": " << percentile(iteration_stage_ms[stage], 0.95)
           << ", \"p99\": " << percentile(iteration_stage_ms[stage], 0.99)
           << ", \"max\": "
           << (iteration_stage_ms[stage].empty()
                   ? 0.0
                   : *std::max_element(iteration_stage_ms[stage].begin(),
                                       iteration_stage_ms[stage].end()))
           << "}";
  }
  output << "}\n}\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Arguments args = parse_arguments(argc, argv);
    std::filesystem::create_directories(args.output);
    const auto imu_samples = load_imu(args.imu);
    if (imu_samples.empty()) throw std::runtime_error("IMU stream is empty");
    const auto orientations = build_orientation(imu_samples);

    std::ifstream points_input(args.points, std::ios::binary);
    if (!points_input) throw std::runtime_error("could not open point stream");
    livox_record::StreamHeader stream{};
    points_input.read(reinterpret_cast<char*>(&stream), sizeof(stream));
    if (!points_input ||
        std::memcmp(stream.magic, livox_record::kStreamMagic,
                    sizeof(stream.magic)) != 0) {
      throw std::runtime_error("invalid point stream header");
    }

    Probe probe(args, imu_samples, orientations);
    std::vector<FrameMetrics> frame_metrics;
    std::size_t skipped_partial_frames = 0;
    Frame frame;
    bool has_frame = false;
    std::uint64_t base_timestamp_ns = 0;
    const std::uint64_t frame_duration_ns =
        static_cast<std::uint64_t>(args.frame_ms * 1.0e6);
    std::vector<std::uint8_t> payload;

    const auto process_frame = [&]() {
      if (!has_frame || frame.points.empty()) return;
      const std::uint64_t actual_duration_ns =
          frame.end_ns >= frame.start_ns ? frame.end_ns - frame.start_ns : 0U;
      if (actual_duration_ns <
          static_cast<std::uint64_t>(args.min_frame_fill *
                                     static_cast<double>(frame_duration_ns))) {
        ++skipped_partial_frames;
        std::cerr << "skip partial frame=" << frame.index
                  << " fill="
                  << static_cast<double>(actual_duration_ns) /
                         static_cast<double>(frame_duration_ns)
                  << '\n';
        frame = Frame{};
        has_frame = false;
        return;
      }
      frame_metrics.push_back(probe.process(frame));
      const auto& metrics = frame_metrics.back();
      if (metrics.index % args.print_every == 0U ||
          (args.max_frames != 0U &&
           metrics.index + 1U >= args.max_frames)) {
        std::cout << "frame=" << metrics.index
                  << " nraw=" << metrics.raw_points
                  << " ns=" << metrics.source_voxels
                  << " m=" << metrics.correspondences
                  << " iter=" << metrics.iterations
                  << " cond=" << metrics.condition
                  << " dt=" << metrics.translation_m
                  << " dr_deg=" << metrics.rotation_deg << '\n';
      }
      frame = Frame{};
      has_frame = false;
    };

    while (true) {
      const auto read_start = now_ns();
      Record record{};
      points_input.read(reinterpret_cast<char*>(&record), sizeof(record));
      if (!points_input) break;
      if (std::memcmp(record.magic, livox_record::kRecordMagic,
                      sizeof(record.magic)) != 0) {
        throw std::runtime_error("invalid point record");
      }
      payload.resize(record.payload_size);
      points_input.read(reinterpret_cast<char*>(payload.data()), payload.size());
      if (!points_input) throw std::runtime_error("truncated point payload");
      const auto read_end = now_ns();
      if (record.data_type != kLivoxLidarCartesianCoordinateHighData ||
          payload.size() < record.dot_num *
                               sizeof(LivoxLidarCartesianHighRawPoint)) {
        continue;
      }
      if (base_timestamp_ns == 0U) base_timestamp_ns = record.sensor_timestamp_ns;
      const std::size_t frame_index =
          static_cast<std::size_t>((record.sensor_timestamp_ns -
                                    base_timestamp_ns) /
                                   frame_duration_ns);
      if (has_frame && frame_index != frame.index) {
        process_frame();
      }
      if (args.max_frames != 0U && frame_index >= args.max_frames) break;

      if (!has_frame) {
        frame.index = frame_index;
        frame.start_ns = base_timestamp_ns + frame_index * frame_duration_ns;
        frame.end_ns = frame.start_ns;
        frame.reference.rotation = orientation_at(
            imu_samples, orientations, frame.start_ns);
        has_frame = true;
      }
      frame.o0_ns += read_end - read_start;

      const auto deskew_start = now_ns();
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
          imu_samples, orientations,
          record.sensor_timestamp_ns + packet_span_ns);
      const auto* raw = reinterpret_cast<const LivoxLidarCartesianHighRawPoint*>(
          payload.data());
      for (std::uint32_t index = 0; index < record.dot_num; ++index) {
        if (args.filter_zero_points &&
            raw[index].x == 0 && raw[index].y == 0 && raw[index].z == 0) {
          continue;
        }
        const double fraction =
            record.dot_num > 1U
                ? static_cast<double>(index) /
                      static_cast<double>(record.dot_num - 1U)
                : 0.0;
        Vec3 point{raw[index].x / 1000.0, raw[index].y / 1000.0,
                   raw[index].z / 1000.0};
        if (args.deskew) {
          const Quaternion orientation =
              slerp(packet_start_orientation, packet_end_orientation, fraction);
          const Quaternion relative =
              normalized(multiply(conjugate(frame.reference.rotation),
                                  orientation));
          point = rotate(relative, point);
        }
        frame.points.push_back(
            {point, static_cast<double>(raw[index].reflectivity)});
      }
      frame.end_ns = std::max(
          frame.end_ns, record.sensor_timestamp_ns + packet_span_ns);
      frame.o0_ns += now_ns() - deskew_start;
    }
    process_frame();

    write_metrics(args.output / "frames.csv", frame_metrics);
    write_iterations(args.output / "iterations.csv",
                     probe.iteration_metrics());
    write_iteration_timings(args.output / "iteration_timings.csv",
                            probe.iteration_metrics());
    write_trajectory(args.output / "trajectory.csv", frame_metrics);
    write_map_pcd(args.output / "map.pcd", probe.map());
    write_summary(args, frame_metrics, probe.iteration_metrics(),
                  probe.map().size(), skipped_partial_frames);

    std::cout << "VGICP_PROBE_DONE frames=" << frame_metrics.size()
              << " iterations=" << probe.iteration_metrics().size()
              << " map_voxels=" << probe.map().size() << '\n';
    return frame_metrics.empty() ? 4 : 0;
  } catch (const std::exception& error) {
    std::cerr << "ERROR: " << error.what() << '\n';
    return 2;
  }
}
