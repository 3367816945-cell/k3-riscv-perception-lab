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
#include <arpa/inet.h>
#include <sched.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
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
  static constexpr std::uint32_t kNotFound =
      std::numeric_limits<std::uint32_t>::max();

  bool empty() const { return values_.empty(); }
  std::size_t size() const { return values_.size(); }

  void reserve(std::size_t expected) {
    if (expected == 0U) return;
    values_.reserve(expected);
    std::size_t cap = 64U;
    while (cap < expected * 2U) cap <<= 1U;
    if (cap > slots_.size()) rehash(cap);
  }

  std::uint32_t find_index(const VoxelKey& key) const {
    if (slots_.empty()) return kNotFound;
    const std::size_t mask = slots_.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots_[index].value_index != kEmpty) {
      if (slots_[index].key == key) return slots_[index].value_index;
      index = (index + 1U) & mask;
    }
    return kNotFound;
  }

  const MapVoxel& value_at(std::uint32_t idx) const { return values_[idx]; }
  MapVoxel& value_at(std::uint32_t idx) { return values_[idx]; }

  const MapVoxel* find(const VoxelKey& key) const {
    const std::uint32_t idx = find_index(key);
    return idx != kNotFound ? &values_[idx] : nullptr;
  }

  MapVoxel* find(const VoxelKey& key) {
    const std::uint32_t idx = find_index(key);
    return idx != kNotFound ? &values_[idx] : nullptr;
  }

  std::uint32_t insert_returning_index(const VoxelKey& key,
                                       const MapVoxel& value) {
    if (slots_.empty() || (values_.size() + 1U) * 2U > slots_.size()) {
      rehash(slots_.empty() ? 64U : slots_.size() * 2U);
    }
    const std::uint32_t value_index = static_cast<std::uint32_t>(values_.size());
    values_.push_back(value);
    insert_slot(slots_, key, value_index);
    return value_index;
  }

  void insert(const VoxelKey& key, const MapVoxel& value) {
    insert_returning_index(key, value);
  }

  template <typename Function>
  void for_each(Function&& function) const {
    for (const auto& slot : slots_) {
      if (slot.value_index != kEmpty) {
        function(slot.key, values_[slot.value_index]);
      }
    }
  }

 private:
  static constexpr std::uint32_t kEmpty =
      std::numeric_limits<std::uint32_t>::max();

  struct Slot {
    VoxelKey key{};
    std::uint32_t value_index{kEmpty};
  };

  static void insert_slot(std::vector<Slot>& slots, const VoxelKey& key,
                          std::uint32_t value_index) {
    const std::size_t mask = slots.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots[index].value_index != kEmpty) {
      index = (index + 1U) & mask;
    }
    slots[index].key = key;
    slots[index].value_index = value_index;
  }

  void rehash(std::size_t capacity) {
    std::vector<Slot> replacement(capacity);
    for (const auto& slot : slots_) {
      if (slot.value_index != kEmpty) {
        insert_slot(replacement, slot.key, slot.value_index);
      }
    }
    slots_.swap(replacement);
  }

  std::vector<Slot> slots_;
  std::vector<MapVoxel> values_;
};

// Compact 44-byte voxel storage (2.55x smaller than 112B MapVoxel):
// stores symmetric 3x3 covariance upper triangle in float32 (3.5 um resolution
// at 30 m vs ~10 mm LiDAR noise), while all aggregation/Jacobi/Gauss-Newton
// math remains full float64.
struct CompactMapVoxel {
  float mx{0.0f};
  float my{0.0f};
  float mz{0.0f};
  float c00{0.0f};
  float c01{0.0f};
  float c02{0.0f};
  float c11{0.0f};
  float c12{0.0f};
  float c22{0.0f};
  float weight{0.0f};
  float intensity{0.0f};
};

class CompactVoxelMap {
 public:
  static constexpr std::uint32_t kNotFound =
      std::numeric_limits<std::uint32_t>::max();

  bool empty() const { return values_.empty(); }
  std::size_t size() const { return values_.size(); }

  void reserve(std::size_t expected) {
    if (expected == 0U) return;
    values_.reserve(expected);
    std::size_t cap = 64U;
    while (cap < expected * 2U) cap <<= 1U;
    if (cap > slots_.size()) rehash(cap);
  }

  const CompactMapVoxel* find(const VoxelKey& key) const {
    if (slots_.empty()) return nullptr;
    const std::size_t mask = slots_.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots_[index].value_index != kEmpty) {
      if (slots_[index].key == key) return &values_[slots_[index].value_index];
      index = (index + 1U) & mask;
    }
    return nullptr;
  }

  CompactMapVoxel* find(const VoxelKey& key) {
    return const_cast<CompactMapVoxel*>(
        static_cast<const CompactVoxelMap&>(*this).find(key));
  }

  void insert(const VoxelKey& key, const CompactMapVoxel& value) {
    if (slots_.empty() || (values_.size() + 1U) * 2U > slots_.size()) {
      rehash(slots_.empty() ? 64U : slots_.size() * 2U);
    }
    const std::uint32_t value_index = static_cast<std::uint32_t>(values_.size());
    values_.push_back(value);
    insert_slot(slots_, key, value_index);
  }

  template <typename Function>
  void for_each(Function&& function) const {
    for (const auto& slot : slots_) {
      if (slot.value_index != kEmpty) {
        function(slot.key, values_[slot.value_index]);
      }
    }
  }

 private:
  static constexpr std::uint32_t kEmpty =
      std::numeric_limits<std::uint32_t>::max();

  struct Slot {
    VoxelKey key{};
    std::uint32_t value_index{kEmpty};
  };

  static void insert_slot(std::vector<Slot>& slots, const VoxelKey& key,
                          std::uint32_t value_index) {
    const std::size_t mask = slots.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots[index].value_index != kEmpty) {
      index = (index + 1U) & mask;
    }
    slots[index].key = key;
    slots[index].value_index = value_index;
  }

  void rehash(std::size_t capacity) {
    std::vector<Slot> replacement(capacity);
    for (const auto& slot : slots_) {
      if (slot.value_index != kEmpty) {
        insert_slot(replacement, slot.key, slot.value_index);
      }
    }
    slots_.swap(replacement);
  }

  std::vector<Slot> slots_;
  std::vector<CompactMapVoxel> values_;
};

// 4x4x4 Dense Voxel Block Hash Map (Space-Time Tradeoff for K3 X100):
// Reduces 27-neighbor random hash probes from 27 down to 1..8 (avg 2.38)
// and shrinks hash index table ~16x so it fits inside K3's 4 MB L2 cache.
struct VoxelBlock {
  std::uint64_t occ_mask{0ULL};
  CompactMapVoxel cells[64];
};

class VoxelBlockMap {
 public:
  bool empty() const { return voxel_count_ == 0U; }
  std::size_t size() const { return voxel_count_; }
  std::size_t block_count() const { return blocks_.size(); }

  void reserve_blocks(std::size_t expected_blocks) {
    if (expected_blocks == 0U) return;
    blocks_.reserve(expected_blocks);
    std::size_t cap = 64U;
    while (cap < expected_blocks * 2U) cap <<= 1U;
    if (cap > slots_.size()) rehash(cap);
  }

  static inline VoxelKey block_key_of(const VoxelKey& k) {
    return {k.x >> 2, k.y >> 2, k.z >> 2};
  }

  static inline std::uint32_t local_index_of(const VoxelKey& k) {
    return static_cast<std::uint32_t>(((k.x & 3) << 4) | ((k.y & 3) << 2) |
                                      (k.z & 3));
  }

  const VoxelBlock* find_block(const VoxelKey& bkey) const {
    if (slots_.empty()) return nullptr;
    const std::size_t mask = slots_.size() - 1U;
    std::size_t index = VoxelHash{}(bkey) & mask;
    while (slots_[index].block_index != kEmpty) {
      if (slots_[index].key == bkey) return &blocks_[slots_[index].block_index];
      index = (index + 1U) & mask;
    }
    return nullptr;
  }

  VoxelBlock* find_or_create_block(const VoxelKey& bkey) {
    if (slots_.empty() || (blocks_.size() + 1U) * 2U > slots_.size()) {
      rehash(slots_.empty() ? 64U : slots_.size() * 2U);
    }
    const std::size_t mask = slots_.size() - 1U;
    std::size_t index = VoxelHash{}(bkey) & mask;
    while (slots_[index].block_index != kEmpty) {
      if (slots_[index].key == bkey) return &blocks_[slots_[index].block_index];
      index = (index + 1U) & mask;
    }
    const std::uint32_t bidx = static_cast<std::uint32_t>(blocks_.size());
    blocks_.emplace_back();
    slots_[index].key = bkey;
    slots_[index].block_index = bidx;
    return &blocks_.back();
  }

  const CompactMapVoxel* find(const VoxelKey& key) const {
    const VoxelBlock* blk = find_block(block_key_of(key));
    if (blk == nullptr) return nullptr;
    const std::uint32_t li = local_index_of(key);
    return (blk->occ_mask & (1ULL << li)) ? &blk->cells[li] : nullptr;
  }

  // Returns true if a brand-new voxel was created, false if existing voxel found
  bool find_or_insert(const VoxelKey& key, const CompactMapVoxel& init_val,
                      CompactMapVoxel*& out_ptr) {
    VoxelBlock* blk = find_or_create_block(block_key_of(key));
    const std::uint32_t li = local_index_of(key);
    const std::uint64_t bit = 1ULL << li;
    if ((blk->occ_mask & bit) == 0ULL) {
      blk->occ_mask |= bit;
      blk->cells[li] = init_val;
      ++voxel_count_;
      out_ptr = &blk->cells[li];
      return true;
    }
    out_ptr = &blk->cells[li];
    return false;
  }

  template <typename Function>
  void for_each(Function&& function) const {
    for (const auto& slot : slots_) {
      if (slot.block_index == kEmpty) continue;
      const VoxelKey& bk = slot.key;
      const VoxelBlock& blk = blocks_[slot.block_index];
      std::uint64_t m = blk.occ_mask;
      while (m != 0ULL) {
        const unsigned bit = static_cast<unsigned>(__builtin_ctzll(m));
        m &= (m - 1ULL);
        const VoxelKey vk{(bk.x << 2) | static_cast<std::int32_t>((bit >> 4) & 3U),
                          (bk.y << 2) | static_cast<std::int32_t>((bit >> 2) & 3U),
                          (bk.z << 2) | static_cast<std::int32_t>(bit & 3U)};
        function(vk, blk.cells[bit]);
      }
    }
  }

 private:
  static constexpr std::uint32_t kEmpty =
      std::numeric_limits<std::uint32_t>::max();

  struct Slot {
    VoxelKey key{};
    std::uint32_t block_index{kEmpty};
  };

  static void insert_slot(std::vector<Slot>& slots, const VoxelKey& key,
                          std::uint32_t block_index) {
    const std::size_t mask = slots.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots[index].block_index != kEmpty) {
      index = (index + 1U) & mask;
    }
    slots[index].key = key;
    slots[index].block_index = block_index;
  }

  void rehash(std::size_t capacity) {
    std::vector<Slot> replacement(capacity);
    for (const auto& slot : slots_) {
      if (slot.block_index != kEmpty) {
        insert_slot(replacement, slot.key, slot.block_index);
      }
    }
    slots_.swap(replacement);
  }

  std::vector<Slot> slots_;
  std::vector<VoxelBlock> blocks_;
  std::size_t voxel_count_{0};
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
  double min_range{0.0};
  double max_range{0.0};
  double estimate_gyro_bias_s{0.0};
  std::uint32_t min_voxel_points{1};
  double cov_regularization{1.0e-5};
  bool gicp_plane_cov{false};
  double plane_epsilon{1.0e-3};
  bool point_to_plane{false};
  double plane_ratio{0.08};
  double plane_sigma{0.01};
  std::size_t init_frames{1};
  double imu_rot_prior_deg{0.0};
  bool geman_mcclure{false};
  double robust_threshold{7.815};
  double max_correspondence_dist{0.0};
  double trans_eps{1.0e-4};
  double rot_eps{1.0e-3};
  bool high_precision{false};
  bool handheld{false};
  bool lio_iekf{false};
  std::filesystem::path calib_path;
  bool constant_velocity{false};
  bool stream_json{false};
  std::string live_udp_host;
  double live_seconds{30.0};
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

inline void cpu_pause_hint() {
#if defined(__riscv)
  // RISC-V Zihintpause (0x0100000f): low-power spin wait, NOP if unsupported
  asm volatile(".word 0x0100000f" ::: "memory");
#else
  asm volatile("" ::: "memory");
#endif
}

class WorkerPool {
 public:
  explicit WorkerPool(int threads) : thread_count_(std::max(threads, 1)) {
    for (int index = 1; index < thread_count_; ++index) {
      workers_.emplace_back(&WorkerPool::worker_loop, this);
    }
  }

  ~WorkerPool() {
    stopping_.store(true, std::memory_order_release);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      generation_.fetch_add(1U, std::memory_order_release);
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

    body_ = &body;
    task_count_ = count;
    task_grain_ = std::max<std::size_t>(grain, 1U);
    next_.store(0U, std::memory_order_relaxed);
    completed_workers_.store(0U, std::memory_order_relaxed);
    generation_.fetch_add(1U, std::memory_order_seq_cst);

    if (sleeping_workers_.load(std::memory_order_seq_cst) > 0U) {
      std::lock_guard<std::mutex> lock(mutex_);
      start_cv_.notify_all();
    }

    while (true) {
      const std::size_t begin =
          next_.fetch_add(task_grain_, std::memory_order_relaxed);
      if (begin >= count) break;
      const std::size_t end = std::min(count, begin + task_grain_);
      for (std::size_t index = begin; index < end; ++index) body(index);
    }

    const std::size_t expected = workers_.size();
    while (completed_workers_.load(std::memory_order_acquire) < expected) {
      cpu_pause_hint();
    }
    body_ = nullptr;
  }

 private:
  void worker_loop() {
    constexpr std::uint32_t kSpinBeforePark = 24000U;
    std::uint64_t seen_generation = 0U;
    while (true) {
      std::uint64_t cur_gen = generation_.load(std::memory_order_acquire);
      if (cur_gen == seen_generation) {
        std::uint32_t spins = 0U;
        while (cur_gen == seen_generation && spins < kSpinBeforePark) {
          if (stopping_.load(std::memory_order_relaxed)) return;
          cpu_pause_hint();
          cur_gen = generation_.load(std::memory_order_acquire);
          ++spins;
        }
        if (cur_gen == seen_generation) {
          sleeping_workers_.fetch_add(1U, std::memory_order_seq_cst);
          {
            std::unique_lock<std::mutex> lock(mutex_);
            start_cv_.wait(lock, [this, seen_generation] {
              return stopping_.load(std::memory_order_relaxed) ||
                     generation_.load(std::memory_order_seq_cst) !=
                         seen_generation;
            });
          }
          sleeping_workers_.fetch_sub(1U, std::memory_order_seq_cst);
          if (stopping_.load(std::memory_order_acquire)) return;
          cur_gen = generation_.load(std::memory_order_acquire);
        }
      }
      if (stopping_.load(std::memory_order_acquire)) return;
      seen_generation = cur_gen;

      while (true) {
        const std::size_t begin =
            next_.fetch_add(task_grain_, std::memory_order_relaxed);
        if (begin >= task_count_) break;
        const std::size_t end = std::min(task_count_, begin + task_grain_);
        for (std::size_t index = begin; index < end; ++index) {
          (*body_)(index);
        }
      }

      completed_workers_.fetch_add(1U, std::memory_order_release);
    }
  }

  int thread_count_{1};
  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable start_cv_;
  const std::function<void(std::size_t)>* body_{nullptr};
  std::size_t task_count_{0};
  std::size_t task_grain_{1};
  alignas(64) std::atomic<std::uint64_t> generation_{0};
  alignas(64) std::atomic<std::size_t> completed_workers_{0};
  alignas(64) std::atomic<std::uint32_t> sleeping_workers_{0};
  alignas(64) std::atomic<bool> stopping_{false};
  alignas(64) std::atomic<std::size_t> next_{0};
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
    } else if (argument == "--min-range") {
      args.min_range = std::stod(value());
    } else if (argument == "--max-range") {
      args.max_range = std::stod(value());
    } else if (argument == "--estimate-gyro-bias-s") {
      args.estimate_gyro_bias_s = std::stod(value());
    } else if (argument == "--min-voxel-points") {
      args.min_voxel_points =
          static_cast<std::uint32_t>(std::stoul(value()));
    } else if (argument == "--cov-regularization") {
      args.cov_regularization = std::stod(value());
    } else if (argument == "--gicp-plane-cov") {
      args.gicp_plane_cov = true;
    } else if (argument == "--plane-epsilon") {
      args.plane_epsilon = std::stod(value());
    } else if (argument == "--point-to-plane") {
      args.point_to_plane = true;
    } else if (argument == "--plane-ratio") {
      args.plane_ratio = std::stod(value());
    } else if (argument == "--plane-sigma") {
      args.plane_sigma = std::stod(value());
    } else if (argument == "--init-frames") {
      args.init_frames = static_cast<std::size_t>(std::stoull(value()));
    } else if (argument == "--imu-rot-prior-deg") {
      args.imu_rot_prior_deg = std::stod(value());
    } else if (argument == "--geman-mcclure") {
      args.geman_mcclure = true;
    } else if (argument == "--robust-threshold") {
      args.robust_threshold = std::stod(value());
    } else if (argument == "--max-correspondence-dist") {
      args.max_correspondence_dist = std::stod(value());
    } else if (argument == "--trans-eps") {
      args.trans_eps = std::stod(value());
    } else if (argument == "--rot-eps") {
      args.rot_eps = std::stod(value());
    } else if (argument == "--high-precision") {
      args.high_precision = true;
      args.filter_zero_points = true;
      args.min_range = 0.35;
      args.max_range = 30.0;
      args.estimate_gyro_bias_s = 0.5;
      args.frame_ms = 200.0;
      args.point_to_plane = true;
      args.plane_ratio = 0.04;
      args.plane_sigma = 0.006;
      args.init_frames = 3;
      args.imu_rot_prior_deg = 0.005;
      args.geman_mcclure = true;
      args.robust_threshold = 3.841;
      args.source_leaf = 0.04;
      args.map_leaf = 0.06;
      args.neighbors = 15;
      args.max_iterations = 10;
      args.trans_eps = 1.0e-5;
      args.rot_eps = 1.0e-4;
    } else if (argument == "--constant-velocity") {
      args.constant_velocity = true;
    } else if (argument == "--lio-iekf") {
      args.lio_iekf = true;
      args.point_to_plane = true;
      args.geman_mcclure = true;
      args.filter_zero_points = true;
      if (args.min_range == 0.0) args.min_range = 0.35;
      if (args.max_range == 0.0) args.max_range = 30.0;
      if (args.estimate_gyro_bias_s == 0.0) args.estimate_gyro_bias_s = 0.5;
    } else if (argument == "--calib") {
      args.calib_path = value();
    } else if (argument == "--stream-json") {
      args.stream_json = true;
    } else if (argument == "--live-udp") {
      args.live_udp_host = value();
    } else if (argument == "--seconds") {
      args.live_seconds = std::stod(value());
    } else if (argument == "--handheld") {
      args.handheld = true;
      args.filter_zero_points = true;
      args.min_range = 0.40;
      args.max_range = 25.0;
      args.estimate_gyro_bias_s = 0.5;
      args.frame_ms = 100.0;
      args.point_to_plane = true;
      args.plane_ratio = 0.05;
      args.plane_sigma = 0.008;
      args.init_frames = 3;
      args.imu_rot_prior_deg = 0.0;
      args.constant_velocity = true;
      args.geman_mcclure = true;
      args.robust_threshold = 5.0;
      args.source_leaf = 0.05;
      args.map_leaf = 0.08;
      args.neighbors = 15;
      args.max_iterations = 10;
      args.trans_eps = 1.0e-4;
      args.rot_eps = 1.0e-3;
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
  if (args.live_udp_host.empty() &&
      (args.points.empty() || args.imu.empty())) {
    throw std::runtime_error(
        "--points and --imu (or --live-udp <host>) are required");
  }
  if (args.output.empty()) {
    throw std::runtime_error("--output is required");
  }
  if (args.frame_ms <= 0.0 || args.source_leaf <= 0.0 ||
      args.map_leaf <= 0.0 || args.max_iterations <= 0 ||
      args.neighbors <= 0 || args.threads < 0 ||
      args.min_frame_fill <= 0.0 ||
      args.min_frame_fill > 1.0 || args.print_every == 0U ||
      args.min_range < 0.0 || args.max_range < 0.0 ||
      (args.max_range > 0.0 && args.max_range <= args.min_range) ||
      args.estimate_gyro_bias_s < 0.0 || args.min_voxel_points == 0U ||
      args.cov_regularization <= 0.0 || args.max_correspondence_dist < 0.0 ||
      args.trans_eps <= 0.0 || args.rot_eps <= 0.0) {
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

Vec3 vector_from_rotation(const Quaternion& q_in) {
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

// Plane-verified GICP covariance conditioning via 3x3 symmetric Jacobi
// eigendecomposition. Only genuinely planar voxels (weight >= 4, lambda_2 > 1e-5,
// lambda_3 / lambda_2 < 0.25) receive sharp plane-normal stiffness
// (normal_var = tangent_var * plane_epsilon); collinear or sparse voxels receive
// isotropic high variance so they cannot inject false normal constraints.
bool plane_regularize_covariance(const Mat3& covariance, double weight,
                                 double plane_epsilon, Mat3& out,
                                 double tangent_var = 0.02) {
  if (weight < 4.0) {
    out = {};
    out.value[0][0] = tangent_var;
    out.value[1][1] = tangent_var;
    out.value[2][2] = tangent_var;
    return false;
  }
  Mat3 a = covariance;
  Mat3 v{};
  v.value[0][0] = 1.0;
  v.value[1][1] = 1.0;
  v.value[2][2] = 1.0;
  for (int sweep = 0; sweep < 15; ++sweep) {
    const double off =
        a.value[0][1] * a.value[0][1] + a.value[0][2] * a.value[0][2] +
        a.value[1][2] * a.value[1][2];
    if (off < 1.0e-24) break;
    constexpr std::array<std::pair<std::size_t, std::size_t>, 3> kPairs{
        {{0, 1}, {0, 2}, {1, 2}}};
    for (const auto& pair : kPairs) {
      const std::size_t p = pair.first;
      const std::size_t q = pair.second;
      const double apq = a.value[p][q];
      if (std::abs(apq) < 1.0e-18) continue;
      const double angle =
          0.5 * std::atan2(2.0 * apq, a.value[q][q] - a.value[p][p]);
      const double c = std::cos(angle);
      const double s = std::sin(angle);
      for (std::size_t i = 0; i < 3; ++i) {
        const double aip = a.value[i][p];
        const double aiq = a.value[i][q];
        a.value[i][p] = c * aip - s * aiq;
        a.value[i][q] = s * aip + c * aiq;
      }
      for (std::size_t i = 0; i < 3; ++i) {
        const double api = a.value[p][i];
        const double aqi = a.value[q][i];
        a.value[p][i] = c * api - s * aqi;
        a.value[q][i] = s * api + c * aqi;
      }
      for (std::size_t i = 0; i < 3; ++i) {
        const double vip = v.value[i][p];
        const double viq = v.value[i][q];
        v.value[i][p] = c * vip - s * viq;
        v.value[i][q] = s * vip + c * viq;
      }
    }
  }
  std::array<std::size_t, 3> order{0, 1, 2};
  std::sort(order.begin(), order.end(), [&](std::size_t lhs, std::size_t rhs) {
    return a.value[lhs][lhs] > a.value[rhs][rhs];
  });
  const double l1 = std::max(a.value[order[0]][order[0]], 0.0);
  const double l2 = std::max(a.value[order[1]][order[1]], 0.0);
  const double l3 = std::max(a.value[order[2]][order[2]], 0.0);
  const bool is_planar = (l2 > 1.0e-5) && (l3 < 0.25 * l2);
  if (!is_planar) {
    out = {};
    out.value[0][0] = tangent_var;
    out.value[1][1] = tangent_var;
    out.value[2][2] = tangent_var;
    return false;
  }
  const double t_var = std::max(l1, tangent_var);
  const double n_var = t_var * plane_epsilon;
  std::array<double, 3> evals{t_var, t_var, t_var};
  evals[order[2]] = n_var;
  out = {};
  for (std::size_t r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < 3; ++c) {
      out.value[r][c] = evals[0] * v.value[r][0] * v.value[c][0] +
                        evals[1] * v.value[r][1] * v.value[c][1] +
                        evals[2] * v.value[r][2] * v.value[c][2];
    }
  }
  return true;
}

bool extract_plane_normal(const Mat3& covariance, double max_plane_ratio,
                          Vec3& normal, double& lambda3) {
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
  normal = {v[0][i2], v[1][i2], v[2][i2]};
  const double n_norm = norm(normal);
  if (n_norm <= 1.0e-12) return false;
  normal = scale(normal, 1.0 / n_norm);
  lambda3 = l3;
  return true;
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

std::vector<double> parse_json_numbers_after(const std::string& text,
                                             const std::string& key,
                                             std::size_t expected) {
  const std::size_t pos = text.find("\"" + key + "\"");
  if (pos == std::string::npos) return {};
  const std::size_t colon = text.find(':', pos + key.size() + 2U);
  if (colon == std::string::npos) return {};
  std::vector<double> out;
  std::size_t i = colon + 1U;
  while (i < text.size() && out.size() < expected) {
    const char ch = text[i];
    if ((ch >= '0' && ch <= '9') || ch == '-' || ch == '+') {
      char* end_ptr = nullptr;
      const double v = std::strtod(text.c_str() + i, &end_ptr);
      if (end_ptr != text.c_str() + i) {
        out.push_back(v);
        i = static_cast<std::size_t>(end_ptr - text.c_str());
        continue;
      }
    } else if (ch == '}' && expected == 1U) {
      break;
    }
    ++i;
  }
  return out;
}

ImuCalibration load_imu_calibration(const std::filesystem::path& path) {
  ImuCalibration calib;
  if (path.empty()) return calib;
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("could not open calibration file: " +
                             path.string());
  }
  std::ostringstream ss;
  ss << input.rdbuf();
  const std::string text = ss.str();
  const auto r_vals = parse_json_numbers_after(text, "R_imu_to_lidar", 9U);
  if (r_vals.size() == 9U) {
    for (std::size_t r = 0; r < 3; ++r) {
      for (std::size_t c = 0; c < 3; ++c) {
        calib.r_imu_to_lidar.value[r][c] = r_vals[r * 3U + c];
      }
    }
  }
  const auto t_vals = parse_json_numbers_after(text, "t_imu_in_lidar_m", 3U);
  if (t_vals.size() == 3U) {
    calib.t_imu_in_lidar = {t_vals[0], t_vals[1], t_vals[2]};
  }
  const auto bg_vals = parse_json_numbers_after(text, "gyro_bias_rad_s", 3U);
  if (bg_vals.size() == 3U) {
    calib.gyro_bias = {bg_vals[0], bg_vals[1], bg_vals[2]};
  }
  const auto sc_vals =
      parse_json_numbers_after(text, "accel_scale_to_m_s2", 1U);
  if (sc_vals.size() == 1U && sc_vals[0] > 0.0) {
    calib.accel_scale = sc_vals[0];
  }
  const auto td_vals = parse_json_numbers_after(text, "time_offset_s", 1U);
  if (td_vals.size() == 1U) {
    calib.time_offset_s = td_vals[0];
  }
  calib.loaded = true;
  return calib;
}

Vec3 mat3_vec(const Mat3& m, const Vec3& v) {
  return {
      m.value[0][0] * v.x + m.value[0][1] * v.y + m.value[0][2] * v.z,
      m.value[1][0] * v.x + m.value[1][1] * v.y + m.value[1][2] * v.z,
      m.value[2][0] * v.x + m.value[2][1] * v.y + m.value[2][2] * v.z,
  };
}

std::vector<ImuSample> load_imu(const std::filesystem::path& path,
                                const ImuCalibration& calib = {}) {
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
    Vec3 g{static_cast<double>(raw.gyro_x), static_cast<double>(raw.gyro_y),
           static_cast<double>(raw.gyro_z)};
    Vec3 a{static_cast<double>(raw.acc_x), static_cast<double>(raw.acc_y),
           static_cast<double>(raw.acc_z)};
    std::uint64_t ts = record.sensor_timestamp_ns;
    if (calib.loaded) {
      g = mat3_vec(calib.r_imu_to_lidar, g);
      a = mat3_vec(calib.r_imu_to_lidar, scale(a, calib.accel_scale));
      const std::int64_t shifted =
          static_cast<std::int64_t>(ts) +
          static_cast<std::int64_t>(std::llround(calib.time_offset_s * 1.0e9));
      ts = shifted > 0 ? static_cast<std::uint64_t>(shifted) : 0U;
    }
    samples.push_back({ts, g, a});
  }
  std::sort(samples.begin(), samples.end(),
            [](const ImuSample& left, const ImuSample& right) {
              return left.timestamp_ns < right.timestamp_ns;
            });
  return samples;
}

Vec3 estimate_gyro_bias(const std::vector<ImuSample>& samples,
                        double window_seconds) {
  if (samples.empty() || window_seconds <= 0.0) return {};
  const std::uint64_t end_ns =
      samples.front().timestamp_ns +
      static_cast<std::uint64_t>(window_seconds * 1.0e9);
  Vec3 sum{};
  std::size_t count = 0;
  for (const auto& sample : samples) {
    if (sample.timestamp_ns > end_ns && count > 0U) break;
    sum = add(sum, sample.gyro);
    ++count;
  }
  return count > 0U ? scale(sum, 1.0 / static_cast<double>(count)) : Vec3{};
}

std::vector<Quaternion> build_orientation(
    const std::vector<ImuSample>& samples, const Vec3& gyro_bias = {},
    bool subtract_bias = false) {
  std::vector<Quaternion> orientations(samples.size());
  for (std::size_t index = 1; index < samples.size(); ++index) {
    const double seconds =
        static_cast<double>(samples[index].timestamp_ns -
                            samples[index - 1].timestamp_ns) /
        1.0e9;
    Vec3 average{
        0.5 * (samples[index].gyro.x + samples[index - 1].gyro.x),
        0.5 * (samples[index].gyro.y + samples[index - 1].gyro.y),
        0.5 * (samples[index].gyro.z + samples[index - 1].gyro.z),
    };
    if (subtract_bias) {
      average = subtract(average, gyro_bias);
    }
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

class FlatAccumulatorMap {
 public:
  void reset(std::size_t expected) {
    keys_.clear();
    values_.clear();
    std::size_t cap = 64U;
    while (cap < std::max<std::size_t>(expected * 2U, 64U)) cap <<= 1U;
    if (slots_.size() < cap) {
      slots_.assign(cap, Slot{});
    } else {
      for (const std::size_t used : used_slots_) {
        slots_[used].value_index = kEmpty;
      }
    }
    used_slots_.clear();
    keys_.reserve(expected);
    values_.reserve(expected);
    used_slots_.reserve(expected);
  }

  Accumulator& operator[](const VoxelKey& key) {
    if ((values_.size() + 1U) * 2U > slots_.size()) {
      rehash(slots_.size() * 2U);
    }
    const std::size_t mask = slots_.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots_[index].value_index != kEmpty) {
      if (slots_[index].key == key) return values_[slots_[index].value_index];
      index = (index + 1U) & mask;
    }
    const std::uint32_t value_index =
        static_cast<std::uint32_t>(values_.size());
    keys_.push_back(key);
    values_.emplace_back();
    slots_[index].key = key;
    slots_[index].value_index = value_index;
    used_slots_.push_back(index);
    return values_.back();
  }

  std::size_t size() const { return values_.size(); }
  const VoxelKey& key_at(std::size_t index) const { return keys_[index]; }
  const Accumulator& value_at(std::size_t index) const { return values_[index]; }

 private:
  static constexpr std::uint32_t kEmpty =
      std::numeric_limits<std::uint32_t>::max();

  struct Slot {
    VoxelKey key{};
    std::uint32_t value_index{kEmpty};
  };

  void rehash(std::size_t capacity) {
    slots_.assign(capacity, Slot{});
    used_slots_.clear();
    const std::size_t mask = capacity - 1U;
    for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(keys_.size());
         ++i) {
      std::size_t idx = VoxelHash{}(keys_[i]) & mask;
      while (slots_[idx].value_index != kEmpty) {
        idx = (idx + 1U) & mask;
      }
      slots_[idx].key = keys_[i];
      slots_[idx].value_index = i;
      used_slots_.push_back(idx);
    }
  }

  std::vector<Slot> slots_;
  std::vector<std::size_t> used_slots_;
  std::vector<VoxelKey> keys_;
  std::vector<Accumulator> values_;
};

std::vector<SourceVoxel> voxelize(const Frame& frame, double leaf,
                                  bool use_rvv,
                                  std::uint32_t min_voxel_points = 1U,
                                  double cov_regularization = 1.0e-5,
                                  FlatAccumulatorMap* scratch_map = nullptr) {
  FlatAccumulatorMap local_map;
  FlatAccumulatorMap& accumulators = scratch_map ? *scratch_map : local_map;
  accumulators.reset(frame.points.size() / 2U + 1U);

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

  const double inv_leaf = 1.0 / leaf;
  for (; point_index < frame.points.size(); ++point_index) {
    const auto& point = frame.points[point_index];
    const double x = point.position.x;
    const double y = point.position.y;
    const double z = point.position.z;
    const VoxelKey key{static_cast<std::int32_t>(std::floor(x * inv_leaf)),
                       static_cast<std::int32_t>(std::floor(y * inv_leaf)),
                       static_cast<std::int32_t>(std::floor(z * inv_leaf))};
    auto& accumulator = accumulators[key];
    accumulator.sum.x += x;
    accumulator.sum.y += y;
    accumulator.sum.z += z;
    accumulator.second.value[0][0] += x * x;
    accumulator.second.value[0][1] += x * y;
    accumulator.second.value[0][2] += x * z;
    accumulator.second.value[1][1] += y * y;
    accumulator.second.value[1][2] += y * z;
    accumulator.second.value[2][2] += z * z;
    accumulator.intensity_sum += point.intensity;
    ++accumulator.count;
  }

  struct KeyIdx {
    std::int32_t x;
    std::int32_t y;
    std::int32_t z;
    std::uint32_t idx;
  };
  std::vector<KeyIdx> order;
  order.reserve(accumulators.size());
  for (std::size_t idx = 0; idx < accumulators.size(); ++idx) {
    if (accumulators.value_at(idx).count < min_voxel_points) continue;
    const auto& key = accumulators.key_at(idx);
    order.push_back({key.x, key.y, key.z, static_cast<std::uint32_t>(idx)});
  }
  std::sort(order.begin(), order.end(),
            [](const KeyIdx& left, const KeyIdx& right) {
              if (left.x != right.x) return left.x < right.x;
              if (left.y != right.y) return left.y < right.y;
              return left.z < right.z;
            });

  std::vector<SourceVoxel> voxels;
  voxels.reserve(order.size());
  for (const auto& item : order) {
    const VoxelKey key{item.x, item.y, item.z};
    const auto& acc = accumulators.value_at(item.idx);
    const double inverse_count = 1.0 / static_cast<double>(acc.count);
    const double mx = acc.sum.x * inverse_count;
    const double my = acc.sum.y * inverse_count;
    const double mz = acc.sum.z * inverse_count;
    Mat3 covariance{};
    covariance.value[0][0] =
        acc.second.value[0][0] * inverse_count - mx * mx + cov_regularization;
    covariance.value[0][1] =
        acc.second.value[0][1] * inverse_count - mx * my;
    covariance.value[0][2] =
        acc.second.value[0][2] * inverse_count - mx * mz;
    covariance.value[1][1] =
        acc.second.value[1][1] * inverse_count - my * my + cov_regularization;
    covariance.value[1][2] =
        acc.second.value[1][2] * inverse_count - my * mz;
    covariance.value[2][2] =
        acc.second.value[2][2] * inverse_count - mz * mz + cov_regularization;
    covariance.value[1][0] = covariance.value[0][1];
    covariance.value[2][0] = covariance.value[0][2];
    covariance.value[2][1] = covariance.value[1][2];
    voxels.push_back(
        {key, {mx, my, mz}, covariance,
         acc.intensity_sum * inverse_count,
         static_cast<double>(acc.count)});
  }
  return voxels;
}

struct ParallelVoxelScratch {
  static constexpr std::size_t kBuckets = 8U;
  struct BinnedPoint {
    VoxelKey key;
    std::uint32_t point_idx;
  };
  std::array<std::array<std::vector<BinnedPoint>, kBuckets>, kBuckets> bins;
  std::array<FlatAccumulatorMap, kBuckets> maps;
  std::array<std::vector<SourceVoxel>, kBuckets> bucket_voxels;
};

std::vector<SourceVoxel> voxelize_parallel(
    const Frame& frame, double leaf, WorkerPool& pool,
    std::uint32_t min_voxel_points, double cov_regularization,
    ParallelVoxelScratch& scratch) {
  constexpr std::size_t kB = ParallelVoxelScratch::kBuckets;
  const std::size_t n_pts = frame.points.size();
  if (n_pts == 0U) return {};
  const double inv_leaf = 1.0 / leaf;
  const std::size_t per_worker = (n_pts + kB - 1U) / kB;

  // Stage 1: parallel key computation & hash-partitioning into disjoint buckets
  pool.run(kB, [&](std::size_t t) {
    auto& my_bins = scratch.bins[t];
    for (std::size_t b = 0; b < kB; ++b) {
      my_bins[b].clear();
      my_bins[b].reserve(per_worker / kB + 32U);
    }
    const std::size_t begin = t * per_worker;
    const std::size_t end = std::min(n_pts, begin + per_worker);
    for (std::size_t idx = begin; idx < end; ++idx) {
      const Vec3& p = frame.points[idx].position;
      const VoxelKey key{static_cast<std::int32_t>(std::floor(p.x * inv_leaf)),
                         static_cast<std::int32_t>(std::floor(p.y * inv_leaf)),
                         static_cast<std::int32_t>(std::floor(p.z * inv_leaf))};
      // Spatial-slab partitioning preserves 3D spatial locality for O4/O9 cache reuse
      // while keeping bucket key spaces strictly disjoint (lock-free).
      const std::size_t b =
          static_cast<std::size_t>((key.x >> 3) & static_cast<std::int32_t>(kB - 1U));
      my_bins[b].push_back({key, static_cast<std::uint32_t>(idx)});
    }
  }, 1U);

  // Stage 2: lock-free per-bucket accumulation, lightweight sort & SourceVoxel build
  struct KeyIdx {
    std::int32_t x, y, z;
    std::uint32_t idx;
  };
  pool.run(kB, [&](std::size_t b) {
    std::size_t total_in_bucket = 0;
    for (std::size_t t = 0; t < kB; ++t) {
      total_in_bucket += scratch.bins[t][b].size();
    }
    auto& acc_map = scratch.maps[b];
    acc_map.reset(total_in_bucket / 2U + 16U);
    for (std::size_t t = 0; t < kB; ++t) {
      for (const auto& bp : scratch.bins[t][b]) {
        const auto& pt = frame.points[bp.point_idx];
        const double x = pt.position.x;
        const double y = pt.position.y;
        const double z = pt.position.z;
        auto& acc = acc_map[bp.key];
        acc.sum.x += x;
        acc.sum.y += y;
        acc.sum.z += z;
        acc.second.value[0][0] += x * x;
        acc.second.value[0][1] += x * y;
        acc.second.value[0][2] += x * z;
        acc.second.value[1][1] += y * y;
        acc.second.value[1][2] += y * z;
        acc.second.value[2][2] += z * z;
        acc.intensity_sum += pt.intensity;
        ++acc.count;
      }
    }
    std::vector<KeyIdx> order;
    order.reserve(acc_map.size());
    for (std::size_t idx = 0; idx < acc_map.size(); ++idx) {
      if (acc_map.value_at(idx).count < min_voxel_points) continue;
      const auto& key = acc_map.key_at(idx);
      order.push_back({key.x, key.y, key.z, static_cast<std::uint32_t>(idx)});
    }
    std::sort(order.begin(), order.end(),
              [](const KeyIdx& left, const KeyIdx& right) {
                if (left.x != right.x) return left.x < right.x;
                if (left.y != right.y) return left.y < right.y;
                return left.z < right.z;
              });
    auto& out = scratch.bucket_voxels[b];
    out.clear();
    out.reserve(order.size());
    for (const auto& item : order) {
      const VoxelKey key{item.x, item.y, item.z};
      const auto& acc = acc_map.value_at(item.idx);
      const double inv_c = 1.0 / static_cast<double>(acc.count);
      const double mx = acc.sum.x * inv_c;
      const double my = acc.sum.y * inv_c;
      const double mz = acc.sum.z * inv_c;
      Mat3 cov{};
      cov.value[0][0] = acc.second.value[0][0] * inv_c - mx * mx + cov_regularization;
      cov.value[0][1] = acc.second.value[0][1] * inv_c - mx * my;
      cov.value[0][2] = acc.second.value[0][2] * inv_c - mx * mz;
      cov.value[1][1] = acc.second.value[1][1] * inv_c - my * my + cov_regularization;
      cov.value[1][2] = acc.second.value[1][2] * inv_c - my * mz;
      cov.value[2][2] = acc.second.value[2][2] * inv_c - mz * mz + cov_regularization;
      cov.value[1][0] = cov.value[0][1];
      cov.value[2][0] = cov.value[0][2];
      cov.value[2][1] = cov.value[1][2];
      out.push_back({key, {mx, my, mz}, cov, acc.intensity_sum * inv_c,
                     static_cast<double>(acc.count)});
    }
  }, 1U);

  std::size_t total_voxels = 0;
  for (std::size_t b = 0; b < kB; ++b) total_voxels += scratch.bucket_voxels[b].size();
  std::vector<SourceVoxel> voxels;
  voxels.reserve(total_voxels);
  for (std::size_t b = 0; b < kB; ++b) {
    voxels.insert(voxels.end(), scratch.bucket_voxels[b].begin(),
                  scratch.bucket_voxels[b].end());
  }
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
                                     int neighbors,
                                     double cov_regularization = 1.0e-5) {
  if (candidates.count == 0U) {
    return {{false}, {}, {}, 0U, 0U};
  }
  const std::size_t selected = std::min<std::size_t>(
      static_cast<std::size_t>(neighbors), candidates.count);
  const MapCandidate* __restrict__ list = candidates.candidates.data();
  CandidateSet sorted_copy;
  if (candidates.count > selected) {
    sorted_copy = candidates;
    const auto by_distance = [](const MapCandidate& left,
                                const MapCandidate& right) {
      return left.distance_squared < right.distance_squared;
    };
    std::partial_sort(sorted_copy.candidates.begin(),
                      sorted_copy.candidates.begin() + selected,
                      sorted_copy.candidates.begin() + sorted_copy.count,
                      by_distance);
    list = sorted_copy.candidates.data();
  }
  double total_weight = 0.0;
  double mx = 0.0;
  double my = 0.0;
  double mz = 0.0;
  for (std::size_t index = 0; index < selected; ++index) {
    const MapVoxel* __restrict__ v = list[index].voxel;
    const double weight = v->weight;
    total_weight += weight;
    mx += v->mean.x * weight;
    my += v->mean.y * weight;
    mz += v->mean.z * weight;
  }
  if (total_weight <= 0.0) return {{false}, {}, {}, 0U, 0U};
  const double inverse_weight = 1.0 / total_weight;
  mx *= inverse_weight;
  my *= inverse_weight;
  mz *= inverse_weight;
  double c00 = 0.0;
  double c01 = 0.0;
  double c02 = 0.0;
  double c11 = 0.0;
  double c12 = 0.0;
  double c22 = 0.0;
  for (std::size_t index = 0; index < selected; ++index) {
    const MapVoxel* __restrict__ v = list[index].voxel;
    const double w = v->weight;
    const double dx = v->mean.x - mx;
    const double dy = v->mean.y - my;
    const double dz = v->mean.z - mz;
    c00 += w * (v->covariance.value[0][0] + dx * dx);
    c01 += w * (v->covariance.value[0][1] + dx * dy);
    c02 += w * (v->covariance.value[0][2] + dx * dz);
    c11 += w * (v->covariance.value[1][1] + dy * dy);
    c12 += w * (v->covariance.value[1][2] + dy * dz);
    c22 += w * (v->covariance.value[2][2] + dz * dz);
  }
  Mat3 covariance{};
  covariance.value[0][0] = c00 * inverse_weight + cov_regularization;
  covariance.value[0][1] = c01 * inverse_weight;
  covariance.value[0][2] = c02 * inverse_weight;
  covariance.value[1][0] = covariance.value[0][1];
  covariance.value[1][1] = c11 * inverse_weight + cov_regularization;
  covariance.value[1][2] = c12 * inverse_weight;
  covariance.value[2][0] = covariance.value[0][2];
  covariance.value[2][1] = covariance.value[1][2];
  covariance.value[2][2] = c22 * inverse_weight + cov_regularization;
  return {true, {mx, my, mz}, covariance,
          static_cast<std::uint32_t>(candidates.count),
          static_cast<std::uint32_t>(selected)};
}

inline VoxelKey voxel_key_inv(const Vec3& point, double inv_leaf) {
  return {static_cast<std::int32_t>(std::floor(point.x * inv_leaf)),
          static_cast<std::int32_t>(std::floor(point.y * inv_leaf)),
          static_cast<std::int32_t>(std::floor(point.z * inv_leaf))};
}

TargetAggregate query_and_aggregate_p2p(const VoxelBlockMap& map,
                                        const Vec3& world_source,
                                        double leaf, double inv_leaf,
                                        int neighbors,
                                        double cov_regularization = 1.0e-5) {
  const VoxelKey base = voxel_key_inv(world_source, inv_leaf);
  const std::int32_t x0 = base.x - 1, x1 = base.x + 1;
  const std::int32_t y0 = base.y - 1, y1 = base.y + 1;
  const std::int32_t z0 = base.z - 1, z1 = base.z + 1;
  const std::int32_t bx0 = x0 >> 2, bx1 = x1 >> 2;
  const std::int32_t by0 = y0 >> 2, by1 = y1 >> 2;
  const std::int32_t bz0 = z0 >> 2, bz1 = z1 >> 2;

  const CompactMapVoxel* ptrs[27];
  VoxelKey keys[27];
  std::size_t count = 0;

  for (std::int32_t bx = bx0; bx <= bx1; ++bx) {
    const std::int32_t bx_base = bx << 2;
    const int lx0 = std::max(0, static_cast<int>(x0 - bx_base));
    const int lx1 = std::min(3, static_cast<int>(x1 - bx_base));
    std::uint64_t mask_x = 0ULL;
    for (int lx = lx0; lx <= lx1; ++lx) mask_x |= (0xFFFFULL << (lx * 16));

    for (std::int32_t by = by0; by <= by1; ++by) {
      const std::int32_t by_base = by << 2;
      const int ly0 = std::max(0, static_cast<int>(y0 - by_base));
      const int ly1 = std::min(3, static_cast<int>(y1 - by_base));
      std::uint64_t y16 = 0ULL;
      for (int ly = ly0; ly <= ly1; ++ly) y16 |= (0xFULL << (ly * 4));
      const std::uint64_t mask_xy = mask_x & (0x0001000100010001ULL * y16);

      for (std::int32_t bz = bz0; bz <= bz1; ++bz) {
        const VoxelBlock* blk = map.find_block({bx, by, bz});
        if (blk == nullptr) continue;
        const std::int32_t bz_base = bz << 2;
        const int lz0 = std::max(0, static_cast<int>(z0 - bz_base));
        const int lz1 = std::min(3, static_cast<int>(z1 - bz_base));
        const std::uint64_t z_bits =
            ((1ULL << (lz1 - lz0 + 1)) - 1ULL) << lz0;
        const std::uint64_t sub_mask =
            mask_xy & (0x1111111111111111ULL * z_bits);

        std::uint64_t hits = blk->occ_mask & sub_mask;
        while (hits != 0ULL) {
          const unsigned bit = static_cast<unsigned>(__builtin_ctzll(hits));
          hits &= (hits - 1ULL);
          ptrs[count] = &blk->cells[bit];
          keys[count] = {
              bx_base | static_cast<std::int32_t>((bit >> 4) & 3U),
              by_base | static_cast<std::int32_t>((bit >> 2) & 3U),
              bz_base | static_cast<std::int32_t>(bit & 3U)};
          ++count;
        }
      }
    }
  }
  if (count < 3U) {
    return {{false}, {}, {}, static_cast<std::uint32_t>(count), 0U};
  }
  const std::size_t selected =
      std::min<std::size_t>(static_cast<std::size_t>(neighbors), count);
  const CompactMapVoxel* chosen_buf[27];
  const CompactMapVoxel* const* __restrict__ chosen = ptrs;
  if (count > selected) {
    struct DistIdx {
      double dist_sq;
      const CompactMapVoxel* voxel;
    };
    DistIdx items[27];
    for (std::size_t i = 0; i < count; ++i) {
      const double cx = (static_cast<double>(keys[i].x) + 0.5) * leaf - world_source.x;
      const double cy = (static_cast<double>(keys[i].y) + 0.5) * leaf - world_source.y;
      const double cz = (static_cast<double>(keys[i].z) + 0.5) * leaf - world_source.z;
      items[i] = {cx * cx + cy * cy + cz * cz, ptrs[i]};
    }
    std::nth_element(items, items + selected, items + count,
                     [](const DistIdx& a, const DistIdx& b) {
                       return a.dist_sq < b.dist_sq;
                     });
    for (std::size_t i = 0; i < selected; ++i) {
      chosen_buf[i] = items[i].voxel;
    }
    chosen = chosen_buf;
  }

  const double p0x = static_cast<double>(chosen[0]->mx);
  const double p0y = static_cast<double>(chosen[0]->my);
  const double p0z = static_cast<double>(chosen[0]->mz);
  double total_weight = 0.0;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double m00 = 0.0, m01 = 0.0, m02 = 0.0, m11 = 0.0, m12 = 0.0, m22 = 0.0;
  for (std::size_t i = 0; i < selected; ++i) {
    const CompactMapVoxel* __restrict__ v = chosen[i];
    const double w = static_cast<double>(v->weight);
    const double dx = static_cast<double>(v->mx) - p0x;
    const double dy = static_cast<double>(v->my) - p0y;
    const double dz = static_cast<double>(v->mz) - p0z;
    total_weight += w;
    sx += w * dx;
    sy += w * dy;
    sz += w * dz;
    m00 += w * (static_cast<double>(v->c00) + dx * dx);
    m01 += w * (static_cast<double>(v->c01) + dx * dy);
    m02 += w * (static_cast<double>(v->c02) + dx * dz);
    m11 += w * (static_cast<double>(v->c11) + dy * dy);
    m12 += w * (static_cast<double>(v->c12) + dy * dz);
    m22 += w * (static_cast<double>(v->c22) + dz * dz);
  }
  if (total_weight <= 0.0) return {{false}, {}, {}, 0U, 0U};
  const double inv_w = 1.0 / total_weight;
  const double dmx = sx * inv_w;
  const double dmy = sy * inv_w;
  const double dmz = sz * inv_w;
  Mat3 covariance{};
  covariance.value[0][0] = m00 * inv_w - dmx * dmx + cov_regularization;
  covariance.value[0][1] = m01 * inv_w - dmx * dmy;
  covariance.value[0][2] = m02 * inv_w - dmx * dmz;
  covariance.value[1][0] = covariance.value[0][1];
  covariance.value[1][1] = m11 * inv_w - dmy * dmy + cov_regularization;
  covariance.value[1][2] = m12 * inv_w - dmy * dmz;
  covariance.value[2][0] = covariance.value[0][2];
  covariance.value[2][1] = covariance.value[1][2];
  covariance.value[2][2] = m22 * inv_w - dmz * dmz + cov_regularization;
  return {true, {p0x + dmx, p0y + dmy, p0z + dmz}, covariance,
          static_cast<std::uint32_t>(count),
          static_cast<std::uint32_t>(selected)};
}

TargetAggregate query_and_aggregate_p2p(const CompactVoxelMap& map,
                                        const Vec3& world_source,
                                        double leaf, double inv_leaf,
                                        int neighbors,
                                        double cov_regularization = 1.0e-5) {
  const VoxelKey base = voxel_key_inv(world_source, inv_leaf);
  const CompactMapVoxel* ptrs[27];
  VoxelKey keys[27];
  std::size_t count = 0;
  for (int dx = -1; dx <= 1; ++dx) {
    const std::int32_t kx = base.x + dx;
    for (int dy = -1; dy <= 1; ++dy) {
      const std::int32_t ky = base.y + dy;
      for (int dz = -1; dz <= 1; ++dz) {
        const VoxelKey key{kx, ky, base.z + dz};
        const CompactMapVoxel* found = map.find(key);
        if (found != nullptr) {
          ptrs[count] = found;
          keys[count] = key;
          ++count;
        }
      }
    }
  }
  if (count < 3U) {
    return {{false}, {}, {}, static_cast<std::uint32_t>(count), 0U};
  }
  const std::size_t selected =
      std::min<std::size_t>(static_cast<std::size_t>(neighbors), count);
  const CompactMapVoxel* chosen_buf[27];
  const CompactMapVoxel* const* __restrict__ chosen = ptrs;
  if (count > selected) {
    struct DistIdx {
      double dist_sq;
      const CompactMapVoxel* voxel;
    };
    DistIdx items[27];
    for (std::size_t i = 0; i < count; ++i) {
      const double cx = (static_cast<double>(keys[i].x) + 0.5) * leaf - world_source.x;
      const double cy = (static_cast<double>(keys[i].y) + 0.5) * leaf - world_source.y;
      const double cz = (static_cast<double>(keys[i].z) + 0.5) * leaf - world_source.z;
      items[i] = {cx * cx + cy * cy + cz * cz, ptrs[i]};
    }
    std::nth_element(items, items + selected, items + count,
                     [](const DistIdx& a, const DistIdx& b) {
                       return a.dist_sq < b.dist_sq;
                     });
    for (std::size_t i = 0; i < selected; ++i) {
      chosen_buf[i] = items[i].voxel;
    }
    chosen = chosen_buf;
  }

  // Promote 44B float storage to full float64 for shifted one-pass aggregation
  const double p0x = static_cast<double>(chosen[0]->mx);
  const double p0y = static_cast<double>(chosen[0]->my);
  const double p0z = static_cast<double>(chosen[0]->mz);
  double total_weight = 0.0;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double m00 = 0.0, m01 = 0.0, m02 = 0.0, m11 = 0.0, m12 = 0.0, m22 = 0.0;
  for (std::size_t i = 0; i < selected; ++i) {
    const CompactMapVoxel* __restrict__ v = chosen[i];
    const double w = static_cast<double>(v->weight);
    const double dx = static_cast<double>(v->mx) - p0x;
    const double dy = static_cast<double>(v->my) - p0y;
    const double dz = static_cast<double>(v->mz) - p0z;
    total_weight += w;
    sx += w * dx;
    sy += w * dy;
    sz += w * dz;
    m00 += w * (static_cast<double>(v->c00) + dx * dx);
    m01 += w * (static_cast<double>(v->c01) + dx * dy);
    m02 += w * (static_cast<double>(v->c02) + dx * dz);
    m11 += w * (static_cast<double>(v->c11) + dy * dy);
    m12 += w * (static_cast<double>(v->c12) + dy * dz);
    m22 += w * (static_cast<double>(v->c22) + dz * dz);
  }
  if (total_weight <= 0.0) return {{false}, {}, {}, 0U, 0U};
  const double inv_w = 1.0 / total_weight;
  const double dmx = sx * inv_w;
  const double dmy = sy * inv_w;
  const double dmz = sz * inv_w;
  Mat3 covariance{};
  covariance.value[0][0] = m00 * inv_w - dmx * dmx + cov_regularization;
  covariance.value[0][1] = m01 * inv_w - dmx * dmy;
  covariance.value[0][2] = m02 * inv_w - dmx * dmz;
  covariance.value[1][0] = covariance.value[0][1];
  covariance.value[1][1] = m11 * inv_w - dmy * dmy + cov_regularization;
  covariance.value[1][2] = m12 * inv_w - dmy * dmz;
  covariance.value[2][0] = covariance.value[0][2];
  covariance.value[2][1] = covariance.value[1][2];
  covariance.value[2][2] = m22 * inv_w - dmz * dmz + cov_regularization;
  return {true, {p0x + dmx, p0y + dmy, p0z + dmz}, covariance,
          static_cast<std::uint32_t>(count),
          static_cast<std::uint32_t>(selected)};
}

TargetAggregate query_and_aggregate_p2p(const VoxelMap& map,
                                        const Vec3& world_source,
                                        double leaf, double inv_leaf,
                                        int neighbors,
                                        double cov_regularization = 1.0e-5) {
  const VoxelKey base = voxel_key_inv(world_source, inv_leaf);
  const MapVoxel* ptrs[27];
  VoxelKey keys[27];
  std::size_t count = 0;
  for (int dx = -1; dx <= 1; ++dx) {
    const std::int32_t kx = base.x + dx;
    for (int dy = -1; dy <= 1; ++dy) {
      const std::int32_t ky = base.y + dy;
      for (int dz = -1; dz <= 1; ++dz) {
        const VoxelKey key{kx, ky, base.z + dz};
        const MapVoxel* found = map.find(key);
        if (found != nullptr) {
          ptrs[count] = found;
          keys[count] = key;
          ++count;
        }
      }
    }
  }
  if (count < 3U) {
    return {{false}, {}, {}, static_cast<std::uint32_t>(count), 0U};
  }
  const std::size_t selected =
      std::min<std::size_t>(static_cast<std::size_t>(neighbors), count);
  const MapVoxel* chosen_buf[27];
  const MapVoxel* const* __restrict__ chosen = ptrs;
  if (count > selected) {
    struct DistIdx {
      double dist_sq;
      const MapVoxel* voxel;
    };
    DistIdx items[27];
    for (std::size_t i = 0; i < count; ++i) {
      const double cx = (static_cast<double>(keys[i].x) + 0.5) * leaf - world_source.x;
      const double cy = (static_cast<double>(keys[i].y) + 0.5) * leaf - world_source.y;
      const double cz = (static_cast<double>(keys[i].z) + 0.5) * leaf - world_source.z;
      items[i] = {cx * cx + cy * cy + cz * cz, ptrs[i]};
    }
    std::nth_element(items, items + selected, items + count,
                     [](const DistIdx& a, const DistIdx& b) {
                       return a.dist_sq < b.dist_sq;
                     });
    for (std::size_t i = 0; i < selected; ++i) {
      chosen_buf[i] = items[i].voxel;
    }
    chosen = chosen_buf;
  }

  // One-pass shifted parallel-axis aggregation: halves random MapVoxel reads
  // while preserving double-precision stability via origin shift p0.
  const Vec3 p0 = chosen[0]->mean;
  double total_weight = 0.0;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double m00 = 0.0, m01 = 0.0, m02 = 0.0, m11 = 0.0, m12 = 0.0, m22 = 0.0;
  for (std::size_t i = 0; i < selected; ++i) {
    const MapVoxel* __restrict__ v = chosen[i];
    const double w = v->weight;
    const double dx = v->mean.x - p0.x;
    const double dy = v->mean.y - p0.y;
    const double dz = v->mean.z - p0.z;
    total_weight += w;
    sx += w * dx;
    sy += w * dy;
    sz += w * dz;
    const auto& vc = v->covariance.value;
    m00 += w * (vc[0][0] + dx * dx);
    m01 += w * (vc[0][1] + dx * dy);
    m02 += w * (vc[0][2] + dx * dz);
    m11 += w * (vc[1][1] + dy * dy);
    m12 += w * (vc[1][2] + dy * dz);
    m22 += w * (vc[2][2] + dz * dz);
  }
  if (total_weight <= 0.0) return {{false}, {}, {}, 0U, 0U};
  const double inv_w = 1.0 / total_weight;
  const double dmx = sx * inv_w;
  const double dmy = sy * inv_w;
  const double dmz = sz * inv_w;
  Mat3 covariance{};
  covariance.value[0][0] = m00 * inv_w - dmx * dmx + cov_regularization;
  covariance.value[0][1] = m01 * inv_w - dmx * dmy;
  covariance.value[0][2] = m02 * inv_w - dmx * dmz;
  covariance.value[1][0] = covariance.value[0][1];
  covariance.value[1][1] = m11 * inv_w - dmy * dmy + cov_regularization;
  covariance.value[1][2] = m12 * inv_w - dmy * dmz;
  covariance.value[2][0] = covariance.value[0][2];
  covariance.value[2][1] = covariance.value[1][2];
  covariance.value[2][2] = m22 * inv_w - dmz * dmz + cov_regularization;
  return {true, {p0.x + dmx, p0.y + dmy, p0.z + dmz}, covariance,
          static_cast<std::uint32_t>(count),
          static_cast<std::uint32_t>(selected)};
}

void transform_chunk_soa(const double* __restrict__ sx,
                         const double* __restrict__ sy,
                         const double* __restrict__ sz,
                         std::size_t n, const Mat3& rot, const Vec3& trans,
                         bool use_rvv,
                         double* __restrict__ ox,
                         double* __restrict__ oy,
                         double* __restrict__ oz) {
  const double r00 = rot.value[0][0], r01 = rot.value[0][1], r02 = rot.value[0][2];
  const double r10 = rot.value[1][0], r11 = rot.value[1][1], r12 = rot.value[1][2];
  const double r20 = rot.value[2][0], r21 = rot.value[2][1], r22 = rot.value[2][2];
  const double tx = trans.x, ty = trans.y, tz = trans.z;
#if defined(__riscv_v)
  if (use_rvv) {
    std::size_t i = 0;
    while (i < n) {
      const std::size_t vl = __riscv_vsetvl_e64m2(n - i);
      const vfloat64m2_t vx = __riscv_vle64_v_f64m2(sx + i, vl);
      const vfloat64m2_t vy = __riscv_vle64_v_f64m2(sy + i, vl);
      const vfloat64m2_t vz = __riscv_vle64_v_f64m2(sz + i, vl);

      vfloat64m2_t ax = __riscv_vfmv_v_f_f64m2(tx, vl);
      ax = __riscv_vfmacc_vf_f64m2(ax, r00, vx, vl);
      ax = __riscv_vfmacc_vf_f64m2(ax, r01, vy, vl);
      ax = __riscv_vfmacc_vf_f64m2(ax, r02, vz, vl);
      __riscv_vse64_v_f64m2(ox + i, ax, vl);

      vfloat64m2_t ay = __riscv_vfmv_v_f_f64m2(ty, vl);
      ay = __riscv_vfmacc_vf_f64m2(ay, r10, vx, vl);
      ay = __riscv_vfmacc_vf_f64m2(ay, r11, vy, vl);
      ay = __riscv_vfmacc_vf_f64m2(ay, r12, vz, vl);
      __riscv_vse64_v_f64m2(oy + i, ay, vl);

      vfloat64m2_t az = __riscv_vfmv_v_f_f64m2(tz, vl);
      az = __riscv_vfmacc_vf_f64m2(az, r20, vx, vl);
      az = __riscv_vfmacc_vf_f64m2(az, r21, vy, vl);
      az = __riscv_vfmacc_vf_f64m2(az, r22, vz, vl);
      __riscv_vse64_v_f64m2(oz + i, az, vl);

      i += vl;
    }
    return;
  }
#else
  (void)use_rvv;
#endif
  for (std::size_t i = 0; i < n; ++i) {
    const double x = sx[i], y = sy[i], z = sz[i];
    ox[i] = r00 * x + r01 * y + r02 * z + tx;
    oy[i] = r10 * x + r11 * y + r12 * z + ty;
    oz[i] = r20 * x + r21 * y + r22 * z + tz;
  }
}

struct P2PChunkResult {
  std::array<std::array<double, 6>, 6> hessian{};
  std::array<double, 6> gradient{};
  double cost{0.0};
  std::size_t valid_count{0};
};

__attribute__((noinline))
P2PChunkResult accumulate_p2p_chunk(
    const double* __restrict__ px, const double* __restrict__ py,
    const double* __restrict__ pz, const double* __restrict__ tx,
    const double* __restrict__ ty, const double* __restrict__ tz,
    const double* __restrict__ nx, const double* __restrict__ ny,
    const double* __restrict__ nz, const double* __restrict__ inv_sig,
    const double* __restrict__ sw, std::size_t n, double max_corr_sq,
    double threshold, bool geman_mcclure, bool use_rvv) {
  P2PChunkResult out{};
  if (n == 0U) return out;

#if defined(__riscv_v)
  if (use_rvv) {
    // L1-resident SoA scratch for Jacobians & weights (chunk <= 256 -> 16 KB)
    alignas(64) double j0_buf[256];
    alignas(64) double j1_buf[256];
    alignas(64) double j2_buf[256];
    alignas(64) double j3_buf[256];
    alignas(64) double j4_buf[256];
    alignas(64) double j5_buf[256];
    alignas(64) double w_buf[256];
    alignas(64) double wd_buf[256];

    const std::size_t vlmax = __riscv_vsetvlmax_e64m1();
    const vfloat64m1_t vzero_full = __riscv_vfmv_v_f_f64m1(0.0, vlmax);
    const vfloat64m1_t vzero_s = __riscv_vfmv_s_f_f64m1(0.0, 1);
    const double max_finite = std::numeric_limits<double>::max();

    // Pass 1: residual, distance mask, Geman-McClure/Huber, n x p Jacobian
    vfloat64m1_t vcost = vzero_full;
    std::size_t valid_count = 0;
    for (std::size_t i = 0; i < n;) {
      const std::size_t vl = __riscv_vsetvl_e64m1(n - i);
      const vfloat64m1_t vpx = __riscv_vle64_v_f64m1(px + i, vl);
      const vfloat64m1_t vpy = __riscv_vle64_v_f64m1(py + i, vl);
      const vfloat64m1_t vpz = __riscv_vle64_v_f64m1(pz + i, vl);
      const vfloat64m1_t vtx = __riscv_vle64_v_f64m1(tx + i, vl);
      const vfloat64m1_t vty = __riscv_vle64_v_f64m1(ty + i, vl);
      const vfloat64m1_t vtz = __riscv_vle64_v_f64m1(tz + i, vl);
      const vfloat64m1_t vnx = __riscv_vle64_v_f64m1(nx + i, vl);
      const vfloat64m1_t vny = __riscv_vle64_v_f64m1(ny + i, vl);
      const vfloat64m1_t vnz = __riscv_vle64_v_f64m1(nz + i, vl);
      const vfloat64m1_t vis = __riscv_vle64_v_f64m1(inv_sig + i, vl);
      const vfloat64m1_t vsw = __riscv_vle64_v_f64m1(sw + i, vl);

      const vfloat64m1_t rx = __riscv_vfsub_vv_f64m1(vtx, vpx, vl);
      const vfloat64m1_t ry = __riscv_vfsub_vv_f64m1(vty, vpy, vl);
      const vfloat64m1_t rz = __riscv_vfsub_vv_f64m1(vtz, vpz, vl);

      vfloat64m1_t d_perp = __riscv_vfmul_vv_f64m1(vnx, rx, vl);
      d_perp = __riscv_vfmacc_vv_f64m1(d_perp, vny, ry, vl);
      d_perp = __riscv_vfmacc_vv_f64m1(d_perp, vnz, rz, vl);

      const vfloat64m1_t m =
          __riscv_vfmul_vv_f64m1(__riscv_vfmul_vv_f64m1(d_perp, d_perp, vl),
                                 vis, vl);
      vbool64_t mask = __riscv_vmfle_vf_f64m1_b64(m, max_finite, vl);
      if (max_corr_sq > 0.0) {
        vfloat64m1_t r2 = __riscv_vfmul_vv_f64m1(rx, rx, vl);
        r2 = __riscv_vfmacc_vv_f64m1(r2, ry, ry, vl);
        r2 = __riscv_vfmacc_vv_f64m1(r2, rz, rz, vl);
        mask = __riscv_vmand_mm_b64(
            mask, __riscv_vmfle_vf_f64m1_b64(r2, max_corr_sq, vl), vl);
      }
      valid_count += __riscv_vcpop_m_b64(mask, vl);

      vfloat64m1_t rw;
      if (geman_mcclure) {
        const vfloat64m1_t denom = __riscv_vfadd_vf_f64m1(m, threshold, vl);
        const vfloat64m1_t ratio = __riscv_vfrdiv_vf_f64m1(denom, threshold, vl);
        rw = __riscv_vfmul_vv_f64m1(__riscv_vfmul_vv_f64m1(ratio, ratio, vl),
                                    vsw, vl);
      } else {
        const vbool64_t in_thresh = __riscv_vmfle_vf_f64m1_b64(m, threshold, vl);
        const vfloat64m1_t huber = __riscv_vfrdiv_vf_f64m1(m, threshold, vl);
        const vfloat64m1_t vone = __riscv_vfmv_v_f_f64m1(1.0, vl);
        rw = __riscv_vfmul_vv_f64m1(
            __riscv_vmerge_vvm_f64m1(huber, vone, in_thresh, vl), vsw, vl);
      }
      const vfloat64m1_t vzero = __riscv_vfmv_v_f_f64m1(0.0, vl);
      rw = __riscv_vmerge_vvm_f64m1(vzero, rw, mask, vl);
      vcost = __riscv_vfmacc_vv_f64m1_tu(vcost, m, rw, vl);

      const vfloat64m1_t vw = __riscv_vfmul_vv_f64m1(rw, vis, vl);
      const vfloat64m1_t vwd = __riscv_vfmul_vv_f64m1(vw, d_perp, vl);
      __riscv_vse64_v_f64m1(w_buf + i, vw, vl);
      __riscv_vse64_v_f64m1(wd_buf + i, vwd, vl);

      // j0..2 = n x p, j3..5 = -n
      vfloat64m1_t vj0 = __riscv_vfmul_vv_f64m1(vny, vpz, vl);
      vj0 = __riscv_vfnmsac_vv_f64m1(vj0, vnz, vpy, vl);
      vfloat64m1_t vj1 = __riscv_vfmul_vv_f64m1(vnz, vpx, vl);
      vj1 = __riscv_vfnmsac_vv_f64m1(vj1, vnx, vpz, vl);
      vfloat64m1_t vj2 = __riscv_vfmul_vv_f64m1(vnx, vpy, vl);
      vj2 = __riscv_vfnmsac_vv_f64m1(vj2, vny, vpx, vl);
      __riscv_vse64_v_f64m1(j0_buf + i, vj0, vl);
      __riscv_vse64_v_f64m1(j1_buf + i, vj1, vl);
      __riscv_vse64_v_f64m1(j2_buf + i, vj2, vl);
      __riscv_vse64_v_f64m1(j3_buf + i, __riscv_vfneg_v_f64m1(vnx, vl), vl);
      __riscv_vse64_v_f64m1(j4_buf + i, __riscv_vfneg_v_f64m1(vny, vl), vl);
      __riscv_vse64_v_f64m1(j5_buf + i, __riscv_vfneg_v_f64m1(vnz, vl), vl);
      i += vl;
    }
    out.valid_count = valid_count;
    out.cost = __riscv_vfmv_f_s_f64m1_f64(
        __riscv_vfredusum_vs_f64m1_f64m1(vcost, vzero_s, vlmax));

    // Pass 2A: rows 0, 1, 2 (3 gradient + 15 upper-tri Hessian = 18 accs, fits in 32 vregs)
    vfloat64m1_t g0 = vzero_full, g1 = vzero_full, g2 = vzero_full;
    vfloat64m1_t h00 = vzero_full, h01 = vzero_full, h02 = vzero_full;
    vfloat64m1_t h03 = vzero_full, h04 = vzero_full, h05 = vzero_full;
    vfloat64m1_t h11 = vzero_full, h12 = vzero_full, h13 = vzero_full;
    vfloat64m1_t h14 = vzero_full, h15 = vzero_full;
    vfloat64m1_t h22 = vzero_full, h23 = vzero_full, h24 = vzero_full;
    vfloat64m1_t h25 = vzero_full;
    for (std::size_t i = 0; i < n;) {
      const std::size_t vl = __riscv_vsetvl_e64m1(n - i);
      const vfloat64m1_t vw = __riscv_vle64_v_f64m1(w_buf + i, vl);
      const vfloat64m1_t vwd = __riscv_vle64_v_f64m1(wd_buf + i, vl);
      const vfloat64m1_t j0 = __riscv_vle64_v_f64m1(j0_buf + i, vl);
      const vfloat64m1_t j1 = __riscv_vle64_v_f64m1(j1_buf + i, vl);
      const vfloat64m1_t j2 = __riscv_vle64_v_f64m1(j2_buf + i, vl);
      const vfloat64m1_t j3 = __riscv_vle64_v_f64m1(j3_buf + i, vl);
      const vfloat64m1_t j4 = __riscv_vle64_v_f64m1(j4_buf + i, vl);
      const vfloat64m1_t j5 = __riscv_vle64_v_f64m1(j5_buf + i, vl);

      g0 = __riscv_vfmacc_vv_f64m1_tu(g0, vwd, j0, vl);
      g1 = __riscv_vfmacc_vv_f64m1_tu(g1, vwd, j1, vl);
      g2 = __riscv_vfmacc_vv_f64m1_tu(g2, vwd, j2, vl);

      const vfloat64m1_t wj0 = __riscv_vfmul_vv_f64m1(vw, j0, vl);
      h00 = __riscv_vfmacc_vv_f64m1_tu(h00, wj0, j0, vl);
      h01 = __riscv_vfmacc_vv_f64m1_tu(h01, wj0, j1, vl);
      h02 = __riscv_vfmacc_vv_f64m1_tu(h02, wj0, j2, vl);
      h03 = __riscv_vfmacc_vv_f64m1_tu(h03, wj0, j3, vl);
      h04 = __riscv_vfmacc_vv_f64m1_tu(h04, wj0, j4, vl);
      h05 = __riscv_vfmacc_vv_f64m1_tu(h05, wj0, j5, vl);

      const vfloat64m1_t wj1 = __riscv_vfmul_vv_f64m1(vw, j1, vl);
      h11 = __riscv_vfmacc_vv_f64m1_tu(h11, wj1, j1, vl);
      h12 = __riscv_vfmacc_vv_f64m1_tu(h12, wj1, j2, vl);
      h13 = __riscv_vfmacc_vv_f64m1_tu(h13, wj1, j3, vl);
      h14 = __riscv_vfmacc_vv_f64m1_tu(h14, wj1, j4, vl);
      h15 = __riscv_vfmacc_vv_f64m1_tu(h15, wj1, j5, vl);

      const vfloat64m1_t wj2 = __riscv_vfmul_vv_f64m1(vw, j2, vl);
      h22 = __riscv_vfmacc_vv_f64m1_tu(h22, wj2, j2, vl);
      h23 = __riscv_vfmacc_vv_f64m1_tu(h23, wj2, j3, vl);
      h24 = __riscv_vfmacc_vv_f64m1_tu(h24, wj2, j4, vl);
      h25 = __riscv_vfmacc_vv_f64m1_tu(h25, wj2, j5, vl);
      i += vl;
    }

    const auto hsum = [&](vfloat64m1_t v) -> double {
      return __riscv_vfmv_f_s_f64m1_f64(
          __riscv_vfredusum_vs_f64m1_f64m1(v, vzero_s, vlmax));
    };
    out.gradient[0] = hsum(g0);
    out.gradient[1] = hsum(g1);
    out.gradient[2] = hsum(g2);
    out.hessian[0][0] = hsum(h00);
    out.hessian[0][1] = hsum(h01);
    out.hessian[0][2] = hsum(h02);
    out.hessian[0][3] = hsum(h03);
    out.hessian[0][4] = hsum(h04);
    out.hessian[0][5] = hsum(h05);
    out.hessian[1][1] = hsum(h11);
    out.hessian[1][2] = hsum(h12);
    out.hessian[1][3] = hsum(h13);
    out.hessian[1][4] = hsum(h14);
    out.hessian[1][5] = hsum(h15);
    out.hessian[2][2] = hsum(h22);
    out.hessian[2][3] = hsum(h23);
    out.hessian[2][4] = hsum(h24);
    out.hessian[2][5] = hsum(h25);

    // Pass 2B: rows 3, 4, 5 (3 gradient + 6 upper-tri Hessian = 9 accs)
    vfloat64m1_t g3 = vzero_full, g4 = vzero_full, g5 = vzero_full;
    vfloat64m1_t h33 = vzero_full, h34 = vzero_full, h35 = vzero_full;
    vfloat64m1_t h44 = vzero_full, h45 = vzero_full, h55 = vzero_full;
    for (std::size_t i = 0; i < n;) {
      const std::size_t vl = __riscv_vsetvl_e64m1(n - i);
      const vfloat64m1_t vw = __riscv_vle64_v_f64m1(w_buf + i, vl);
      const vfloat64m1_t vwd = __riscv_vle64_v_f64m1(wd_buf + i, vl);
      const vfloat64m1_t j3 = __riscv_vle64_v_f64m1(j3_buf + i, vl);
      const vfloat64m1_t j4 = __riscv_vle64_v_f64m1(j4_buf + i, vl);
      const vfloat64m1_t j5 = __riscv_vle64_v_f64m1(j5_buf + i, vl);

      g3 = __riscv_vfmacc_vv_f64m1_tu(g3, vwd, j3, vl);
      g4 = __riscv_vfmacc_vv_f64m1_tu(g4, vwd, j4, vl);
      g5 = __riscv_vfmacc_vv_f64m1_tu(g5, vwd, j5, vl);

      const vfloat64m1_t wj3 = __riscv_vfmul_vv_f64m1(vw, j3, vl);
      h33 = __riscv_vfmacc_vv_f64m1_tu(h33, wj3, j3, vl);
      h34 = __riscv_vfmacc_vv_f64m1_tu(h34, wj3, j4, vl);
      h35 = __riscv_vfmacc_vv_f64m1_tu(h35, wj3, j5, vl);

      const vfloat64m1_t wj4 = __riscv_vfmul_vv_f64m1(vw, j4, vl);
      h44 = __riscv_vfmacc_vv_f64m1_tu(h44, wj4, j4, vl);
      h45 = __riscv_vfmacc_vv_f64m1_tu(h45, wj4, j5, vl);

      const vfloat64m1_t wj5 = __riscv_vfmul_vv_f64m1(vw, j5, vl);
      h55 = __riscv_vfmacc_vv_f64m1_tu(h55, wj5, j5, vl);
      i += vl;
    }
    out.gradient[3] = hsum(g3);
    out.gradient[4] = hsum(g4);
    out.gradient[5] = hsum(g5);
    out.hessian[3][3] = hsum(h33);
    out.hessian[3][4] = hsum(h34);
    out.hessian[3][5] = hsum(h35);
    out.hessian[4][4] = hsum(h44);
    out.hessian[4][5] = hsum(h45);
    out.hessian[5][5] = hsum(h55);
    return out;
  }
#else
  (void)use_rvv;
#endif

  // Scalar reference path (--no-rvv / non-RVV host)
  double g[6] = {};
  double h[6][6] = {};
  double cost = 0.0;
  std::size_t valid_count = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const double rx = tx[i] - px[i];
    const double ry = ty[i] - py[i];
    const double rz = tz[i] - pz[i];
    if (max_corr_sq > 0.0 && (rx * rx + ry * ry + rz * rz) > max_corr_sq) {
      continue;
    }
    const double d_perp = nx[i] * rx + ny[i] * ry + nz[i] * rz;
    const double isig = inv_sig[i];
    const double m = (d_perp * d_perp) * isig;
    if (!std::isfinite(m)) continue;
    double rw = 1.0;
    if (geman_mcclure) {
      const double ratio = threshold / (threshold + m);
      rw = ratio * ratio;
    } else {
      rw = m <= threshold ? 1.0 : threshold / m;
    }
    rw *= sw[i];
    cost += m * rw;
    ++valid_count;
    const double w = rw * isig;
    const double wd = w * d_perp;
    const double j[6] = {ny[i] * pz[i] - nz[i] * py[i],
                         nz[i] * px[i] - nx[i] * pz[i],
                         nx[i] * py[i] - ny[i] * px[i],
                         -nx[i], -ny[i], -nz[i]};
    for (std::size_t r = 0; r < 6; ++r) {
      g[r] += wd * j[r];
      const double wjr = w * j[r];
      for (std::size_t c = r; c < 6; ++c) {
        h[r][c] += wjr * j[c];
      }
    }
  }
  out.cost = cost;
  out.valid_count = valid_count;
  for (std::size_t r = 0; r < 6; ++r) {
    out.gradient[r] = g[r];
    for (std::size_t c = r; c < 6; ++c) {
      out.hessian[r][c] = h[r][c];
    }
  }
  return out;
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

  std::array<std::array<double, 6>, 6> local_h = hessian;
  std::array<double, 6> local_g = gradient;
  const Correspondence* __restrict__ corr_ptr = correspondences.data();
  const auto* __restrict__ jac_ptr = jacobians.data();
  const std::size_t count = correspondences.size();
  for (std::size_t index = 0; index < count; ++index) {
    const auto& correspondence = corr_ptr[index];
    const auto& correspondence_jacobian = jac_ptr[index];
    const double residual_components[3] = {
        correspondence.residual.x, correspondence.residual.y,
        correspondence.residual.z};
    const double rw = correspondence.robust_weight;
    for (std::size_t row = 0; row < 3; ++row) {
      const double* __restrict__ j_row = correspondence_jacobian[row].data();
      for (std::size_t column = 0; column < 3; ++column) {
        const double coefficient =
            rw * correspondence.weight.value[row][column];
        const double g_scale = coefficient * residual_components[column];
        const double* __restrict__ j_col =
            correspondence_jacobian[column].data();
        for (std::size_t left = 0; left < 6; ++left) {
          const double jl = j_row[left];
          local_g[left] += g_scale * jl;
          const double cjl = coefficient * jl;
          for (std::size_t right = 0; right < 6; ++right) {
            local_h[left][right] += cjl * j_col[right];
          }
        }
      }
    }
  }
  hessian = local_h;
  gradient = local_g;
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
    VoxelMap& map, std::vector<Vec3>* newly_added = nullptr) {
  const Mat3 rot = rotation_matrix(pose.rotation);
  const auto& R = rot.value;
  const Vec3 trans = pose.translation;
  const double inv_map_leaf = 1.0 / map_leaf;
  for (const auto& source : voxels) {
    const Vec3& sm = source.mean;
    const Vec3 world_mean{
        R[0][0] * sm.x + R[0][1] * sm.y + R[0][2] * sm.z + trans.x,
        R[1][0] * sm.x + R[1][1] * sm.y + R[1][2] * sm.z + trans.y,
        R[2][0] * sm.x + R[2][1] * sm.y + R[2][2] * sm.z + trans.z,
    };
    const auto& C = source.covariance.value;
    const double t00 = R[0][0] * C[0][0] + R[0][1] * C[1][0] + R[0][2] * C[2][0];
    const double t01 = R[0][0] * C[0][1] + R[0][1] * C[1][1] + R[0][2] * C[2][1];
    const double t02 = R[0][0] * C[0][2] + R[0][1] * C[1][2] + R[0][2] * C[2][2];
    const double t10 = R[1][0] * C[0][0] + R[1][1] * C[1][0] + R[1][2] * C[2][0];
    const double t11 = R[1][0] * C[0][1] + R[1][1] * C[1][1] + R[1][2] * C[2][1];
    const double t12 = R[1][0] * C[0][2] + R[1][1] * C[1][2] + R[1][2] * C[2][2];
    const double t20 = R[2][0] * C[0][0] + R[2][1] * C[1][0] + R[2][2] * C[2][0];
    const double t21 = R[2][0] * C[0][1] + R[2][1] * C[1][1] + R[2][2] * C[2][1];
    const double t22 = R[2][0] * C[0][2] + R[2][1] * C[1][2] + R[2][2] * C[2][2];
    const double wc00 = t00 * R[0][0] + t01 * R[0][1] + t02 * R[0][2];
    const double wc01 = t00 * R[1][0] + t01 * R[1][1] + t02 * R[1][2];
    const double wc02 = t00 * R[2][0] + t01 * R[2][1] + t02 * R[2][2];
    const double wc11 = t10 * R[1][0] + t11 * R[1][1] + t12 * R[1][2];
    const double wc12 = t10 * R[2][0] + t11 * R[2][1] + t12 * R[2][2];
    const double wc22 = t20 * R[2][0] + t21 * R[2][1] + t22 * R[2][2];
    const VoxelKey key = voxel_key_inv(world_mean, inv_map_leaf);
    MapVoxel* __restrict__ target = map.find(key);
    if (target == nullptr) {
      Mat3 world_covariance{};
      world_covariance.value[0][0] = wc00;
      world_covariance.value[0][1] = wc01;
      world_covariance.value[0][2] = wc02;
      world_covariance.value[1][0] = wc01;
      world_covariance.value[1][1] = wc11;
      world_covariance.value[1][2] = wc12;
      world_covariance.value[2][0] = wc02;
      world_covariance.value[2][1] = wc12;
      world_covariance.value[2][2] = wc22;
      map.insert(key, MapVoxel{world_mean, world_covariance, source.intensity,
                               source.weight});
      if (newly_added != nullptr) newly_added->push_back(world_mean);
      continue;
    }
    const double tw = target->weight;
    const double sw = source.weight;
    const double combined_weight = tw + sw;
    const double inv_w = 1.0 / combined_weight;
    const double nmx = (target->mean.x * tw + world_mean.x * sw) * inv_w;
    const double nmy = (target->mean.y * tw + world_mean.y * sw) * inv_w;
    const double nmz = (target->mean.z * tw + world_mean.z * sw) * inv_w;
    const double dtx = target->mean.x - nmx;
    const double dty = target->mean.y - nmy;
    const double dtz = target->mean.z - nmz;
    const double dsx = world_mean.x - nmx;
    const double dsy = world_mean.y - nmy;
    const double dsz = world_mean.z - nmz;
    const auto& tc = target->covariance.value;
    const double c00 = (tw * (tc[0][0] + dtx * dtx) + sw * (wc00 + dsx * dsx)) * inv_w;
    const double c01 = (tw * (tc[0][1] + dtx * dty) + sw * (wc01 + dsx * dsy)) * inv_w;
    const double c02 = (tw * (tc[0][2] + dtx * dtz) + sw * (wc02 + dsx * dsz)) * inv_w;
    const double c11 = (tw * (tc[1][1] + dty * dty) + sw * (wc11 + dsy * dsy)) * inv_w;
    const double c12 = (tw * (tc[1][2] + dty * dtz) + sw * (wc12 + dsy * dsz)) * inv_w;
    const double c22 = (tw * (tc[2][2] + dtz * dtz) + sw * (wc22 + dsz * dsz)) * inv_w;
    target->covariance.value[0][0] = c00;
    target->covariance.value[0][1] = c01;
    target->covariance.value[0][2] = c02;
    target->covariance.value[1][0] = c01;
    target->covariance.value[1][1] = c11;
    target->covariance.value[1][2] = c12;
    target->covariance.value[2][0] = c02;
    target->covariance.value[2][1] = c12;
    target->covariance.value[2][2] = c22;
    target->mean = {nmx, nmy, nmz};
    target->intensity = (target->intensity * tw + source.intensity * sw) * inv_w;
    target->weight = combined_weight;
  }
}

void integrate_map_compact(
    const std::vector<SourceVoxel>& voxels, const Pose& pose, double map_leaf,
    CompactVoxelMap& map, std::vector<Vec3>* newly_added = nullptr) {
  const Mat3 rot = rotation_matrix(pose.rotation);
  const auto& R = rot.value;
  const Vec3 trans = pose.translation;
  const double inv_map_leaf = 1.0 / map_leaf;
  for (const auto& source : voxels) {
    const Vec3& sm = source.mean;
    const Vec3 world_mean{
        R[0][0] * sm.x + R[0][1] * sm.y + R[0][2] * sm.z + trans.x,
        R[1][0] * sm.x + R[1][1] * sm.y + R[1][2] * sm.z + trans.y,
        R[2][0] * sm.x + R[2][1] * sm.y + R[2][2] * sm.z + trans.z,
    };
    const auto& C = source.covariance.value;
    const double t00 = R[0][0] * C[0][0] + R[0][1] * C[1][0] + R[0][2] * C[2][0];
    const double t01 = R[0][0] * C[0][1] + R[0][1] * C[1][1] + R[0][2] * C[2][1];
    const double t02 = R[0][0] * C[0][2] + R[0][1] * C[1][2] + R[0][2] * C[2][2];
    const double t10 = R[1][0] * C[0][0] + R[1][1] * C[1][0] + R[1][2] * C[2][0];
    const double t11 = R[1][0] * C[0][1] + R[1][1] * C[1][1] + R[1][2] * C[2][1];
    const double t12 = R[1][0] * C[0][2] + R[1][1] * C[1][2] + R[1][2] * C[2][2];
    const double t20 = R[2][0] * C[0][0] + R[2][1] * C[1][0] + R[2][2] * C[2][0];
    const double t21 = R[2][0] * C[0][1] + R[2][1] * C[1][1] + R[2][2] * C[2][1];
    const double t22 = R[2][0] * C[0][2] + R[2][1] * C[1][2] + R[2][2] * C[2][2];
    const double wc00 = t00 * R[0][0] + t01 * R[0][1] + t02 * R[0][2];
    const double wc01 = t00 * R[1][0] + t01 * R[1][1] + t02 * R[1][2];
    const double wc02 = t00 * R[2][0] + t01 * R[2][1] + t02 * R[2][2];
    const double wc11 = t10 * R[1][0] + t11 * R[1][1] + t12 * R[1][2];
    const double wc12 = t10 * R[2][0] + t11 * R[2][1] + t12 * R[2][2];
    const double wc22 = t20 * R[2][0] + t21 * R[2][1] + t22 * R[2][2];
    const VoxelKey key = voxel_key_inv(world_mean, inv_map_leaf);
    CompactMapVoxel* __restrict__ target = map.find(key);
    if (target == nullptr) {
      map.insert(key, CompactMapVoxel{
                          static_cast<float>(world_mean.x),
                          static_cast<float>(world_mean.y),
                          static_cast<float>(world_mean.z),
                          static_cast<float>(wc00), static_cast<float>(wc01),
                          static_cast<float>(wc02), static_cast<float>(wc11),
                          static_cast<float>(wc12), static_cast<float>(wc22),
                          static_cast<float>(source.weight),
                          static_cast<float>(source.intensity)});
      if (newly_added != nullptr) newly_added->push_back(world_mean);
      continue;
    }
    const double tw = static_cast<double>(target->weight);
    const double sw = source.weight;
    const double combined_weight = tw + sw;
    const double inv_w = 1.0 / combined_weight;
    const double tmx = static_cast<double>(target->mx);
    const double tmy = static_cast<double>(target->my);
    const double tmz = static_cast<double>(target->mz);
    const double nmx = (tmx * tw + world_mean.x * sw) * inv_w;
    const double nmy = (tmy * tw + world_mean.y * sw) * inv_w;
    const double nmz = (tmz * tw + world_mean.z * sw) * inv_w;
    const double dtx = tmx - nmx;
    const double dty = tmy - nmy;
    const double dtz = tmz - nmz;
    const double dsx = world_mean.x - nmx;
    const double dsy = world_mean.y - nmy;
    const double dsz = world_mean.z - nmz;
    target->c00 = static_cast<float>(
        (tw * (static_cast<double>(target->c00) + dtx * dtx) +
         sw * (wc00 + dsx * dsx)) * inv_w);
    target->c01 = static_cast<float>(
        (tw * (static_cast<double>(target->c01) + dtx * dty) +
         sw * (wc01 + dsx * dsy)) * inv_w);
    target->c02 = static_cast<float>(
        (tw * (static_cast<double>(target->c02) + dtx * dtz) +
         sw * (wc02 + dsx * dsz)) * inv_w);
    target->c11 = static_cast<float>(
        (tw * (static_cast<double>(target->c11) + dty * dty) +
         sw * (wc11 + dsy * dsy)) * inv_w);
    target->c12 = static_cast<float>(
        (tw * (static_cast<double>(target->c12) + dty * dtz) +
         sw * (wc12 + dsy * dsz)) * inv_w);
    target->c22 = static_cast<float>(
        (tw * (static_cast<double>(target->c22) + dtz * dtz) +
         sw * (wc22 + dsz * dsz)) * inv_w);
    target->mx = static_cast<float>(nmx);
    target->my = static_cast<float>(nmy);
    target->mz = static_cast<float>(nmz);
    target->intensity = static_cast<float>(
        (static_cast<double>(target->intensity) * tw + source.intensity * sw) *
        inv_w);
    target->weight = static_cast<float>(combined_weight);
  }
}

struct OutputPoint {
  float x;
  float y;
  float z;
  float intensity;
};

void integrate_map_block(
    const std::vector<SourceVoxel>& voxels, const Pose& pose, double map_leaf,
    VoxelBlockMap& map, std::vector<Vec3>* newly_added = nullptr) {
  const Mat3 rot = rotation_matrix(pose.rotation);
  const auto& R = rot.value;
  const Vec3 trans = pose.translation;
  const double inv_map_leaf = 1.0 / map_leaf;
  for (const auto& source : voxels) {
    const Vec3& sm = source.mean;
    const Vec3 world_mean{
        R[0][0] * sm.x + R[0][1] * sm.y + R[0][2] * sm.z + trans.x,
        R[1][0] * sm.x + R[1][1] * sm.y + R[1][2] * sm.z + trans.y,
        R[2][0] * sm.x + R[2][1] * sm.y + R[2][2] * sm.z + trans.z,
    };
    const auto& C = source.covariance.value;
    const double t00 = R[0][0] * C[0][0] + R[0][1] * C[1][0] + R[0][2] * C[2][0];
    const double t01 = R[0][0] * C[0][1] + R[0][1] * C[1][1] + R[0][2] * C[2][1];
    const double t02 = R[0][0] * C[0][2] + R[0][1] * C[1][2] + R[0][2] * C[2][2];
    const double t10 = R[1][0] * C[0][0] + R[1][1] * C[1][0] + R[1][2] * C[2][0];
    const double t11 = R[1][0] * C[0][1] + R[1][1] * C[1][1] + R[1][2] * C[2][1];
    const double t12 = R[1][0] * C[0][2] + R[1][1] * C[1][2] + R[1][2] * C[2][2];
    const double t20 = R[2][0] * C[0][0] + R[2][1] * C[1][0] + R[2][2] * C[2][0];
    const double t21 = R[2][0] * C[0][1] + R[2][1] * C[1][1] + R[2][2] * C[2][1];
    const double t22 = R[2][0] * C[0][2] + R[2][1] * C[1][2] + R[2][2] * C[2][2];
    const double wc00 = t00 * R[0][0] + t01 * R[0][1] + t02 * R[0][2];
    const double wc01 = t00 * R[1][0] + t01 * R[1][1] + t02 * R[1][2];
    const double wc02 = t00 * R[2][0] + t01 * R[2][1] + t02 * R[2][2];
    const double wc11 = t10 * R[1][0] + t11 * R[1][1] + t12 * R[1][2];
    const double wc12 = t10 * R[2][0] + t11 * R[2][1] + t12 * R[2][2];
    const double wc22 = t20 * R[2][0] + t21 * R[2][1] + t22 * R[2][2];
    const VoxelKey key = voxel_key_inv(world_mean, inv_map_leaf);
    const CompactMapVoxel init_val{
        static_cast<float>(world_mean.x), static_cast<float>(world_mean.y),
        static_cast<float>(world_mean.z), static_cast<float>(wc00),
        static_cast<float>(wc01),         static_cast<float>(wc02),
        static_cast<float>(wc11),         static_cast<float>(wc12),
        static_cast<float>(wc22),         static_cast<float>(source.weight),
        static_cast<float>(source.intensity)};
    CompactMapVoxel* target = nullptr;
    if (map.find_or_insert(key, init_val, target)) {
      if (newly_added != nullptr) newly_added->push_back(world_mean);
      continue;
    }
    const double tw = static_cast<double>(target->weight);
    const double sw = source.weight;
    const double combined_weight = tw + sw;
    const double inv_w = 1.0 / combined_weight;
    const double tmx = static_cast<double>(target->mx);
    const double tmy = static_cast<double>(target->my);
    const double tmz = static_cast<double>(target->mz);
    const double nmx = (tmx * tw + world_mean.x * sw) * inv_w;
    const double nmy = (tmy * tw + world_mean.y * sw) * inv_w;
    const double nmz = (tmz * tw + world_mean.z * sw) * inv_w;
    const double dtx = tmx - nmx;
    const double dty = tmy - nmy;
    const double dtz = tmz - nmz;
    const double dsx = world_mean.x - nmx;
    const double dsy = world_mean.y - nmy;
    const double dsz = world_mean.z - nmz;
    target->c00 = static_cast<float>(
        (tw * (static_cast<double>(target->c00) + dtx * dtx) +
         sw * (wc00 + dsx * dsx)) * inv_w);
    target->c01 = static_cast<float>(
        (tw * (static_cast<double>(target->c01) + dtx * dty) +
         sw * (wc01 + dsx * dsy)) * inv_w);
    target->c02 = static_cast<float>(
        (tw * (static_cast<double>(target->c02) + dtx * dtz) +
         sw * (wc02 + dsx * dsz)) * inv_w);
    target->c11 = static_cast<float>(
        (tw * (static_cast<double>(target->c11) + dty * dty) +
         sw * (wc11 + dsy * dsy)) * inv_w);
    target->c12 = static_cast<float>(
        (tw * (static_cast<double>(target->c12) + dty * dtz) +
         sw * (wc12 + dsy * dsz)) * inv_w);
    target->c22 = static_cast<float>(
        (tw * (static_cast<double>(target->c22) + dtz * dtz) +
         sw * (wc22 + dsz * dsz)) * inv_w);
    target->mx = static_cast<float>(nmx);
    target->my = static_cast<float>(nmy);
    target->mz = static_cast<float>(nmz);
    target->intensity = static_cast<float>(
        (static_cast<double>(target->intensity) * tw + source.intensity * sw) *
        inv_w);
    target->weight = static_cast<float>(combined_weight);
  }
}

void write_map_pcd(const std::filesystem::path& path,
                   const VoxelBlockMap& map) {
  std::vector<VoxelKey> keys;
  keys.reserve(map.size());
  map.for_each([&](const VoxelKey& key, const CompactMapVoxel&) {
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
    const OutputPoint point{voxel.mx, voxel.my, voxel.mz, voxel.weight};
    output.write(reinterpret_cast<const char*>(&point), sizeof(point));
  }
}

void write_map_pcd(const std::filesystem::path& path,
                   const CompactVoxelMap& map) {
  std::vector<VoxelKey> keys;
  keys.reserve(map.size());
  map.for_each([&](const VoxelKey& key, const CompactMapVoxel&) {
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
    const OutputPoint point{voxel.mx, voxel.my, voxel.mz, voxel.weight};
    output.write(reinterpret_cast<const char*>(&point), sizeof(point));
  }
}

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

bool invert6x6(const std::array<std::array<double, 6>, 6>& input,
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

// 18-DoF Error-State Iterated Extended Kalman Filter (FAST-LIO2 core)
// State: [0..2] rot (world), [3..5] pos, [6..8] vel, [9..11] bg, [12..14] ba, [15..17] g
class LioIekf {
 public:
  void initialize(const std::vector<ImuSample>& imu_samples,
                  double static_window_s, double default_accel_scale) {
    R_ = {};
    p_ = {};
    v_ = {};
    ba_ = {};
    bg_ = {};
    g_ = {0.0, 0.0, -9.80665};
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
        Vec3 a_mean = scale(a_sum, 1.0 / static_cast<double>(count));
        const double an = norm(a_mean);
        if (an > 0.1) {
          accel_scale_ = (an < 3.0) ? default_accel_scale : 1.0;
          g_ = scale(a_mean, -accel_scale_);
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

  Pose propagate(std::uint64_t from_ns, std::uint64_t to_ns,
                 const std::vector<ImuSample>& imu_samples) {
    if (!initialized_ || to_ns <= from_ns) return {R_, p_};
    auto it = std::lower_bound(
        imu_samples.begin(), imu_samples.end(), from_ns,
        [](const ImuSample& s, std::uint64_t v) { return s.timestamp_ns < v; });
    if (it != imu_samples.begin()) --it;
    std::uint64_t prev_t = from_ns;
    Vec3 prev_g = (it != imu_samples.end()) ? it->gyro : bg_;
    Vec3 prev_a = (it != imu_samples.end()) ? scale(it->accel, accel_scale_)
                                            : scale(g_, -1.0);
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
        const Quaternion R_next =
            normalized(multiply(R_, rotation_from_vector(scale(omega, dt))));
        const Vec3 a0 = rotate(R_, subtract(prev_a, ba_));
        const Vec3 a1 = rotate(R_next, subtract(curr_a, ba_));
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

    // alpha = P66^{-1} * dx6
    double alpha[6]{};
    for (std::size_t r = 0; r < 6; ++r) {
      for (std::size_t c = 0; c < 6; ++c) alpha[r] += p66_inv_[r][c] * dx6[c];
    }
    // Update remaining 12 states: dx18 = P_{18,6} * alpha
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

    // Exact Woodbury covariance update:
    // S = P66^{-1} - P66^{-1} * (P66^{-1} + H_lidar)^{-1} * P66^{-1}
    // P_post = P - P_{18,6} * S * P_{6,18}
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
  void propagate_covariance(const Quaternion& rot, const Vec3& a_body,
                            double dt) {
    // Linearized F = I + A*dt (18x18)
    std::array<std::array<double, 18>, 18> F{};
    for (std::size_t i = 0; i < 18; ++i) F[i][i] = 1.0;
    const Mat3 R = rotation_matrix(rot);
    const Vec3 aw = mat3_vec(R, a_body);
    // d(rot)/d(bg) = -R * dt
    for (std::size_t r = 0; r < 3; ++r) {
      for (std::size_t c = 0; c < 3; ++c) {
        F[r][9 + c] = -R.value[r][c] * dt;
        F[6 + r][12 + c] = -R.value[r][c] * dt;
      }
      F[3 + r][6 + r] = dt;
      F[6 + r][15 + r] = dt;
    }
    // d(vel)/d(rot) = -[R*a]_x * dt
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
    // Process noise Q (SkylandX C01 physical noise scales)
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
  double accel_scale_{9.80665};
  Quaternion R_{};
  Vec3 p_{};
  Vec3 v_{};
  Vec3 bg_{};
  Vec3 ba_{};
  Vec3 g_{0.0, 0.0, -9.80665};
  Quaternion pred_R_{};
  Vec3 pred_p_{};
  std::array<std::array<double, 18>, 18> P_{};
  std::array<std::array<double, 6>, 6> p66_inv_{};
};

class Probe {
 public:
  Probe(Arguments arguments, const std::vector<ImuSample>& imu_samples,
        const std::vector<Quaternion>& orientations)
      : arguments_(std::move(arguments)),
        pool_(arguments_.threads),
        imu_samples_(imu_samples),
        orientations_(orientations) {
    if (arguments_.point_to_plane) {
      block_map_.reserve_blocks(arguments_.map_leaf <= 0.10 ? 16384U : 2048U);
    } else {
      map_.reserve(arguments_.map_leaf <= 0.10 ? 131072U : 16384U);
    }
    if (arguments_.lio_iekf) {
      iekf_.initialize(imu_samples_, arguments_.estimate_gyro_bias_s, 9.80665);
    }
  }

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
        (arguments_.point_to_plane && arguments_.threads > 1)
            ? voxelize_parallel(frame, arguments_.source_leaf, pool_,
                                arguments_.min_voxel_points,
                                arguments_.cov_regularization,
                                o1_parallel_scratch_)
            : voxelize(frame, arguments_.source_leaf, arguments_.rvv_o1,
                       arguments_.min_voxel_points,
                       arguments_.cov_regularization, &o1_scratch_);
    metrics.source_voxels = source.size();
    metrics.stage_ns[1] = now_ns() - o1_start;
    metrics.logical_bytes[1] =
        frame.points.size() * 16U + source.size() * 40U;

    Pose pose{};
    if (has_previous_pose_) {
      pose = previous_pose_;
      if (arguments_.lio_iekf && iekf_.initialized()) {
        pose = iekf_.propagate(previous_frame_start_ns_, frame.start_ns,
                               imu_samples_);
      } else if (arguments_.constant_velocity && has_velocity_delta_) {
        pose.rotation = normalized(
            multiply(previous_pose_.rotation, velocity_delta_rot_));
        pose.translation = add(
            previous_pose_.translation,
            rotate(previous_pose_.rotation, velocity_delta_trans_));
      } else if (arguments_.imu_rot_prior_deg > 0.0 && has_previous_imu_rot_) {
        const Quaternion delta_imu = normalized(multiply(
            conjugate(previous_imu_rot_), frame.reference.rotation));
        pose.rotation = normalized(multiply(previous_pose_.rotation, delta_imu));
      }
    }
    const Pose initial_pose = pose;
    const Quaternion imu_predicted_rot = pose.rotation;
    const double imu_rot_inv_var =
        arguments_.imu_rot_prior_deg > 0.0
            ? 1.0 / ((arguments_.imu_rot_prior_deg * kPi / 180.0) *
                     (arguments_.imu_rot_prior_deg * kPi / 180.0))
            : 0.0;
    double previous_cost = std::numeric_limits<double>::infinity();

    if (!block_map_.empty() && frames_integrated_ >= arguments_.init_frames &&
        metrics.source_voxels >= 6U && arguments_.point_to_plane) {
      struct CachedPlane {
        VoxelKey key{};
        Vec3 target_mean{};
        Vec3 normal{};
        double inv_sigma_sq{0.0};
        std::uint32_t candidates{0};
        std::uint32_t selected{0};
        std::uint8_t valid{0};
        std::uint8_t populated{0};
      };
      struct ChunkAccum {
        std::array<std::array<double, 6>, 6> hessian{};
        std::array<double, 6> gradient{};
        double cost{0.0};
        std::size_t valid_count{0};
        std::uint64_t candidate_sum{0};
        std::uint64_t selected_sum{0};
      };
      const std::size_t n_src = source.size();
      std::vector<double> src_x(n_src), src_y(n_src), src_z(n_src),
          src_w(n_src);
      for (std::size_t i = 0; i < n_src; ++i) {
        src_x[i] = source[i].mean.x;
        src_y[i] = source[i].mean.y;
        src_z[i] = source[i].mean.z;
        src_w[i] = std::min(source[i].weight, 50.0);
      }
      std::vector<CachedPlane> cache(n_src);
      const double inv_map_leaf = 1.0 / arguments_.map_leaf;
      const double max_corr_sq =
          arguments_.max_correspondence_dist > 0.0
              ? arguments_.max_correspondence_dist *
                    arguments_.max_correspondence_dist
              : 0.0;
      const double min_sigma_sq =
          arguments_.plane_sigma * arguments_.plane_sigma;
      const double threshold = arguments_.robust_threshold;
      constexpr std::size_t chunk_size = 256U;
      const std::size_t num_chunks =
          (n_src + chunk_size - 1U) / chunk_size;
      std::vector<ChunkAccum> chunks(num_chunks);

      std::array<std::array<double, 6>, 6> last_h_lidar{};
      bool has_lidar_update = false;
      for (int iteration = 0; iteration < arguments_.max_iterations;
           ++iteration) {
        const auto stages_before = metrics.stage_ns;
        const Mat3 rot_mat = rotation_matrix(pose.rotation);
        const Vec3 trans = pose.translation;

        const auto o234_start = now_ns();
        pool_.run(num_chunks, [&](std::size_t chunk_idx) {
          const std::size_t begin = chunk_idx * chunk_size;
          const std::size_t end = std::min(n_src, begin + chunk_size);
          const std::size_t len = end - begin;

          alignas(64) double pw_x[chunk_size];
          alignas(64) double pw_y[chunk_size];
          alignas(64) double pw_z[chunk_size];
          transform_chunk_soa(src_x.data() + begin, src_y.data() + begin,
                              src_z.data() + begin, len, rot_mat, trans,
                              arguments_.rvv_o6, pw_x, pw_y, pw_z);

          alignas(64) double v_px[chunk_size];
          alignas(64) double v_py[chunk_size];
          alignas(64) double v_pz[chunk_size];
          alignas(64) double v_tx[chunk_size];
          alignas(64) double v_ty[chunk_size];
          alignas(64) double v_tz[chunk_size];
          alignas(64) double v_nx[chunk_size];
          alignas(64) double v_ny[chunk_size];
          alignas(64) double v_nz[chunk_size];
          alignas(64) double v_isig[chunk_size];
          alignas(64) double v_sw[chunk_size];

          std::size_t valid_n = 0;
          std::uint64_t cand_sum = 0;
          std::uint64_t sel_sum = 0;
          for (std::size_t k = 0; k < len; ++k) {
            const std::size_t index = begin + k;
            const Vec3 pw{pw_x[k], pw_y[k], pw_z[k]};
            const VoxelKey base = voxel_key_inv(pw, inv_map_leaf);
            CachedPlane& entry = cache[index];
            if (!entry.populated || !(entry.key == base)) {
              entry.key = base;
              entry.populated = 1U;
              entry.valid = 0U;
              const TargetAggregate target = query_and_aggregate_p2p(
                  block_map_, pw, arguments_.map_leaf, inv_map_leaf,
                  arguments_.neighbors, arguments_.cov_regularization);
              if (target.valid && target.selected >= 3U) {
                Vec3 normal{};
                double lambda3 = 0.0;
                if (extract_plane_normal(target.covariance,
                                         arguments_.plane_ratio, normal,
                                         lambda3)) {
                  entry.target_mean = target.mean;
                  entry.normal = normal;
                  entry.inv_sigma_sq =
                      1.0 / std::max(lambda3, min_sigma_sq);
                  entry.candidates = target.candidates;
                  entry.selected = target.selected;
                  entry.valid = 1U;
                }
              }
            }
            if (!entry.valid) continue;
            v_px[valid_n] = pw.x;
            v_py[valid_n] = pw.y;
            v_pz[valid_n] = pw.z;
            v_tx[valid_n] = entry.target_mean.x;
            v_ty[valid_n] = entry.target_mean.y;
            v_tz[valid_n] = entry.target_mean.z;
            v_nx[valid_n] = entry.normal.x;
            v_ny[valid_n] = entry.normal.y;
            v_nz[valid_n] = entry.normal.z;
            v_isig[valid_n] = entry.inv_sigma_sq;
            v_sw[valid_n] = src_w[index];
            cand_sum += entry.candidates;
            sel_sum += entry.selected;
            ++valid_n;
          }

          const P2PChunkResult res = accumulate_p2p_chunk(
              v_px, v_py, v_pz, v_tx, v_ty, v_tz, v_nx, v_ny, v_nz, v_isig,
              v_sw, valid_n, max_corr_sq, threshold, arguments_.geman_mcclure,
              arguments_.rvv_o6);
          ChunkAccum acc{};
          acc.hessian = res.hessian;
          acc.gradient = res.gradient;
          acc.cost = res.cost;
          acc.valid_count = res.valid_count;
          acc.candidate_sum = cand_sum;
          acc.selected_sum = sel_sum;
          chunks[chunk_idx] = acc;
        }, 1U);

        std::array<std::array<double, 6>, 6> hessian{};
        std::array<double, 6> gradient{};
        double cost = 0.0;
        std::size_t valid_correspondences = 0;
        std::uint64_t cand_sum = 0;
        std::uint64_t sel_sum = 0;
        for (const auto& ch : chunks) {
          cost += ch.cost;
          valid_correspondences += ch.valid_count;
          cand_sum += ch.candidate_sum;
          sel_sum += ch.selected_sum;
          for (std::size_t r = 0; r < 6; ++r) {
            gradient[r] += ch.gradient[r];
            for (std::size_t c = r; c < 6; ++c) {
              hessian[r][c] += ch.hessian[r][c];
            }
          }
        }
        for (std::size_t r = 0; r < 6; ++r) {
          for (std::size_t c = 0; c < r; ++c) {
            hessian[r][c] = hessian[c][r];
          }
        }
        last_h_lidar = hessian;
        has_lidar_update = true;
        if (arguments_.lio_iekf && iekf_.initialized()) {
          iekf_.add_prior_to_system(pose, hessian, gradient);
        } else if (imu_rot_inv_var > 0.0) {
          const Vec3 rot_err = vector_from_rotation(
              multiply(pose.rotation, conjugate(imu_predicted_rot)));
          hessian[0][0] += imu_rot_inv_var;
          hessian[1][1] += imu_rot_inv_var;
          hessian[2][2] += imu_rot_inv_var;
          gradient[0] += imu_rot_inv_var * rot_err.x;
          gradient[1] += imu_rot_inv_var * rot_err.y;
          gradient[2] += imu_rot_inv_var * rot_err.z;
        }
        metrics.stage_ns[4] += now_ns() - o234_start;
        metrics.logical_bytes[4] +=
            valid_correspondences * (40U + 24U + 36U);

        if (valid_correspondences < 6U) break;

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
        metrics.correspondences = valid_correspondences;
        metrics.average_candidates =
            static_cast<double>(cand_sum) /
            static_cast<double>(valid_correspondences);
        metrics.average_selected =
            static_cast<double>(sel_sum) /
            static_cast<double>(valid_correspondences);
        metrics.condition = solution.condition;
        metrics.final_cost = cost / static_cast<double>(valid_correspondences);
        if (iteration == 0) metrics.initial_cost = metrics.final_cost;
        IterationMetric iteration_metric;
        iteration_metric.frame = frame.index;
        iteration_metric.iteration =
            static_cast<std::size_t>(iteration + 1);
        iteration_metric.correspondences = valid_correspondences;
        iteration_metric.average_candidates = metrics.average_candidates;
        iteration_metric.average_selected = metrics.average_selected;
        iteration_metric.cost = metrics.final_cost;
        iteration_metric.condition = solution.condition;
        iteration_metric.translation_step_m = translation_step;
        iteration_metric.rotation_step_deg = rotation_step;
        iteration_metric.converged =
            rotation_step < arguments_.rot_eps &&
            translation_step < arguments_.trans_eps;
        for (std::size_t stage = 0; stage < kStageCount; ++stage) {
          iteration_metric.stage_ns[stage] =
              metrics.stage_ns[stage] - stages_before[stage];
        }
        iteration_metrics_.push_back(iteration_metric);
        if (rotation_step < arguments_.rot_eps &&
            translation_step < arguments_.trans_eps) {
          metrics.converged = true;
          break;
        }
        if (std::abs(previous_cost - metrics.final_cost) < 1.0e-6) {
          metrics.converged = true;
          break;
        }
        previous_cost = metrics.final_cost;
      }
      if (arguments_.lio_iekf && iekf_.initialized() && has_lidar_update) {
        iekf_.finish_update(pose, last_h_lidar);
      }
    } else if (!map_.empty() && frames_integrated_ >= arguments_.init_frames &&
               metrics.source_voxels >= 6U) {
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
              candidate_sets[index], arguments_.neighbors,
              arguments_.cov_regularization);
        }, 8U);
        metrics.stage_ns[3] += now_ns() - o3_start;
        metrics.logical_bytes[3] += source.size() * 40U;

        std::vector<Correspondence> correspondences;
        correspondences.resize(source.size());
        std::vector<std::uint8_t> correspondence_valid(source.size(), 0U);
        std::vector<double> correspondence_costs(source.size(), 0.0);
        const double max_corr_sq =
            arguments_.max_correspondence_dist > 0.0
                ? arguments_.max_correspondence_dist *
                      arguments_.max_correspondence_dist
                : 0.0;
        const auto o4_start = now_ns();
        pool_.run(source.size(), [&](std::size_t index) {
          if (!targets[index].valid) return;
          const Vec3 residual =
              subtract(targets[index].mean, transformed_sources[index]);
          if (max_corr_sq > 0.0 && dot(residual, residual) > max_corr_sq) {
            return;
          }
          Mat3 information{};
          double mahalanobis = 0.0;
          if (arguments_.point_to_plane) {
            if (targets[index].selected < 3U) return;
            Vec3 normal{};
            double lambda3 = 0.0;
            if (!extract_plane_normal(targets[index].covariance,
                                      arguments_.plane_ratio, normal,
                                      lambda3)) {
              return;
            }
            const double d_perp = dot(normal, residual);
            const double sigma_sq = std::max(
                lambda3, arguments_.plane_sigma * arguments_.plane_sigma);
            const double inv_sigma_sq = 1.0 / sigma_sq;
            mahalanobis = (d_perp * d_perp) * inv_sigma_sq;
            if (!std::isfinite(mahalanobis)) return;
            const std::array<double, 3> nv{normal.x, normal.y, normal.z};
            for (std::size_t r = 0; r < 3; ++r) {
              for (std::size_t c = 0; c < 3; ++c) {
                information.value[r][c] = nv[r] * nv[c] * inv_sigma_sq;
              }
            }
          } else {
            Mat3 target_cov = targets[index].covariance;
            Mat3 source_cov = source[index].covariance;
            if (arguments_.gicp_plane_cov) {
              const bool target_planar = plane_regularize_covariance(
                  targets[index].covariance,
                  static_cast<double>(targets[index].selected) * 4.0,
                  arguments_.plane_epsilon, target_cov);
              const bool source_planar = plane_regularize_covariance(
                  source[index].covariance, source[index].weight,
                  arguments_.plane_epsilon, source_cov);
              if (!target_planar && !source_planar) return;
            }
            Mat3 combined = add_matrix(
                target_cov,
                rotate_covariance(pose.rotation, source_cov));
            if (!arguments_.gicp_plane_cov) {
              combined = regularize(combined, arguments_.cov_regularization);
            }
            double determinant = 0.0;
            if (!inverse3(combined, information, determinant)) return;
            mahalanobis = quadratic(residual, information);
            if (!std::isfinite(mahalanobis)) return;
          }
          const double threshold = arguments_.robust_threshold;
          double robust_weight = 1.0;
          if (arguments_.geman_mcclure) {
            const double denom = threshold + mahalanobis;
            const double ratio = threshold / denom;
            robust_weight = ratio * ratio;
          } else {
            robust_weight =
                mahalanobis <= threshold ? 1.0 : threshold / mahalanobis;
          }
          if (arguments_.point_to_plane) {
            robust_weight *= std::min(source[index].weight, 50.0);
          }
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
        if (imu_rot_inv_var > 0.0) {
          const Vec3 rot_err = vector_from_rotation(
              multiply(pose.rotation, conjugate(imu_predicted_rot)));
          hessian[0][0] += imu_rot_inv_var;
          hessian[1][1] += imu_rot_inv_var;
          hessian[2][2] += imu_rot_inv_var;
          gradient[0] += imu_rot_inv_var * rot_err.x;
          gradient[1] += imu_rot_inv_var * rot_err.y;
          gradient[2] += imu_rot_inv_var * rot_err.z;
        }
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
            rotation_step < arguments_.rot_eps &&
            translation_step < arguments_.trans_eps;
        for (std::size_t stage = 0; stage < kStageCount; ++stage) {
          iteration_metric.stage_ns[stage] =
              metrics.stage_ns[stage] - stages_before[stage];
        }
        iteration_metrics_.push_back(iteration_metric);
        if (rotation_step < arguments_.rot_eps &&
            translation_step < arguments_.trans_eps) {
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
    metrics.target_voxels = map_size();

    const auto o9_start = now_ns();
    last_new_voxels_.clear();
    if (arguments_.point_to_plane) {
      integrate_map_block(
          source, pose, arguments_.map_leaf, block_map_,
          arguments_.stream_json ? &last_new_voxels_ : nullptr);
    } else {
      integrate_map(source, pose, arguments_.map_leaf, map_,
                    arguments_.stream_json ? &last_new_voxels_ : nullptr);
    }
    ++frames_integrated_;
    metrics.stage_ns[9] = now_ns() - o9_start;
    metrics.logical_bytes[9] += source.size() * 80U;
    metrics.target_voxels = map_size();

    if (has_previous_pose_ && frames_integrated_ > arguments_.init_frames) {
      const Quaternion prev_conj = conjugate(previous_pose_.rotation);
      velocity_delta_rot_ = normalized(multiply(prev_conj, pose.rotation));
      velocity_delta_trans_ =
          rotate(prev_conj, subtract(pose.translation, previous_pose_.translation));
      // Clamp extreme jumps so an outlier frame never destabilizes prediction.
      if (norm(velocity_delta_trans_) < 1.5) {
        has_velocity_delta_ = true;
      } else {
        has_velocity_delta_ = false;
      }
    }
    previous_pose_ = pose;
    previous_frame_start_ns_ = frame.start_ns;
    has_previous_pose_ = true;
    previous_imu_rot_ = frame.reference.rotation;
    has_previous_imu_rot_ = true;
    return metrics;
  }

  const std::vector<Vec3>& last_new_voxels() const { return last_new_voxels_; }

  const std::vector<IterationMetric>& iteration_metrics() const {
    return iteration_metrics_;
  }

  const VoxelMap& map() const {
    return map_;
  }

  std::size_t map_size() const {
    return arguments_.point_to_plane ? block_map_.size() : map_.size();
  }

  void write_map(const std::filesystem::path& path) const {
    if (arguments_.point_to_plane) {
      write_map_pcd(path, block_map_);
    } else {
      write_map_pcd(path, map_);
    }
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
  VoxelBlockMap block_map_;
  FlatAccumulatorMap o1_scratch_;
  ParallelVoxelScratch o1_parallel_scratch_;
  LioIekf iekf_;
  std::size_t frames_integrated_{0};
  Pose previous_pose_{};
  std::uint64_t previous_frame_start_ns_{0};
  bool has_previous_pose_{false};
  Quaternion velocity_delta_rot_{};
  Vec3 velocity_delta_trans_{};
  bool has_velocity_delta_{false};
  Quaternion previous_imu_rot_{};
  bool has_previous_imu_rot_{false};
  std::vector<Vec3> last_new_voxels_;
  std::vector<IterationMetric> iteration_metrics_;
};

void emit_stream_frame(const FrameMetrics& metrics,
                       const std::vector<Vec3>& new_voxels,
                       double map_leaf_m) {
  double total_ms = 0.0;
  for (const auto ns : metrics.stage_ns) total_ms += static_cast<double>(ns) / 1.0e6;
  std::cout << "{\"type\":\"frame\",\"frame\":" << metrics.index
            << ",\"t_ms\":" << static_cast<double>(metrics.start_ns) / 1.0e6
            << ",\"proc_ms\":" << std::fixed << std::setprecision(2) << total_ms
            << ",\"o0_ms\":" << static_cast<double>(metrics.stage_ns[0]) / 1.0e6
            << ",\"o1_ms\":" << static_cast<double>(metrics.stage_ns[1]) / 1.0e6
            << ",\"match_ms\":"
            << static_cast<double>(metrics.stage_ns[2] + metrics.stage_ns[3] +
                                   metrics.stage_ns[4] + metrics.stage_ns[5] +
                                   metrics.stage_ns[6] + metrics.stage_ns[7] +
                                   metrics.stage_ns[8]) /
                   1.0e6
            << ",\"o9_ms\":" << static_cast<double>(metrics.stage_ns[9]) / 1.0e6
            << ",\"raw_points\":" << metrics.raw_points
            << ",\"map_voxels\":" << metrics.target_voxels
            << ",\"map_leaf_m\":" << map_leaf_m
            << ",\"iters\":" << metrics.iterations
            << ",\"pose\":[" << std::setprecision(5)
            << metrics.pose.translation.x << ','
            << metrics.pose.translation.y << ','
            << metrics.pose.translation.z << ','
            << metrics.pose.rotation.x << ','
            << metrics.pose.rotation.y << ','
            << metrics.pose.rotation.z << ','
            << metrics.pose.rotation.w << "],\"new_pts\":[";
  constexpr std::size_t kMaxStreamPts = 5000U;
  const std::size_t stride =
      new_voxels.size() > kMaxStreamPts
          ? (new_voxels.size() + kMaxStreamPts - 1U) / kMaxStreamPts
          : 1U;
  bool first = true;
  for (std::size_t i = 0; i < new_voxels.size(); i += stride) {
    if (!first) std::cout << ',';
    first = false;
    const auto& p = new_voxels[i];
    std::cout << static_cast<std::int32_t>(std::llround(p.x * 1000.0)) << ','
              << static_cast<std::int32_t>(std::llround(p.y * 1000.0)) << ','
              << static_cast<std::int32_t>(std::llround(p.z * 1000.0));
  }
  std::cout << "]}\n" << std::flush;
}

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
         << "  \"high_precision\": "
         << (args.high_precision ? "true" : "false") << ",\n"
         << "  \"min_range_m\": " << args.min_range << ",\n"
         << "  \"max_range_m\": " << args.max_range << ",\n"
         << "  \"estimate_gyro_bias_s\": " << args.estimate_gyro_bias_s << ",\n"
         << "  \"min_voxel_points\": " << args.min_voxel_points << ",\n"
         << "  \"cov_regularization\": " << args.cov_regularization << ",\n"
         << "  \"gicp_plane_cov\": "
         << (args.gicp_plane_cov ? "true" : "false") << ",\n"
         << "  \"plane_epsilon\": " << args.plane_epsilon << ",\n"
         << "  \"point_to_plane\": "
         << (args.point_to_plane ? "true" : "false") << ",\n"
         << "  \"plane_ratio\": " << args.plane_ratio << ",\n"
         << "  \"plane_sigma_m\": " << args.plane_sigma << ",\n"
         << "  \"init_frames\": " << args.init_frames << ",\n"
         << "  \"imu_rot_prior_deg\": " << args.imu_rot_prior_deg << ",\n"
         << "  \"geman_mcclure\": "
         << (args.geman_mcclure ? "true" : "false") << ",\n"
         << "  \"max_correspondence_dist_m\": " << args.max_correspondence_dist
         << ",\n"
         << "  \"trans_eps_m\": " << args.trans_eps << ",\n"
         << "  \"rot_eps_deg\": " << args.rot_eps << ",\n"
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

#if defined(__linux__)
class SensorClock32 {
 public:
  std::uint64_t unwrap(std::uint32_t raw) {
    if (!initialized_) {
      last_ = raw;
      initialized_ = true;
      return last_;
    }
    const std::int32_t delta = static_cast<std::int32_t>(
        raw - static_cast<std::uint32_t>(last_ & 0xFFFFFFFFULL));
    last_ = static_cast<std::uint64_t>(static_cast<std::int64_t>(last_) + delta);
    return last_;
  }

 private:
  bool initialized_{false};
  std::uint64_t last_{0};
};

int bind_udp_socket(const std::string& host, std::uint16_t port) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) throw std::runtime_error("failed to create UDP socket");
  const int rcvbuf = 4 * 1024 * 1024;
  ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
  const int reuse = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
    ::close(fd);
    throw std::runtime_error("invalid UDP host IP: " + host);
  }
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    ::close(fd);
    throw std::runtime_error("failed to bind UDP " + host + ":" +
                             std::to_string(port));
  }
  return fd;
}

int run_live_udp(const Arguments& args) {
  constexpr std::uint16_t kPointPort = 56301;
  constexpr std::uint16_t kImuPort = 56401;
  constexpr std::size_t kHeaderBytes = 36;
  constexpr std::size_t kPointPktBytes = 1380;
  constexpr std::size_t kImuPktBytes = 60;
  constexpr std::size_t kPointsPerPkt = 96;
  constexpr std::uint64_t kPacketSpanNs = 240000ULL;

  const int pt_fd = bind_udp_socket(args.live_udp_host, kPointPort);
  const int imu_fd = bind_udp_socket(args.live_udp_host, kImuPort);
  const int max_fd = std::max(pt_fd, imu_fd) + 1;

  std::vector<ImuSample> imu_samples;
  std::vector<Quaternion> orientations;
  Probe probe(args, imu_samples, orientations);
  std::vector<FrameMetrics> frame_metrics;
  std::size_t skipped_partial_frames = 0;

  SensorClock32 clock;
  Vec3 gyro_bias{};
  Vec3 gyro_bias_sum{};
  std::size_t gyro_bias_count = 0;
  bool gyro_bias_locked = (args.estimate_gyro_bias_s <= 0.0);
  std::uint64_t imu_start_ns = 0;
  Quaternion live_orientation{};
  std::uint64_t last_imu_ns = 0;
  Vec3 last_gyro{};
  bool has_imu = false;

  Frame frame;
  frame.points.reserve(40000U);
  bool has_frame = false;
  std::uint64_t base_timestamp_ns = 0;
  const std::uint64_t frame_duration_ns =
      static_cast<std::uint64_t>(args.frame_ms * 1.0e6);
  const double min_range_sq = args.min_range * args.min_range;
  const double max_range_sq = args.max_range * args.max_range;
  const std::uint64_t start_wall = now_ns();
  const std::uint64_t deadline_wall =
      start_wall + static_cast<std::uint64_t>(args.live_seconds * 1.0e9);

  const auto flush_frame = [&]() {
    if (!has_frame || frame.points.empty()) return;
    const std::uint64_t actual_duration_ns =
        frame.end_ns >= frame.start_ns ? frame.end_ns - frame.start_ns : 0U;
    if (actual_duration_ns <
        static_cast<std::uint64_t>(args.min_frame_fill *
                                   static_cast<double>(frame_duration_ns))) {
      ++skipped_partial_frames;
      frame.points.clear();
      frame.index = 0;
      frame.start_ns = 0;
      frame.end_ns = 0;
      frame.o0_ns = 0;
      frame.reference = Pose{};
      has_frame = false;
      return;
    }
    frame_metrics.push_back(probe.process(frame));
    const auto& metrics = frame_metrics.back();
    if (args.stream_json) {
      emit_stream_frame(metrics, probe.last_new_voxels(), args.map_leaf);
    } else if (metrics.index % args.print_every == 0U) {
      std::cout << "frame=" << metrics.index << " nraw=" << metrics.raw_points
                << " ns=" << metrics.source_voxels
                << " m=" << metrics.correspondences
                << " iter=" << metrics.iterations
                << " vox=" << metrics.target_voxels << '\n'
                << std::flush;
    }
    frame.points.clear();
    frame.index = 0;
    frame.start_ns = 0;
    frame.end_ns = 0;
    frame.o0_ns = 0;
    frame.reference = Pose{};
    has_frame = false;
  };

  std::array<std::uint8_t, 2048> buf{};
  while (now_ns() < deadline_wall) {
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(pt_fd, &rfds);
    FD_SET(imu_fd, &rfds);
    timeval tv{0, 50000};
    const int ready = ::select(max_fd, &rfds, nullptr, nullptr, &tv);
    if (ready <= 0) continue;

    if (FD_ISSET(imu_fd, &rfds)) {
      const ssize_t n = ::recv(imu_fd, buf.data(), buf.size(), 0);
      if (n == static_cast<ssize_t>(kImuPktBytes)) {
        std::uint32_t raw_ts = 0;
        std::memcpy(&raw_ts, buf.data() + 28, sizeof(raw_ts));
        const std::uint64_t ts_ns = clock.unwrap(raw_ts);
        float vals[6]{};
        std::memcpy(vals, buf.data() + kHeaderBytes, sizeof(vals));
        const Vec3 g{vals[0], vals[1], vals[2]};
        if (imu_start_ns == 0U) imu_start_ns = ts_ns;
        if (!gyro_bias_locked) {
          gyro_bias_sum = add(gyro_bias_sum, g);
          ++gyro_bias_count;
          if (ts_ns - imu_start_ns >=
              static_cast<std::uint64_t>(args.estimate_gyro_bias_s * 1.0e9)) {
            gyro_bias =
                scale(gyro_bias_sum, 1.0 / static_cast<double>(gyro_bias_count));
            gyro_bias_locked = true;
          }
        }
        const Vec3 g_corr = gyro_bias_locked ? subtract(g, gyro_bias) : Vec3{};
        if (has_imu && ts_ns > last_imu_ns) {
          const double dt = static_cast<double>(ts_ns - last_imu_ns) / 1.0e9;
          if (dt > 0.0 && dt < 0.1) {
            const Vec3 avg = scale(add(last_gyro, g_corr), 0.5);
            live_orientation = normalized(multiply(
                live_orientation, rotation_from_vector(scale(avg, dt))));
          }
        }
        last_imu_ns = ts_ns;
        last_gyro = g_corr;
        has_imu = true;
      }
    }

    if (FD_ISSET(pt_fd, &rfds)) {
      const auto pkt_start = now_ns();
      const ssize_t n = ::recv(pt_fd, buf.data(), buf.size(), 0);
      if (n != static_cast<ssize_t>(kPointPktBytes)) continue;
      std::uint32_t raw_ts = 0;
      std::memcpy(&raw_ts, buf.data() + 28, sizeof(raw_ts));
      const std::uint64_t ts_ns = clock.unwrap(raw_ts);
      if (base_timestamp_ns == 0U) base_timestamp_ns = ts_ns;
      if (ts_ns < base_timestamp_ns) continue;
      const std::size_t frame_index =
          static_cast<std::size_t>((ts_ns - base_timestamp_ns) / frame_duration_ns);
      if (has_frame && frame_index != frame.index) {
        flush_frame();
      }
      if (args.max_frames != 0U && frame_index >= args.max_frames) break;
      if (!has_frame) {
        frame.index = frame_index;
        frame.start_ns = base_timestamp_ns + frame_index * frame_duration_ns;
        frame.end_ns = frame.start_ns;
        frame.reference.rotation = live_orientation;
        has_frame = true;
      }
      const Quaternion rel = normalized(
          multiply(conjugate(frame.reference.rotation), live_orientation));
      const auto* raw = reinterpret_cast<const LivoxLidarCartesianHighRawPoint*>(
          buf.data() + kHeaderBytes);
      for (std::size_t i = 0; i < kPointsPerPkt; ++i) {
        if (args.filter_zero_points &&
            raw[i].x == 0 && raw[i].y == 0 && raw[i].z == 0) {
          continue;
        }
        Vec3 pt{raw[i].x * 0.001, raw[i].y * 0.001, raw[i].z * 0.001};
        if (min_range_sq > 0.0 || max_range_sq > 0.0) {
          const double r2 = dot(pt, pt);
          if ((min_range_sq > 0.0 && r2 < min_range_sq) ||
              (max_range_sq > 0.0 && r2 > max_range_sq)) {
            continue;
          }
        }
        if (args.deskew && has_imu) {
          pt = rotate(rel, pt);
        }
        frame.points.push_back({pt, static_cast<double>(raw[i].reflectivity)});
      }
      frame.end_ns = std::max(frame.end_ns, ts_ns + kPacketSpanNs);
      frame.o0_ns += now_ns() - pkt_start;
    }
  }
  flush_frame();
  ::close(pt_fd);
  ::close(imu_fd);

  write_metrics(args.output / "frames.csv", frame_metrics);
  write_iterations(args.output / "iterations.csv", probe.iteration_metrics());
  write_iteration_timings(args.output / "iteration_timings.csv",
                          probe.iteration_metrics());
  write_trajectory(args.output / "trajectory.csv", frame_metrics);
  probe.write_map(args.output / "map.pcd");
  write_summary(args, frame_metrics, probe.iteration_metrics(),
                probe.map_size(), skipped_partial_frames);
  if (args.stream_json) {
    std::cout << "{\"type\":\"done\",\"frames\":" << frame_metrics.size()
              << ",\"map_voxels\":" << probe.map_size() << "}\n"
              << std::flush;
  } else {
    std::cout << "VGICP_PROBE_DONE frames=" << frame_metrics.size()
              << " iterations=" << probe.iteration_metrics().size()
              << " map_voxels=" << probe.map_size() << '\n';
  }
  return frame_metrics.empty() ? 4 : 0;
}
#endif

void decode_and_deskew_packet_fast(
    const LivoxLidarCartesianHighRawPoint* __restrict__ raw,
    std::uint32_t dot_num, bool filter_zero_points, double min_range_sq,
    double max_range_sq, const Quaternion& rel_start, const Quaternion& rel_end,
    double inv_dot_span, bool use_rvv, std::vector<RawPoint>& out_points) {
  const Mat3 r0 = rotation_matrix(rel_start);
  const Mat3 r1 = rotation_matrix(rel_end);
  const double a00 = r0.value[0][0], a01 = r0.value[0][1], a02 = r0.value[0][2];
  const double a10 = r0.value[1][0], a11 = r0.value[1][1], a12 = r0.value[1][2];
  const double a20 = r0.value[2][0], a21 = r0.value[2][1], a22 = r0.value[2][2];
  const double d00 = r1.value[0][0] - a00, d01 = r1.value[0][1] - a01,
               d02 = r1.value[0][2] - a02;
  const double d10 = r1.value[1][0] - a10, d11 = r1.value[1][1] - a11,
               d12 = r1.value[1][2] - a12;
  const double d20 = r1.value[2][0] - a20, d21 = r1.value[2][1] - a21,
               d22 = r1.value[2][2] - a22;

  constexpr std::size_t kBlk = 128U;
  alignas(64) double bx[kBlk], by[kBlk], bz[kBlk], bf[kBlk];
  alignas(64) double ox[kBlk], oy[kBlk], oz[kBlk];
  double bref[kBlk];

  std::uint32_t pos = 0;
  while (pos < dot_num) {
    const std::uint32_t chunk_end =
        std::min<std::uint32_t>(dot_num, pos + static_cast<std::uint32_t>(kBlk));
    std::size_t n = 0;
    for (std::uint32_t idx = pos; idx < chunk_end; ++idx) {
      const std::int32_t rx = raw[idx].x;
      const std::int32_t ry = raw[idx].y;
      const std::int32_t rz = raw[idx].z;
      if (filter_zero_points && (rx | ry | rz) == 0) continue;
      const double x = static_cast<double>(rx) * 0.001;
      const double y = static_cast<double>(ry) * 0.001;
      const double z = static_cast<double>(rz) * 0.001;
      if (min_range_sq > 0.0 || max_range_sq > 0.0) {
        const double r2 = x * x + y * y + z * z;
        if ((min_range_sq > 0.0 && r2 < min_range_sq) ||
            (max_range_sq > 0.0 && r2 > max_range_sq)) {
          continue;
        }
      }
      bx[n] = x;
      by[n] = y;
      bz[n] = z;
      bf[n] = static_cast<double>(idx) * inv_dot_span;
      bref[n] = static_cast<double>(raw[idx].reflectivity);
      ++n;
    }

#if defined(__riscv_v)
    if (use_rvv && n > 0U) {
      for (std::size_t i = 0; i < n;) {
        const std::size_t vl = __riscv_vsetvl_e64m2(n - i);
        const vfloat64m2_t vx = __riscv_vle64_v_f64m2(bx + i, vl);
        const vfloat64m2_t vy = __riscv_vle64_v_f64m2(by + i, vl);
        const vfloat64m2_t vz = __riscv_vle64_v_f64m2(bz + i, vl);
        const vfloat64m2_t vf = __riscv_vle64_v_f64m2(bf + i, vl);

        const vfloat64m2_t m00 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d00, vl), a00, vl);
        const vfloat64m2_t m01 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d01, vl), a01, vl);
        const vfloat64m2_t m02 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d02, vl), a02, vl);
        vfloat64m2_t rxv = __riscv_vfmul_vv_f64m2(m00, vx, vl);
        rxv = __riscv_vfmacc_vv_f64m2(rxv, m01, vy, vl);
        rxv = __riscv_vfmacc_vv_f64m2(rxv, m02, vz, vl);
        __riscv_vse64_v_f64m2(ox + i, rxv, vl);

        const vfloat64m2_t m10 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d10, vl), a10, vl);
        const vfloat64m2_t m11 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d11, vl), a11, vl);
        const vfloat64m2_t m12 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d12, vl), a12, vl);
        vfloat64m2_t ryv = __riscv_vfmul_vv_f64m2(m10, vx, vl);
        ryv = __riscv_vfmacc_vv_f64m2(ryv, m11, vy, vl);
        ryv = __riscv_vfmacc_vv_f64m2(ryv, m12, vz, vl);
        __riscv_vse64_v_f64m2(oy + i, ryv, vl);

        const vfloat64m2_t m20 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d20, vl), a20, vl);
        const vfloat64m2_t m21 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d21, vl), a21, vl);
        const vfloat64m2_t m22 = __riscv_vfadd_vf_f64m2(__riscv_vfmul_vf_f64m2(vf, d22, vl), a22, vl);
        vfloat64m2_t rzv = __riscv_vfmul_vv_f64m2(m20, vx, vl);
        rzv = __riscv_vfmacc_vv_f64m2(rzv, m21, vy, vl);
        rzv = __riscv_vfmacc_vv_f64m2(rzv, m22, vz, vl);
        __riscv_vse64_v_f64m2(oz + i, rzv, vl);
        i += vl;
      }
      for (std::size_t i = 0; i < n; ++i) {
        out_points.push_back({{ox[i], oy[i], oz[i]}, bref[i]});
      }
      pos = chunk_end;
      continue;
    }
#else
    (void)use_rvv;
#endif

    for (std::size_t i = 0; i < n; ++i) {
      const double f = bf[i];
      const double x = bx[i], y = by[i], z = bz[i];
      out_points.push_back(
          {{(a00 + f * d00) * x + (a01 + f * d01) * y + (a02 + f * d02) * z,
            (a10 + f * d10) * x + (a11 + f * d11) * y + (a12 + f * d12) * z,
            (a20 + f * d20) * x + (a21 + f * d21) * y + (a22 + f * d22) * z},
           bref[i]});
    }
    pos = chunk_end;
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Arguments args = parse_arguments(argc, argv);
    std::filesystem::create_directories(args.output);
    if (!args.live_udp_host.empty()) {
#if defined(__linux__)
      return run_live_udp(args);
#else
      throw std::runtime_error("--live-udp is only supported on Linux / K3");
#endif
    }
    const ImuCalibration calib = load_imu_calibration(args.calib_path);
    const auto imu_samples = load_imu(args.imu, calib);
    if (imu_samples.empty()) throw std::runtime_error("IMU stream is empty");
    const bool subtract_gyro_bias = args.estimate_gyro_bias_s > 0.0;
    const Vec3 gyro_bias =
        subtract_gyro_bias
            ? estimate_gyro_bias(imu_samples, args.estimate_gyro_bias_s)
            : Vec3{};
    const auto orientations =
        build_orientation(imu_samples, gyro_bias, subtract_gyro_bias);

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
      if (args.stream_json) {
        emit_stream_frame(metrics, probe.last_new_voxels(), args.map_leaf);
      } else if (metrics.index % args.print_every == 0U ||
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
      frame.points.clear();
      frame.index = 0;
      frame.start_ns = 0;
      frame.end_ns = 0;
      frame.o0_ns = 0;
      frame.reference = Pose{};
      has_frame = false;
    };
    frame.points.reserve(40000U);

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
      const double min_range_sq = args.min_range * args.min_range;
      const double max_range_sq = args.max_range * args.max_range;
      const bool fast_deskew = args.deskew && (args.point_to_plane || args.high_precision);
      const Quaternion ref_conj = conjugate(frame.reference.rotation);
      const Quaternion rel_start =
          fast_deskew ? normalized(multiply(ref_conj, packet_start_orientation))
                      : Quaternion{};
      const Quaternion rel_end =
          fast_deskew ? normalized(multiply(ref_conj, packet_end_orientation))
                      : Quaternion{};
      const double inv_dot_span =
          record.dot_num > 1U ? 1.0 / static_cast<double>(record.dot_num - 1U)
                              : 0.0;
      if (fast_deskew) {
        decode_and_deskew_packet_fast(raw, record.dot_num,
                                      args.filter_zero_points, min_range_sq,
                                      max_range_sq, rel_start, rel_end,
                                      inv_dot_span, args.rvv_o6, frame.points);
      } else {
        for (std::uint32_t index = 0; index < record.dot_num; ++index) {
          if (args.filter_zero_points &&
              raw[index].x == 0 && raw[index].y == 0 && raw[index].z == 0) {
            continue;
          }
          Vec3 point{raw[index].x * 0.001, raw[index].y * 0.001,
                     raw[index].z * 0.001};
          if (min_range_sq > 0.0 || max_range_sq > 0.0) {
            const double range_sq = dot(point, point);
            if ((min_range_sq > 0.0 && range_sq < min_range_sq) ||
                (max_range_sq > 0.0 && range_sq > max_range_sq)) {
              continue;
            }
          }
          if (args.deskew) {
            const double fraction =
                record.dot_num > 1U
                    ? static_cast<double>(index) /
                          static_cast<double>(record.dot_num - 1U)
                    : 0.0;
            const Quaternion orientation =
                slerp(packet_start_orientation, packet_end_orientation,
                      fraction);
            const Quaternion relative =
                normalized(multiply(ref_conj, orientation));
            point = rotate(relative, point);
          }
          frame.points.push_back(
              {point, static_cast<double>(raw[index].reflectivity)});
        }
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
    probe.write_map(args.output / "map.pcd");
    write_summary(args, frame_metrics, probe.iteration_metrics(),
                  probe.map_size(), skipped_partial_frames);

    if (args.stream_json) {
      std::cout << "{\"type\":\"done\",\"frames\":" << frame_metrics.size()
                << ",\"map_voxels\":" << probe.map_size() << "}\n"
                << std::flush;
    } else {
      std::cout << "VGICP_PROBE_DONE frames=" << frame_metrics.size()
                << " iterations=" << probe.iteration_metrics().size()
                << " map_voxels=" << probe.map_size() << '\n';
    }
    return frame_metrics.empty() ? 4 : 0;
  } catch (const std::exception& error) {
    std::cerr << "ERROR: " << error.what() << '\n';
    return 2;
  }
}
