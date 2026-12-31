// Hardware-aware ROS 2 (Humble / Jazzy) node for SpacemiT K3.
// Keeps 100% of bare-metal K3 optimizations on the hot path:
//   - Zero-allocation pre-allocated scratch buffers
//   - 8-core lock-free spatial-slab parallel voxelization ((key.x >> 3) & 7)
//   - 4x4x4 VoxelBlockMap (64-bit occupancy bitmask + RVA23 Zbb ctz)
//   - L1-chunked RVV 1.0 FP64 Point-to-Plane Hessian kernels (zero spills)
//   - Hybrid Zihintpause spin-then-park WorkerPool (0.83 us barrier)
//   - 18-DoF ES-IEKF (gravity alignment + ZUPT + centripetal lever arm)
//   - Non-blocking AsyncLoopClosureWorker (SE(3) Lie-manifold LM PGO)
//   - Dual input mode: standard ROS 2 topics OR direct-UDP (SkylandX C01 /
//     Livox Mid-360 / Generic K3LI) bypassing driver->DDS PointCloud2 copy.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#if defined(__linux__)
#include <arpa/inet.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "k3_lio/deskew_se3.hpp"
#include "k3_lio/es_iekf.hpp"
#include "k3_lio/lidar_source.hpp"
#include "k3_lio/loop_closure.hpp"
#include "k3_lio/math_types.hpp"
#include "k3_lio/rvv_p2p_kernels.hpp"
#include "k3_lio/voxel_block_map.hpp"
#include "k3_lio/zihintpause_pool.hpp"

namespace {

using namespace k3_lio;

// Zero-malloc reusable flat open-addressing voxel accumulator (per worker bucket).
class FlatVoxelTable {
 public:
  struct Entry {
    VoxelKey key{};
    double sx{0.0}, sy{0.0}, sz{0.0};
    std::uint32_t count{0};
  };

  void reset(std::size_t expected) {
    entries_.clear();
    std::size_t cap = 64U;
    while (cap < expected * 2U) cap <<= 1U;
    if (slots_.size() < cap) {
      slots_.assign(cap, kEmpty);
    } else {
      std::fill(slots_.begin(), slots_.end(), kEmpty);
    }
    mask_ = slots_.size() - 1U;
  }

  inline void accumulate(const VoxelKey& key, double x, double y, double z) {
    if ((entries_.size() + 1U) * 10U >= slots_.size() * 7U) {
      rehash(slots_.size() * 2U);
    }
    std::size_t idx = VoxelHash{}(key) & mask_;
    while (true) {
      const std::uint32_t slot = slots_[idx];
      if (slot == kEmpty) {
        const std::uint32_t new_id = static_cast<std::uint32_t>(entries_.size());
        slots_[idx] = new_id;
        entries_.push_back({key, x, y, z, 1U});
        return;
      }
      auto& e = entries_[slot];
      if (e.key == key) {
        e.sx += x;
        e.sy += y;
        e.sz += z;
        ++e.count;
        return;
      }
      idx = (idx + 1U) & mask_;
    }
  }

  const std::vector<Entry>& entries() const { return entries_; }

 private:
  static constexpr std::uint32_t kEmpty = 0xFFFFFFFFU;

  void rehash(std::size_t new_cap) {
    slots_.assign(new_cap, kEmpty);
    mask_ = new_cap - 1U;
    for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(entries_.size()); ++i) {
      std::size_t idx = VoxelHash{}(entries_[i].key) & mask_;
      while (slots_[idx] != kEmpty) idx = (idx + 1U) & mask_;
      slots_[idx] = i;
    }
  }

  std::vector<std::uint32_t> slots_;
  std::vector<Entry> entries_;
  std::size_t mask_{0};
};

// Reusable 8-bucket lock-free spatial-slab parallel voxelizer (matches bare-metal K3).
struct ParallelVoxelizerScratch {
  static constexpr std::size_t kBuckets = 8U;
  struct BinItem {
    VoxelKey key{};
    std::uint32_t idx{0};
  };
  std::array<std::array<std::vector<BinItem>, kBuckets>, kBuckets> bins;
  std::array<FlatVoxelTable, kBuckets> tables;
  std::array<std::vector<Vec3>, kBuckets> out_buckets;
};

void voxelize_parallel_zero_alloc(const std::vector<Vec3>& pts, double leaf,
                                  WorkerPool& pool,
                                  ParallelVoxelizerScratch& scratch,
                                  std::vector<Vec3>& out_voxels) {
  constexpr std::size_t kB = ParallelVoxelizerScratch::kBuckets;
  out_voxels.clear();
  const std::size_t n_pts = pts.size();
  if (n_pts == 0U) return;
  const double inv_leaf = 1.0 / leaf;
  const std::size_t per_worker = (n_pts + kB - 1U) / kB;

  // Stage 1: parallel key computation + spatial-slab bucketing ((key.x >> 3) & 7)
  pool.run(kB, [&](std::size_t t) {
    auto& my_bins = scratch.bins[t];
    for (std::size_t b = 0; b < kB; ++b) {
      my_bins[b].clear();
      if (my_bins[b].capacity() < per_worker / kB + 64U) {
        my_bins[b].reserve(per_worker / kB + 64U);
      }
    }
    const std::size_t beg = t * per_worker;
    const std::size_t end = std::min(n_pts, beg + per_worker);
    for (std::size_t i = beg; i < end; ++i) {
      const Vec3& p = pts[i];
      const VoxelKey key{static_cast<std::int32_t>(std::floor(p.x * inv_leaf)),
                         static_cast<std::int32_t>(std::floor(p.y * inv_leaf)),
                         static_cast<std::int32_t>(std::floor(p.z * inv_leaf))};
      const std::size_t b =
          static_cast<std::size_t>((key.x >> 3) & static_cast<std::int32_t>(kB - 1U));
      my_bins[b].push_back({key, static_cast<std::uint32_t>(i)});
    }
  }, 1U);

  // Stage 2: lock-free per-bucket accumulation
  pool.run(kB, [&](std::size_t b) {
    std::size_t total = 0;
    for (std::size_t t = 0; t < kB; ++t) total += scratch.bins[t][b].size();
    auto& tbl = scratch.tables[b];
    tbl.reset(total / 2U + 32U);
    for (std::size_t t = 0; t < kB; ++t) {
      for (const auto& item : scratch.bins[t][b]) {
        const Vec3& p = pts[item.idx];
        tbl.accumulate(item.key, p.x, p.y, p.z);
      }
    }
    auto& out_b = scratch.out_buckets[b];
    out_b.clear();
    out_b.reserve(tbl.entries().size());
    for (const auto& e : tbl.entries()) {
      const double inv_c = 1.0 / static_cast<double>(e.count);
      out_b.push_back({e.sx * inv_c, e.sy * inv_c, e.sz * inv_c});
    }
  }, 1U);

  std::size_t total_vox = 0;
  for (std::size_t b = 0; b < kB; ++b) total_vox += scratch.out_buckets[b].size();
  out_voxels.reserve(total_vox);
  for (std::size_t b = 0; b < kB; ++b) {
    out_voxels.insert(out_voxels.end(), scratch.out_buckets[b].begin(),
                      scratch.out_buckets[b].end());
  }
}

bool extract_plane_normal_jacobi(const Mat3& cov, double plane_ratio,
                                 Vec3& out_normal, double& out_lambda3) {
  double a[3][3];
  double v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) a[r][c] = cov.value[r][c];
  for (int iter = 0; iter < 15; ++iter) {
    int p = 0, q = 1;
    double max_off = std::abs(a[0][1]);
    if (std::abs(a[0][2]) > max_off) { p = 0; q = 2; max_off = std::abs(a[0][2]); }
    if (std::abs(a[1][2]) > max_off) { p = 1; q = 2; max_off = std::abs(a[1][2]); }
    if (max_off < 1.0e-12) break;
    const double diff = a[q][q] - a[p][p];
    const double tau = diff / (2.0 * a[p][q]);
    const double t = (tau >= 0.0 ? 1.0 : -1.0) /
                     (std::abs(tau) + std::sqrt(1.0 + tau * tau));
    const double c = 1.0 / std::sqrt(1.0 + t * t);
    const double s = t * c;
    const double app = a[p][p], aqq = a[q][q], apq = a[p][q];
    a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
    a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
    a[p][q] = a[q][p] = 0.0;
    const int r = 3 - p - q;
    const double arp = a[r][p], arq = a[r][q];
    a[r][p] = a[p][r] = c * arp - s * arq;
    a[r][q] = a[q][r] = s * arp + c * arq;
    for (int i = 0; i < 3; ++i) {
      const double vip = v[i][p], viq = v[i][q];
      v[i][p] = c * vip - s * viq;
      v[i][q] = s * vip + c * viq;
    }
  }
  int ord[3] = {0, 1, 2};
  if (a[ord[0]][ord[0]] > a[ord[1]][ord[1]]) std::swap(ord[0], ord[1]);
  if (a[ord[1]][ord[1]] > a[ord[2]][ord[2]]) std::swap(ord[1], ord[2]);
  if (a[ord[0]][ord[0]] > a[ord[1]][ord[1]]) std::swap(ord[0], ord[1]);
  const double l0 = std::max(a[ord[0]][ord[0]], 0.0);
  const double l1 = std::max(a[ord[1]][ord[1]], 0.0);
  const double l2 = std::max(a[ord[2]][ord[2]], 0.0);
  if (l1 <= 1.0e-9 || l2 <= 1.0e-9 || l0 > plane_ratio * l1) return false;
  out_normal = {v[0][ord[0]], v[1][ord[0]], v[2][ord[0]]};
  out_lambda3 = l0;
  return true;
}

bool solve_6x6(const std::array<std::array<double, 6>, 6>& H,
               const std::array<double, 6>& b, std::array<double, 6>& x) {
  double a[6][7];
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) a[r][c] = H[r][c];
    a[r][6] = b[r];
  }
  for (int col = 0; col < 6; ++col) {
    int piv = col;
    for (int r = col + 1; r < 6; ++r)
      if (std::abs(a[r][col]) > std::abs(a[piv][col])) piv = r;
    if (std::abs(a[piv][col]) < 1.0e-12) return false;
    if (piv != col)
      for (int c = col; c < 7; ++c) std::swap(a[col][c], a[piv][c]);
    const double inv = 1.0 / a[col][col];
    for (int r = col + 1; r < 6; ++r) {
      const double f = a[r][col] * inv;
      for (int c = col; c < 7; ++c) a[r][c] -= f * a[col][c];
    }
  }
  for (int r = 5; r >= 0; --r) {
    double s = a[r][6];
    for (int c = r + 1; c < 6; ++c) s -= a[r][c] * x[c];
    x[r] = s / a[r][r];
  }
  return true;
}

struct CloudFieldOffsets {
  int x{-1};
  int y{-1};
  int z{-1};
};

CloudFieldOffsets parse_pointcloud2_fields(
    const sensor_msgs::msg::PointCloud2& msg) {
  CloudFieldOffsets off;
  for (const auto& f : msg.fields) {
    if (f.name == "x" && f.datatype == sensor_msgs::msg::PointField::FLOAT32)
      off.x = static_cast<int>(f.offset);
    else if (f.name == "y" && f.datatype == sensor_msgs::msg::PointField::FLOAT32)
      off.y = static_cast<int>(f.offset);
    else if (f.name == "z" && f.datatype == sensor_msgs::msg::PointField::FLOAT32)
      off.z = static_cast<int>(f.offset);
  }
  return off;
}

#if defined(__linux__)
int bind_udp_socket_ros(const std::string& host_ip, std::uint16_t port) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) return -1;
  int reuse = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  int rcvbuf = 4 * 1024 * 1024;
  ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (host_ip.empty() || host_ip == "0.0.0.0") {
    addr.sin_addr.s_addr = INADDR_ANY;
  } else {
    ::inet_pton(AF_INET, host_ip.c_str(), &addr.sin_addr);
  }
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}
#endif

class K3LioRos2Node : public rclcpp::Node {
 public:
  K3LioRos2Node()
      : Node("k3_lio_node"),
        pool_(static_cast<std::size_t>(
            this->declare_parameter<int>("threads", 8))),
        loop_worker_() {
    input_mode_ = this->declare_parameter<std::string>("input_mode", "ros_topics");
    lidar_profile_ = this->declare_parameter<std::string>("lidar_profile", "skylandx_c01");
    udp_host_ = this->declare_parameter<std::string>("udp_host", "192.168.100.150");
    frame_ms_ = this->declare_parameter<double>("frame_ms", 100.0);
    lidar_topic_ = this->declare_parameter<std::string>("lidar_topic", "/skylandx/lidar");
    imu_topic_ = this->declare_parameter<std::string>("imu_topic", "/skylandx/imu");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    source_leaf_ = this->declare_parameter<double>("source_leaf", 0.05);
    map_leaf_ = this->declare_parameter<double>("map_leaf", 0.08);
    min_range_ = this->declare_parameter<double>("min_range", 0.40);
    max_range_ = this->declare_parameter<double>("max_range", 25.0);
    max_iterations_ = this->declare_parameter<int>("max_iterations", 10);
    align_gravity_ = this->declare_parameter<bool>("align_gravity", true);
    zupt_ = this->declare_parameter<bool>("zupt", true);
    loop_closure_ = this->declare_parameter<bool>("loop_closure", false);
    always_publish_cloud_ = this->declare_parameter<bool>("always_publish_cloud", false);

    // Pre-allocate all scratch buffers once (zero per-frame heap churn)
    map_.reserve_blocks(16384U);
    raw_pts_.reserve(32768U);
    src_vox_.reserve(12000U);
    sx_.reserve(12000U); sy_.reserve(12000U); sz_.reserve(12000U);
    wx_.reserve(12000U); wy_.reserve(12000U); wz_.reserve(12000U);
    chunk_res_.reserve(64U);
    imu_samples_.reserve(16384U);

    // Pre-initialize static ROS 2 message metadata once
    odom_msg_.header.frame_id = odom_frame_;
    odom_msg_.child_frame_id = base_frame_;
    tf_msg_.header.frame_id = odom_frame_;
    tf_msg_.child_frame_id = base_frame_;
    out_cloud_.header.frame_id = odom_frame_;
    out_cloud_.height = 1;
    out_cloud_.is_bigendian = false;
    out_cloud_.is_dense = true;
    out_cloud_.point_step = 12;
    out_cloud_.fields.resize(3);
    const char* names[3] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      out_cloud_.fields[i].name = names[i];
      out_cloud_.fields[i].offset = static_cast<std::uint32_t>(i * 4);
      out_cloud_.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
      out_cloud_.fields[i].count = 1;
    }
    out_cloud_.data.reserve(12000U * 12U);

    if (loop_closure_) loop_worker_.start();

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/k3_lio/odom", 10);
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/k3_lio/cloud_registered", 5);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    if (input_mode_ == "udp") {
#if defined(__linux__)
      udp_running_.store(true);
      udp_thread_ = std::thread(&K3LioRos2Node::udp_ingest_loop, this);
      RCLCPP_INFO(this->get_logger(),
                  "k3_lio_ros2 started (DIRECT-UDP mode): profile=%s host=%s leaf=(%.2f/%.2f m)",
                  lidar_profile_.c_str(), udp_host_.c_str(), source_leaf_, map_leaf_);
#endif
    } else {
      auto qos = rclcpp::SensorDataQoS();
      imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
          imu_topic_, qos,
          std::bind(&K3LioRos2Node::on_imu, this, std::placeholders::_1));
      lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          lidar_topic_, qos,
          std::bind(&K3LioRos2Node::on_lidar, this, std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(),
                  "k3_lio_ros2 started (ROS2-TOPICS mode): lidar=%s imu=%s leaf=(%.2f/%.2f m)",
                  lidar_topic_.c_str(), imu_topic_.c_str(), source_leaf_, map_leaf_);
    }
  }

  ~K3LioRos2Node() override {
    udp_running_.store(false);
    if (udp_thread_.joinable()) udp_thread_.join();
    if (loop_closure_) loop_worker_.finish_and_join();
  }

 private:
  static std::uint64_t stamp_to_ns(const builtin_interfaces::msg::Time& t) {
    return static_cast<std::uint64_t>(t.sec) * 1000000000ULL +
           static_cast<std::uint64_t>(t.nanosec);
  }

  static builtin_interfaces::msg::Time ns_to_stamp(std::uint64_t ns) {
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<std::int32_t>(ns / 1000000000ULL);
    t.nanosec = static_cast<std::uint32_t>(ns % 1000000000ULL);
    return t;
  }

  void push_imu_sample(std::uint64_t ts, const Vec3& gyro, const Vec3& accel) {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (imu_samples_.empty() || ts >= imu_samples_.back().timestamp_ns) {
      imu_samples_.push_back({ts, gyro, accel});
    }
    if (!iekf_.initialized() && imu_samples_.size() >= 40U) {
      iekf_.initialize(imu_samples_, 0.25, 9.80665, align_gravity_, zupt_);
    }
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    push_imu_sample(stamp_to_ns(msg->header.stamp),
                    {msg->angular_velocity.x, msg->angular_velocity.y,
                     msg->angular_velocity.z},
                    {msg->linear_acceleration.x, msg->linear_acceleration.y,
                     msg->linear_acceleration.z});
  }

  void on_lidar(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    const auto t_total0 = std::chrono::steady_clock::now();
    const CloudFieldOffsets off = parse_pointcloud2_fields(*msg);
    if (off.x < 0 || off.y < 0 || off.z < 0 || msg->point_step == 0U) return;

    const std::size_t n_pts =
        static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;
    raw_pts_.clear();
    const std::uint8_t* base = msg->data.data();
    const std::size_t step = msg->point_step;
    for (std::size_t i = 0; i < n_pts; ++i) {
      const std::uint8_t* p = base + i * step;
      float fx = 0.0f, fy = 0.0f, fz = 0.0f;
      std::memcpy(&fx, p + off.x, 4);
      std::memcpy(&fy, p + off.y, 4);
      std::memcpy(&fz, p + off.z, 4);
      if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) continue;
      const double x = fx, y = fy, z = fz;
      const double r2 = x * x + y * y + z * z;
      if (r2 < min_r2 || r2 > max_r2) continue;
      raw_pts_.push_back({x, y, z});
    }
    const auto t_after_decode = std::chrono::steady_clock::now();
    const double decode_ms =
        std::chrono::duration<double, std::milli>(t_after_decode - t_total0).count();
    process_scan_bare_metal(msg->header.stamp, stamp_to_ns(msg->header.stamp),
                            n_pts, decode_ms);
  }

  void process_scan_bare_metal(const builtin_interfaces::msg::Time& stamp,
                               std::uint64_t ts_ns, std::size_t raw_count,
                               double decode_ms) {
    const auto t_lio0 = std::chrono::steady_clock::now();

    // 1. 8-core lock-free spatial-slab parallel voxelization (zero heap alloc)
    voxelize_parallel_zero_alloc(raw_pts_, source_leaf_, pool_, vox_scratch_,
                                 src_vox_);

    // 2. IMU ES-IEKF prediction
    Pose pose = prev_pose_;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      if (!has_prev_ && iekf_.initialized() && align_gravity_) {
        pose = iekf_.initial_pose();
      } else if (has_prev_ && iekf_.initialized() && ts_ns > prev_ts_ns_) {
        pose = iekf_.propagate(prev_ts_ns_, ts_ns, imu_samples_);
      }
    }

    // 3. 8-core + RVV 1.0 Point-to-Plane ICP on 4x4x4 VoxelBlockMap (zero alloc)
    const double inv_map_leaf = 1.0 / map_leaf_;
    const double plane_sigma_sq = 0.008 * 0.008;
    int iters = 0;
    std::size_t matched = 0;
    std::array<std::array<double, 6>, 6> last_h_lidar{};
    if (frames_integrated_ >= 2U && src_vox_.size() >= 12U) {
      const std::size_t ns = src_vox_.size();
      sx_.resize(ns); sy_.resize(ns); sz_.resize(ns);
      wx_.resize(ns); wy_.resize(ns); wz_.resize(ns);
      for (std::size_t i = 0; i < ns; ++i) {
        sx_[i] = src_vox_[i].x;
        sy_[i] = src_vox_[i].y;
        sz_[i] = src_vox_[i].z;
      }
      constexpr std::size_t kChunk = 256U;
      const std::size_t n_chunks = (ns + kChunk - 1U) / kChunk;
      chunk_res_.resize(n_chunks);

      for (int it = 0; it < max_iterations_; ++it) {
        ++iters;
        const Mat3 R = rotation_matrix(pose.rotation);
        transform_chunk_soa(sx_.data(), sy_.data(), sz_.data(), ns, R,
                            pose.translation, true, wx_.data(), wy_.data(),
                            wz_.data());

        pool_.run(n_chunks, [&](std::size_t c) {
          const std::size_t beg = c * kChunk;
          const std::size_t end = std::min(ns, beg + kChunk);
          alignas(64) double px[kChunk], py[kChunk], pz[kChunk];
          alignas(64) double mx[kChunk], my[kChunk], mz[kChunk];
          alignas(64) double nx[kChunk], ny[kChunk], nz[kChunk];
          alignas(64) double inv_var[kChunk], sw[kChunk];
          std::size_t m = 0;
          for (std::size_t i = beg; i < end; ++i) {
            const Vec3 wp{wx_[i], wy_[i], wz_[i]};
            const TargetAggregate agg = query_and_aggregate_p2p(
                map_, wp, map_leaf_, inv_map_leaf, 15, 1.0e-5);
            if (!agg.valid || agg.selected < 3U) continue;
            Vec3 nrm{};
            double l3 = 0.0;
            if (!extract_plane_normal_jacobi(agg.covariance, 0.06, nrm, l3))
              continue;
            px[m] = wp.x; py[m] = wp.y; pz[m] = wp.z;
            mx[m] = agg.mean.x; my[m] = agg.mean.y; mz[m] = agg.mean.z;
            nx[m] = nrm.x; ny[m] = nrm.y; nz[m] = nrm.z;
            inv_var[m] = 1.0 / std::max(l3, plane_sigma_sq);
            sw[m] = 1.0;
            ++m;
          }
          chunk_res_[c] = (m > 0U)
                              ? accumulate_p2p_chunk(
                                    px, py, pz, mx, my, mz, nx, ny, nz, inv_var,
                                    sw, m, 0.0, 5.0, true, true)
                              : P2PChunkResult{};
        }, 1U);

        std::array<std::array<double, 6>, 6> H{};
        std::array<double, 6> g{};
        matched = 0;
        for (const auto& cr : chunk_res_) {
          matched += cr.valid_count;
          for (int r = 0; r < 6; ++r) {
            g[r] += cr.gradient[r];
            for (int c = r; c < 6; ++c) H[r][c] += cr.hessian[r][c];
          }
        }
        if (matched < 10U) break;
        for (int r = 0; r < 6; ++r) {
          for (int c = 0; c < r; ++c) H[r][c] = H[c][r];
        }
        last_h_lidar = H;
        {
          std::lock_guard<std::mutex> lock(imu_mutex_);
          if (iekf_.initialized()) iekf_.add_prior_to_system(pose, H, g);
        }
        for (int r = 0; r < 6; ++r) H[r][r] += 1.0e-3;
        std::array<double, 6> rhs{};
        for (int r = 0; r < 6; ++r) rhs[r] = -g[r];
        std::array<double, 6> step{};
        if (!solve_6x6(H, rhs, step)) break;
        const Vec3 dphi{step[0], step[1], step[2]};
        const Vec3 dt{step[3], step[4], step[5]};
        pose.rotation =
            normalized(multiply(rotation_from_vector(dphi), pose.rotation));
        pose.translation = add(pose.translation, dt);
        if (norm(dt) < 1.0e-4 && norm(dphi) < 1.0e-3) break;
      }
      {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        if (iekf_.initialized() && matched >= 10U) {
          iekf_.finish_update(pose, last_h_lidar);
        }
      }
    }

    // 4. Incremental map integration into 4x4x4 VoxelBlockMap
    const Mat3 pt_cov = regularize(Mat3{}, 1.0e-4);
    for (const auto& lp : src_vox_) {
      const Vec3 wp = add(rotate(pose.rotation, lp), pose.translation);
      const VoxelKey vk{static_cast<std::int32_t>(std::floor(wp.x * inv_map_leaf)),
                        static_cast<std::int32_t>(std::floor(wp.y * inv_map_leaf)),
                        static_cast<std::int32_t>(std::floor(wp.z * inv_map_leaf))};
      CompactMapVoxel init{};
      init.mx = static_cast<float>(wp.x);
      init.my = static_cast<float>(wp.y);
      init.mz = static_cast<float>(wp.z);
      init.c00 = static_cast<float>(pt_cov.value[0][0]);
      init.c11 = static_cast<float>(pt_cov.value[1][1]);
      init.c22 = static_cast<float>(pt_cov.value[2][2]);
      init.weight = 1.0f;
      CompactMapVoxel* ptr = nullptr;
      if (!map_.find_or_insert(vk, init, ptr)) {
        const double w_old = ptr->weight;
        const double w_new = w_old + 1.0;
        const Vec3 m_old{ptr->mx, ptr->my, ptr->mz};
        const Vec3 d = subtract(wp, m_old);
        const Vec3 m_new = add(m_old, scale(d, 1.0 / w_new));
        const Vec3 d2 = subtract(wp, m_new);
        ptr->c00 = static_cast<float>((ptr->c00 * w_old + d.x * d2.x) / w_new);
        ptr->c01 = static_cast<float>((ptr->c01 * w_old + d.x * d2.y) / w_new);
        ptr->c02 = static_cast<float>((ptr->c02 * w_old + d.x * d2.z) / w_new);
        ptr->c11 = static_cast<float>((ptr->c11 * w_old + d.y * d2.y) / w_new);
        ptr->c12 = static_cast<float>((ptr->c12 * w_old + d.y * d2.z) / w_new);
        ptr->c22 = static_cast<float>((ptr->c22 * w_old + d.z * d2.z) / w_new);
        ptr->mx = static_cast<float>(m_new.x);
        ptr->my = static_cast<float>(m_new.y);
        ptr->mz = static_cast<float>(m_new.z);
        ptr->weight = static_cast<float>(w_new);
      }
    }

    if (loop_closure_ && loop_worker_.should_enqueue(pose)) {
      loop_worker_.enqueue(frames_integrated_, ts_ns, pose, src_vox_);
    }

    prev_pose_ = pose;
    prev_ts_ns_ = ts_ns;
    has_prev_ = true;
    ++frames_integrated_;

    const auto t_pub0 = std::chrono::steady_clock::now();

    // 5. Publish standard ROS 2 Odometry + TF (+ lazy PointCloud2 when subscribed)
    const Pose pub_pose =
        loop_closure_ ? pose_compose(loop_worker_.latest_map_from_odom(), pose)
                      : pose;

    odom_msg_.header.stamp = stamp;
    odom_msg_.pose.pose.position.x = pub_pose.translation.x;
    odom_msg_.pose.pose.position.y = pub_pose.translation.y;
    odom_msg_.pose.pose.position.z = pub_pose.translation.z;
    odom_msg_.pose.pose.orientation.w = pub_pose.rotation.w;
    odom_msg_.pose.pose.orientation.x = pub_pose.rotation.x;
    odom_msg_.pose.pose.orientation.y = pub_pose.rotation.y;
    odom_msg_.pose.pose.orientation.z = pub_pose.rotation.z;
    odom_pub_->publish(odom_msg_);

    tf_msg_.header.stamp = stamp;
    tf_msg_.transform.translation.x = pub_pose.translation.x;
    tf_msg_.transform.translation.y = pub_pose.translation.y;
    tf_msg_.transform.translation.z = pub_pose.translation.z;
    tf_msg_.transform.rotation = odom_msg_.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf_msg_);

    if (always_publish_cloud_ || cloud_pub_->get_subscription_count() > 0U) {
      out_cloud_.header.stamp = stamp;
      out_cloud_.width = static_cast<std::uint32_t>(src_vox_.size());
      out_cloud_.row_step = out_cloud_.width * 12U;
      out_cloud_.data.resize(src_vox_.size() * 12U);
      for (std::size_t i = 0; i < src_vox_.size(); ++i) {
        const Vec3 wp =
            add(rotate(pub_pose.rotation, src_vox_[i]), pub_pose.translation);
        const float xyz[3] = {static_cast<float>(wp.x), static_cast<float>(wp.y),
                              static_cast<float>(wp.z)};
        std::memcpy(out_cloud_.data.data() + i * 12U, xyz, 12);
      }
      cloud_pub_->publish(out_cloud_);
    }

    const auto t_end = std::chrono::steady_clock::now();
    const double lio_ms =
        std::chrono::duration<double, std::milli>(t_pub0 - t_lio0).count();
    const double pub_ms =
        std::chrono::duration<double, std::milli>(t_end - t_pub0).count();
    const double total_ms = decode_ms + lio_ms + pub_ms;

    if (frames_integrated_ % 10U == 0U || frames_integrated_ <= 5U) {
      RCLCPP_INFO(
          this->get_logger(),
          "frame=%zu raw=%zu src=%zu m=%zu it=%d vox=%zu | lio=%.2fms decode=%.2fms pub=%.2fms total=%.2fms",
          frames_integrated_, raw_count, src_vox_.size(), matched, iters,
          map_.size(), lio_ms, decode_ms, pub_ms, total_ms);
    }
  }

#if defined(__linux__)
  void udp_ingest_loop() {
    const LidarProfileSpec spec = parse_lidar_profile(lidar_profile_);
    auto decoder = make_udp_decoder(spec);
    const int pt_fd = bind_udp_socket_ros(udp_host_, spec.default_point_port);
    const int imu_fd = bind_udp_socket_ros(udp_host_, spec.default_imu_port);
    if (pt_fd < 0 || imu_fd < 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to bind UDP sockets on %s",
                   udp_host_.c_str());
      if (pt_fd >= 0) ::close(pt_fd);
      if (imu_fd >= 0) ::close(imu_fd);
      return;
    }
    const int max_fd = std::max(pt_fd, imu_fd) + 1;
    const std::uint64_t frame_dur_ns =
        static_cast<std::uint64_t>(frame_ms_ * 1.0e6);
    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;
    std::array<std::uint8_t, 4096> buf{};
    std::array<GenericPoint, 256> pts_buf{};
    std::uint64_t base_ts = 0;
    std::size_t cur_fidx = 0;
    bool has_frame = false;

    while (udp_running_.load() && rclcpp::ok()) {
      fd_set rfds;
      FD_ZERO(&rfds);
      FD_SET(pt_fd, &rfds);
      FD_SET(imu_fd, &rfds);
      timeval tv{0, 50000};
      if (::select(max_fd, &rfds, nullptr, nullptr, &tv) <= 0) continue;

      if (FD_ISSET(imu_fd, &rfds)) {
        const ssize_t n = ::recv(imu_fd, buf.data(), buf.size(), 0);
        GenericImu im{};
        if (n > 0 && decoder->decode_imu(buf.data(), static_cast<std::size_t>(n), im)) {
          push_imu_sample(im.timestamp_ns, im.gyro_rad_s, im.acc_m_s2);
        }
      }
      if (FD_ISSET(pt_fd, &rfds)) {
        const ssize_t n = ::recv(pt_fd, buf.data(), buf.size(), 0);
        if (n <= 0) continue;
        std::uint64_t pkt_ts = 0;
        const std::size_t cnt = decoder->decode_points(
            buf.data(), static_cast<std::size_t>(n), pkt_ts, pts_buf.data(),
            pts_buf.size());
        if (cnt == 0U) continue;
        if (base_ts == 0U) base_ts = pkt_ts;
        if (pkt_ts < base_ts) continue;
        const std::size_t fidx = static_cast<std::size_t>((pkt_ts - base_ts) / frame_dur_ns);
        if (has_frame && fidx != cur_fidx && !raw_pts_.empty()) {
          const std::uint64_t f_ts = base_ts + cur_fidx * frame_dur_ns;
          process_scan_bare_metal(ns_to_stamp(f_ts), f_ts, raw_pts_.size(), 0.0);
          raw_pts_.clear();
        }
        cur_fidx = fidx;
        has_frame = true;
        for (std::size_t i = 0; i < cnt; ++i) {
          const auto& gp = pts_buf[i];
          if (gp.x == 0.0 && gp.y == 0.0 && gp.z == 0.0) continue;
          const double r2 = gp.x * gp.x + gp.y * gp.y + gp.z * gp.z;
          if (r2 < min_r2 || r2 > max_r2) continue;
          raw_pts_.push_back({gp.x, gp.y, gp.z});
        }
      }
    }
    ::close(pt_fd);
    ::close(imu_fd);
  }
#endif

  std::string input_mode_;
  std::string lidar_profile_;
  std::string udp_host_;
  double frame_ms_{100.0};
  std::string lidar_topic_;
  std::string imu_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  double source_leaf_{0.05};
  double map_leaf_{0.08};
  double min_range_{0.40};
  double max_range_{25.0};
  int max_iterations_{10};
  bool align_gravity_{true};
  bool zupt_{true};
  bool loop_closure_{false};
  bool always_publish_cloud_{false};

  WorkerPool pool_;
  ParallelVoxelizerScratch vox_scratch_;
  VoxelBlockMap map_;
  LioIekf iekf_;
  AsyncLoopClosureWorker loop_worker_;

  // Persistent pre-allocated scratch buffers (zero hot-path malloc)
  std::vector<Vec3> raw_pts_;
  std::vector<Vec3> src_vox_;
  std::vector<double> sx_, sy_, sz_, wx_, wy_, wz_;
  std::vector<P2PChunkResult> chunk_res_;
  nav_msgs::msg::Odometry odom_msg_;
  geometry_msgs::msg::TransformStamped tf_msg_;
  sensor_msgs::msg::PointCloud2 out_cloud_;

  std::mutex imu_mutex_;
  std::vector<ImuSample> imu_samples_;
  Pose prev_pose_{};
  std::uint64_t prev_ts_ns_{0};
  bool has_prev_{false};
  std::size_t frames_integrated_{0};

  std::atomic<bool> udp_running_{false};
  std::thread udp_thread_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<K3LioRos2Node>());
  rclcpp::shutdown();
  return 0;
}
