// Thin ROS 2 (Humble / Jazzy) wrapper node around the pure C++17 k3_lio core.
// Zero Eigen, zero PCL — directly reuses k3_lio::VoxelBlockMap, LioIekf,
// WorkerPool, RVV 1.0 Point-to-Plane kernels, and AsyncLoopClosureWorker.
//
// Subscribes (standard ROS 2 topics):
//   /skylandx/lidar  (sensor_msgs/msg/PointCloud2)
//   /skylandx/imu    (sensor_msgs/msg/Imu)
// Publishes (Nav2 / RViz2 / Vision-node compatible):
//   /k3_lio/odom             (nav_msgs/msg/Odometry)
//   /k3_lio/cloud_registered (sensor_msgs/msg/PointCloud2)
//   /tf                      (odom -> base_link)

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "k3_lio/deskew_se3.hpp"
#include "k3_lio/es_iekf.hpp"
#include "k3_lio/loop_closure.hpp"
#include "k3_lio/math_types.hpp"
#include "k3_lio/rvv_p2p_kernels.hpp"
#include "k3_lio/voxel_block_map.hpp"
#include "k3_lio/zihintpause_pool.hpp"

namespace {

using namespace k3_lio;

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
  int intensity{-1};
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
    else if (f.name == "intensity" &&
             f.datatype == sensor_msgs::msg::PointField::FLOAT32)
      off.intensity = static_cast<int>(f.offset);
  }
  return off;
}

class K3LioRos2Node : public rclcpp::Node {
 public:
  K3LioRos2Node()
      : Node("k3_lio_node"),
        pool_(static_cast<std::size_t>(
            this->declare_parameter<int>("threads", 8))),
        loop_worker_() {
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

    map_.reserve_blocks(4096U);
    if (loop_closure_) loop_worker_.start();

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/k3_lio/odom", 10);
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/k3_lio/cloud_registered", 5);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    auto qos = rclcpp::SensorDataQoS();
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, qos,
        std::bind(&K3LioRos2Node::on_imu, this, std::placeholders::_1));
    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic_, qos,
        std::bind(&K3LioRos2Node::on_lidar, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
                "k3_lio_ros2 started: lidar=%s imu=%s leaf=(%.2f/%.2f m) loop_closure=%s",
                lidar_topic_.c_str(), imu_topic_.c_str(), source_leaf_, map_leaf_,
                loop_closure_ ? "on" : "off");
  }

 private:
  static std::uint64_t stamp_to_ns(const builtin_interfaces::msg::Time& t) {
    return static_cast<std::uint64_t>(t.sec) * 1000000000ULL +
           static_cast<std::uint64_t>(t.nanosec);
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const std::uint64_t ts = stamp_to_ns(msg->header.stamp);
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (imu_samples_.empty() || ts >= imu_samples_.back().timestamp_ns) {
      imu_samples_.push_back(
          {ts,
           {msg->angular_velocity.x, msg->angular_velocity.y,
            msg->angular_velocity.z},
           {msg->linear_acceleration.x, msg->linear_acceleration.y,
            msg->linear_acceleration.z}});
    }
    if (!iekf_.initialized() && imu_samples_.size() >= 40U) {
      iekf_.initialize(imu_samples_, 0.25, 9.80665, align_gravity_, zupt_);
    }
  }

  void on_lidar(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    const auto t_total0 = std::chrono::steady_clock::now();
    const CloudFieldOffsets off = parse_pointcloud2_fields(*msg);
    if (off.x < 0 || off.y < 0 || off.z < 0 || msg->point_step == 0U) return;

    const std::uint64_t ts_ns = stamp_to_ns(msg->header.stamp);
    const std::size_t n_pts =
        static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;

    // 1. Decode PointCloud2 + voxel-grid downsampling (fast flat hash)
    const double inv_src_leaf = 1.0 / source_leaf_;
    src_vox_.clear();
    src_vox_.reserve(n_pts / 4U + 64U);
    std::vector<Vec3> raw_pts;
    raw_pts.reserve(n_pts);
    for (std::size_t i = 0; i < n_pts; ++i) {
      const std::uint8_t* p = msg->data.data() + i * msg->point_step;
      float fx = 0.0f, fy = 0.0f, fz = 0.0f;
      std::memcpy(&fx, p + off.x, 4);
      std::memcpy(&fy, p + off.y, 4);
      std::memcpy(&fz, p + off.z, 4);
      if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) continue;
      const double x = fx, y = fy, z = fz;
      const double r2 = x * x + y * y + z * z;
      if (r2 < min_r2 || r2 > max_r2) continue;
      raw_pts.push_back({x, y, z});
    }

    // Simple deterministic spatial voxel filter via VoxelBlockMap
    VoxelBlockMap src_grid;
    src_grid.reserve_blocks(raw_pts.size() / 8U + 32U);
    for (const auto& pt : raw_pts) {
      const VoxelKey vk{static_cast<std::int32_t>(std::floor(pt.x * inv_src_leaf)),
                        static_cast<std::int32_t>(std::floor(pt.y * inv_src_leaf)),
                        static_cast<std::int32_t>(std::floor(pt.z * inv_src_leaf))};
      CompactMapVoxel init{};
      init.mx = static_cast<float>(pt.x);
      init.my = static_cast<float>(pt.y);
      init.mz = static_cast<float>(pt.z);
      init.weight = 1.0f;
      CompactMapVoxel* ptr = nullptr;
      if (!src_grid.find_or_insert(vk, init, ptr)) {
        const float w_old = ptr->weight;
        const float w_new = w_old + 1.0f;
        ptr->mx = (ptr->mx * w_old + static_cast<float>(pt.x)) / w_new;
        ptr->my = (ptr->my * w_old + static_cast<float>(pt.y)) / w_new;
        ptr->mz = (ptr->mz * w_old + static_cast<float>(pt.z)) / w_new;
        ptr->weight = w_new;
      }
    }
    src_grid.for_each([&](const VoxelKey&, const CompactMapVoxel& v) {
      src_vox_.push_back({v.mx, v.my, v.mz});
    });

    const auto t_lio0 = std::chrono::steady_clock::now();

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

    // 3. Point-to-Plane ICP using k3_lio::VoxelBlockMap + RVV 1.0 kernel
    const double inv_map_leaf = 1.0 / map_leaf_;
    const double plane_sigma_sq = 0.008 * 0.008;
    int iters = 0;
    std::size_t matched = 0;
    std::array<std::array<double, 6>, 6> last_h_lidar{};
    if (frames_integrated_ >= 2U && src_vox_.size() >= 12U) {
      const std::size_t ns = src_vox_.size();
      std::vector<double> sx(ns), sy(ns), sz(ns), wx(ns), wy(ns), wz(ns);
      for (std::size_t i = 0; i < ns; ++i) {
        sx[i] = src_vox_[i].x;
        sy[i] = src_vox_[i].y;
        sz[i] = src_vox_[i].z;
      }
      for (int it = 0; it < max_iterations_; ++it) {
        ++iters;
        const Mat3 R = rotation_matrix(pose.rotation);
        transform_chunk_soa(sx.data(), sy.data(), sz.data(), ns, R,
                            pose.translation, true, wx.data(), wy.data(),
                            wz.data());

        // Parallel 8-core query + L1-chunked RVV 1.0 Point-to-Plane accumulation
        constexpr std::size_t kChunk = 256U;
        const std::size_t n_chunks = (ns + kChunk - 1U) / kChunk;
        std::vector<P2PChunkResult> chunk_res(n_chunks);
        pool_.run(n_chunks, [&](std::size_t c) {
          const std::size_t beg = c * kChunk;
          const std::size_t end = std::min(ns, beg + kChunk);
          alignas(64) double px[kChunk], py[kChunk], pz[kChunk];
          alignas(64) double mx[kChunk], my[kChunk], mz[kChunk];
          alignas(64) double nx[kChunk], ny[kChunk], nz[kChunk];
          alignas(64) double inv_var[kChunk], sw[kChunk];
          std::size_t m = 0;
          for (std::size_t i = beg; i < end; ++i) {
            const Vec3 wp{wx[i], wy[i], wz[i]};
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
          if (m > 0U) {
            chunk_res[c] = accumulate_p2p_chunk(
                px, py, pz, mx, my, mz, nx, ny, nz, inv_var, sw, m, 0.0, 5.0,
                true, true);
          }
        }, 1U);

        std::array<std::array<double, 6>, 6> H{};
        std::array<double, 6> g{};
        matched = 0;
        for (const auto& cr : chunk_res) {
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

    // 5. Publish standard ROS 2 Odometry + TF + registered PointCloud2
    const Pose pub_pose =
        loop_closure_ ? pose_compose(loop_worker_.latest_map_from_odom(), pose)
                      : pose;

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg->header.stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pub_pose.translation.x;
    odom.pose.pose.position.y = pub_pose.translation.y;
    odom.pose.pose.position.z = pub_pose.translation.z;
    odom.pose.pose.orientation.w = pub_pose.rotation.w;
    odom.pose.pose.orientation.x = pub_pose.rotation.x;
    odom.pose.pose.orientation.y = pub_pose.rotation.y;
    odom.pose.pose.orientation.z = pub_pose.rotation.z;
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header = odom.header;
    tf_msg.child_frame_id = base_frame_;
    tf_msg.transform.translation.x = pub_pose.translation.x;
    tf_msg.transform.translation.y = pub_pose.translation.y;
    tf_msg.transform.translation.z = pub_pose.translation.z;
    tf_msg.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf_msg);

    sensor_msgs::msg::PointCloud2 out_cloud;
    out_cloud.header.stamp = msg->header.stamp;
    out_cloud.header.frame_id = odom_frame_;
    out_cloud.height = 1;
    out_cloud.width = static_cast<std::uint32_t>(src_vox_.size());
    out_cloud.is_bigendian = false;
    out_cloud.is_dense = true;
    out_cloud.point_step = 12;
    out_cloud.row_step = out_cloud.width * 12;
    out_cloud.fields.resize(3);
    const char* names[3] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      out_cloud.fields[i].name = names[i];
      out_cloud.fields[i].offset = static_cast<std::uint32_t>(i * 4);
      out_cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
      out_cloud.fields[i].count = 1;
    }
    out_cloud.data.resize(src_vox_.size() * 12U);
    for (std::size_t i = 0; i < src_vox_.size(); ++i) {
      const Vec3 wp =
          add(rotate(pub_pose.rotation, src_vox_[i]), pub_pose.translation);
      const float xyz[3] = {static_cast<float>(wp.x), static_cast<float>(wp.y),
                            static_cast<float>(wp.z)};
      std::memcpy(out_cloud.data.data() + i * 12U, xyz, 12);
    }
    cloud_pub_->publish(out_cloud);

    const auto t_end = std::chrono::steady_clock::now();
    const double lio_ms =
        std::chrono::duration<double, std::milli>(t_pub0 - t_lio0).count();
    const double ros_ms =
        std::chrono::duration<double, std::milli>(t_end - t_pub0).count() +
        std::chrono::duration<double, std::milli>(t_lio0 - t_total0).count();
    const double total_ms =
        std::chrono::duration<double, std::milli>(t_end - t_total0).count();

    if (frames_integrated_ % 10U == 0U || frames_integrated_ <= 5U) {
      RCLCPP_INFO(
          this->get_logger(),
          "frame=%zu raw=%zu src=%zu m=%zu it=%d vox=%zu | lio=%.2fms ros_io=%.2fms total=%.2fms",
          frames_integrated_, n_pts, src_vox_.size(), matched, iters,
          map_.size(), lio_ms, ros_ms, total_ms);
    }
  }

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

  WorkerPool pool_;
  VoxelBlockMap map_;
  LioIekf iekf_;
  AsyncLoopClosureWorker loop_worker_;
  std::vector<Vec3> src_vox_;
  std::mutex imu_mutex_;
  std::vector<ImuSample> imu_samples_;
  Pose prev_pose_{};
  std::uint64_t prev_ts_ns_{0};
  bool has_prev_{false};
  std::size_t frames_integrated_{0};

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
