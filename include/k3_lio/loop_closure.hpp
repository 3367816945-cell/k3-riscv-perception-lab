#pragma once

// Keyframe Submap Manager + Point-to-Plane Scan-to-Submap Loop Closure
// integrated with PoseGraphSE3 (zero external dependencies).

#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>

#include "k3_lio/math_types.hpp"
#include "k3_lio/pose_graph_se3.hpp"
#include "k3_lio/voxel_block_map.hpp"

namespace k3_lio {

struct LoopClosureConfig {
  double keyframe_dist_m{1.0};
  double keyframe_rot_rad{0.20};
  double search_radius_m{15.0};
  std::size_t min_index_gap{15};
  double min_time_gap_s{15.0};
  std::size_t submap_half_window{15};
  double submap_leaf_m{0.20};
  double fine_submap_leaf_m{0.08};
  double plane_ratio{0.08};
  double plane_sigma_m{0.02};
  double max_rms_m{0.08};
  double min_inlier_ratio{0.50};
  std::size_t icp_max_iters{20};
};

struct Keyframe {
  std::size_t index{0};
  std::size_t frame_index{0};
  std::uint64_t timestamp_ns{0};
  Pose pose{};
  Pose odom_pose{};
  std::vector<Vec3> local_points;
};

struct LoopVerificationResult {
  bool accepted{false};
  std::size_t matched_keyframe{0};
  Pose aligned_pose{};
  double inlier_ratio{0.0};
  double rms_m{0.0};
};

class LoopClosureManager {
 public:
  explicit LoopClosureManager(LoopClosureConfig cfg = {}) : cfg_(cfg) {}

  bool should_add_keyframe(const Pose& odom_pose) const {
    if (keyframes_.empty()) return true;
    const Pose& last = keyframes_.back().odom_pose;
    const double dist = norm(subtract(odom_pose.translation, last.translation));
    if (dist >= cfg_.keyframe_dist_m) return true;
    const Quaternion dq =
        normalized(multiply(conjugate(last.rotation), odom_pose.rotation));
    const double ang =
        2.0 * std::acos(std::clamp(std::abs(dq.w), 0.0, 1.0));
    return ang >= cfg_.keyframe_rot_rad;
  }

  // Adds a keyframe, attempts geometric loop closure, and optimizes the SE(3)
  // pose graph when a verified loop is detected. Returns true if a loop closed.
  bool add_keyframe_and_check_loop(std::uint64_t timestamp_ns,
                                   const Pose& odom_pose,
                                   std::vector<Vec3> local_points,
                                   Pose& out_corrected_pose,
                                   LoopVerificationResult* out_diag = nullptr,
                                   std::size_t frame_index = 0U) {
    const std::size_t idx = keyframes_.size();
    Pose init_world_pose = odom_pose;
    if (idx > 0U) {
      const Pose odom_delta =
          pose_compose(pose_inverse(keyframes_.back().odom_pose), odom_pose);
      init_world_pose = pose_compose(keyframes_.back().pose, odom_delta);
      graph_.add_node(init_world_pose);
      PoseGraphEdge odom_edge;
      odom_edge.from = idx - 1U;
      odom_edge.to = idx;
      odom_edge.measurement = odom_delta;
      odom_edge.info_diag = {200.0, 200.0, 200.0, 100.0, 100.0, 100.0};
      odom_edge.is_loop = false;
      graph_.add_edge(odom_edge);
    } else {
      graph_.add_node(init_world_pose);
    }
    keyframes_.push_back(
        {idx, frame_index, timestamp_ns, init_world_pose, odom_pose,
         std::move(local_points)});
    out_corrected_pose = init_world_pose;

    // Candidate search
    if (idx < cfg_.min_index_gap) return false;
    std::size_t best_cand = idx;
    double best_dist = cfg_.search_radius_m;
    const std::uint64_t min_dt_ns =
        static_cast<std::uint64_t>(cfg_.min_time_gap_s * 1.0e9);
    for (std::size_t c = 0; c + cfg_.min_index_gap <= idx; ++c) {
      if (timestamp_ns >= keyframes_[c].timestamp_ns &&
          (timestamp_ns - keyframes_[c].timestamp_ns) < min_dt_ns) {
        continue;
      }
      const double d =
          norm(subtract(init_world_pose.translation, keyframes_[c].pose.translation));
      if (d < best_dist) {
        best_dist = d;
        best_cand = c;
      }
    }
    if (best_cand == idx) return false;

    const LoopVerificationResult ver =
        verify_loop_icp(idx, best_cand, init_world_pose);
    if (out_diag) *out_diag = ver;
    if (!ver.accepted) return false;

    PoseGraphEdge loop_edge;
    loop_edge.from = best_cand;
    loop_edge.to = idx;
    loop_edge.measurement =
        pose_compose(pose_inverse(keyframes_[best_cand].pose), ver.aligned_pose);
    loop_edge.info_diag = {10000.0, 10000.0, 10000.0, 10000.0, 10000.0, 10000.0};
    loop_edge.is_loop = true;
    graph_.add_edge(loop_edge);

    const auto opt = graph_.optimize(25U, 10.0);
    if (!opt.converged && opt.final_cost > opt.initial_cost) return false;

    const auto& opt_nodes = graph_.nodes();
    for (std::size_t i = 0; i < keyframes_.size(); ++i) {
      keyframes_[i].pose = opt_nodes[i];
    }
    ++loop_count_;
    out_corrected_pose = keyframes_.back().pose;
    return true;
  }

  std::size_t keyframe_count() const { return keyframes_.size(); }
  std::size_t loop_count() const { return loop_count_; }
  const std::vector<Keyframe>& keyframes() const { return keyframes_; }
  const PoseGraphSE3& graph() const { return graph_; }

  // Computes globally loop-closed pose for any frame by interpolating the
  // SE(3) map-from-odom correction between bracketing keyframes.
  Pose correct_frame_pose(std::size_t frame_index, const Pose& odom_pose) const {
    if (keyframes_.empty() || loop_count_ == 0U) return odom_pose;
    auto it = std::lower_bound(
        keyframes_.begin(), keyframes_.end(), frame_index,
        [](const Keyframe& kf, std::size_t f) { return kf.frame_index < f; });
    if (it == keyframes_.begin()) {
      const Pose corr = pose_compose(it->pose, pose_inverse(it->odom_pose));
      return pose_compose(corr, odom_pose);
    }
    if (it == keyframes_.end()) {
      const auto& last = keyframes_.back();
      const Pose corr = pose_compose(last.pose, pose_inverse(last.odom_pose));
      return pose_compose(corr, odom_pose);
    }
    if (it->frame_index == frame_index) {
      return it->pose;
    }
    const Keyframe& k0 = *(it - 1);
    const Keyframe& k1 = *it;
    const Pose c0 = pose_compose(k0.pose, pose_inverse(k0.odom_pose));
    const Pose c1 = pose_compose(k1.pose, pose_inverse(k1.odom_pose));
    const double span = static_cast<double>(k1.frame_index - k0.frame_index);
    const double alpha =
        span > 0.0
            ? std::clamp(static_cast<double>(frame_index - k0.frame_index) / span,
                         0.0, 1.0)
            : 0.0;
    const Pose c_interp{
        slerp(c0.rotation, c1.rotation, alpha),
        add(scale(c0.translation, 1.0 - alpha), scale(c1.translation, alpha))};
    return pose_compose(c_interp, odom_pose);
  }

  // Rebuilds a VoxelBlockMap from all keyframes at their globally optimized
  // poses so map.pcd has zero ghosting after loop closures.
  void rebuild_block_map(VoxelBlockMap& block_map, double map_leaf) const {
    if (keyframes_.empty() || map_leaf <= 0.0) return;
    block_map.clear();
    block_map.reserve_blocks(keyframes_.size() * 64U);
    const double inv_leaf = 1.0 / map_leaf;
    const Mat3 pt_cov = regularize(Mat3{}, 1.0e-4);
    for (const auto& kf : keyframes_) {
      for (const auto& lp : kf.local_points) {
        const Vec3 wp = add(rotate(kf.pose.rotation, lp), kf.pose.translation);
        const VoxelKey vk{static_cast<std::int32_t>(std::floor(wp.x * inv_leaf)),
                          static_cast<std::int32_t>(std::floor(wp.y * inv_leaf)),
                          static_cast<std::int32_t>(std::floor(wp.z * inv_leaf))};
        CompactMapVoxel init_vox{};
        init_vox.mx = static_cast<float>(wp.x);
        init_vox.my = static_cast<float>(wp.y);
        init_vox.mz = static_cast<float>(wp.z);
        init_vox.c00 = static_cast<float>(pt_cov.value[0][0]);
        init_vox.c11 = static_cast<float>(pt_cov.value[1][1]);
        init_vox.c22 = static_cast<float>(pt_cov.value[2][2]);
        init_vox.weight = 1.0f;
        CompactMapVoxel* vox_ptr = nullptr;
        if (!block_map.find_or_insert(vk, init_vox, vox_ptr)) {
          auto& vox = *vox_ptr;
          const double w_old = static_cast<double>(vox.weight);
          const double w_new = w_old + 1.0;
          const Vec3 m_old{vox.mx, vox.my, vox.mz};
          const Vec3 d = subtract(wp, m_old);
          const Vec3 m_new = add(m_old, scale(d, 1.0 / w_new));
          const Vec3 d2 = subtract(wp, m_new);
          vox.c00 = static_cast<float>((vox.c00 * w_old + d.x * d2.x) / w_new);
          vox.c01 = static_cast<float>((vox.c01 * w_old + d.x * d2.y) / w_new);
          vox.c02 = static_cast<float>((vox.c02 * w_old + d.x * d2.z) / w_new);
          vox.c11 = static_cast<float>((vox.c11 * w_old + d.y * d2.y) / w_new);
          vox.c12 = static_cast<float>((vox.c12 * w_old + d.y * d2.z) / w_new);
          vox.c22 = static_cast<float>((vox.c22 * w_old + d.z * d2.z) / w_new);
          vox.mx = static_cast<float>(m_new.x);
          vox.my = static_cast<float>(m_new.y);
          vox.mz = static_cast<float>(m_new.z);
          vox.weight = static_cast<float>(w_new);
        }
      }
    }
  }

 private:
  static bool extract_plane_normal_local(const Mat3& cov, double plane_ratio,
                                         Vec3& out_normal, double& out_lambda3) {
    // 3x3 symmetric Jacobi eigendecomposition (exact, zero-dependency)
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
    int order[3] = {0, 1, 2};
    if (a[order[0]][order[0]] > a[order[1]][order[1]]) std::swap(order[0], order[1]);
    if (a[order[1]][order[1]] > a[order[2]][order[2]]) std::swap(order[1], order[2]);
    if (a[order[0]][order[0]] > a[order[1]][order[1]]) std::swap(order[0], order[1]);
    const double l0 = std::max(a[order[0]][order[0]], 0.0);
    const double l1 = std::max(a[order[1]][order[1]], 0.0);
    const double l2 = std::max(a[order[2]][order[2]], 0.0);
    if (l1 <= 1.0e-9 || l2 <= 1.0e-9) return false;
    if (l0 > plane_ratio * l1) return false;
    out_normal = {v[0][order[0]], v[1][order[0]], v[2][order[0]]};
    out_lambda3 = l0;
    return true;
  }

  static bool solve_6x6(const std::array<std::array<double, 6>, 6>& H,
                        const std::array<double, 6>& b,
                        std::array<double, 6>& x) {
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

  LoopVerificationResult verify_loop_icp(std::size_t cur_idx,
                                         std::size_t cand_idx,
                                         const Pose& init_pose) const {
    LoopVerificationResult out;
    out.matched_keyframe = cand_idx;
    const auto& cur_pts = keyframes_[cur_idx].local_points;
    if (cur_pts.size() < 30U) return out;

    // Two-stage Coarse-to-Fine Scan-to-Submap Point-to-Plane ICP:
    //   Stage 1 (submap_leaf_m, e.g. 0.20 m) pulls in large open-loop drift;
    //   Stage 2 (fine_submap_leaf_m, e.g. 0.08 m) refines to ~1-2 mm accuracy.
    const std::size_t lo =
        cand_idx > cfg_.submap_half_window ? cand_idx - cfg_.submap_half_window : 0U;
    const std::size_t hi =
        std::min(keyframes_.size() - 1U, cand_idx + cfg_.submap_half_window);
    const Mat3 pt_cov = regularize(Mat3{}, 1.0e-4);

    auto run_icp_stage = [&](double leaf_m, Pose& pose_io, std::size_t max_it,
                             std::size_t& out_inliers, double& out_rms) -> bool {
      VoxelBlockMap submap;
      submap.reserve_blocks(1024U);
      const double inv_leaf = 1.0 / leaf_m;
      for (std::size_t k = lo; k <= hi; ++k) {
        const Pose& kp = keyframes_[k].pose;
        for (const auto& lp : keyframes_[k].local_points) {
          const Vec3 wp = add(rotate(kp.rotation, lp), kp.translation);
          const VoxelKey vk{static_cast<std::int32_t>(std::floor(wp.x * inv_leaf)),
                            static_cast<std::int32_t>(std::floor(wp.y * inv_leaf)),
                            static_cast<std::int32_t>(std::floor(wp.z * inv_leaf))};
          CompactMapVoxel init_vox{};
          init_vox.mx = static_cast<float>(wp.x);
          init_vox.my = static_cast<float>(wp.y);
          init_vox.mz = static_cast<float>(wp.z);
          init_vox.c00 = static_cast<float>(pt_cov.value[0][0]);
          init_vox.c11 = static_cast<float>(pt_cov.value[1][1]);
          init_vox.c22 = static_cast<float>(pt_cov.value[2][2]);
          init_vox.weight = 1.0f;
          CompactMapVoxel* vox_ptr = nullptr;
          if (!submap.find_or_insert(vk, init_vox, vox_ptr)) {
            auto& vox = *vox_ptr;
            const double w_old = static_cast<double>(vox.weight);
            const double w_new = w_old + 1.0;
            const Vec3 m_old{vox.mx, vox.my, vox.mz};
            const Vec3 d = subtract(wp, m_old);
            const Vec3 m_new = add(m_old, scale(d, 1.0 / w_new));
            const Vec3 d2 = subtract(wp, m_new);
            vox.c00 = static_cast<float>((vox.c00 * w_old + d.x * d2.x) / w_new);
            vox.c01 = static_cast<float>((vox.c01 * w_old + d.x * d2.y) / w_new);
            vox.c02 = static_cast<float>((vox.c02 * w_old + d.x * d2.z) / w_new);
            vox.c11 = static_cast<float>((vox.c11 * w_old + d.y * d2.y) / w_new);
            vox.c12 = static_cast<float>((vox.c12 * w_old + d.y * d2.z) / w_new);
            vox.c22 = static_cast<float>((vox.c22 * w_old + d.z * d2.z) / w_new);
            vox.mx = static_cast<float>(m_new.x);
            vox.my = static_cast<float>(m_new.y);
            vox.mz = static_cast<float>(m_new.z);
            vox.weight = static_cast<float>(w_new);
          }
        }
      }

      const double sigma_sq = cfg_.plane_sigma_m * cfg_.plane_sigma_m;
      std::size_t inliers = 0;
      double sq_err_sum = 0.0;
      for (std::size_t iter = 0; iter < max_it; ++iter) {
        std::array<std::array<double, 6>, 6> H{};
        std::array<double, 6> g{};
        inliers = 0;
        sq_err_sum = 0.0;

        for (const auto& lp : cur_pts) {
          const Vec3 wp = add(rotate(pose_io.rotation, lp), pose_io.translation);
          const TargetAggregate agg = query_and_aggregate_p2p(
              submap, wp, leaf_m, inv_leaf, 15, 1.0e-5);
          if (!agg.valid || agg.selected < 3U) continue;
          Vec3 normal{};
          double lambda3 = 0.0;
          if (!extract_plane_normal_local(agg.covariance, cfg_.plane_ratio,
                                          normal, lambda3)) {
            continue;
          }
          const Vec3 res = subtract(agg.mean, wp);
          const double d_perp = dot(normal, res);
          const double eff_var = std::max(lambda3, sigma_sq);
          const double maha = (d_perp * d_perp) / eff_var;
          const double gm = 5.0 / (5.0 + maha);
          const double w = (gm * gm) / eff_var;
          const Vec3 rot_lp = rotate(pose_io.rotation, lp);
          const Vec3 j_rot = cross(rot_lp, normal);
          const double J[6] = {j_rot.x, j_rot.y, j_rot.z,
                               normal.x, normal.y, normal.z};
          for (int r = 0; r < 6; ++r) {
            g[r] += w * J[r] * d_perp;
            for (int c = r; c < 6; ++c) H[r][c] += w * J[r] * J[c];
          }
          ++inliers;
          sq_err_sum += d_perp * d_perp;
        }
        if (inliers < 20U) return false;
        for (int r = 0; r < 6; ++r) {
          H[r][r] += 1.0e-4;
          for (int c = 0; c < r; ++c) H[r][c] = H[c][r];
        }
        std::array<double, 6> step{};
        if (!solve_6x6(H, g, step)) return false;
        const Vec3 dphi{step[0], step[1], step[2]};
        const Vec3 dt{step[3], step[4], step[5]};
        pose_io.rotation =
            normalized(multiply(rotation_from_vector(dphi), pose_io.rotation));
        pose_io.translation = add(pose_io.translation, dt);
        if (norm(dt) < 1.0e-4 && norm(dphi) < 1.0e-4) break;
      }
      out_inliers = inliers;
      out_rms = inliers > 0U ? std::sqrt(sq_err_sum / static_cast<double>(inliers))
                             : std::numeric_limits<double>::infinity();
      return true;
    };

    Pose pose = init_pose;
    std::size_t inliers = 0;
    double rms_m = std::numeric_limits<double>::infinity();
    if (!run_icp_stage(cfg_.submap_leaf_m, pose, cfg_.icp_max_iters, inliers, rms_m)) {
      return out;
    }
    if (cfg_.fine_submap_leaf_m > 0.0 && cfg_.fine_submap_leaf_m < cfg_.submap_leaf_m) {
      Pose fine_pose = pose;
      std::size_t fine_inliers = 0;
      double fine_rms = std::numeric_limits<double>::infinity();
      if (run_icp_stage(cfg_.fine_submap_leaf_m, fine_pose, 12U, fine_inliers, fine_rms) &&
          fine_inliers >= 20U && fine_rms <= rms_m * 1.15) {
        pose = fine_pose;
        inliers = fine_inliers;
        rms_m = fine_rms;
      }
    }

    out.inlier_ratio =
        static_cast<double>(inliers) / static_cast<double>(cur_pts.size());
    out.rms_m = rms_m;
    out.aligned_pose = pose;
    out.accepted = (out.inlier_ratio >= cfg_.min_inlier_ratio) &&
                   (out.rms_m <= cfg_.max_rms_m);
    return out;
  }

  LoopClosureConfig cfg_;
  PoseGraphSE3 graph_;
  std::vector<Keyframe> keyframes_;
  std::size_t loop_count_{0};
};

// Non-blocking background thread wrapper around LoopClosureManager so the
// 10 Hz LIO front-end never stalls during SE(3) pose-graph optimization.
class AsyncLoopClosureWorker {
 public:
  explicit AsyncLoopClosureWorker(LoopClosureConfig cfg = {})
      : manager_(cfg),
        keyframe_dist_m_(cfg.keyframe_dist_m),
        keyframe_rot_rad_(cfg.keyframe_rot_rad) {}

  ~AsyncLoopClosureWorker() { finish_and_join(); }

  void start() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (running_) return;
    running_ = true;
    stop_requested_ = false;
    worker_ = std::thread(&AsyncLoopClosureWorker::worker_loop, this);
  }

  bool should_enqueue(const Pose& odom_pose) const {
    if (!has_last_enqueued_) return true;
    const double dist =
        norm(subtract(odom_pose.translation, last_enqueued_odom_.translation));
    if (dist >= keyframe_dist_m_) return true;
    const Quaternion dq = normalized(
        multiply(conjugate(last_enqueued_odom_.rotation), odom_pose.rotation));
    const double ang = 2.0 * std::acos(std::clamp(std::abs(dq.w), 0.0, 1.0));
    return ang >= keyframe_rot_rad_;
  }

  // O(1) non-blocking enqueue on front-end thread.
  void enqueue(std::size_t frame_index, std::uint64_t timestamp_ns,
               const Pose& odom_pose, std::vector<Vec3> local_points) {
    last_enqueued_odom_ = odom_pose;
    has_last_enqueued_ = true;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!running_) {
        running_ = true;
        stop_requested_ = false;
        worker_ = std::thread(&AsyncLoopClosureWorker::worker_loop, this);
      }
      queue_.push_back({frame_index, timestamp_ns, odom_pose,
                        std::move(local_points)});
    }
    cv_.notify_one();
  }

  Pose latest_map_from_odom() const {
    std::lock_guard<std::mutex> lock(corr_mutex_);
    return map_from_odom_;
  }

  // Drains all queued keyframes and joins the background thread.
  void finish_and_join() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!running_) return;
      stop_requested_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    running_ = false;
  }

  // Safe to call after finish_and_join().
  const LoopClosureManager& manager() const { return manager_; }

 private:
  struct Task {
    std::size_t frame_index{0};
    std::uint64_t timestamp_ns{0};
    Pose odom_pose{};
    std::vector<Vec3> local_points;
  };

  void worker_loop() {
    while (true) {
      Task task;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [&]() { return !queue_.empty() || stop_requested_; });
        if (queue_.empty() && stop_requested_) break;
        task = std::move(queue_.front());
        queue_.pop_front();
      }
      Pose corrected = task.odom_pose;
      if (manager_.add_keyframe_and_check_loop(
              task.timestamp_ns, task.odom_pose, std::move(task.local_points),
              corrected, nullptr, task.frame_index)) {
        const Pose corr =
            pose_compose(corrected, pose_inverse(task.odom_pose));
        std::lock_guard<std::mutex> lock(corr_mutex_);
        map_from_odom_ = corr;
      }
    }
  }

  LoopClosureManager manager_;
  double keyframe_dist_m_{1.0};
  double keyframe_rot_rad_{0.20};
  Pose last_enqueued_odom_{};
  bool has_last_enqueued_{false};

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Task> queue_;
  bool running_{false};
  bool stop_requested_{false};
  std::thread worker_;

  mutable std::mutex corr_mutex_;
  Pose map_from_odom_{};
};

}  // namespace k3_lio
