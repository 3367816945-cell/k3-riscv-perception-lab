// Standalone Mathematical Equivalence Unit Tests & Micro-Benchmarks
// for k3_lio header-only modules (RVV 1.0 Point-to-Plane Kernels,
// 4x4x4 VoxelBlockMap, and Zihintpause WorkerPool).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <unordered_map>
#include <vector>

#include "k3_lio/deskew_se3.hpp"
#include "k3_lio/es_iekf.hpp"
#include "k3_lio/lidar_source.hpp"
#include "k3_lio/loop_closure.hpp"
#include "k3_lio/pose_graph_se3.hpp"
#include "k3_lio/math_types.hpp"
#include "k3_lio/rvv_p2p_kernels.hpp"
#include "k3_lio/voxel_block_map.hpp"
#include "k3_lio/zihintpause_pool.hpp"

using namespace k3_lio;

namespace {

inline std::uint64_t now_ns() {
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(ts.tv_nsec);
}

bool test_transform_chunk_soa() {
  constexpr std::size_t kN = 4096;
  std::mt19937_64 rng(12345);
  std::uniform_real_distribution<double> dist(-15.0, 15.0);

  std::vector<double> sx(kN), sy(kN), sz(kN);
  std::vector<double> ox_sc(kN), oy_sc(kN), oz_sc(kN);
  std::vector<double> ox_rv(kN), oy_rv(kN), oz_rv(kN);
  for (std::size_t i = 0; i < kN; ++i) {
    sx[i] = dist(rng);
    sy[i] = dist(rng);
    sz[i] = dist(rng);
  }
  const Mat3 rot = rotation_matrix(normalized({0.92, 0.21, -0.18, 0.27}));
  const Vec3 trans{1.25, -0.75, 0.42};

  transform_chunk_soa(sx.data(), sy.data(), sz.data(), kN, rot, trans, false,
                      ox_sc.data(), oy_sc.data(), oz_sc.data());
  transform_chunk_soa(sx.data(), sy.data(), sz.data(), kN, rot, trans, true,
                      ox_rv.data(), oy_rv.data(), oz_rv.data());

  double max_err = 0.0;
  for (std::size_t i = 0; i < kN; ++i) {
    max_err = std::max(max_err, std::abs(ox_sc[i] - ox_rv[i]));
    max_err = std::max(max_err, std::abs(oy_sc[i] - oy_rv[i]));
    max_err = std::max(max_err, std::abs(oz_sc[i] - oz_rv[i]));
  }

  constexpr int kIters = 2000;
  const std::uint64_t t0 = now_ns();
  for (int it = 0; it < kIters; ++it) {
    transform_chunk_soa(sx.data(), sy.data(), sz.data(), kN, rot, trans, false,
                        ox_sc.data(), oy_sc.data(), oz_sc.data());
  }
  const std::uint64_t t1 = now_ns();
  for (int it = 0; it < kIters; ++it) {
    transform_chunk_soa(sx.data(), sy.data(), sz.data(), kN, rot, trans, true,
                        ox_rv.data(), oy_rv.data(), oz_rv.data());
  }
  const std::uint64_t t2 = now_ns();
  const double sc_us = static_cast<double>(t1 - t0) / (1000.0 * kIters);
  const double rv_us = static_cast<double>(t2 - t1) / (1000.0 * kIters);
  const bool pass = max_err < 1.0e-12;
  std::printf("[%-4s] transform_chunk_soa (4096 pts):  scalar=%6.2f us | rvv=%6.2f us | speedup=%.2fx | max_err=%.2e\n",
              pass ? "PASS" : "FAIL", sc_us, rv_us, sc_us / rv_us, max_err);
  return pass;
}

bool test_accumulate_p2p_chunk() {
  constexpr std::size_t kTotal = 4096;
  constexpr std::size_t kChunk = 256;
  std::mt19937_64 rng(67890);
  std::uniform_real_distribution<double> pdist(-10.0, 10.0);
  std::uniform_real_distribution<double> rdist(-0.05, 0.05);
  std::uniform_real_distribution<double> wdist(1.0, 50.0);

  std::vector<double> px(kTotal), py(kTotal), pz(kTotal);
  std::vector<double> tx(kTotal), ty(kTotal), tz(kTotal);
  std::vector<double> nx(kTotal), ny(kTotal), nz(kTotal);
  std::vector<double> isig(kTotal), sw(kTotal);
  for (std::size_t i = 0; i < kTotal; ++i) {
    px[i] = pdist(rng);
    py[i] = pdist(rng);
    pz[i] = pdist(rng);
    tx[i] = px[i] + rdist(rng);
    ty[i] = py[i] + rdist(rng);
    tz[i] = pz[i] + rdist(rng);
    Vec3 n = {pdist(rng), pdist(rng), pdist(rng)};
    const double nn = norm(n);
    n = scale(n, 1.0 / std::max(nn, 1.0e-6));
    nx[i] = n.x;
    ny[i] = n.y;
    nz[i] = n.z;
    isig[i] = 1.0 / (0.006 * 0.006);
    sw[i] = wdist(rng);
  }

  auto run_all = [&](bool use_rvv) -> P2PChunkResult {
    P2PChunkResult tot{};
    for (std::size_t off = 0; off < kTotal; off += kChunk) {
      const P2PChunkResult ch = accumulate_p2p_chunk(
          px.data() + off, py.data() + off, pz.data() + off,
          tx.data() + off, ty.data() + off, tz.data() + off,
          nx.data() + off, ny.data() + off, nz.data() + off,
          isig.data() + off, sw.data() + off, kChunk, 0.0, 3.841, true,
          use_rvv);
      tot.cost += ch.cost;
      tot.valid_count += ch.valid_count;
      for (std::size_t r = 0; r < 6; ++r) {
        tot.gradient[r] += ch.gradient[r];
        for (std::size_t c = r; c < 6; ++c) {
          tot.hessian[r][c] += ch.hessian[r][c];
        }
      }
    }
    return tot;
  };

  const P2PChunkResult sc = run_all(false);
  const P2PChunkResult rv = run_all(true);

  double max_rel_err = std::abs(sc.cost - rv.cost) / std::max(std::abs(sc.cost), 1.0);
  for (std::size_t r = 0; r < 6; ++r) {
    max_rel_err = std::max(
        max_rel_err,
        std::abs(sc.gradient[r] - rv.gradient[r]) /
            std::max(std::abs(sc.gradient[r]), 1.0));
    for (std::size_t c = r; c < 6; ++c) {
      max_rel_err = std::max(
          max_rel_err,
          std::abs(sc.hessian[r][c] - rv.hessian[r][c]) /
              std::max(std::abs(sc.hessian[r][c]), 1.0));
    }
  }

  constexpr int kIters = 1000;
  volatile double sink = 0.0;
  const std::uint64_t t0 = now_ns();
  for (int it = 0; it < kIters; ++it) sink = run_all(false).cost;
  const std::uint64_t t1 = now_ns();
  for (int it = 0; it < kIters; ++it) sink = run_all(true).cost;
  const std::uint64_t t2 = now_ns();
  (void)sink;

  const double sc_us = static_cast<double>(t1 - t0) / (1000.0 * kIters);
  const double rv_us = static_cast<double>(t2 - t1) / (1000.0 * kIters);
  const bool pass = (sc.valid_count == rv.valid_count) && (max_rel_err < 1.0e-11);
  std::printf("[%-4s] accumulate_p2p_chunk (4096 pts): scalar=%6.2f us | rvv=%6.2f us | speedup=%.2fx | rel_err=%.2e\n",
              pass ? "PASS" : "FAIL", sc_us, rv_us, sc_us / rv_us, max_rel_err);
  return pass;
}

bool test_voxel_block_map() {
  VoxelBlockMap bmap;
  bmap.reserve_blocks(256);
  std::unordered_map<VoxelKey, CompactMapVoxel, VoxelHash> ref;

  std::mt19937_64 rng(2026);
  std::uniform_int_distribution<int> kdist(-20, 20);
  const double leaf = 0.06;
  const double inv_leaf = 1.0 / leaf;

  for (int i = 0; i < 4000; ++i) {
    const VoxelKey key{kdist(rng), kdist(rng), kdist(rng)};
    const Vec3 c = voxel_center(key, leaf);
    CompactMapVoxel v{static_cast<float>(c.x), static_cast<float>(c.y),
                      static_cast<float>(c.z), 0.001f, 0.0f, 0.0f,
                      0.001f, 0.0f, 0.0001f, 5.0f, 100.0f};
    CompactMapVoxel* ptr = nullptr;
    if (bmap.find_or_insert(key, v, ptr)) {
      ref.emplace(key, v);
    }
  }

  bool ok = (bmap.size() == ref.size());
  for (int q = 0; q < 500 && ok; ++q) {
    const VoxelKey base{kdist(rng), kdist(rng), kdist(rng)};
    const Vec3 pt = voxel_center(base, leaf);
    const TargetAggregate agg =
        query_and_aggregate_p2p(bmap, pt, leaf, inv_leaf, 27, 1.0e-5);
    std::uint32_t expected_cnt = 0;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz)
          if (ref.count({base.x + dx, base.y + dy, base.z + dz}))
            ++expected_cnt;
    if (agg.candidates != expected_cnt) ok = false;
  }
  std::printf("[%-4s] VoxelBlockMap 27-neighbor exactness: voxels=%zu blocks=%zu (500 random queries)\n",
              ok ? "PASS" : "FAIL", bmap.size(), bmap.block_count());
  return ok;
}

bool test_gravity_alignment_and_zupt() {
  // 1. Gravity alignment: simulate robot parked on a tilted slope (roll=15 deg, pitch=-20 deg)
  const Quaternion true_tilt = normalized(multiply(
      rotation_from_vector({15.0 * kPi / 180.0, 0.0, 0.0}),
      rotation_from_vector({0.0, -20.0 * kPi / 180.0, 0.0})));
  // Body-frame accelerometer measures specific force f_body = R_wb^T * (0, 0, +1g)
  const Vec3 a_body_g = rotate(conjugate(true_tilt), {0.0, 0.0, 1.0});
  std::vector<ImuSample> static_imu;
  for (int i = 0; i < 120; ++i) {
    static_imu.push_back(
        {static_cast<std::uint64_t>(i) * 5000000ULL, {0.002, -0.003, 0.001},
         a_body_g});
  }
  LioIekf iekf;
  iekf.initialize(static_imu, 0.5, 9.80665, /*align_gravity=*/true,
                  /*enable_zupt=*/true);
  const Pose p0 = iekf.initial_pose();
  const Vec3 aligned_up = rotate(p0.rotation, a_body_g);
  const double up_err = norm(subtract(aligned_up, {0.0, 0.0, 1.0}));
  const double g_err = norm(subtract(iekf.gravity(), {0.0, 0.0, -9.80665}));
  const bool grav_ok = (up_err < 1.0e-12) && (g_err < 1.0e-12);

  // 2. ZUPT standstill suppression: inject 0.30 m/s velocity perturbation during standstill
  iekf.set_velocity_for_test({0.30, -0.20, 0.15});
  for (int f = 0; f < 5; ++f) {
    iekf.propagate(static_cast<std::uint64_t>(f * 100000000ULL),
                   static_cast<std::uint64_t>((f + 1) * 100000000ULL),
                   static_imu);
  }
  const double v_after_zupt = norm(iekf.velocity());
  const std::size_t static_triggers = iekf.zupt_triggers();

  // 3. ZUPT must NOT trigger under dynamic rotation (1.0 rad/s)
  std::vector<ImuSample> dyn_imu;
  for (int i = 0; i < 25; ++i) {
    dyn_imu.push_back(
        {600000000ULL + static_cast<std::uint64_t>(i) * 5000000ULL,
         {0.0, 0.0, 1.0}, a_body_g});
  }
  iekf.propagate(600000000ULL, 700000000ULL, dyn_imu);
  const bool no_false_zupt = (iekf.zupt_triggers() == static_triggers);
  const bool zupt_ok = (static_triggers == 5U) && (v_after_zupt < 0.05) && no_false_zupt;

  std::printf("[%-4s] ES-IEKF Gravity Alignment (25 deg tilt): up_err=%.2e g_err=%.2e\n",
              grav_ok ? "PASS" : "FAIL", up_err, g_err);
  std::printf("[%-4s] ES-IEKF ZUPT standstill/dynamic gate: triggers=%zu/5 v_norm=%.4f m/s false_dyn=%s\n",
              zupt_ok ? "PASS" : "FAIL", static_triggers, v_after_zupt,
              no_false_zupt ? "0" : "YES");
  return grav_ok && zupt_ok;
}

bool test_lidar_source_adapters() {
  using namespace k3_lio;
  // 1. SkylandX C01 (32-bit wraparound timestamp + 96 CartesianHigh points)
  auto c01 = make_udp_decoder(parse_lidar_profile("skylandx_c01"));
  std::array<std::uint8_t, 1380> pkt{};
  std::uint32_t ts1 = 0xFFFFFF00U;
  std::memcpy(pkt.data() + 28, &ts1, 4);
  std::int32_t xyz[3]{1250, -2500, 500};
  std::memcpy(pkt.data() + 36, xyz, 12);
  pkt[36 + 12] = 88;
  std::array<GenericPoint, 128> pts{};
  std::uint64_t out_ts1 = 0, out_ts2 = 0;
  const std::size_t n1 = c01->decode_points(pkt.data(), pkt.size(), out_ts1, pts.data(), pts.size());
  std::uint32_t ts2 = 0x00000100U;
  std::memcpy(pkt.data() + 28, &ts2, 4);
  const std::size_t n2 = c01->decode_points(pkt.data(), pkt.size(), out_ts2, pts.data(), pts.size());
  const bool c01_ok = (n1 == 96U) && (n2 == 96U) &&
                      (out_ts2 - out_ts1 == 512ULL) &&
                      (std::fabs(pts[0].x - 1.25) < 1e-9) &&
                      (std::fabs(pts[0].y + 2.50) < 1e-9) &&
                      (std::fabs(pts[0].z - 0.50) < 1e-9) &&
                      (pts[0].intensity == 88.0f);

  // 2. Livox Mid-360 (64-bit timestamp + data_type=1 points & data_type=0 IMU)
  auto mid = make_udp_decoder(parse_lidar_profile("mid360"));
  std::array<std::uint8_t, 1380> mid_pkt{};
  mid_pkt[10] = 1U;
  const std::uint64_t mid_ts = 1700000000123456789ULL;
  std::memcpy(mid_pkt.data() + 28, &mid_ts, 8);
  std::memcpy(mid_pkt.data() + 36, xyz, 12);
  mid_pkt[36 + 12] = 120;
  std::uint64_t mid_out_ts = 0;
  const std::size_t mid_n = mid->decode_points(mid_pkt.data(), mid_pkt.size(), mid_out_ts, pts.data(), pts.size());
  std::array<std::uint8_t, 60> mid_imu_pkt{};
  mid_imu_pkt[10] = 0U;
  std::memcpy(mid_imu_pkt.data() + 28, &mid_ts, 8);
  float imu_vals[6]{0.1f, -0.2f, 0.3f, 0.0f, 0.0f, 1.0f};
  std::memcpy(mid_imu_pkt.data() + 36, imu_vals, sizeof(imu_vals));
  GenericImu mid_imu{};
  const bool mid_imu_ok = mid->decode_imu(mid_imu_pkt.data(), mid_imu_pkt.size(), mid_imu) &&
                          (mid_imu.timestamp_ns == mid_ts) &&
                          (std::fabs(mid_imu.acc_m_s2.z - 9.80665) < 1e-4);
  const bool mid_ok = (mid_n == 96U) && (mid_out_ts == mid_ts) && mid_imu_ok;

  // 3. Generic K3LI UDP decoder (sensor-agnostic 3D LiDAR)
  auto gen = make_udp_decoder(parse_lidar_profile("generic"));
  std::array<std::uint8_t, 16 + 32> gen_pkt{};
  const std::uint32_t magic = GenericBinaryUdpDecoder::kMagic;
  const std::uint16_t type = GenericBinaryUdpDecoder::kTypePoints;
  const std::uint16_t cnt = 2;
  const std::uint64_t gen_ts = 9876543210ULL;
  std::memcpy(gen_pkt.data(), &magic, 4);
  std::memcpy(gen_pkt.data() + 4, &type, 2);
  std::memcpy(gen_pkt.data() + 6, &cnt, 2);
  std::memcpy(gen_pkt.data() + 8, &gen_ts, 8);
  float gp[8]{1.5f, 2.5f, -0.5f, 42.0f, 3.0f, 4.0f, 5.0f, 99.0f};
  std::memcpy(gen_pkt.data() + 16, gp, sizeof(gp));
  std::uint64_t gen_out_ts = 0;
  const std::size_t gen_n = gen->decode_points(gen_pkt.data(), gen_pkt.size(), gen_out_ts, pts.data(), pts.size());
  const bool gen_ok = (gen_n == 2U) && (gen_out_ts == gen_ts) &&
                      (std::fabs(pts[1].x - 3.0) < 1e-6) &&
                      (pts[1].intensity == 99.0f);

  const bool ok = c01_ok && mid_ok && gen_ok;
  std::printf("[%-4s] Generic LiDAR Adapters (skylandx_c01=%s mid360=%s generic=%s)\n",
              ok ? "PASS" : "FAIL",
              c01_ok ? "ok" : "FAIL",
              mid_ok ? "ok" : "FAIL",
              gen_ok ? "ok" : "FAIL");
  return ok;
}

bool test_se3_deskew_lever_arm_exactness() {
  using namespace k3_lio;
  // Exact SkylandX C01 lever arm + non-trivial 15 deg yaw + 5 deg pitch extrinsic
  const Quaternion q_imu_to_lidar =
      normalized(multiply(rotation_from_vector({0.0, 0.0, 15.0 * kPi / 180.0}),
                          rotation_from_vector({0.0, 5.0 * kPi / 180.0, 0.0})));
  const Mat3 R_imu_to_lidar = rotation_matrix(q_imu_to_lidar);
  const Vec3 t_imu_in_lidar{0.01890, 0.02464, -0.05350};
  const LidarImuExtrinsic ext =
      extrinsic_from_imu_in_lidar(R_imu_to_lidar, t_imu_in_lidar);
  const LidarImuExtrinsic ext_wrong_sign{
      ext.R_lidar_to_imu, scale(ext.t_lidar_in_imu, -1.0)};

  // Constant-angular-velocity + constant-world-acceleration SE(3) motion over 100 ms
  const std::uint64_t t0 = 1000000000ULL;
  const std::uint64_t t1 = 1100000000ULL;
  const Quaternion R0 = rotation_from_vector({0.1, -0.2, 0.3});
  const Vec3 p0{1.0, -0.5, 0.8};
  const Vec3 v0{2.0, -1.0, 0.5};
  const Vec3 a_world{1.5, 0.8, -0.3};
  const Vec3 omega{0.8, -0.6, 1.2};

  // Single exact analytical knot covers [t0, t1] with exact quadratic p(t) & Exp(omega*dt)
  std::vector<Se3PoseSample> traj;
  traj.push_back({t0, R0, p0, v0, a_world, omega});
  const double dt_full = 0.1;
  const Quaternion R1 = normalized(multiply(R0, rotation_from_vector(scale(omega, dt_full))));
  const Vec3 p1 = add(p0, add(scale(v0, dt_full), scale(a_world, 0.5 * dt_full * dt_full)));
  const Vec3 v1 = add(v0, scale(a_world, dt_full));
  traj.push_back({t1, R1, p1, v1, a_world, omega});

  // Ground-truth world points on 3 orthogonal planes (x=5, y=5, z=0)
  double max_err_exact = 0.0;
  double max_err_wrong_sign = 0.0;
  double max_err_rot_only = 0.0;
  const Mat3 R_LI = transpose(ext.R_lidar_to_imu);
  for (int i = 0; i < 300; ++i) {
    const double frac = static_cast<double>(i) / 299.0;
    const std::uint64_t ts = t0 + static_cast<std::uint64_t>(frac * 1.0e8);
    const double dt = static_cast<double>(ts - t0) * 1.0e-9;
    const Quaternion R_j = normalized(multiply(R0, rotation_from_vector(scale(omega, dt))));
    const Vec3 p_j = add(p0, add(scale(v0, dt), scale(a_world, 0.5 * dt * dt)));

    Vec3 p_w{};
    if (i % 3 == 0) p_w = {5.0, -2.0 + 0.04 * i, 0.5 + 0.01 * i};
    else if (i % 3 == 1) p_w = {-1.0 + 0.03 * i, 5.0, 0.2 + 0.015 * i};
    else p_w = {-2.0 + 0.03 * i, -1.0 + 0.02 * i, 0.0};

    // Forward measurement into moving LiDAR frame L(t_j):
    // p_I(t_j) = R_j^T * (p_w - p_j)
    // p_L(t_j) = R_IL^T * (p_I(t_j) - t_IL)
    const Vec3 p_I_j = rotate(conjugate(R_j), subtract(p_w, p_j));
    const Vec3 p_L_j = mat3_vec(R_LI, subtract(p_I_j, ext.t_lidar_in_imu));

    // Undistort to scan start t0
    const Vec3 p_L_0 = deskew_point_se3(p_L_j, ts, traj, R0, p0, ext);
    const Vec3 p_w_rec = add(rotate(R0, add(mat3_vec(ext.R_lidar_to_imu, p_L_0), ext.t_lidar_in_imu)), p0);
    max_err_exact = std::max(max_err_exact, norm(subtract(p_w_rec, p_w)));

    // Verify wrong lever-arm sign produces large detectable error
    const Vec3 p_L_wrong = deskew_point_se3(p_L_j, ts, traj, R0, p0, ext_wrong_sign);
    const Vec3 p_w_wrong = add(rotate(R0, add(mat3_vec(ext.R_lidar_to_imu, p_L_wrong), ext.t_lidar_in_imu)), p0);
    max_err_wrong_sign = std::max(max_err_wrong_sign, norm(subtract(p_w_wrong, p_w)));

    // Compare against naive rotation-only deskew (no translation, no lever arm)
    const Quaternion R_rel = normalized(multiply(conjugate(R0), R_j));
    const Vec3 p_L_rot = rotate(R_rel, p_L_j);
    const Vec3 p_w_rot = add(rotate(R0, add(mat3_vec(ext.R_lidar_to_imu, p_L_rot), ext.t_lidar_in_imu)), p0);
    max_err_rot_only = std::max(max_err_rot_only, norm(subtract(p_w_rot, p_w)));
  }

  const bool ok = (max_err_exact < 1.0e-12) &&
                  (max_err_wrong_sign > 0.010) &&
                  (max_err_rot_only > 0.050);
  std::printf("[%-4s] SE(3) Deskew + 6.2cm Lever Arm: exact_err=%.2e m | wrong_sign=%.1f mm | rot_only=%.1f mm\n",
              ok ? "PASS" : "FAIL", max_err_exact,
              max_err_wrong_sign * 1000.0, max_err_rot_only * 1000.0);
  return ok;
}

bool test_se3_pose_graph_60m_loop() {
  using namespace k3_lio;
  // 1. Verify analytical 6x6 Jacobians Ji, Jj against central finite differences
  const Pose Ti{rotation_from_vector({0.15, -0.25, 0.40}), {1.2, -0.8, 0.5}};
  const Pose Tj{rotation_from_vector({-0.10, 0.30, 0.85}), {2.7, 0.9, 1.4}};
  const Pose Zij{rotation_from_vector({-0.20, 0.45, 0.35}), {1.1, 1.5, 0.8}};
  std::array<double, 6> e0{};
  std::array<std::array<double, 6>, 6> Ji{}, Jj{};
  compute_se3_edge_error_and_jacobians(Ti, Tj, Zij, e0, Ji, Jj);

  const double eps = 1.0e-6;
  double max_jac_err = 0.0;
  for (std::size_t col = 0; col < 6; ++col) {
    std::array<double, 6> dp{}, dm{};
    dp[col] = eps;
    dm[col] = -eps;
    std::array<double, 6> ep{}, em{};
    std::array<std::array<double, 6>, 6> dummy1{}, dummy2{};

    compute_se3_edge_error_and_jacobians(pose_retract(Ti, dp), Tj, Zij, ep, dummy1, dummy2);
    compute_se3_edge_error_and_jacobians(pose_retract(Ti, dm), Tj, Zij, em, dummy1, dummy2);
    for (std::size_t row = 0; row < 6; ++row) {
      const double fd = (ep[row] - em[row]) / (2.0 * eps);
      max_jac_err = std::max(max_jac_err, std::abs(fd - Ji[row][col]));
    }

    compute_se3_edge_error_and_jacobians(Ti, pose_retract(Tj, dp), Zij, ep, dummy1, dummy2);
    compute_se3_edge_error_and_jacobians(Ti, pose_retract(Tj, dm), Zij, em, dummy1, dummy2);
    for (std::size_t row = 0; row < 6; ++row) {
      const double fd = (ep[row] - em[row]) / (2.0 * eps);
      max_jac_err = std::max(max_jac_err, std::abs(fd - Jj[row][col]));
    }
  }

  // 2. Synthetic 60m 3D multi-floor closed loop (60 keyframes, 1 m/step)
  // Inject per-step systematic drift -> ~500 mm translation + 5 deg yaw drift at return
  constexpr std::size_t kN = 60;
  std::vector<Pose> gt(kN);
  const double radius = 60.0 / (2.0 * kPi);
  for (std::size_t i = 0; i < kN; ++i) {
    const double ang = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(kN);
    const double z = 1.5 * (1.0 - std::cos(ang));  // goes up 3.0 m (2nd floor) and returns
    gt[i].translation = {radius * (std::cos(ang) - 1.0), radius * std::sin(ang), z};
    gt[i].rotation = rotation_from_vector({0.0, 0.0, ang});
  }

  PoseGraphSE3 graph;
  const Pose drift_step{
      rotation_from_vector({0.0002, -0.0001, (5.0 * kPi / 180.0) / static_cast<double>(kN)}),
      {0.008, -0.004, 0.003}};
  Pose cur{};
  graph.add_node(cur);
  for (std::size_t i = 1; i < kN; ++i) {
    const Pose rel_gt = pose_compose(pose_inverse(gt[i - 1]), gt[i]);
    const Pose rel_noisy = pose_compose(rel_gt, drift_step);
    cur = pose_compose(cur, rel_noisy);
    graph.add_node(cur);
    PoseGraphEdge e;
    e.from = i - 1;
    e.to = i;
    e.measurement = rel_noisy;
    e.info_diag = {200.0, 200.0, 200.0, 100.0, 100.0, 100.0};
    e.is_loop = false;
    graph.add_edge(e);
  }
  // Measure raw open-loop closure error between node (kN-1) and true loop return to node 0
  const Pose true_loop_rel = pose_compose(pose_inverse(gt[kN - 1]), gt[0]);
  const Pose before_end = pose_compose(graph.nodes()[kN - 1], true_loop_rel);
  const double err_before_mm = norm(before_end.translation) * 1000.0;

  // Add loop-closure edge (kN-1 -> 0) with strong geometric ICP weight
  PoseGraphEdge loop_edge;
  loop_edge.from = kN - 1;
  loop_edge.to = 0;
  loop_edge.measurement = true_loop_rel;
  loop_edge.info_diag = {20000.0, 20000.0, 20000.0, 20000.0, 20000.0, 20000.0};
  loop_edge.is_loop = true;
  graph.add_edge(loop_edge);

  const auto opt_t0 = std::chrono::steady_clock::now();
  const auto res = graph.optimize(25U, 0.0);
  const double opt_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - opt_t0)
                            .count();

  const Pose after_end = pose_compose(graph.nodes()[kN - 1], true_loop_rel);
  const double err_after_mm = norm(after_end.translation) * 1000.0;
  const bool ok = (max_jac_err < 1.0e-7) && res.converged &&
                  (err_before_mm > 300.0) && (err_after_mm < 2.0);
  std::printf("[%-4s] SE(3) Pose Graph (60m 3D loop): jac_err=%.2e | before=%.1f mm -> after=%.3f mm | iters=%zu (%.2f ms)\n",
              ok ? "PASS" : "FAIL", max_jac_err, err_before_mm, err_after_mm,
              res.iterations, opt_ms);
  return ok;
}

bool test_loop_closure_scan_to_submap() {
  using namespace k3_lio;
  // Synthetic 3D corridor room (4 walls + floor + ceiling)
  // Robot travels 25 keyframes around a 20m loop with 150 mm + 2 deg drift
  // and returns to the start; LoopClosureManager must detect, align via
  // Point-to-Plane ICP against historical submap, and close to < 5 mm.
  std::vector<Vec3> room_world;
  for (int ix = -24; ix <= 24; ++ix) {
    for (int iy = -24; iy <= 24; ++iy) {
      const double x = ix * 0.25;
      const double y = iy * 0.25;
      room_world.push_back({x, y, 0.0});
      room_world.push_back({x, y, 3.0});
    }
  }
  for (int iz = 1; iz <= 11; ++iz) {
    const double z = iz * 0.25;
    for (int i = -24; i <= 24; ++i) {
      const double c = i * 0.25;
      room_world.push_back({6.0, c, z});
      room_world.push_back({-6.0, c, z});
      room_world.push_back({c, 6.0, z});
      room_world.push_back({c, -6.0, z});
    }
  }

  auto make_scan = [&](const Pose& true_pose) {
    std::vector<Vec3> pts;
    pts.reserve(1200U);
    const Pose inv = pose_inverse(true_pose);
    for (std::size_t i = 0; i < room_world.size(); i += 3U) {
      const Vec3 lp = add(rotate(inv.rotation, room_world[i]), inv.translation);
      if (norm(lp) < 9.0) pts.push_back(lp);
    }
    return pts;
  };

  LoopClosureConfig cfg;
  cfg.keyframe_dist_m = 0.3;
  cfg.min_index_gap = 45;
  cfg.min_time_gap_s = 10.0;
  cfg.search_radius_m = 3.0;
  cfg.submap_half_window = 2;
  cfg.submap_leaf_m = 0.30;
  cfg.max_rms_m = 0.05;
  cfg.min_inlier_ratio = 0.50;
  LoopClosureManager mgr(cfg);

  constexpr std::size_t kSteps = 61;
  const double R = 2.0;
  Pose odom_cur{};
  double closure_before_mm = 0.0;
  double closure_after_mm = 999.0;
  bool loop_fired = false;
  LoopVerificationResult diag{};

  for (std::size_t i = 0; i < kSteps; ++i) {
    const double ang = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(kSteps - 1);
    const Pose gt{rotation_from_vector({0.0, 0.0, ang}),
                  {R * (std::cos(ang) - 1.0), R * std::sin(ang), 0.0}};
    if (i > 0) {
      const double prev_ang = 2.0 * kPi * static_cast<double>(i - 1) / static_cast<double>(kSteps - 1);
      const Pose prev_gt{rotation_from_vector({0.0, 0.0, prev_ang}),
                         {R * (std::cos(prev_ang) - 1.0), R * std::sin(prev_ang), 0.0}};
      const Pose rel = pose_compose(pose_inverse(prev_gt), gt);
      const Pose drift{rotation_from_vector({0.0, 0.0, (2.0 * kPi / 180.0) / 60.0}),
                       {0.003, -0.0015, 0.001}};
      odom_cur = pose_compose(odom_cur, pose_compose(rel, drift));
    }
    if (i == kSteps - 1) closure_before_mm = norm(odom_cur.translation) * 1000.0;
    Pose corr = odom_cur;
    const std::uint64_t ts = static_cast<std::uint64_t>(i) * 500000000ULL;
    if (mgr.add_keyframe_and_check_loop(ts, odom_cur, make_scan(gt), corr, &diag)) {
      loop_fired = true;
      closure_after_mm = norm(corr.translation) * 1000.0;
    }
  }

  const bool ok = loop_fired && (closure_before_mm > 80.0) &&
                  (closure_after_mm < 5.0) && (diag.rms_m < 0.02);
  std::printf("[%-4s] End-to-End Loop Closure (Scan-to-Submap ICP + SE3 PGO): before=%.1f mm -> after=%.2f mm | inliers=%.0f%% rms=%.2f mm\n",
              ok ? "PASS" : "FAIL", closure_before_mm, closure_after_mm,
              diag.inlier_ratio * 100.0, diag.rms_m * 1000.0);
  return ok;
}

bool test_centripetal_and_async_loop_rebuild() {
  using namespace k3_lio;
  // 1. Centripetal acceleration lever-arm compensation:
  // Pure rotation about LiDAR center L at omega = (0, 0, 2.0) rad/s with IMU at
  // r = (0.0189, 0.02464, -0.0535) m. True LiDAR-center acceleration is 0, so
  // IMU measures specific force a_I = (0, 0, g) + omega x (omega x r).
  const Vec3 r{0.01890, 0.02464, -0.05350};
  const Vec3 omega{0.0, 0.0, 2.0};
  const Vec3 cent = cross(omega, cross(omega, r));
  std::vector<ImuSample> imu;
  // 0.3 s static init (0..0.3 s)
  for (int i = 0; i <= 60; ++i) {
    imu.push_back({static_cast<std::uint64_t>(i) * 5000000ULL,
                   {0.0, 0.0, 0.0}, {0.0, 0.0, 9.80665}});
  }
  // 0.5 s pure Z-axis rotation at 2 rad/s (0.3..0.8 s)
  for (int i = 61; i <= 160; ++i) {
    imu.push_back({static_cast<std::uint64_t>(i) * 5000000ULL,
                   omega, add({0.0, 0.0, 9.80665}, cent)});
  }
  LioIekf iekf_comp;
  iekf_comp.set_lever_arm(r);
  iekf_comp.initialize(imu, 0.25, 9.80665, true, false);
  const Pose p_comp = iekf_comp.propagate(305000000ULL, 800000000ULL, imu);

  LioIekf iekf_nocomp;
  iekf_nocomp.initialize(imu, 0.25, 9.80665, true, false);
  const Pose p_nocomp = iekf_nocomp.propagate(305000000ULL, 800000000ULL, imu);

  const double err_comp_mm = norm(p_comp.translation) * 1000.0;
  const double err_nocomp_mm = norm(p_nocomp.translation) * 1000.0;
  const bool cent_ok = (err_comp_mm < 1.0e-9) && (err_nocomp_mm > 10.0);

  // 2. AsyncLoopClosureWorker non-blocking enqueue + trajectory refresh + map rebuild
  LoopClosureConfig cfg;
  cfg.keyframe_dist_m = 0.2;
  cfg.min_index_gap = 10;
  cfg.min_time_gap_s = 1.0;
  cfg.search_radius_m = 3.0;
  cfg.submap_half_window = 2;
  cfg.submap_leaf_m = 0.25;
  AsyncLoopClosureWorker worker(cfg);
  worker.start();
  const auto enq_t0 = std::chrono::steady_clock::now();
  for (std::size_t i = 0; i < 5; ++i) {
    Pose p{{1.0, 0.0, 0.0, 0.0}, {static_cast<double>(i) * 0.5, 0.0, 0.0}};
    worker.enqueue(i * 10U, i * 1000000000ULL, p, {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}});
  }
  const double enq_us = std::chrono::duration<double, std::micro>(
                            std::chrono::steady_clock::now() - enq_t0)
                            .count();
  worker.finish_and_join();
  VoxelBlockMap rebuilt;
  worker.manager().rebuild_block_map(rebuilt, 0.25);
  const bool async_ok = (worker.manager().keyframe_count() == 5U) &&
                        (rebuilt.size() >= 5U) && (enq_us < 5000.0);

  const bool ok = cent_ok && async_ok;
  std::printf("[%-4s] Centripetal Lever Arm & Async Loop Rebuild: cent_err=%.2e mm (uncomp=%.1f mm) | async_enq=%.1f us rebuilt_vox=%zu\n",
              ok ? "PASS" : "FAIL", err_comp_mm, err_nocomp_mm, enq_us,
              rebuilt.size());
  return ok;
}

}  // namespace

int main() {
  std::printf("=== k3_lio Modular Kernel Equivalence & Benchmark Suite ===\n");
  bool all_ok = true;
  all_ok &= test_transform_chunk_soa();
  all_ok &= test_accumulate_p2p_chunk();
  all_ok &= test_voxel_block_map();
  all_ok &= test_gravity_alignment_and_zupt();
  all_ok &= test_lidar_source_adapters();
  all_ok &= test_se3_deskew_lever_arm_exactness();
  all_ok &= test_se3_pose_graph_60m_loop();
  all_ok &= test_loop_closure_scan_to_submap();
  all_ok &= test_centripetal_and_async_loop_rebuild();
  std::printf("=== RESULT: %s ===\n", all_ok ? "ALL PASSED" : "FAILED");
  return all_ok ? 0 : 1;
}
