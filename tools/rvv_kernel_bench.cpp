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

#include "k3_lio/es_iekf.hpp"
#include "k3_lio/lidar_source.hpp"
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

}  // namespace

int main() {
  std::printf("=== k3_lio Modular Kernel Equivalence & Benchmark Suite ===\n");
  bool all_ok = true;
  all_ok &= test_transform_chunk_soa();
  all_ok &= test_accumulate_p2p_chunk();
  all_ok &= test_voxel_block_map();
  all_ok &= test_gravity_alignment_and_zupt();
  all_ok &= test_lidar_source_adapters();
  std::printf("=== RESULT: %s ===\n", all_ok ? "ALL PASSED" : "FAILED");
  return all_ok ? 0 : 1;
}
