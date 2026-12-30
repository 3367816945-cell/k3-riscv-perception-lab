#pragma once

// RISC-V Vector (RVV 1.0) Structure-of-Arrays (SoA) Point-to-Plane Kernels:
//   1. transform_chunk_soa:  batch SE(3) point transform (e64m2)
//   2. accumulate_p2p_chunk: residual + distance gate + Geman-McClure/Huber
//                            + n x p Jacobian + rank-1 6x6 Hessian reduction
//                            (two-pass e64m1, 0 vector register spills on K3)

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "k3_lio/math_types.hpp"

#if defined(__riscv_v)
#include <riscv_vector.h>
#endif

namespace k3_lio {

inline void transform_chunk_soa(
    const double* __restrict__ sx, const double* __restrict__ sy,
    const double* __restrict__ sz, std::size_t n, const Mat3& rot,
    const Vec3& trans, bool use_rvv, double* __restrict__ ox,
    double* __restrict__ oy, double* __restrict__ oz) {
  const double r00 = rot.value[0][0], r01 = rot.value[0][1],
               r02 = rot.value[0][2];
  const double r10 = rot.value[1][0], r11 = rot.value[1][1],
               r12 = rot.value[1][2];
  const double r20 = rot.value[2][0], r21 = rot.value[2][1],
               r22 = rot.value[2][2];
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

// Note: n must be <= 256 (L1-resident scratch buffers). For larger batches,
// chunk at 256 and sum P2PChunkResult across chunks.
inline P2PChunkResult accumulate_p2p_chunk(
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

}  // namespace k3_lio
