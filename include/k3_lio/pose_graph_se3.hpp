#pragma once

// Exact 3D SE(3) Lie-Manifold Pose-Graph Optimizer (Levenberg-Marquardt +
// Cholesky LDLT/LLT) with Huber robust kernel on loop-closure edges.
//
// Convention (right-trivialized SE(3), matching GTSAM Pose3):
//   T_i = (R_i, t_i) maps body -> world.
//   Retract: R_i <- R_i * Exp(dphi),  t_i <- t_i + R_i * drho
//   Edge (i, j) with measurement Z_ij = (R_z, t_z) ~ T_i^-1 * T_j:
//     T_hat = T_i^-1 * T_j = (R_i^T * R_j,  R_i^T * (t_j - t_i))
//     E_ij  = Z_ij^-1 * T_hat = (R_e, t_e)
//     e_ij  = [ Log(R_e) ; t_e ] in R^6

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "k3_lio/math_types.hpp"

namespace k3_lio {

inline Vec3 so3_log(const Mat3& R) {
  const double trace = R.value[0][0] + R.value[1][1] + R.value[2][2];
  const double cos_theta = std::clamp(0.5 * (trace - 1.0), -1.0, 1.0);
  const double theta = std::acos(cos_theta);
  const Vec3 vee{R.value[2][1] - R.value[1][2],
                 R.value[0][2] - R.value[2][0],
                 R.value[1][0] - R.value[0][1]};
  if (theta < 1.0e-7) {
    return scale(vee, 0.5);
  }
  const double sin_theta = std::sin(theta);
  if (std::abs(sin_theta) < 1.0e-7) {
    // Near pi: extract axis from symmetric part (R + I) / 2
    Vec3 axis{
        std::sqrt(std::max(0.0, 0.5 * (R.value[0][0] + 1.0))),
        std::sqrt(std::max(0.0, 0.5 * (R.value[1][1] + 1.0))),
        std::sqrt(std::max(0.0, 0.5 * (R.value[2][2] + 1.0)))};
    if (R.value[2][1] - R.value[1][2] < 0.0) axis.x = -axis.x;
    if (R.value[0][2] - R.value[2][0] < 0.0) axis.y = -axis.y;
    if (R.value[1][0] - R.value[0][1] < 0.0) axis.z = -axis.z;
    const double n = norm(axis);
    return n > 1.0e-12 ? scale(axis, theta / n) : Vec3{theta, 0.0, 0.0};
  }
  return scale(vee, theta / (2.0 * sin_theta));
}

inline Mat3 skew3(const Vec3& v) {
  Mat3 m{};
  m.value[0][1] = -v.z;
  m.value[0][2] = v.y;
  m.value[1][0] = v.z;
  m.value[1][2] = -v.x;
  m.value[2][0] = -v.y;
  m.value[2][1] = v.x;
  return m;
}

inline Mat3 so3_right_jacobian_inv(const Vec3& phi) {
  const double theta = norm(phi);
  const Mat3 K = skew3(phi);
  const Mat3 K2 = multiply_matrix(K, K);
  double c2 = 1.0 / 12.0;
  if (theta > 1.0e-5) {
    const double half = 0.5 * theta;
    const double cot_half = std::cos(half) / std::sin(half);
    c2 = (1.0 / (theta * theta)) - (cot_half / (2.0 * theta));
  }
  Mat3 out = identity3();
  for (std::size_t r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < 3; ++c) {
      out.value[r][c] += 0.5 * K.value[r][c] + c2 * K2.value[r][c];
    }
  }
  return out;
}

inline Pose pose_inverse(const Pose& T) {
  const Quaternion R_inv = conjugate(T.rotation);
  return {R_inv, scale(rotate(R_inv, T.translation), -1.0)};
}

inline Pose pose_compose(const Pose& A, const Pose& B) {
  return {normalized(multiply(A.rotation, B.rotation)),
          add(A.translation, rotate(A.rotation, B.translation))};
}

inline Pose pose_retract(const Pose& T, const std::array<double, 6>& dxi) {
  const Vec3 dphi{dxi[0], dxi[1], dxi[2]};
  const Vec3 drho{dxi[3], dxi[4], dxi[5]};
  return {normalized(multiply(T.rotation, rotation_from_vector(dphi))),
          add(T.translation, rotate(T.rotation, drho))};
}

struct PoseGraphEdge {
  std::size_t from{0};
  std::size_t to{0};
  Pose measurement{};  // Z_ij ~ T_i^-1 * T_j
  std::array<double, 6> info_diag{100.0, 100.0, 100.0, 100.0, 100.0, 100.0};
  bool is_loop{false};
};

// Computes 6-D residual e_ij and exact analytical 6x6 Jacobians J_i, J_j.
inline void compute_se3_edge_error_and_jacobians(
    const Pose& Ti, const Pose& Tj, const Pose& Zij,
    std::array<double, 6>& e_out,
    std::array<std::array<double, 6>, 6>& Ji_out,
    std::array<std::array<double, 6>, 6>& Jj_out) {
  const Mat3 Ri = rotation_matrix(Ti.rotation);
  const Mat3 Rj = rotation_matrix(Tj.rotation);
  const Mat3 Rz = rotation_matrix(Zij.rotation);
  const Mat3 RiT = transpose(Ri);
  const Mat3 RzT = transpose(Rz);

  const Mat3 Rij = multiply_matrix(RiT, Rj);
  const Vec3 tij = mat3_vec(RiT, subtract(Tj.translation, Ti.translation));
  const Mat3 Re = multiply_matrix(RzT, Rij);
  const Vec3 te = mat3_vec(RzT, subtract(tij, Zij.translation));

  const Vec3 e_phi = so3_log(Re);
  e_out = {e_phi.x, e_phi.y, e_phi.z, te.x, te.y, te.z};

  const Mat3 Jr_inv = so3_right_jacobian_inv(e_phi);
  const Mat3 Rji = transpose(Rij);
  const Mat3 dphi_dphii = multiply_matrix(Jr_inv, Rji);
  const Mat3 drho_dphii = multiply_matrix(RzT, skew3(tij));

  Ji_out = {};
  Jj_out = {};
  for (std::size_t r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < 3; ++c) {
      // Ji = [ -Jr_inv * Rji,        0   ]
      //      [  Rz^T * [tij]_x,   -Rz^T  ]
      Ji_out[r][c] = -dphi_dphii.value[r][c];
      Ji_out[3 + r][c] = drho_dphii.value[r][c];
      Ji_out[3 + r][3 + c] = -RzT.value[r][c];

      // Jj = [ Jr_inv,  0  ]
      //      [   0,     Re ]
      Jj_out[r][c] = Jr_inv.value[r][c];
      Jj_out[3 + r][3 + c] = Re.value[r][c];
    }
  }
}

struct PoseGraphOptimizeResult {
  bool converged{false};
  std::size_t iterations{0};
  double initial_cost{0.0};
  double final_cost{0.0};
};

class PoseGraphSE3 {
 public:
  std::size_t add_node(const Pose& pose) {
    nodes_.push_back(pose);
    return nodes_.size() - 1U;
  }

  void add_edge(const PoseGraphEdge& edge) { edges_.push_back(edge); }

  const std::vector<Pose>& nodes() const { return nodes_; }
  std::vector<Pose>& mutable_nodes() { return nodes_; }
  const std::vector<PoseGraphEdge>& edges() const { return edges_; }

  PoseGraphOptimizeResult optimize(std::size_t max_iterations = 25U,
                                   double huber_delta_loop = 1.0) {
    PoseGraphOptimizeResult res;
    const std::size_t n_nodes = nodes_.size();
    if (n_nodes < 2U || edges_.empty()) {
      res.converged = true;
      return res;
    }

    const std::size_t dim = n_nodes * 6U;
    std::vector<double> H(dim * dim, 0.0);
    std::vector<double> b(dim, 0.0);
    std::vector<double> dx(dim, 0.0);

    const auto eval_cost = [&](const std::vector<Pose>& cand_nodes) {
      double cost = 0.0;
      std::array<double, 6> e{};
      std::array<std::array<double, 6>, 6> Ji{}, Jj{};
      for (const auto& edge : edges_) {
        compute_se3_edge_error_and_jacobians(
            cand_nodes[edge.from], cand_nodes[edge.to], edge.measurement, e, Ji,
            Jj);
        double sq = 0.0;
        for (std::size_t k = 0; k < 6; ++k) {
          sq += edge.info_diag[k] * e[k] * e[k];
        }
        if (edge.is_loop && huber_delta_loop > 0.0) {
          const double r = std::sqrt(sq);
          if (r <= huber_delta_loop) {
            cost += 0.5 * sq;
          } else {
            cost += huber_delta_loop * (r - 0.5 * huber_delta_loop);
          }
        } else {
          cost += 0.5 * sq;
        }
      }
      return cost;
    };

    res.initial_cost = eval_cost(nodes_);
    double current_cost = res.initial_cost;
    double lambda = 1.0e-4;

    for (std::size_t iter = 0; iter < max_iterations; ++iter) {
      std::fill(H.begin(), H.end(), 0.0);
      std::fill(b.begin(), b.end(), 0.0);

      // Anchor node 0 (gauge freedom)
      for (std::size_t k = 0; k < 6; ++k) {
        H[k * dim + k] += 1.0e8;
      }

      std::array<double, 6> e{};
      std::array<std::array<double, 6>, 6> Ji{}, Jj{};
      for (const auto& edge : edges_) {
        compute_se3_edge_error_and_jacobians(
            nodes_[edge.from], nodes_[edge.to], edge.measurement, e, Ji, Jj);
        double sq = 0.0;
        for (std::size_t k = 0; k < 6; ++k) {
          sq += edge.info_diag[k] * e[k] * e[k];
        }
        double rob_w = 1.0;
        if (edge.is_loop && huber_delta_loop > 0.0) {
          const double r = std::sqrt(sq);
          if (r > huber_delta_loop) {
            rob_w = huber_delta_loop / r;
          }
        }
        const std::size_t bi = edge.from * 6U;
        const std::size_t bj = edge.to * 6U;
        for (std::size_t r = 0; r < 6; ++r) {
          double wi_e = 0.0;
          double wj_e = 0.0;
          for (std::size_t m = 0; m < 6; ++m) {
            const double wm = rob_w * edge.info_diag[m];
            wi_e += Ji[m][r] * wm * e[m];
            wj_e += Jj[m][r] * wm * e[m];
          }
          b[bi + r] -= wi_e;
          b[bj + r] -= wj_e;
          for (std::size_t c = 0; c < 6; ++c) {
            double hii = 0.0, hjj = 0.0, hij = 0.0;
            for (std::size_t m = 0; m < 6; ++m) {
              const double wm = rob_w * edge.info_diag[m];
              hii += Ji[m][r] * wm * Ji[m][c];
              hjj += Jj[m][r] * wm * Jj[m][c];
              hij += Ji[m][r] * wm * Jj[m][c];
            }
            H[(bi + r) * dim + (bi + c)] += hii;
            H[(bj + r) * dim + (bj + c)] += hjj;
            H[(bi + r) * dim + (bj + c)] += hij;
            H[(bj + c) * dim + (bi + r)] += hij;
          }
        }
      }

      bool step_accepted = false;
      for (int attempt = 0; attempt < 8; ++attempt) {
        std::vector<double> Hd = H;
        for (std::size_t k = 0; k < dim; ++k) {
          Hd[k * dim + k] += lambda * std::max(Hd[k * dim + k], 1.0);
        }
        if (!solve_cholesky(Hd, b, dim, dx)) {
          lambda *= 10.0;
          continue;
        }
        std::vector<Pose> cand = nodes_;
        double step_norm_sq = 0.0;
        for (std::size_t i = 0; i < n_nodes; ++i) {
          std::array<double, 6> dxi{};
          for (std::size_t k = 0; k < 6; ++k) {
            dxi[k] = dx[i * 6U + k];
            step_norm_sq += dxi[k] * dxi[k];
          }
          cand[i] = pose_retract(nodes_[i], dxi);
        }
        const double cand_cost = eval_cost(cand);
        if (cand_cost <= current_cost + 1.0e-12) {
          nodes_ = std::move(cand);
          const double cost_drop = current_cost - cand_cost;
          current_cost = cand_cost;
          lambda = std::max(lambda * 0.3, 1.0e-9);
          step_accepted = true;
          res.iterations = iter + 1U;
          if (std::sqrt(step_norm_sq) < 1.0e-8 ||
              (cost_drop >= 0.0 && cost_drop < 1.0e-10 * std::max(1.0, current_cost))) {
            res.converged = true;
            res.final_cost = current_cost;
            return res;
          }
          break;
        }
        lambda = std::min(lambda * 10.0, 1.0e9);
      }
      if (!step_accepted) {
        res.final_cost = current_cost;
        return res;
      }
    }
    res.final_cost = current_cost;
    return res;
  }

 private:
  static bool solve_cholesky(std::vector<double>& A,
                             const std::vector<double>& b, std::size_t n,
                             std::vector<double>& x) {
    // In-place lower-triangular Cholesky A = L * L^T
    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = 0; j <= i; ++j) {
        double sum = A[i * n + j];
        const double* row_i = &A[i * n];
        const double* row_j = &A[j * n];
        for (std::size_t k = 0; k < j; ++k) {
          sum -= row_i[k] * row_j[k];
        }
        if (i == j) {
          if (sum <= 1.0e-15 || !std::isfinite(sum)) return false;
          A[i * n + i] = std::sqrt(sum);
        } else {
          A[i * n + j] = sum / A[j * n + j];
        }
      }
    }
    // Forward substitution L y = b
    x.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
      double sum = b[i];
      const double* row_i = &A[i * n];
      for (std::size_t k = 0; k < i; ++k) {
        sum -= row_i[k] * x[k];
      }
      x[i] = sum / A[i * n + i];
    }
    // Backward substitution L^T x = y
    for (std::size_t i = n; i-- > 0;) {
      double sum = x[i];
      for (std::size_t k = i + 1; k < n; ++k) {
        sum -= A[k * n + i] * x[k];
      }
      x[i] = sum / A[i * n + i];
    }
    return true;
  }

  std::vector<Pose> nodes_;
  std::vector<PoseGraphEdge> edges_;
};

}  // namespace k3_lio
