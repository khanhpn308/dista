#include "dista/swf/swf_backend.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>

#include "dista/swf/swf_factors.hpp"
#include "dista/vio/so3.hpp"

namespace dista::swf {

namespace {

constexpr int kMaxWinFrames = kMaxSwfWindow + 1;
// Transient W+1 window dimension used during SolveLm/MarginalizeOld before shrinking to W.
constexpr int kMaxSwfSolveDim = kKeyframeStateDim * kMaxWinFrames + kGlobalStateDim;
constexpr std::size_t kMaxImuLinks = static_cast<std::size_t>(kMaxWinFrames);
constexpr std::size_t kMaxAcousticLinks = static_cast<std::size_t>(kMaxWinFrames);
constexpr std::size_t kMaxVisualLinks =
    static_cast<std::size_t>(kMaxWinFrames) * kMaxVisualObsPerKf;

using SolveMaxMat = Eigen::MatrixXd;
using SolveMaxVec = Eigen::VectorXd;

constexpr double kEigenPinvRelFloor = 1.0e-14;
constexpr double kEigenRelNoiseFloor = 1.0e-13;
constexpr double kEigenCondThreshold = 1.0e12;
constexpr double kCovVarMinClamp = 1.0e-10;
constexpr double kMinInnovationVarS2 = 1.0e-18;
constexpr double kMinVisualInfoEval = 1.0e-18;
constexpr double kMinPredReduction = 1.0e-18;
constexpr double kLmLambdaMin = 1.0e-9;
constexpr double kLmLambdaMax = 1.0e12;
constexpr double kDefaultResetDPriorSigmaM = 0.05;
constexpr double kMinBootstrapDPriorSigmaM = 0.02;
constexpr double kDefaultFallbackPosSigmaM = 0.05;
constexpr double kDefaultFallbackRotSigmaRad = 0.05;
constexpr double kDefaultFallbackVelSigmaMps = 0.2;
constexpr double kDefaultFallbackBgSigmaRadS = 0.02;
constexpr double kDefaultFallbackBaSigmaMS2 = 0.2;
constexpr double kDefaultFallbackDSigmaM = 0.10;
constexpr double kNsToSec = 1.0e-9;

struct WindowFrame {
  std::int64_t frame_id = 0;
  std::int64_t timestamp_boottime_ns = 0;
  bool is_keyframe = true;
  vio::PoseState state{};
  Eigen::Vector3d gyro_at_kf_rad_s = Eigen::Vector3d::Zero();
};

struct ImuLink {
  std::int64_t frame_i_id = 0;
  std::int64_t frame_j_id = 0;
  vio::ImuPreintegrationResult preint{};
};

struct VisualLink {
  std::int64_t frame_i_id = 0;
  std::int64_t frame_j_id = 0;
  VisualObservation obs{};
};

struct AcousticLink {
  std::int64_t frame_k_id = 0;
  AcousticPacket packet{};
  double dt_ak_s = 0.0;
  Eigen::Vector3d gyro_meas_rad_s = Eigen::Vector3d::Zero();
  AcousticCandidate candidate{};
  double variance_s2 = 0.0;
};

struct FejEntry {
  std::int64_t frame_id = 0;
  vio::PoseState state{};
};

struct SystemBuffer {
  SolveMaxMat hessian{kMaxSwfSolveDim, kMaxSwfSolveDim};
  SolveMaxVec gradient{kMaxSwfSolveDim};
  double cost = 0.0;
  double chi2_dof = 0.0;
  int visual_inliers = 0;
  int acoustic_accepted = 0;
  int dim = 0;
};

struct WindowStateBuf {
  std::array<vio::PoseState, kMaxWinFrames> states{};
  PlaneState plane{};
  double dt_clock_s = 0.0;
};

struct LinAlgScratch {
  SolveMaxMat sym{kMaxSwfSolveDim, kMaxSwfSolveDim};
  SolveMaxMat tmp_a{kMaxSwfSolveDim, kMaxSwfSolveDim};
  SolveMaxMat tmp_b{kMaxSwfSolveDim, kMaxSwfSolveDim};
  SolveMaxMat eig_vecs{kMaxSwfSolveDim, kMaxSwfSolveDim};
  SolveMaxVec vec_a{kMaxSwfSolveDim};
  SolveMaxVec vec_b{kMaxSwfSolveDim};
  SolveMaxVec eig_vals{kMaxSwfSolveDim};
  SolveMaxVec eig_sub{kMaxSwfSolveDim};
  Eigen::LDLT<Eigen::MatrixXd> ldlt_m15{kKeyframeStateDim};
  std::array<Eigen::LDLT<Eigen::MatrixXd>, kMaxWinFrames + 1> ldlt_by_win{};
  std::array<bool, kMaxWinFrames + 1> ldlt_ready{};
  Eigen::LDLT<Eigen::MatrixXd> ldlt_dyn{};

  void InitLdltPool(int max_win) {
    ldlt_m15.compute(Eigen::MatrixXd::Identity(kKeyframeStateDim, kKeyframeStateDim));
    ldlt_ready.fill(false);
    const int capped = std::min(max_win, kMaxWinFrames);
    for (int w = 1; w <= capped; ++w) {
      const int dim = kKeyframeStateDim * w + kGlobalStateDim;
      ldlt_by_win[static_cast<std::size_t>(w)].compute(Eigen::MatrixXd::Identity(dim, dim));
      ldlt_ready[static_cast<std::size_t>(w)] = true;
    }
  }

  Eigen::LDLT<Eigen::MatrixXd>& LdltForDim(int n) {
    if (n == kKeyframeStateDim) {
      return ldlt_m15;
    }
    if (n > kGlobalStateDim && (n - kGlobalStateDim) % kKeyframeStateDim == 0) {
      const int w = (n - kGlobalStateDim) / kKeyframeStateDim;
      if (w >= 1 && w <= kMaxWinFrames && ldlt_ready[static_cast<std::size_t>(w)]) {
        return ldlt_by_win[static_cast<std::size_t>(w)];
      }
    }
    return ldlt_dyn;
  }
};

// Self-contained symmetric eigendecomposition (Householder tred2 + implicit-shift QL tql2)
// sorted in ascending eigenvalue order. Strictly zero heap allocation and < 1 KB stack.
// Writes eigenvectors into sc->eig_vecs.topLeftCorner(n, n) (columns) and eigenvalues into
// sc->eig_vals.head(n).
bool SymEigAscendingInPlace(const SolveMaxMat& mat, int n, LinAlgScratch* sc) {
  if (n <= 0 || n > kMaxSwfSolveDim || sc == nullptr) {
    return false;
  }
  auto& z = sc->eig_vecs;
  auto& d = sc->eig_vals;
  auto& e = sc->eig_sub;

  for (int j = 0; j < n; ++j) {
    z(j, j) = mat(j, j);
    for (int i = j + 1; i < n; ++i) {
      const double avg = 0.5 * (mat(i, j) + mat(j, i));
      z(i, j) = avg;
      z(j, i) = avg;
    }
  }
  if (n == 1) {
    d(0) = z(0, 0);
    e(0) = 0.0;
    z(0, 0) = 1.0;
    return std::isfinite(d(0));
  }

  // 1. Householder reduction to tridiagonal form (tred2).
  for (int j = 0; j < n; ++j) {
    d(j) = z(n - 1, j);
  }
  for (int i = n - 1; i > 0; --i) {
    double scale = 0.0;
    double h = 0.0;
    for (int k = 0; k < i; ++k) {
      scale += std::fabs(d(k));
    }
    if (scale == 0.0) {
      e(i) = d(i - 1);
      for (int j = 0; j < i; ++j) {
        d(j) = z(i - 1, j);
        z(i, j) = 0.0;
        z(j, i) = 0.0;
      }
    } else {
      for (int k = 0; k < i; ++k) {
        d(k) /= scale;
        h += d(k) * d(k);
      }
      double f = d(i - 1);
      double g = std::sqrt(h);
      if (f > 0.0) {
        g = -g;
      }
      e(i) = scale * g;
      h -= f * g;
      d(i - 1) = f - g;
      for (int j = 0; j < i; ++j) {
        e(j) = 0.0;
      }
      for (int j = 0; j < i; ++j) {
        f = d(j);
        z(j, i) = f;
        g = e(j) + z(j, j) * f;
        for (int k = j + 1; k < i; ++k) {
          g += z(k, j) * d(k);
          e(k) += z(k, j) * f;
        }
        e(j) = g;
      }
      f = 0.0;
      for (int j = 0; j < i; ++j) {
        e(j) /= h;
        f += e(j) * d(j);
      }
      const double hh = f / (h + h);
      for (int j = 0; j < i; ++j) {
        e(j) -= hh * d(j);
      }
      for (int j = 0; j < i; ++j) {
        f = d(j);
        g = e(j);
        for (int k = j; k < i; ++k) {
          z(k, j) -= (f * e(k) + g * d(k));
        }
        d(j) = z(i - 1, j);
        z(i, j) = 0.0;
      }
    }
    d(i) = h;
  }
  for (int i = 0; i < n - 1; ++i) {
    z(n - 1, i) = z(i, i);
    z(i, i) = 1.0;
    const double h = d(i + 1);
    if (h != 0.0) {
      for (int k = 0; k <= i; ++k) {
        d(k) = z(k, i + 1) / h;
      }
      for (int j = 0; j <= i; ++j) {
        double g = 0.0;
        for (int k = 0; k <= i; ++k) {
          g += z(k, i + 1) * z(k, j);
        }
        for (int k = 0; k <= i; ++k) {
          z(k, j) -= g * d(k);
        }
      }
    }
    for (int k = 0; k <= i; ++k) {
      z(k, i + 1) = 0.0;
    }
  }
  for (int j = 0; j < n; ++j) {
    d(j) = z(n - 1, j);
    z(n - 1, j) = 0.0;
  }
  z(n - 1, n - 1) = 1.0;
  e(0) = 0.0;

  // 2. Implicit-shift symmetric tridiagonal QL algorithm (tql2).
  for (int i = 1; i < n; ++i) {
    e(i - 1) = e(i);
  }
  e(n - 1) = 0.0;

  double f = 0.0;
  double tst1 = 0.0;
  const double eps = std::numeric_limits<double>::epsilon();
  constexpr int kMaxQlIters = 60;

  for (int l = 0; l < n; ++l) {
    tst1 = std::max(tst1, std::fabs(d(l)) + std::fabs(e(l)));
    int m = l;
    while (m < n) {
      if (std::fabs(e(m)) <= eps * tst1) {
        break;
      }
      ++m;
    }
    if (m > l) {
      int iter = 0;
      do {
        if (++iter > kMaxQlIters) {
          return false;
        }
        double g = d(l);
        double p = (d(l + 1) - g) / (2.0 * e(l));
        double r = std::hypot(p, 1.0);
        if (p < 0.0) {
          r = -r;
        }
        d(l) = e(l) / (p + r);
        d(l + 1) = e(l) * (p + r);
        const double dl1 = d(l + 1);
        double h = g - d(l);
        for (int i = l + 2; i < n; ++i) {
          d(i) -= h;
        }
        f += h;

        p = d(m);
        double c = 1.0;
        double c2 = c;
        double c3 = c;
        const double el1 = e(l + 1);
        double s = 0.0;
        double s2 = 0.0;
        for (int i = m - 1; i >= l; --i) {
          c3 = c2;
          c2 = c;
          s2 = s;
          g = c * e(i);
          h = c * p;
          r = std::hypot(p, e(i));
          e(i + 1) = s * r;
          s = e(i) / r;
          c = p / r;
          p = c * d(i) - s * g;
          d(i + 1) = h + s * (c * g + s * d(i));
          for (int k = 0; k < n; ++k) {
            h = z(k, i + 1);
            z(k, i + 1) = s * z(k, i) + c * h;
            z(k, i) = c * z(k, i) - s * h;
          }
        }
        p = -s * s2 * c3 * el1 * e(l) / dl1;
        e(l) = s * p;
        d(l) = c * p;
      } while (std::fabs(e(l)) > eps * tst1);
    }
    d(l) += f;
    e(l) = 0.0;
  }

  // 3. Sort eigenvalues ascending (selection sort keeps eigenvectors paired).
  for (int i = 0; i < n - 1; ++i) {
    int k_min = i;
    double p_min = d(i);
    for (int j = i + 1; j < n; ++j) {
      if (d(j) < p_min) {
        k_min = j;
        p_min = d(j);
      }
    }
    if (k_min != i) {
      d(k_min) = d(i);
      d(i) = p_min;
      for (int r = 0; r < n; ++r) {
        std::swap(z(r, i), z(r, k_min));
      }
    }
  }

  return d.head(n).allFinite() && z.topLeftCorner(n, n).allFinite();
}

void SymmetrizeInPlace(SwfMaxMat* mat, int n) {
  for (int j = 0; j < n; ++j) {
    for (int i = j + 1; i < n; ++i) {
      const double avg = 0.5 * ((*mat)(i, j) + (*mat)(j, i));
      (*mat)(i, j) = avg;
      (*mat)(j, i) = avg;
    }
  }
}

void SymmetrizeSolveInPlace(SolveMaxMat* mat, int n) {
  for (int j = 0; j < n; ++j) {
    for (int i = j + 1; i < n; ++i) {
      const double avg = 0.5 * ((*mat)(i, j) + (*mat)(j, i));
      (*mat)(i, j) = avg;
      (*mat)(j, i) = avg;
    }
  }
}

void SymmetrizeFromRef(const Eigen::Ref<const Eigen::MatrixXd>& src, SolveMaxMat* dst, int n) {
  for (int j = 0; j < n; ++j) {
    (*dst)(j, j) = src(j, j);
    for (int i = j + 1; i < n; ++i) {
      const double avg = 0.5 * (src(i, j) + src(j, i));
      (*dst)(i, j) = avg;
      (*dst)(j, i) = avg;
    }
  }
}

bool SafeSymSolveVecInPlace(const SolveMaxMat& mat, int n, const SolveMaxVec& rhs, double svd_eps,
                            LinAlgScratch* sc, SolveMaxVec* out) {
  if (n <= 0 || n > kMaxSwfSolveDim) {
    return false;
  }
  for (int j = 0; j < n; ++j) {
    sc->sym(j, j) = mat(j, j);
    for (int i = j + 1; i < n; ++i) {
      const double avg = 0.5 * (mat(i, j) + mat(j, i));
      sc->sym(i, j) = avg;
      sc->sym(j, i) = avg;
    }
  }

  // Fast path: pre-allocated Eigen::LDLT for well-conditioned SPD systems (zero heap alloc).
  Eigen::LDLT<Eigen::MatrixXd>& ldlt = sc->LdltForDim(n);
  ldlt.compute(sc->sym.topLeftCorner(n, n));
  if (ldlt.info() == Eigen::Success) {
    const auto d_vec = ldlt.vectorD();
    const double min_d = d_vec.minCoeff();
    const double max_d = d_vec.maxCoeff();
    const double tol_d = std::max(
        {svd_eps * 1.0e-4, kEigenPinvRelFloor, std::max(0.0, max_d) * kEigenRelNoiseFloor});
    if (std::isfinite(min_d) && std::isfinite(max_d) && min_d > tol_d &&
        max_d / min_d < kEigenCondThreshold) {
      out->head(n) = rhs.head(n);
      auto sol_head = out->head(n);
      ldlt.solveInPlace(sol_head);
      if (out->head(n).allFinite()) {
        return true;
      }
    }
  }

  // Robust fallback: zero-alloc symmetric eigendecomposition pseudoinverse.
  if (!SymEigAscendingInPlace(sc->sym, n, sc)) {
    return false;
  }
  const auto evals = sc->eig_vals.head(n);
  const auto evecs = sc->eig_vecs.topLeftCorner(n, n);
  const double max_eval = evals(n - 1);
  const double tol = std::max(
      {svd_eps * 1.0e-4, kEigenPinvRelFloor, std::max(0.0, max_eval) * kEigenRelNoiseFloor});

  int first_keep = 0;
  while (first_keep < n && evals(first_keep) <= tol) {
    ++first_keep;
  }
  if (first_keep >= n) {
    out->head(n).setZero();
    return true;
  }

  sc->vec_a.head(n).noalias() = evecs.transpose() * rhs.head(n);
  for (int i = 0; i < first_keep; ++i) {
    sc->vec_a(i) = 0.0;
  }
  for (int i = first_keep; i < n; ++i) {
    sc->vec_a(i) *= (1.0 / evals(i));
  }
  out->head(n).noalias() = evecs * sc->vec_a.head(n);
  return out->head(n).allFinite();
}

bool SafeSymInvInPlace(const SolveMaxMat& mat, int n, double min_eval, LinAlgScratch* sc,
                       SolveMaxMat* out) {
  if (n <= 0 || n > kMaxSwfSolveDim) {
    return false;
  }
  if (!SymEigAscendingInPlace(mat, n, sc)) {
    return false;
  }
  const auto evals = sc->eig_vals.head(n);
  const auto evecs = sc->eig_vecs.topLeftCorner(n, n);

  const double max_eval = evals(n - 1);
  const double eff_min = std::max(min_eval, std::max(0.0, max_eval) * kEigenRelNoiseFloor);
  int first_keep = 0;
  while (first_keep < n && evals(first_keep) <= eff_min) {
    ++first_keep;
  }
  if (first_keep >= n) {
    out->topLeftCorner(n, n).setZero();
    return true;
  }

  const int num_keep = n - first_keep;
  for (int k = 0; k < num_keep; ++k) {
    const int idx = first_keep + k;
    sc->tmp_a.col(k).head(n) = evecs.col(idx) * (1.0 / evals(idx));
  }
  out->topLeftCorner(n, n).noalias() =
      sc->tmp_a.topLeftCorner(n, num_keep) * evecs.rightCols(num_keep).transpose();
  SymmetrizeSolveInPlace(out, n);
  return out->topLeftCorner(n, n).allFinite();
}

bool SafeInfoFromCov2x2(const Eigen::Matrix2d& cov, double min_eval, Eigen::Matrix2d* out) {
  const double a = cov(0, 0);
  const double b = 0.5 * (cov(0, 1) + cov(1, 0));
  const double d = cov(1, 1);
  const double det = a * d - b * b;
  if (a > min_eval && d > min_eval && det > min_eval * std::max({a, d, min_eval})) {
    const double inv_det = 1.0 / det;
    (*out)(0, 0) = d * inv_det;
    (*out)(0, 1) = -b * inv_det;
    (*out)(1, 0) = -b * inv_det;
    (*out)(1, 1) = a * inv_det;
    return out->allFinite();
  }
  Eigen::Matrix2d sym;
  sym << a, b, b, d;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(sym);
  if (eig.info() != Eigen::Success) {
    out->setZero();
    return false;
  }
  out->setZero();
  const auto& evals = eig.eigenvalues();
  const auto& evecs = eig.eigenvectors();
  bool any_keep = false;
  for (int i = 0; i < 2; ++i) {
    if (evals(i) > min_eval) {
      out->noalias() += (1.0 / evals(i)) * (evecs.col(i) * evecs.col(i).transpose());
      any_keep = true;
    }
  }
  const double off = 0.5 * ((*out)(0, 1) + (*out)(1, 0));
  (*out)(0, 1) = off;
  (*out)(1, 0) = off;
  return any_keep && out->allFinite();
}

bool SafeInfoFromCov15x15(const Eigen::Matrix<double, 15, 15>& cov,
                          Eigen::Matrix<double, 15, 15>* out) {
  Eigen::Matrix<double, 15, 15> sym = cov;
  for (int j = 0; j < 15; ++j) {
    for (int i = j + 1; i < 15; ++i) {
      const double avg = 0.5 * (sym(i, j) + sym(j, i));
      sym(i, j) = avg;
      sym(j, i) = avg;
    }
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 15, 15>> eig(sym);
  if (eig.info() != Eigen::Success) {
    out->setZero();
    return false;
  }
  const auto& evals = eig.eigenvalues();
  const auto& evecs = eig.eigenvectors();
  out->setZero();
  bool any_keep = false;
  for (int i = 0; i < 15; ++i) {
    if (evals(i) > kEigenPinvRelFloor) {
      out->noalias() += (1.0 / evals(i)) * (evecs.col(i) * evecs.col(i).transpose());
      any_keep = true;
    }
  }
  for (int j = 0; j < 15; ++j) {
    for (int i = j + 1; i < 15; ++i) {
      const double avg = 0.5 * ((*out)(i, j) + (*out)(j, i));
      (*out)(i, j) = avg;
      (*out)(j, i) = avg;
    }
  }
  return any_keep && out->allFinite();
}

Eigen::Matrix<double, kKeyframeStateDim, 1> StateBoxminus(const vio::PoseState& state_hat,
                                                          const vio::PoseState& state_bar) {
  Eigen::Matrix<double, kKeyframeStateDim, 1> dx;
  dx.segment<3>(0) = vio::LogSo3(state_bar.rotation_wb.transpose() * state_hat.rotation_wb);
  dx.segment<3>(3) = state_hat.position_w_m - state_bar.position_w_m;
  dx.segment<3>(6) = state_hat.velocity_w_m_s - state_bar.velocity_w_m_s;
  dx.segment<3>(9) = state_hat.gyro_bias_rad_s - state_bar.gyro_bias_rad_s;
  dx.segment<3>(12) = state_hat.acc_bias_m_s2 - state_bar.acc_bias_m_s2;
  return dx;
}

vio::PoseState StateBoxplus(const vio::PoseState& state,
                            const Eigen::Matrix<double, kKeyframeStateDim, 1>& dx) {
  vio::PoseState out;
  out.rotation_wb = state.rotation_wb * vio::ExpSo3(dx.segment<3>(0));
  out.position_w_m = state.position_w_m + dx.segment<3>(3);
  out.velocity_w_m_s = state.velocity_w_m_s + dx.segment<3>(6);
  out.gyro_bias_rad_s = state.gyro_bias_rad_s + dx.segment<3>(9);
  out.acc_bias_m_s2 = state.acc_bias_m_s2 + dx.segment<3>(12);
  return out;
}

bool MarginalizeSchurFejCore(const SolveMaxMat& lam_sym, const SolveMaxVec& g_full, int dim,
                             int m_dim, double svd_eps, LinAlgScratch* sc, SchurFejOutput* out) {
  if (out == nullptr || sc == nullptr || dim <= 0 || dim > kMaxSwfSolveDim || m_dim < 0 ||
      m_dim >= dim || !std::isfinite(svd_eps) || svd_eps <= 0.0) {
    return false;
  }

  const int r_dim = dim - m_dim;
  if (r_dim > kMaxSwfDim) {
    return false;
  }
  SwfMaxMat& lambda_p = out->lambda_p_trunc;
  SolveMaxVec& g_p = sc->vec_b;

  if (m_dim == 0) {
    lambda_p.topLeftCorner(r_dim, r_dim) = lam_sym.topLeftCorner(r_dim, r_dim);
    g_p.head(r_dim) = g_full.head(r_dim);
  } else {
    if (m_dim > kMaxSwfDim) {
      return false;
    }
    sc->tmp_b.topLeftCorner(m_dim, r_dim) = lam_sym.block(0, m_dim, m_dim, r_dim);

    for (int j = 0; j < m_dim; ++j) {
      sc->sym(j, j) = lam_sym(j, j);
      for (int i = j + 1; i < m_dim; ++i) {
        const double avg = 0.5 * (lam_sym(i, j) + lam_sym(j, i));
        sc->sym(i, j) = avg;
        sc->sym(j, i) = avg;
      }
    }
    bool used_ldlt = false;
    Eigen::LDLT<Eigen::MatrixXd>& ldlt = sc->LdltForDim(m_dim);
    ldlt.compute(sc->sym.topLeftCorner(m_dim, m_dim));
    if (ldlt.info() == Eigen::Success) {
      const auto d_m = ldlt.vectorD();
      const double min_dm = d_m.minCoeff();
      const double max_dm = d_m.maxCoeff();
      const double tol_dm = std::max(
          {svd_eps * 1.0e-4, kEigenPinvRelFloor, std::max(0.0, max_dm) * kEigenRelNoiseFloor});
      if (std::isfinite(min_dm) && std::isfinite(max_dm) && min_dm > tol_dm &&
          max_dm / min_dm < kEigenCondThreshold) {
        out->h_p.topLeftCorner(m_dim, r_dim) = sc->tmp_b.topLeftCorner(m_dim, r_dim);
        auto h_blk = out->h_p.topLeftCorner(m_dim, r_dim);
        ldlt.solveInPlace(h_blk);
        out->r_p0.head(m_dim) = g_full.head(m_dim);
        auto r_blk = out->r_p0.head(m_dim);
        ldlt.solveInPlace(r_blk);
        used_ldlt =
            out->h_p.topLeftCorner(m_dim, r_dim).allFinite() && out->r_p0.head(m_dim).allFinite();
      }
    }
    if (!used_ldlt) {
      if (!SymEigAscendingInPlace(sc->sym, m_dim, sc)) {
        return false;
      }
      const auto evals_m = sc->eig_vals.head(m_dim);
      const auto evecs_m = sc->eig_vecs.topLeftCorner(m_dim, m_dim);
      const double max_eval_m = evals_m(m_dim - 1);
      const double tol = std::max(
          {svd_eps * 1.0e-4, kEigenPinvRelFloor, std::max(0.0, max_eval_m) * kEigenRelNoiseFloor});
      int first_keep_m = 0;
      while (first_keep_m < m_dim && evals_m(first_keep_m) <= tol) {
        ++first_keep_m;
      }
      if (first_keep_m >= m_dim) {
        out->h_p.topLeftCorner(m_dim, r_dim).setZero();
        out->r_p0.head(m_dim).setZero();
      } else {
        sc->tmp_a.topLeftCorner(m_dim, r_dim).noalias() =
            evecs_m.transpose() * sc->tmp_b.topLeftCorner(m_dim, r_dim);
        sc->vec_a.head(m_dim).noalias() = evecs_m.transpose() * g_full.head(m_dim);
        for (int i = 0; i < first_keep_m; ++i) {
          sc->tmp_a.row(i).head(r_dim).setZero();
          sc->vec_a(i) = 0.0;
        }
        for (int i = first_keep_m; i < m_dim; ++i) {
          const double inv_e = 1.0 / evals_m(i);
          sc->tmp_a.row(i).head(r_dim) *= inv_e;
          sc->vec_a(i) *= inv_e;
        }
        out->h_p.topLeftCorner(m_dim, r_dim).noalias() =
            evecs_m * sc->tmp_a.topLeftCorner(m_dim, r_dim);
        out->r_p0.head(m_dim).noalias() = evecs_m * sc->vec_a.head(m_dim);
      }
      if (!out->h_p.topLeftCorner(m_dim, r_dim).allFinite() || !out->r_p0.head(m_dim).allFinite()) {
        return false;
      }
    }

    lambda_p.topLeftCorner(r_dim, r_dim) = lam_sym.block(m_dim, m_dim, r_dim, r_dim);
    lambda_p.topLeftCorner(r_dim, r_dim).noalias() -=
        sc->tmp_b.topLeftCorner(m_dim, r_dim).transpose() * out->h_p.topLeftCorner(m_dim, r_dim);
    SymmetrizeInPlace(&lambda_p, r_dim);

    g_p.head(r_dim) = g_full.segment(m_dim, r_dim);
    g_p.head(r_dim).noalias() -=
        sc->tmp_b.topLeftCorner(m_dim, r_dim).transpose() * out->r_p0.head(m_dim);
  }

  if (!SymEigAscendingInPlace(lambda_p, r_dim, sc)) {
    return false;
  }
  const auto evals = sc->eig_vals.head(r_dim);
  const auto evecs = sc->eig_vecs.topLeftCorner(r_dim, r_dim);

  out->eigenvalues.head(r_dim) = evals;

  const double max_eval_p = evals(r_dim - 1);
  const double eff_eps = std::max(svd_eps, std::max(0.0, max_eval_p) * kEigenRelNoiseFloor);
  int first_keep = 0;
  while (first_keep < r_dim && evals(first_keep) < eff_eps) {
    ++first_keep;
  }
  const int num_kept = r_dim - first_keep;
  out->num_zeroed = first_keep;
  out->r_dim = r_dim;
  out->num_kept = num_kept;

  if (num_kept > 0) {
    for (int k = 0; k < num_kept; ++k) {
      const int idx = first_keep + k;
      const double sqrt_e = std::sqrt(evals(idx));
      out->h_p.row(k).head(r_dim) = sqrt_e * evecs.col(idx).transpose();
      out->r_p0(k) = evecs.col(idx).dot(g_p.head(r_dim)) / sqrt_e;
    }
    out->lambda_p_trunc.topLeftCorner(r_dim, r_dim).noalias() =
        out->h_p.topLeftCorner(num_kept, r_dim).transpose() *
        out->h_p.topLeftCorner(num_kept, r_dim);
    SymmetrizeInPlace(&out->lambda_p_trunc, r_dim);
    out->g_p_trunc.head(r_dim).noalias() =
        out->h_p.topLeftCorner(num_kept, r_dim).transpose() * out->r_p0.head(num_kept);
  } else {
    out->lambda_p_trunc.topLeftCorner(r_dim, r_dim).setZero();
    out->g_p_trunc.head(r_dim).setZero();
  }

  out->valid = out->lambda_p_trunc.topLeftCorner(r_dim, r_dim).allFinite() &&
               out->g_p_trunc.head(r_dim).allFinite();
  return out->valid;
}

void PropagateCovImu(const Eigen::Matrix<double, kEskfDim, kEskfDim>& p_prev_19,
                     const vio::PoseState& state_i, const vio::ImuPreintegrationResult& preint,
                     Eigen::Matrix<double, kEskfDim, kEskfDim>* out_cov) {
  const Eigen::Matrix3d& r_i = state_i.rotation_wb;
  const double dt = preint.dt_ij_s;
  const Eigen::Vector3d dbg = state_i.gyro_bias_rad_s - preint.bg_bar_rad_s;
  const Eigen::Vector3d dba = state_i.acc_bias_m_s2 - preint.ba_bar_m_s2;

  const Eigen::Vector3d dp_corr = preint.delta_p_m + preint.j_p_bg * dbg + preint.j_p_ba * dba;
  const Eigen::Vector3d dv_corr = preint.delta_v_m_s + preint.j_v_bg * dbg + preint.j_v_ba * dba;
  const Eigen::Matrix3d dr_corr = preint.delta_r * vio::ExpSo3(preint.j_r_bg * dbg);

  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, kEskfDim, kEskfDim> f_mat =
      Eigen::Matrix<double, kEskfDim, kEskfDim>::Identity();
  f_mat.block<3, 3>(0, 0) = dr_corr.transpose();
  f_mat.block<3, 3>(0, 9) = preint.j_r_bg;
  f_mat.block<3, 3>(3, 0) = -r_i * vio::Skew(dp_corr);
  f_mat.block<3, 3>(3, 6) = dt * eye3;
  f_mat.block<3, 3>(3, 9) = r_i * preint.j_p_bg;
  f_mat.block<3, 3>(3, 12) = r_i * preint.j_p_ba;
  f_mat.block<3, 3>(6, 0) = -r_i * vio::Skew(dv_corr);
  f_mat.block<3, 3>(6, 9) = r_i * preint.j_v_bg;
  f_mat.block<3, 3>(6, 12) = r_i * preint.j_v_ba;

  Eigen::Matrix<double, 15, 15> g_map = Eigen::Matrix<double, 15, 15>::Zero();
  g_map.block<3, 3>(0, 0) = eye3;
  g_map.block<3, 3>(3, 6) = r_i;
  g_map.block<3, 3>(6, 3) = r_i;
  g_map.block<3, 3>(9, 9) = eye3;
  g_map.block<3, 3>(12, 12) = eye3;

  out_cov->noalias() = f_mat * p_prev_19 * f_mat.transpose();
  out_cov->topLeftCorner<15, 15>().noalias() += g_map * preint.covariance_15x15 * g_map.transpose();
  for (int j = 0; j < kEskfDim; ++j) {
    for (int i = j + 1; i < kEskfDim; ++i) {
      const double avg = 0.5 * ((*out_cov)(i, j) + (*out_cov)(j, i));
      (*out_cov)(i, j) = avg;
      (*out_cov)(j, i) = avg;
    }
  }
}

bool SelectBestSonarCandidate(const AcousticPacket* packet, const SwfConfig& cfg,
                              AcousticCandidate* out_cand, double* out_c_mps, double* out_var_s2) {
  if (packet == nullptr || !packet->IsValid() || !packet->is_unclipped ||
      packet->num_candidates == 0U) {
    return false;
  }
  const double t_eff = (!packet->has_temperature || !std::isfinite(packet->temperature_c))
                           ? cfg.temp_default_c
                           : packet->temperature_c;
  const double c_mps = SpeedOfSoundMps(t_eff);
  if (!std::isfinite(c_mps) || c_mps <= 0.0) {
    return false;
  }

  bool found = false;
  AcousticCandidate best_cand{};
  double best_var = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0U; i < packet->num_candidates; ++i) {
    const AcousticCandidate& cand = packet->candidates[i];
    const double var_s2 =
        ComputeAcousticVarianceS2(cand.tau_echo_s, cand.psr, packet->is_unclipped,
                                  packet->has_temperature, packet->temperature_c, cfg);
    if (!std::isfinite(var_s2)) {
      continue;
    }
    if (!found || cand.psr > best_cand.psr) {
      best_cand = cand;
      best_var = var_s2;
      found = true;
    }
  }
  if (!found) {
    return false;
  }
  *out_cand = best_cand;
  *out_c_mps = c_mps;
  *out_var_s2 = best_var;
  return true;
}

void RejectedGating(GatingRejectReason reason, GatingResult* out) {
  *out = GatingResult{};
  out->reject_reason = reason;
}

bool ComputeWallDistanceOutput(const vio::PoseState& state_k, const PlaneState& plane,
                               const SolveMaxMat& cov, const LinAlgScratch& sc, int k_idx,
                               int n_win, const SwfConfig& cfg, const SwfEstimate* previous,
                               double* out_d_perp_m, double* out_sigma_d_m, bool* out_valid) {
  const int off_k = kKeyframeStateDim * k_idx;
  const int off_g = kKeyframeStateDim * n_win;
  const std::array<int, 9> idx9 = {off_k,     off_k + 1, off_k + 2, off_k + 3, off_k + 4,
                                   off_k + 5, off_g,     off_g + 1, off_g + 2};
  Eigen::Matrix<double, 1, 9> j_d_perp = Eigen::Matrix<double, 1, 9>::Zero();
  if (!vio::WallDistanceAndJacobian(state_k.rotation_wb, state_k.position_w_m, cfg.p_bc_m,
                                    plane.normal_w, plane.basis_bn, plane.d_m, out_d_perp_m,
                                    &j_d_perp)) {
    return false;
  }
  Eigen::Matrix<double, 9, 9> p_sub_9;
  for (int c = 0; c < 9; ++c) {
    for (int r = 0; r < 9; ++r) {
      p_sub_9(r, c) = cov(idx9[static_cast<std::size_t>(r)], idx9[static_cast<std::size_t>(c)]);
    }
  }
  if (!vio::GaugeInvariantDistanceSigma(j_d_perp, p_sub_9, out_sigma_d_m)) {
    return false;
  }
  // SafeSymInvInPlace left the information eigensystem in scratch. Test
  // the distance Jacobian against the same discarded modes, not covariance.
  const int dim = off_g + kGlobalStateDim;
  const double threshold = std::max({cfg.fej_svd_eps, kEigenPinvRelFloor,
                                     std::max(0.0, sc.eig_vals(dim - 1)) * kEigenRelNoiseFloor});
  double null_projection_sq = 0.0;
  for (int mode = 0; mode < dim && sc.eig_vals(mode) <= threshold; ++mode) {
    double projection = 0.0;
    for (int i = 0; i < 9; ++i) {
      projection += j_d_perp(i) * sc.eig_vecs(idx9.at(static_cast<std::size_t>(i)), mode);
    }
    null_projection_sq += projection * projection;
  }
  *out_valid = null_projection_sq <= kEigenRelNoiseFloor * j_d_perp.squaredNorm();
  if (!*out_valid && previous != nullptr) {
    *out_d_perp_m = previous->d_perp_m;
    *out_sigma_d_m = previous->sigma_d_m;
  }
  return true;
}

void StorePriorFromSchur(const SchurFejOutput& schur, const std::int64_t* lin_ids,
                         const vio::PoseState* lin_states, int num_lin_frames,
                         const PlaneState& lin_plane, double lin_dt_clock_s,
                         const Eigen::Ref<const Eigen::VectorXd>& r_p0,
                         const Eigen::Ref<const Eigen::VectorXd>& g_p, PriorFactor* dst) {
  const int r_dim = schur.r_dim;
  const int num_kept = schur.num_kept;
  dst->lambda_p.topLeftCorner(r_dim, r_dim) = schur.lambda_p_trunc.topLeftCorner(r_dim, r_dim);
  dst->g_p.head(r_dim) = g_p.head(r_dim);
  if (num_kept > 0) {
    dst->h_p.topLeftCorner(num_kept, r_dim) = schur.h_p.topLeftCorner(num_kept, r_dim);
    dst->r_p0.head(num_kept) = r_p0.head(num_kept);
  }
  dst->eigenvalues.head(r_dim) = schur.eigenvalues.head(r_dim);
  dst->num_zeroed = schur.num_zeroed;
  dst->dim = r_dim;
  dst->num_kept = num_kept;
  dst->num_lin_frames = num_lin_frames;
  for (int i = 0; i < num_lin_frames; ++i) {
    dst->lin_frame_ids[static_cast<std::size_t>(i)] = lin_ids[i];
    dst->lin_states[static_cast<std::size_t>(i)] = lin_states[i];
  }
  dst->has_lin_plane = true;
  dst->lin_plane = lin_plane;
  dst->has_lin_dt = true;
  dst->lin_dt_clock_s = lin_dt_clock_s;
  dst->includes_global = true;
  dst->valid = true;
}

bool PriorContainsFrame(const PriorFactor& prior, std::int64_t frame_id) {
  if (!prior.valid) {
    return false;
  }
  for (int i = 0; i < prior.num_lin_frames; ++i) {
    if (prior.lin_frame_ids[static_cast<std::size_t>(i)] == frame_id) {
      return true;
    }
  }
  return false;
}

}  // namespace

bool MarginalizeSchurFej(const Eigen::Ref<const Eigen::MatrixXd>& lambda_full,
                         const Eigen::Ref<const Eigen::VectorXd>& g_full, int m_dim, double svd_eps,
                         SchurFejOutput* out) {
  if (out == nullptr) {
    return false;
  }
  *out = SchurFejOutput{};
  if (lambda_full.rows() != lambda_full.cols() || lambda_full.rows() <= 0 ||
      lambda_full.rows() > kMaxSwfDim) {
    return false;
  }
  const int dim = static_cast<int>(lambda_full.rows());
  if (g_full.size() != dim || m_dim < 0 || m_dim >= dim || !std::isfinite(svd_eps) ||
      svd_eps <= 0.0 || !lambda_full.allFinite() || !g_full.allFinite()) {
    return false;
  }

  auto scratch = std::make_unique<LinAlgScratch>();
  auto lam_sym = std::make_unique<SolveMaxMat>(kMaxSwfSolveDim, kMaxSwfSolveDim);
  SymmetrizeFromRef(lambda_full, lam_sym.get(), dim);
  auto g_buf = std::make_unique<SolveMaxVec>(kMaxSwfSolveDim);
  g_buf->head(dim) = g_full;
  auto tmp = std::make_unique<SchurFejOutput>();
  tmp->lambda_p_trunc.resize(kMaxSwfDim, kMaxSwfDim);
  tmp->g_p_trunc.resize(kMaxSwfDim);
  tmp->h_p.resize(kMaxSwfDim, kMaxSwfDim);
  tmp->r_p0.resize(kMaxSwfDim);
  tmp->eigenvalues.resize(kMaxSwfDim);
  if (!MarginalizeSchurFejCore(*lam_sym, *g_buf, dim, m_dim, svd_eps, scratch.get(), tmp.get())) {
    return false;
  }
  const int r_dim = tmp->r_dim;
  const int num_kept = tmp->num_kept;
  out->lambda_p_trunc = tmp->lambda_p_trunc.topLeftCorner(r_dim, r_dim);
  out->g_p_trunc = tmp->g_p_trunc.head(r_dim);
  out->h_p = tmp->h_p.topLeftCorner(num_kept, r_dim);
  out->r_p0 = tmp->r_p0.head(num_kept);
  out->eigenvalues = tmp->eigenvalues.head(r_dim);
  out->num_zeroed = tmp->num_zeroed;
  out->r_dim = r_dim;
  out->num_kept = num_kept;
  out->valid = tmp->valid;
  return true;
}

bool BuildGaugeNullspace(const vio::PoseState* states, int num_states, const PlaneState& plane,
                         Eigen::MatrixXd* out_n) {
  if (states == nullptr || num_states <= 0 || out_n == nullptr || !plane.IsValid()) {
    return false;
  }
  const int dim = kKeyframeStateDim * num_states + kGlobalStateDim;
  const int off_g = kKeyframeStateDim * num_states;
  out_n->setZero(dim, 4);

  const Eigen::Vector3d e_z(0.0, 0.0, 1.0);
  const Eigen::Vector3d& n_w = plane.normal_w;
  const Eigen::Matrix<double, 3, 2>& b_n = plane.basis_bn;
  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();

  // Columns 0..2: global 3D translation (dp_k = e_a, dd = n^T e_a).
  for (int k = 0; k < num_states; ++k) {
    if (!states[k].IsFinite()) {
      return false;
    }
    const int off_k = kKeyframeStateDim * k;
    out_n->block<3, 3>(off_k + 3, 0) = eye3;
  }
  out_n->block<1, 3>(off_g + 2, 0) = n_w.transpose();

  // Column 3: global 1D yaw around world z-axis (left-mult Exp(eps e_z)).
  for (int k = 0; k < num_states; ++k) {
    const int off_k = kKeyframeStateDim * k;
    (*out_n).block<3, 1>(off_k, 3) = states[k].rotation_wb.transpose() * e_z;
    (*out_n).block<3, 1>(off_k + 3, 3) = e_z.cross(states[k].position_w_m);
    (*out_n).block<3, 1>(off_k + 6, 3) = e_z.cross(states[k].velocity_w_m_s);
  }
  out_n->block<2, 1>(off_g, 3) = b_n.transpose() * e_z.cross(n_w);
  return out_n->allFinite();
}

bool GateAcousticCandidates(const vio::PoseState& state_k, const PlaneState& plane,
                            double dt_clock_s,
                            const Eigen::Matrix<double, kEskfDim, kEskfDim>& p_sub,
                            const AcousticPacket& packet, double dt_ak_s,
                            const Eigen::Vector3d& gyro_meas_rad_s, bool has_prev_tau,
                            double prev_accepted_tau_s, double prev_accepted_dt_s,
                            const SwfConfig& cfg, GatingResult* out) {
  if (out == nullptr) {
    return false;
  }
  *out = GatingResult{};
  if (!state_k.IsFinite() || !plane.IsValid() || !std::isfinite(dt_clock_s) || !p_sub.allFinite() ||
      !packet.IsValid() || !std::isfinite(dt_ak_s) || !gyro_meas_rad_s.allFinite() ||
      !cfg.IsValid()) {
    return false;
  }

  if (!packet.is_unclipped) {
    RejectedGating(GatingRejectReason::kClipped, out);
    return true;
  }
  if (packet.num_candidates == 0U) {
    RejectedGating(GatingRejectReason::kNoCandidates, out);
    return true;
  }

  const double v_r = plane.normal_w.dot(state_k.velocity_w_m_s);
  const bool check_sign = std::fabs(v_r) > cfg.v_sign_deadzone_mps && has_prev_tau &&
                          std::isfinite(prev_accepted_tau_s) && std::isfinite(prev_accepted_dt_s) &&
                          prev_accepted_dt_s > 0.0;

  bool has_best_accepted = false;
  GatingResult best_accepted{};
  bool has_best_rejected = false;
  GatingResult best_rejected{};
  GatingRejectReason fallback_reason = GatingRejectReason::kLowPsr;

  for (std::size_t idx = 0U; idx < packet.num_candidates; ++idx) {
    const AcousticCandidate& cand = packet.candidates[idx];
    const double var_s2 =
        ComputeAcousticVarianceS2(cand.tau_echo_s, cand.psr, packet.is_unclipped,
                                  packet.has_temperature, packet.temperature_c, cfg);
    if (!std::isfinite(var_s2)) {
      continue;
    }

    AcousticFactorEval eval_a{};
    if (!EvaluateAcousticFactor(state_k, plane, dt_clock_s, cand.tau_echo_s, dt_ak_s,
                                gyro_meas_rad_s, packet.has_temperature, packet.temperature_c, cfg,
                                nullptr, nullptr, nullptr, &eval_a) ||
        !eval_a.valid) {
      if (fallback_reason == GatingRejectReason::kLowPsr) {
        fallback_reason = GatingRejectReason::kInvalidFactor;
      }
      continue;
    }

    Eigen::Matrix<double, 1, kEskfDim> j_vec = Eigen::Matrix<double, 1, kEskfDim>::Zero();
    j_vec.segment<3>(0) = eval_a.j_phi_k;
    j_vec.segment<3>(3) = eval_a.j_p_k;
    j_vec.segment<3>(6) = eval_a.j_v_k;
    j_vec.segment<3>(9) = eval_a.j_bg_k;
    j_vec.segment<2>(15) = eval_a.j_xi_pi;
    j_vec(0, 17) = eval_a.j_d(0, 0);
    j_vec(0, 18) = eval_a.j_dt(0, 0);

    const double innov_s2 =
        std::max((j_vec * p_sub * j_vec.transpose())(0, 0) + var_s2, kMinInnovationVarS2);
    const double maha2 = (eval_a.residual * eval_a.residual) / innov_s2;
    const double nll = 0.5 * std::log(innov_s2) + 0.5 * maha2;

    GatingRejectReason reject_reason = GatingRejectReason::kNone;
    if (maha2 > cfg.gating_chi2_threshold) {
      reject_reason = GatingRejectReason::kMahaGate;
    } else if (check_sign) {
      const double delta_tau = cand.tau_echo_s - prev_accepted_tau_s;
      if (std::fabs(delta_tau) > 0.0 && delta_tau * (-v_r) < 0.0) {
        reject_reason = GatingRejectReason::kSignMismatch;
      }
    }
    if (reject_reason == GatingRejectReason::kNone &&
        std::fabs(cand.radial_vel_mps - v_r) > cfg.v_doppler_gate_mps) {
      reject_reason = GatingRejectReason::kDopplerGate;
    }

    GatingResult cand_res{};
    cand_res.candidate_idx = static_cast<int>(idx);
    cand_res.tau_echo_s = cand.tau_echo_s;
    cand_res.psr = cand.psr;
    cand_res.radial_vel_mps = cand.radial_vel_mps;
    cand_res.variance_s2 = var_s2;
    cand_res.innovation_s2 = innov_s2;
    cand_res.mahalanobis_sq = maha2;
    cand_res.nll = nll;
    cand_res.reject_reason = reject_reason;

    if (reject_reason != GatingRejectReason::kNone) {
      cand_res.accepted = false;
      if (!has_best_rejected || maha2 < best_rejected.mahalanobis_sq) {
        best_rejected = cand_res;
        has_best_rejected = true;
      }
    } else {
      cand_res.accepted = true;
      if (!has_best_accepted || nll < best_accepted.nll) {
        best_accepted = cand_res;
        has_best_accepted = true;
      }
    }
  }

  if (has_best_accepted) {
    *out = best_accepted;
  } else if (has_best_rejected) {
    *out = best_rejected;
  } else {
    RejectedGating(fallback_reason, out);
  }
  return true;
}

struct WorkspaceState {
  std::array<WindowFrame, kMaxWinFrames> window{};
  int num_window = 0;

  std::array<ImuLink, kMaxImuLinks> imu_links{};
  std::size_t num_imu_links = 0U;

  std::array<VisualLink, kMaxVisualLinks> visual_links{};
  std::size_t num_visual_links = 0U;

  std::array<AcousticLink, kMaxAcousticLinks> acoustic_links{};
  std::size_t num_acoustic_links = 0U;

  std::array<FejEntry, kMaxWinFrames> fej_states{};
  int num_fej_states = 0;
  bool has_fej_plane = false;
  PlaneState fej_plane{};
  bool has_fej_dt = false;
  double fej_dt_clock_s = 0.0;

  PlaneState plane{};
  double dt_clock_s = 0.0;

  std::array<PriorFactor, 2> priors{};
  int active_prior = 0;

  SolveMaxMat last_cov{kMaxSwfSolveDim, kMaxSwfSolveDim};
  int last_cov_dim = 0;
  bool has_last_cov = false;

  SwfEstimate last_estimate{};
  bool has_last_valid_distance = false;
  bool has_prev_accepted_tau = false;
  double prev_accepted_tau_s = 0.0;
  bool has_prev_accepted_t = false;
  std::int64_t prev_accepted_t_ns = 0;
  std::int64_t last_seen_acoustic_t_ns = -1;

  int vis_fail_count = 0;
  int sonar_fail_count = 0;
  int chi2_fail_count = 0;
  int last_sonar_jump_sign = 0;
  double last_sonar_jump_m = 0.0;

  WorkspaceState() {
    last_cov.setZero();
    for (auto& prior : priors) {
      prior.lambda_p.setZero(kMaxSwfDim, kMaxSwfDim);
      prior.g_p.setZero(kMaxSwfDim);
      prior.h_p.setZero(kMaxSwfDim, kMaxSwfDim);
      prior.r_p0.setZero(kMaxSwfDim);
      prior.eigenvalues.setZero(kMaxSwfDim);
    }
  }
};

struct SwfBackend::Workspace : WorkspaceState {
  // Preallocated rollback state; identical matrix sizes avoid heap allocation on copy.
  WorkspaceState checkpoint{};

  void SaveCheckpoint() {
    checkpoint = static_cast<const WorkspaceState&>(*this);
  }
  void RestoreCheckpoint() {
    static_cast<WorkspaceState&>(*this) = checkpoint;
  }

  // Solver & marginalization scratch buffers (zero heap allocation after Init).
  std::array<SystemBuffer, 2> sys_bufs{};
  std::array<WindowStateBuf, 2> state_bufs{};
  SolveMaxMat a_mat{kMaxSwfSolveDim, kMaxSwfSolveDim};
  SolveMaxVec dx_vec{kMaxSwfSolveDim};
  SolveMaxVec neg_grad{kMaxSwfSolveDim};
  SolveMaxVec hv_vec{kMaxSwfSolveDim};
  SolveMaxVec dx_p{kMaxSwfSolveDim};
  SolveMaxVec r_p{kMaxSwfSolveDim};
  SolveMaxVec g_p_tmp{kMaxSwfSolveDim};
  SolveMaxMat ht_h{kMaxSwfSolveDim, kMaxSwfSolveDim};
  SchurFejOutput schur_out{};
  LinAlgScratch linalg{};

  Workspace() {
    schur_out.lambda_p_trunc.resize(kMaxSwfDim, kMaxSwfDim);
    schur_out.g_p_trunc.resize(kMaxSwfDim);
    schur_out.h_p.resize(kMaxSwfDim, kMaxSwfDim);
    schur_out.r_p0.resize(kMaxSwfDim);
    schur_out.eigenvalues.resize(kMaxSwfDim);
  }

  // Subsystem selection buffers for MarginalizeOld.
  std::array<std::int64_t, kMaxWinFrames> sub_frame_ids{};
  std::array<std::int64_t, kMaxWinFrames> kept_ids{};
  std::array<vio::PoseState, kMaxWinFrames> kept_fej_states{};
  std::array<ImuLink, kMaxImuLinks> marg_imu{};
  std::array<VisualLink, kMaxVisualLinks> marg_vis{};
  std::array<AcousticLink, kMaxAcousticLinks> marg_acou{};
  std::array<int, kMaxSwfDim> prior_indices{};
  std::array<vio::PoseState, kMaxWinFrames> tmp_states{};

  [[nodiscard]] PriorFactor& ActivePrior() {
    return priors[static_cast<std::size_t>(active_prior)];
  }
  [[nodiscard]] const PriorFactor& ActivePrior() const {
    return priors[static_cast<std::size_t>(active_prior)];
  }
  [[nodiscard]] PriorFactor& NextPrior() {
    return priors[static_cast<std::size_t>(1 - active_prior)];
  }
  void SwapPriors() {
    active_prior = 1 - active_prior;
  }

  void ResetFailureCounters() {
    vis_fail_count = 0;
    sonar_fail_count = 0;
    chi2_fail_count = 0;
    last_sonar_jump_sign = 0;
    last_sonar_jump_m = 0.0;
  }

  [[nodiscard]] const vio::PoseState* FindFejState(std::int64_t frame_id) const {
    for (int i = 0; i < num_fej_states; ++i) {
      if (fej_states[static_cast<std::size_t>(i)].frame_id == frame_id) {
        return &fej_states[static_cast<std::size_t>(i)].state;
      }
    }
    return nullptr;
  }

  void LockFejStateOnce(std::int64_t frame_id, const vio::PoseState& state) {
    if (FindFejState(frame_id) != nullptr) {
      return;
    }
    if (num_fej_states < kMaxWinFrames) {
      FejEntry& entry = fej_states[static_cast<std::size_t>(num_fej_states)];
      entry.frame_id = frame_id;
      entry.state = state;
      ++num_fej_states;
    }
  }

  void EraseFejState(std::int64_t frame_id) {
    int write = 0;
    for (int i = 0; i < num_fej_states; ++i) {
      if (fej_states[static_cast<std::size_t>(i)].frame_id != frame_id) {
        if (write != i) {
          fej_states[static_cast<std::size_t>(write)] = fej_states[static_cast<std::size_t>(i)];
        }
        ++write;
      }
    }
    num_fej_states = write;
  }

  void RemoveLinksForFrame(std::int64_t frame_id) {
    std::size_t w_imu = 0U;
    for (std::size_t i = 0U; i < num_imu_links; ++i) {
      if (imu_links[i].frame_i_id != frame_id && imu_links[i].frame_j_id != frame_id) {
        if (w_imu != i) {
          imu_links[w_imu] = imu_links[i];
        }
        ++w_imu;
      }
    }
    num_imu_links = w_imu;

    std::size_t w_vis = 0U;
    for (std::size_t i = 0U; i < num_visual_links; ++i) {
      if (visual_links[i].frame_i_id != frame_id && visual_links[i].frame_j_id != frame_id) {
        if (w_vis != i) {
          visual_links[w_vis] = visual_links[i];
        }
        ++w_vis;
      }
    }
    num_visual_links = w_vis;

    std::size_t w_acou = 0U;
    for (std::size_t i = 0U; i < num_acoustic_links; ++i) {
      if (acoustic_links[i].frame_k_id != frame_id) {
        if (w_acou != i) {
          acoustic_links[w_acou] = acoustic_links[i];
        }
        ++w_acou;
      }
    }
    num_acoustic_links = w_acou;
  }
};

namespace {

int FindFrameOffset(const std::int64_t* frame_ids, int num_frames, std::int64_t frame_id) {
  for (int k = 0; k < num_frames; ++k) {
    if (frame_ids[k] == frame_id) {
      return kKeyframeStateDim * k;
    }
  }
  return -1;
}

int FindWindowIndex(const SwfBackend::Workspace& ws, std::int64_t frame_id) {
  for (int k = 0; k < ws.num_window; ++k) {
    if (ws.window[static_cast<std::size_t>(k)].frame_id == frame_id) {
      return k;
    }
  }
  return -1;
}

bool AssembleSystem(const SwfConfig& cfg, SwfBackend::Workspace* ws, const std::int64_t* frame_ids,
                    int num_frames, const vio::PoseState* frame_states, const PlaneState& plane,
                    double dt_clock_s, const ImuLink* imu_links, std::size_t num_imu,
                    const VisualLink* vis_links, std::size_t num_vis,
                    const AcousticLink* acou_links, std::size_t num_acou, const PriorFactor* prior,
                    bool include_prior, SystemBuffer* out) {
  const int dim = kKeyframeStateDim * num_frames + kGlobalStateDim;
  if (num_frames <= 0 || dim > kMaxSwfSolveDim) {
    return false;
  }
  const int off_g = kKeyframeStateDim * num_frames;

  out->dim = dim;
  out->hessian.topLeftCorner(dim, dim).setZero();
  out->gradient.head(dim).setZero();

  double cost = 0.0;
  double meas_chi2 = 0.0;
  int meas_dof = 0;
  int visual_inliers = 0;
  int acoustic_accepted = 0;

  // 1. Prior factor (FEJ linearized).
  if (include_prior && prior != nullptr && prior->valid && prior->num_kept > 0) {
    int num_p_idx = 0;
    bool valid_prior = true;
    for (int p = 0; p < prior->num_lin_frames; ++p) {
      const std::int64_t fid = prior->lin_frame_ids[static_cast<std::size_t>(p)];
      const int idx_k = FindFrameOffset(frame_ids, num_frames, fid);
      if (idx_k < 0) {
        valid_prior = false;
        break;
      }
      const int kf_slot = idx_k / kKeyframeStateDim;
      for (int j = 0; j < kKeyframeStateDim; ++j) {
        ws->prior_indices[static_cast<std::size_t>(num_p_idx + j)] = idx_k + j;
      }
      ws->dx_p.segment<kKeyframeStateDim>(num_p_idx) =
          StateBoxminus(frame_states[kf_slot], prior->lin_states[static_cast<std::size_t>(p)]);
      num_p_idx += kKeyframeStateDim;
    }

    if (valid_prior && prior->includes_global) {
      if (!prior->has_lin_plane || !prior->has_lin_dt) {
        valid_prior = false;
      } else {
        for (int j = 0; j < kGlobalStateDim; ++j) {
          ws->prior_indices[static_cast<std::size_t>(num_p_idx + j)] = off_g + j;
        }
        Eigen::Vector2d dxi_pi = Eigen::Vector2d::Zero();
        double dd = 0.0;
        if (!vio::PlaneBoxminus(prior->lin_plane.normal_w, prior->lin_plane.basis_bn,
                                prior->lin_plane.d_m, plane.normal_w, plane.d_m, &dxi_pi, &dd)) {
          valid_prior = false;
        } else {
          ws->dx_p(num_p_idx) = dxi_pi(0);
          ws->dx_p(num_p_idx + 1) = dxi_pi(1);
          ws->dx_p(num_p_idx + 2) = dd;
          ws->dx_p(num_p_idx + 3) = dt_clock_s - prior->lin_dt_clock_s;
          num_p_idx += kGlobalStateDim;
        }
      }
    }

    if (valid_prior && num_p_idx == prior->dim) {
      const int np = prior->num_kept;
      const auto hp = prior->h_p.topLeftCorner(np, num_p_idx);
      ws->r_p.head(np) = prior->r_p0.head(np);
      ws->r_p.head(np).noalias() += hp * ws->dx_p.head(num_p_idx);
      cost += ws->r_p.head(np).squaredNorm();

      ws->g_p_tmp.head(num_p_idx).noalias() = hp.transpose() * ws->r_p.head(np);
      ws->ht_h.topLeftCorner(num_p_idx, num_p_idx).noalias() = hp.transpose() * hp;

      for (int c = 0; c < num_p_idx; ++c) {
        const int gc = ws->prior_indices[static_cast<std::size_t>(c)];
        out->gradient(gc) += ws->g_p_tmp(c);
        for (int r = 0; r < num_p_idx; ++r) {
          const int gr = ws->prior_indices[static_cast<std::size_t>(r)];
          out->hessian(gr, gc) += ws->ht_h(r, c);
        }
      }
    }
  }

  // 2. IMU factors (15D, un-robustified Gaussian).
  const Eigen::Vector3d g_w = cfg.imu.GravityWorldMS2();
  for (std::size_t l = 0U; l < num_imu; ++l) {
    const ImuLink& lnk = imu_links[l];
    const int off_i = FindFrameOffset(frame_ids, num_frames, lnk.frame_i_id);
    const int off_j = FindFrameOffset(frame_ids, num_frames, lnk.frame_j_id);
    if (off_i < 0 || off_j < 0 || !lnk.preint.imu_valid || lnk.preint.dt_ij_s <= 0.0) {
      continue;
    }

    const int slot_i = off_i / kKeyframeStateDim;
    const int slot_j = off_j / kKeyframeStateDim;
    vio::ImuFactorEvaluation ev_i{};
    if (!EvaluateImuFactorFej(frame_states[slot_i], frame_states[slot_j], lnk.preint, g_w,
                              ws->FindFejState(lnk.frame_i_id), ws->FindFejState(lnk.frame_j_id),
                              &ev_i) ||
        !ev_i.valid) {
      continue;
    }

    Eigen::Matrix<double, 15, 15> info_imu;
    if (!SafeInfoFromCov15x15(lnk.preint.covariance_15x15, &info_imu)) {
      continue;
    }
    const double s_imu = ev_i.residual.dot(info_imu * ev_i.residual);
    if (!std::isfinite(s_imu)) {
      continue;
    }
    cost += s_imu;
    meas_chi2 += s_imu;
    meas_dof += 15;

    Eigen::Matrix<double, 15, 30> j_pair;
    j_pair.block<15, 3>(0, 0) = ev_i.j_phi_i;
    j_pair.block<15, 3>(0, 3) = ev_i.j_p_i;
    j_pair.block<15, 3>(0, 6) = ev_i.j_v_i;
    j_pair.block<15, 3>(0, 9) = ev_i.j_bg_i;
    j_pair.block<15, 3>(0, 12) = ev_i.j_ba_i;
    j_pair.block<15, 3>(0, 15) = ev_i.j_phi_j;
    j_pair.block<15, 3>(0, 18) = ev_i.j_p_j;
    j_pair.block<15, 3>(0, 21) = ev_i.j_v_j;
    j_pair.block<15, 3>(0, 24) = ev_i.j_bg_j;
    j_pair.block<15, 3>(0, 27) = ev_i.j_ba_j;

    const Eigen::Matrix<double, 15, 30> wj = info_imu * j_pair;
    const Eigen::Matrix<double, 30, 30> h_blk = j_pair.transpose() * wj;
    const Eigen::Matrix<double, 30, 1> g_blk = wj.transpose() * ev_i.residual;

    out->hessian.block<15, 15>(off_i, off_i) += h_blk.block<15, 15>(0, 0);
    out->hessian.block<15, 15>(off_i, off_j) += h_blk.block<15, 15>(0, 15);
    out->hessian.block<15, 15>(off_j, off_i) += h_blk.block<15, 15>(15, 0);
    out->hessian.block<15, 15>(off_j, off_j) += h_blk.block<15, 15>(15, 15);
    out->gradient.segment<15>(off_i) += g_blk.segment<15>(0);
    out->gradient.segment<15>(off_j) += g_blk.segment<15>(15);
  }

  // 3. Visual Homography factors (2D, Huber IRLS).
  const PlaneState* fej_p_ptr = ws->has_fej_plane ? &ws->fej_plane : nullptr;
  for (std::size_t l = 0U; l < num_vis; ++l) {
    const VisualLink& lnk = vis_links[l];
    const int off_i = FindFrameOffset(frame_ids, num_frames, lnk.frame_i_id);
    const int off_j = FindFrameOffset(frame_ids, num_frames, lnk.frame_j_id);
    if (off_i < 0 || off_j < 0) {
      continue;
    }
    const VisualObservation& obs = lnk.obs;
    if (obs.lambda_min < cfg.lambda_th) {
      continue;
    }

    Eigen::Matrix2d cov_2;
    if (obs.has_covariance) {
      cov_2 = obs.covariance_2x2;
    } else if (!ComputeVisualCovarianceNorm(obs.lambda_min, obs.fx_px, obs.fy_px, cfg, &cov_2)) {
      continue;
    }

    const int slot_i = off_i / kKeyframeStateDim;
    const int slot_j = off_j / kKeyframeStateDim;
    VisualFactorEval ev_v{};
    if (!EvaluateVisualFactor(frame_states[slot_i], frame_states[slot_j], plane, obs.u_bar_i,
                              obs.u_bar_j, cfg, ws->FindFejState(lnk.frame_i_id),
                              ws->FindFejState(lnk.frame_j_id), fej_p_ptr, &ev_v) ||
        !ev_v.valid) {
      continue;
    }

    Eigen::Matrix2d info_v;
    if (!SafeInfoFromCov2x2(cov_2, kMinVisualInfoEval, &info_v)) {
      continue;
    }
    const double s_v = ev_v.residual.dot(info_v * ev_v.residual);
    if (!std::isfinite(s_v)) {
      continue;
    }

    const RobustLossResult huber = HuberLossAndWeight(s_v, cfg.huber_delta);
    cost += huber.loss;
    meas_chi2 += s_v;
    meas_dof += 2;
    ++visual_inliers;

    Eigen::Matrix<double, 2, 15> j_v;
    j_v.block<2, 3>(0, 0) = ev_v.j_phi_i;
    j_v.block<2, 3>(0, 3) = ev_v.j_p_i;
    j_v.block<2, 3>(0, 6) = ev_v.j_phi_j;
    j_v.block<2, 3>(0, 9) = ev_v.j_p_j;
    j_v.block<2, 2>(0, 12) = ev_v.j_xi_pi;
    j_v.block<2, 1>(0, 14) = ev_v.j_d;

    const std::array<int, 15> idx_v = {off_i,     off_i + 1, off_i + 2, off_i + 3, off_i + 4,
                                       off_i + 5, off_j,     off_j + 1, off_j + 2, off_j + 3,
                                       off_j + 4, off_j + 5, off_g,     off_g + 1, off_g + 2};
    const Eigen::Matrix2d w_eff_v = huber.weight * info_v;
    const Eigen::Matrix<double, 2, 15> wj_v = w_eff_v * j_v;
    const Eigen::Matrix<double, 15, 15> h_v = j_v.transpose() * wj_v;
    const Eigen::Matrix<double, 15, 1> g_v = wj_v.transpose() * ev_v.residual;

    for (int c = 0; c < 15; ++c) {
      const int gc = idx_v[static_cast<std::size_t>(c)];
      out->gradient(gc) += g_v(c);
      for (int r = 0; r < 15; ++r) {
        out->hessian(idx_v[static_cast<std::size_t>(r)], gc) += h_v(r, c);
      }
    }
  }

  // 4. Acoustic image-source factors (1D, Cauchy IRLS).
  const double* fej_dt_ptr = ws->has_fej_dt ? &ws->fej_dt_clock_s : nullptr;
  for (std::size_t l = 0U; l < num_acou; ++l) {
    const AcousticLink& lnk = acou_links[l];
    const int off_k = FindFrameOffset(frame_ids, num_frames, lnk.frame_k_id);
    if (off_k < 0 || !std::isfinite(lnk.variance_s2) || lnk.variance_s2 <= 0.0) {
      continue;
    }

    const int slot_k = off_k / kKeyframeStateDim;
    AcousticFactorEval ev_a{};
    if (!EvaluateAcousticFactor(frame_states[slot_k], plane, dt_clock_s, lnk.candidate.tau_echo_s,
                                lnk.dt_ak_s, lnk.gyro_meas_rad_s, lnk.packet.has_temperature,
                                lnk.packet.temperature_c, cfg, ws->FindFejState(lnk.frame_k_id),
                                fej_p_ptr, fej_dt_ptr, &ev_a) ||
        !ev_a.valid) {
      continue;
    }

    const double r_a = ev_a.residual;
    const double s_a = (r_a * r_a) / lnk.variance_s2;
    if (!std::isfinite(s_a)) {
      continue;
    }

    const RobustLossResult cauchy = CauchyLossAndWeight(s_a, cfg.cauchy_delta);
    cost += cauchy.loss;
    meas_chi2 += s_a;
    ++meas_dof;
    ++acoustic_accepted;

    Eigen::Matrix<double, 16, 1> j_a;
    j_a.segment<3>(0) = ev_a.j_phi_k.transpose();
    j_a.segment<3>(3) = ev_a.j_p_k.transpose();
    j_a.segment<3>(6) = ev_a.j_v_k.transpose();
    j_a.segment<3>(9) = ev_a.j_bg_k.transpose();
    j_a.segment<2>(12) = ev_a.j_xi_pi.transpose();
    j_a(14) = ev_a.j_d(0, 0);
    j_a(15) = ev_a.j_dt(0, 0);

    const std::array<int, 16> idx_a = {
        off_k,     off_k + 1, off_k + 2,  off_k + 3,  off_k + 4, off_k + 5, off_k + 6, off_k + 7,
        off_k + 8, off_k + 9, off_k + 10, off_k + 11, off_g,     off_g + 1, off_g + 2, off_g + 3};
    const double w_eff_a = cauchy.weight / lnk.variance_s2;
    const double wr_a = w_eff_a * r_a;
    for (int c = 0; c < 16; ++c) {
      const int gc = idx_a[static_cast<std::size_t>(c)];
      const double jc = j_a(c);
      out->gradient(gc) += wr_a * jc;
      for (int r = 0; r < 16; ++r) {
        out->hessian(idx_a[static_cast<std::size_t>(r)], gc) += w_eff_a * j_a(r) * jc;
      }
    }
  }

  SymmetrizeSolveInPlace(&out->hessian, dim);
  out->cost = cost;
  out->chi2_dof = (meas_dof > 0) ? (meas_chi2 / static_cast<double>(meas_dof)) : 0.0;
  out->visual_inliers = visual_inliers;
  out->acoustic_accepted = acoustic_accepted;
  return true;
}

bool RetractWindow(const WindowStateBuf& cur, int num_frames, const SolveMaxVec& dx,
                   WindowStateBuf* cand) {
  for (int k = 0; k < num_frames; ++k) {
    const int off = kKeyframeStateDim * k;
    cand->states[static_cast<std::size_t>(k)] =
        StateBoxplus(cur.states[static_cast<std::size_t>(k)], dx.segment<kKeyframeStateDim>(off));
    if (!cand->states[static_cast<std::size_t>(k)].IsFinite()) {
      return false;
    }
  }
  const int off_g = kKeyframeStateDim * num_frames;
  Eigen::Vector3d n_new = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 3, 2> b_new = Eigen::Matrix<double, 3, 2>::Zero();
  double d_new = 0.0;
  if (!vio::PlaneBoxplus(cur.plane.normal_w, cur.plane.basis_bn, cur.plane.d_m,
                         dx.segment<2>(off_g), dx(off_g + 2), &n_new, &b_new, &d_new)) {
    return false;
  }
  cand->plane.normal_w = n_new;
  cand->plane.basis_bn = b_new;
  cand->plane.d_m = d_new;
  cand->dt_clock_s = cur.dt_clock_s + dx(off_g + 3);
  return cand->plane.IsValid() && std::isfinite(cand->dt_clock_s);
}

bool BuildInitialAnchorPrior(const SwfConfig& cfg, SwfBackend::Workspace* ws, std::int64_t frame_id,
                             const vio::PoseState& state, const PlaneState& plane,
                             double dt_clock_s, bool has_normal_prior_sigma,
                             double normal_prior_sigma_rad, double d_prior_sigma_m,
                             PriorFactor* out_prior) {
  constexpr int kDim = kKeyframeStateDim + kGlobalStateDim;
  SolveMaxMat& lam_p = ws->sys_bufs[0].hessian;
  lam_p.topLeftCorner<kDim, kDim>().setZero();

  const Eigen::Vector3d e_z(0.0, 0.0, 1.0);
  const Eigen::Vector3d u_yaw = state.rotation_wb.transpose() * e_z;
  const double w_yaw = 1.0 / (cfg.gauge_yaw_sigma_rad * cfg.gauge_yaw_sigma_rad);
  lam_p.block<3, 3>(0, 0) = w_yaw * (u_yaw * u_yaw.transpose());

  const double w_pos = 1.0 / (cfg.gauge_pos_sigma_m * cfg.gauge_pos_sigma_m);
  lam_p.block<3, 3>(3, 3) = w_pos * Eigen::Matrix3d::Identity();

  if (has_normal_prior_sigma && normal_prior_sigma_rad > 0.0) {
    const double w_n = 1.0 / (normal_prior_sigma_rad * normal_prior_sigma_rad);
    lam_p.block<2, 2>(15, 15) = w_n * Eigen::Matrix2d::Identity();
  }
  if (d_prior_sigma_m > 0.0) {
    lam_p(17, 17) = 1.0 / (d_prior_sigma_m * d_prior_sigma_m);
  }
  lam_p(18, 18) = 1.0 / (cfg.sigma_dt_prior_s * cfg.sigma_dt_prior_s);

  SolveMaxVec& g_p = ws->sys_bufs[0].gradient;
  g_p.head(kDim).setZero();
  if (!MarginalizeSchurFejCore(lam_p, g_p, kDim, 0, cfg.fej_svd_eps, &ws->linalg, &ws->schur_out)) {
    return false;
  }

  const std::array<std::int64_t, 1> lin_ids = {frame_id};
  const std::array<vio::PoseState, 1> lin_states = {state};
  StorePriorFromSchur(ws->schur_out, lin_ids.data(), lin_states.data(), 1, plane, dt_clock_s,
                      ws->schur_out.r_p0, ws->schur_out.g_p_trunc, out_prior);
  return true;
}

vio::PoseState PredictStateFromImu(const SwfConfig& cfg, const vio::PoseState& prev_state,
                                   const vio::ImuPreintegrationResult* preint) {
  if (preint == nullptr || !preint->imu_valid || preint->dt_ij_s <= 0.0) {
    return prev_state;
  }
  const Eigen::Matrix3d& r_i = prev_state.rotation_wb;
  const Eigen::Vector3d& p_i = prev_state.position_w_m;
  const Eigen::Vector3d& v_i = prev_state.velocity_w_m_s;
  const Eigen::Vector3d& bg_i = prev_state.gyro_bias_rad_s;
  const Eigen::Vector3d& ba_i = prev_state.acc_bias_m_s2;
  const double dt = preint->dt_ij_s;
  const Eigen::Vector3d g_w = cfg.imu.GravityWorldMS2();

  const Eigen::Vector3d dbg = bg_i - preint->bg_bar_rad_s;
  const Eigen::Vector3d dba = ba_i - preint->ba_bar_m_s2;
  const Eigen::Matrix3d dr_corr = preint->delta_r * vio::ExpSo3(preint->j_r_bg * dbg);
  const Eigen::Vector3d dv_corr = preint->delta_v_m_s + preint->j_v_bg * dbg + preint->j_v_ba * dba;
  const Eigen::Vector3d dp_corr = preint->delta_p_m + preint->j_p_bg * dbg + preint->j_p_ba * dba;

  vio::PoseState out;
  out.rotation_wb = r_i * dr_corr;
  out.position_w_m = p_i + v_i * dt + 0.5 * g_w * dt * dt + r_i * dp_corr;
  out.velocity_w_m_s = v_i + g_w * dt + r_i * dv_corr;
  out.gyro_bias_rad_s = bg_i;
  out.acc_bias_m_s2 = ba_i;
  return out;
}

Eigen::Matrix<double, kEskfDim, kEskfDim> PredictedGatingCov19(
    const SwfConfig& cfg, const SwfBackend::Workspace& ws, const WindowFrame& prev_frame,
    const vio::ImuPreintegrationResult* preint) {
  if (ws.has_last_cov && ws.num_window > 0) {
    const int n_prev = ws.num_window;
    const int off_last = kKeyframeStateDim * (n_prev - 1);
    const int off_g = kKeyframeStateDim * n_prev;
    std::array<int, kEskfDim> idx19{};
    for (int i = 0; i < kKeyframeStateDim; ++i) {
      idx19[static_cast<std::size_t>(i)] = off_last + i;
    }
    for (int i = 0; i < kGlobalStateDim; ++i) {
      idx19[static_cast<std::size_t>(kKeyframeStateDim + i)] = off_g + i;
    }
    Eigen::Matrix<double, kEskfDim, kEskfDim> p_prev_19;
    for (int c = 0; c < kEskfDim; ++c) {
      for (int r = 0; r < kEskfDim; ++r) {
        p_prev_19(r, c) =
            ws.last_cov(idx19[static_cast<std::size_t>(r)], idx19[static_cast<std::size_t>(c)]);
      }
    }
    if (preint != nullptr && preint->imu_valid && preint->dt_ij_s > 0.0) {
      Eigen::Matrix<double, kEskfDim, kEskfDim> p_pred;
      PropagateCovImu(p_prev_19, prev_frame.state, *preint, &p_pred);
      return p_pred;
    }
    for (int j = 0; j < kEskfDim; ++j) {
      for (int i = j + 1; i < kEskfDim; ++i) {
        const double avg = 0.5 * (p_prev_19(i, j) + p_prev_19(j, i));
        p_prev_19(i, j) = avg;
        p_prev_19(j, i) = avg;
      }
    }
    return p_prev_19;
  }

  Eigen::Matrix<double, kEskfDim, kEskfDim> p_fb =
      Eigen::Matrix<double, kEskfDim, kEskfDim>::Zero();
  const double rot_var = kDefaultFallbackRotSigmaRad * kDefaultFallbackRotSigmaRad;
  const double pos_var = kDefaultFallbackPosSigmaM * kDefaultFallbackPosSigmaM;
  const double vel_var = kDefaultFallbackVelSigmaMps * kDefaultFallbackVelSigmaMps;
  const double bg_var = kDefaultFallbackBgSigmaRadS * kDefaultFallbackBgSigmaRadS;
  const double ba_var = kDefaultFallbackBaSigmaMS2 * kDefaultFallbackBaSigmaMS2;
  const double n_var = cfg.init_normal_prior_sigma_rad * cfg.init_normal_prior_sigma_rad;
  for (int i = 0; i < 3; ++i) {
    p_fb(i, i) = rot_var;
    p_fb(3 + i, 3 + i) = pos_var;
    p_fb(6 + i, 6 + i) = vel_var;
    p_fb(9 + i, 9 + i) = bg_var;
    p_fb(12 + i, 12 + i) = ba_var;
  }
  p_fb(15, 15) = n_var;
  p_fb(16, 16) = n_var;
  p_fb(17, 17) = kDefaultFallbackDSigmaM * kDefaultFallbackDSigmaM;
  p_fb(18, 18) = cfg.sigma_dt_prior_s * cfg.sigma_dt_prior_s;
  return p_fb;
}

bool SolveLm(const SwfConfig& cfg, SwfBackend::Workspace* ws, int* out_cur_sys_idx,
             int* out_num_iters) {
  const int n_win = ws->num_window;
  for (int k = 0; k < n_win; ++k) {
    ws->sub_frame_ids[static_cast<std::size_t>(k)] =
        ws->window[static_cast<std::size_t>(k)].frame_id;
    ws->state_bufs[0].states[static_cast<std::size_t>(k)] =
        ws->window[static_cast<std::size_t>(k)].state;
  }
  ws->state_bufs[0].plane = ws->plane;
  ws->state_bufs[0].dt_clock_s = ws->dt_clock_s;

  int cur_idx = 0;
  if (!AssembleSystem(cfg, ws, ws->sub_frame_ids.data(), n_win, ws->state_bufs[0].states.data(),
                      ws->state_bufs[0].plane, ws->state_bufs[0].dt_clock_s, ws->imu_links.data(),
                      ws->num_imu_links, ws->visual_links.data(), ws->num_visual_links,
                      ws->acoustic_links.data(), ws->num_acoustic_links, &ws->ActivePrior(), true,
                      &ws->sys_bufs[0])) {
    return false;
  }

  double lam = cfg.lm_init_lambda;
  int num_iters = 0;

  for (int it = 0; it < cfg.lm_max_iters; ++it) {
    const int cand_idx = 1 - cur_idx;
    const SystemBuffer& cur = ws->sys_bufs[static_cast<std::size_t>(cur_idx)];
    SystemBuffer& cand_eval = ws->sys_bufs[static_cast<std::size_t>(cand_idx)];
    const int dim = cur.dim;

    ws->a_mat.topLeftCorner(dim, dim) = cur.hessian.topLeftCorner(dim, dim);
    for (int i = 0; i < dim; ++i) {
      const double diag_damped = std::max(cur.hessian(i, i), cfg.lm_damp_floor);
      ws->a_mat(i, i) += lam * diag_damped;
    }
    ws->neg_grad.head(dim) = -cur.gradient.head(dim);

    num_iters = it + 1;
    if (!SafeSymSolveVecInPlace(ws->a_mat, dim, ws->neg_grad, cfg.fej_svd_eps, &ws->linalg,
                                &ws->dx_vec) ||
        !ws->dx_vec.head(dim).allFinite()) {
      lam = std::min(lam * 10.0, kLmLambdaMax);
      continue;
    }

    const double step_norm = ws->dx_vec.head(dim).norm();
    const WindowStateBuf& cur_st = ws->state_bufs[static_cast<std::size_t>(cur_idx)];
    WindowStateBuf& cand_st = ws->state_bufs[static_cast<std::size_t>(cand_idx)];
    if (!RetractWindow(cur_st, n_win, ws->dx_vec, &cand_st) ||
        !AssembleSystem(cfg, ws, ws->sub_frame_ids.data(), n_win, cand_st.states.data(),
                        cand_st.plane, cand_st.dt_clock_s, ws->imu_links.data(), ws->num_imu_links,
                        ws->visual_links.data(), ws->num_visual_links, ws->acoustic_links.data(),
                        ws->num_acoustic_links, &ws->ActivePrior(), true, &cand_eval)) {
      lam = std::min(lam * 10.0, kLmLambdaMax);
      if (step_norm < cfg.lm_step_tol) {
        break;
      }
      continue;
    }

    ws->hv_vec.head(dim).noalias() = cur.hessian.topLeftCorner(dim, dim) * ws->dx_vec.head(dim);
    const double pred_red = -cur.gradient.head(dim).dot(ws->dx_vec.head(dim)) -
                            0.5 * ws->dx_vec.head(dim).dot(ws->hv_vec.head(dim));

    // Reject trial steps that artificially reduce cost by dropping active factors
    // behind the camera (cheirality collapse) or behind the wall plane.
    const bool factors_preserved = (cand_eval.visual_inliers >= cur.visual_inliers &&
                                    cand_eval.acoustic_accepted >= cur.acoustic_accepted);
    if (std::isfinite(cand_eval.cost) && factors_preserved && cand_eval.cost < cur.cost) {
      const double rho = (cur.cost - cand_eval.cost) / std::max(pred_red, kMinPredReduction);
      const double two_rho_m1 = 2.0 * rho - 1.0;
      const double scale = std::max(1.0 / 3.0, 1.0 - two_rho_m1 * two_rho_m1 * two_rho_m1);
      lam = std::max(lam * scale, kLmLambdaMin);
      cur_idx = cand_idx;
      if (step_norm < cfg.lm_step_tol) {
        break;
      }
    } else {
      lam = std::min(lam * 10.0, kLmLambdaMax);
      if (step_norm < cfg.lm_step_tol) {
        break;
      }
    }
  }

  const WindowStateBuf& final_st = ws->state_bufs[static_cast<std::size_t>(cur_idx)];
  for (int k = 0; k < n_win; ++k) {
    ws->window[static_cast<std::size_t>(k)].state = final_st.states[static_cast<std::size_t>(k)];
  }
  ws->plane = final_st.plane;
  ws->dt_clock_s = final_st.dt_clock_s;
  *out_cur_sys_idx = cur_idx;
  *out_num_iters = num_iters;
  return true;
}

bool MarginalizeOld(const SwfConfig& cfg, SwfBackend::Workspace* ws) {
  if (ws->num_window < 2) {
    return true;
  }
  const WindowFrame& marg_frame = ws->window[0];
  const std::int64_t marg_id = marg_frame.frame_id;

  // Collect factors touching marg_id.
  std::size_t n_marg_imu = 0U;
  for (std::size_t i = 0U; i < ws->num_imu_links; ++i) {
    if (ws->imu_links[i].frame_i_id == marg_id || ws->imu_links[i].frame_j_id == marg_id) {
      ws->marg_imu[n_marg_imu++] = ws->imu_links[i];
    }
  }
  std::size_t n_marg_vis = 0U;
  for (std::size_t i = 0U; i < ws->num_visual_links; ++i) {
    if (ws->visual_links[i].frame_i_id == marg_id || ws->visual_links[i].frame_j_id == marg_id) {
      ws->marg_vis[n_marg_vis++] = ws->visual_links[i];
    }
  }
  std::size_t n_marg_acou = 0U;
  for (std::size_t i = 0U; i < ws->num_acoustic_links; ++i) {
    if (ws->acoustic_links[i].frame_k_id == marg_id) {
      ws->marg_acou[n_marg_acou++] = ws->acoustic_links[i];
    }
  }

  // Build kept_ids preserving window order for frames coupled to marg_id.
  const PriorFactor& cur_prior = ws->ActivePrior();
  int num_kept_ids = 0;
  for (int k = 1; k < ws->num_window; ++k) {
    const std::int64_t fid = ws->window[static_cast<std::size_t>(k)].frame_id;
    bool coupled = PriorContainsFrame(cur_prior, fid);
    if (!coupled) {
      for (std::size_t i = 0U; i < n_marg_imu; ++i) {
        if (ws->marg_imu[i].frame_i_id == fid || ws->marg_imu[i].frame_j_id == fid) {
          coupled = true;
          break;
        }
      }
    }
    if (!coupled) {
      for (std::size_t i = 0U; i < n_marg_vis; ++i) {
        if (ws->marg_vis[i].frame_i_id == fid || ws->marg_vis[i].frame_j_id == fid) {
          coupled = true;
          break;
        }
      }
    }
    if (coupled && num_kept_ids < kMaxSwfWindow) {
      ws->kept_ids[static_cast<std::size_t>(num_kept_ids++)] = fid;
    }
  }

  ws->sub_frame_ids[0] = marg_id;
  ws->tmp_states[0] = marg_frame.state;
  for (int k = 0; k < num_kept_ids; ++k) {
    const std::int64_t fid = ws->kept_ids[static_cast<std::size_t>(k)];
    ws->sub_frame_ids[static_cast<std::size_t>(1 + k)] = fid;
    const int w_idx = FindWindowIndex(*ws, fid);
    ws->tmp_states[static_cast<std::size_t>(1 + k)] =
        ws->window[static_cast<std::size_t>(w_idx)].state;
  }
  const int num_sub = 1 + num_kept_ids;

  // Lock First-Estimates Jacobian (FEJ) linearization points once per coupled variable.
  ws->LockFejStateOnce(marg_id, marg_frame.state);
  for (int k = 0; k < num_kept_ids; ++k) {
    ws->LockFejStateOnce(ws->kept_ids[static_cast<std::size_t>(k)],
                         ws->tmp_states[static_cast<std::size_t>(1 + k)]);
  }
  if (!ws->has_fej_plane) {
    ws->fej_plane = ws->plane;
    ws->has_fej_plane = true;
  }
  if (!ws->has_fej_dt) {
    ws->fej_dt_clock_s = ws->dt_clock_s;
    ws->has_fej_dt = true;
  }

  const bool include_prior = cur_prior.valid;
  SystemBuffer& sub_eval = ws->sys_bufs[0];
  if (!AssembleSystem(cfg, ws, ws->sub_frame_ids.data(), num_sub, ws->tmp_states.data(), ws->plane,
                      ws->dt_clock_s, ws->marg_imu.data(), n_marg_imu, ws->marg_vis.data(),
                      n_marg_vis, ws->marg_acou.data(), n_marg_acou, &cur_prior, include_prior,
                      &sub_eval)) {
    return false;
  }

  if (!MarginalizeSchurFejCore(sub_eval.hessian, sub_eval.gradient, sub_eval.dim, kKeyframeStateDim,
                               cfg.fej_svd_eps, &ws->linalg, &ws->schur_out)) {
    return false;
  }

  // Shift r_p0 from current estimate X_hat_r to frozen FEJ point X_bar_r.
  int off_dx = 0;
  for (int k = 0; k < num_kept_ids; ++k) {
    const std::int64_t fid = ws->kept_ids[static_cast<std::size_t>(k)];
    const vio::PoseState* fej_st = ws->FindFejState(fid);
    if (fej_st == nullptr) {
      return false;
    }
    ws->kept_fej_states[static_cast<std::size_t>(k)] = *fej_st;
    ws->dx_p.segment<kKeyframeStateDim>(off_dx) =
        StateBoxminus(ws->tmp_states[static_cast<std::size_t>(1 + k)], *fej_st);
    off_dx += kKeyframeStateDim;
  }
  Eigen::Vector2d dxi_pi = Eigen::Vector2d::Zero();
  double dd = 0.0;
  if (!vio::PlaneBoxminus(ws->fej_plane.normal_w, ws->fej_plane.basis_bn, ws->fej_plane.d_m,
                          ws->plane.normal_w, ws->plane.d_m, &dxi_pi, &dd)) {
    return false;
  }
  ws->dx_p(off_dx) = dxi_pi(0);
  ws->dx_p(off_dx + 1) = dxi_pi(1);
  ws->dx_p(off_dx + 2) = dd;
  ws->dx_p(off_dx + 3) = ws->dt_clock_s - ws->fej_dt_clock_s;
  off_dx += kGlobalStateDim;

  const int num_kept = ws->schur_out.num_kept;
  if (num_kept > 0) {
    ws->r_p.head(num_kept) = ws->schur_out.r_p0.head(num_kept);
    ws->r_p.head(num_kept).noalias() -=
        ws->schur_out.h_p.topLeftCorner(num_kept, off_dx) * ws->dx_p.head(off_dx);
    ws->g_p_tmp.head(off_dx).noalias() =
        ws->schur_out.h_p.topLeftCorner(num_kept, off_dx).transpose() * ws->r_p.head(num_kept);
  } else {
    ws->g_p_tmp.head(off_dx) = ws->schur_out.g_p_trunc.head(off_dx);
  }

  StorePriorFromSchur(ws->schur_out, ws->kept_ids.data(), ws->kept_fej_states.data(), num_kept_ids,
                      ws->fej_plane, ws->fej_dt_clock_s, ws->r_p, ws->g_p_tmp, &ws->NextPrior());
  ws->SwapPriors();

  // Pop frame 0 and drop all links/FEJ state referencing marg_id.
  for (int k = 1; k < ws->num_window; ++k) {
    ws->window[static_cast<std::size_t>(k - 1)] = ws->window[static_cast<std::size_t>(k)];
  }
  --ws->num_window;
  ws->EraseFejState(marg_id);
  ws->RemoveLinksForFrame(marg_id);
  return true;
}

bool MarginalizeSecondNew(const SwfConfig& cfg, SwfBackend::Workspace* ws) {
  if (ws->num_window < 3) {
    return MarginalizeOld(cfg, ws);
  }
  const int n = ws->num_window;
  const std::int64_t drop_id = ws->window[static_cast<std::size_t>(n - 2)].frame_id;
  if (PriorContainsFrame(ws->ActivePrior(), drop_id)) {
    return MarginalizeOld(cfg, ws);
  }

  const std::int64_t prev_id = ws->window[static_cast<std::size_t>(n - 3)].frame_id;
  const std::int64_t next_id = ws->window[static_cast<std::size_t>(n - 1)].frame_id;

  bool has_ab = false;
  bool has_bc = false;
  vio::ImuPreintegrationResult pre_ab{};
  vio::ImuPreintegrationResult pre_bc{};
  for (std::size_t i = 0U; i < ws->num_imu_links; ++i) {
    const ImuLink& lnk = ws->imu_links[i];
    if (lnk.frame_i_id == prev_id && lnk.frame_j_id == drop_id) {
      pre_ab = lnk.preint;
      has_ab = true;
    } else if (lnk.frame_i_id == drop_id && lnk.frame_j_id == next_id) {
      pre_bc = lnk.preint;
      has_bc = true;
    }
  }

  ws->RemoveLinksForFrame(drop_id);
  if (has_ab && has_bc && ws->num_imu_links < kMaxImuLinks) {
    vio::ImuPreintegrationResult chained{};
    if (RechainImuPreintegration(pre_ab, pre_bc, cfg.imu, &chained)) {
      ImuLink& dst = ws->imu_links[ws->num_imu_links++];
      dst.frame_i_id = prev_id;
      dst.frame_j_id = next_id;
      dst.preint = chained;
    }
  }

  ws->EraseFejState(drop_id);
  ws->window[static_cast<std::size_t>(n - 2)] = ws->window[static_cast<std::size_t>(n - 1)];
  --ws->num_window;
  return true;
}

ResetReason CheckPlaneSwitch(const SwfConfig& cfg, SwfBackend::Workspace* ws,
                             const KeyframeInput& kf, bool has_gating, const GatingResult& gating,
                             double chi2_dof) {
  if (kf.plane_switch_detected_frontend) {
    return ResetReason::kFrontendFlag;
  }

  // Criterion 1: visual inlier ratio drop (only on textured frames).
  bool has_textured = false;
  for (std::size_t i = 0U; i < kf.num_visual_obs; ++i) {
    if (kf.visual_obs[i].lambda_min >= cfg.lambda_th) {
      has_textured = true;
      break;
    }
  }
  if (has_textured && kf.inlier_ratio_model < cfg.reset_inlier_ratio) {
    ++ws->vis_fail_count;
  } else if (has_textured) {
    ws->vis_fail_count = 0;
  }
  if (ws->vis_fail_count >= cfg.reset_n_fail) {
    return ResetReason::kVisualInlierDrop;
  }

  // Criterion 2: consistent clean sonar step jump failing Mahalanobis gate.
  if (kf.has_acoustic_packet && kf.acoustic_packet.is_unclipped && has_gating) {
    if (gating.accepted) {
      ws->sonar_fail_count = 0;
      ws->last_sonar_jump_sign = 0;
      ws->last_sonar_jump_m = 0.0;
    } else if (gating.psr > cfg.psr_min && gating.mahalanobis_sq > cfg.gating_chi2_threshold &&
               std::isfinite(gating.tau_echo_s) && gating.tau_echo_s > 0.0) {
      const WindowFrame& wf_k = ws->window[static_cast<std::size_t>(ws->num_window - 1)];
      const double dt_ak_s =
          static_cast<double>(kf.acoustic_packet.timestamp_boottime_ns - kf.timestamp_boottime_ns) *
          kNsToSec;
      AcousticFactorEval ev_a{};
      if (EvaluateAcousticFactor(wf_k.state, ws->plane, ws->dt_clock_s, gating.tau_echo_s, dt_ak_s,
                                 kf.gyro_at_kf_rad_s, kf.acoustic_packet.has_temperature,
                                 kf.acoustic_packet.temperature_c, cfg, nullptr, nullptr, nullptr,
                                 &ev_a) &&
          ev_a.valid) {
        const double t_eff = (!kf.acoustic_packet.has_temperature ||
                              !std::isfinite(kf.acoustic_packet.temperature_c))
                                 ? cfg.temp_default_c
                                 : kf.acoustic_packet.temperature_c;
        const double c_mps = SpeedOfSoundMps(t_eff);
        const double delta_d_hat = 0.5 * c_mps * ev_a.residual;
        const int sign = (delta_d_hat >= 0.0) ? 1 : -1;
        if (ws->sonar_fail_count > 0 && sign == ws->last_sonar_jump_sign &&
            std::fabs(delta_d_hat - ws->last_sonar_jump_m) < cfg.reset_sonar_jump_tol_m) {
          ++ws->sonar_fail_count;
        } else {
          ws->sonar_fail_count = 1;
        }
        ws->last_sonar_jump_sign = sign;
        ws->last_sonar_jump_m = delta_d_hat;
        if (ws->sonar_fail_count >= cfg.reset_n_fail) {
          return ResetReason::kSonarStepJump;
        }
      }
    }
  }

  // Criterion 3: normalized chi2/dof blowup.
  if (chi2_dof > cfg.reset_chi2_dof) {
    ++ws->chi2_fail_count;
  } else {
    ws->chi2_fail_count = 0;
  }
  if (ws->chi2_fail_count >= cfg.reset_n_fail) {
    return ResetReason::kChi2DofBlowup;
  }

  return ResetReason::kNone;
}

}  // namespace

SwfBackend::SwfBackend() = default;
SwfBackend::~SwfBackend() = default;
SwfBackend::SwfBackend(SwfBackend&&) noexcept = default;
SwfBackend& SwfBackend::operator=(SwfBackend&&) noexcept = default;

bool SwfBackend::Init(const SwfConfig& cfg) {
  if (!cfg.IsValid()) {
    return false;
  }
  cfg_ = cfg;
  ws_ = std::make_unique<Workspace>();
  ws_->linalg.InitLdltPool(std::min(cfg.window_size + 1, kMaxWinFrames));
  initialized_ = false;
  return true;
}

bool SwfBackend::IsInitialized() const {
  return initialized_;
}

bool SwfBackend::InitializeStatic(const vio::PoseState& init_state, const PlaneState& init_plane,
                                  std::int64_t t_ns, std::int64_t frame_id, double init_dt_clock_s,
                                  bool has_normal_prior_sigma, double normal_prior_sigma_rad,
                                  double d_prior_sigma_m, SwfEstimate* out) {
  if (ws_ == nullptr) {
    return false;
  }
  if (t_ns < 0 || frame_id < 0 || !init_state.IsFinite() || !init_plane.IsValid() ||
      !std::isfinite(init_dt_clock_s) || !std::isfinite(d_prior_sigma_m) ||
      d_prior_sigma_m <= 0.0) {
    return false;
  }
  if (has_normal_prior_sigma &&
      (!std::isfinite(normal_prior_sigma_rad) || normal_prior_sigma_rad <= 0.0)) {
    return false;
  }

  ws_->num_window = 1;
  ws_->window[0].frame_id = frame_id;
  ws_->window[0].timestamp_boottime_ns = t_ns;
  ws_->window[0].is_keyframe = true;
  ws_->window[0].state = init_state;
  ws_->window[0].gyro_at_kf_rad_s.setZero();

  ws_->num_imu_links = 0U;
  ws_->num_visual_links = 0U;
  ws_->num_acoustic_links = 0U;
  ws_->plane = init_plane;
  ws_->dt_clock_s = init_dt_clock_s;
  ws_->num_fej_states = 0;
  ws_->has_fej_plane = false;
  ws_->has_fej_dt = false;
  ws_->has_prev_accepted_tau = false;
  ws_->has_prev_accepted_t = false;
  ws_->last_seen_acoustic_t_ns = -1;
  ws_->has_last_valid_distance = false;
  ws_->ResetFailureCounters();

  if (!BuildInitialAnchorPrior(cfg_, ws_.get(), frame_id, init_state, init_plane, init_dt_clock_s,
                               has_normal_prior_sigma, normal_prior_sigma_rad, d_prior_sigma_m,
                               &ws_->ActivePrior())) {
    return false;
  }

  const PriorFactor& prior = ws_->ActivePrior();
  const double inv_eps = std::max(cfg_.fej_svd_eps, kEigenPinvRelFloor);
  if (!SafeSymInvInPlace(prior.lambda_p, prior.dim, inv_eps, &ws_->linalg, &ws_->last_cov)) {
    return false;
  }
  ws_->last_cov_dim = prior.dim;
  ws_->has_last_cov = true;
  initialized_ = true;

  double d_perp_m = 0.0;
  double sigma_d_m = 0.0;
  bool distance_valid = false;
  if (!ComputeWallDistanceOutput(init_state, init_plane, ws_->last_cov, ws_->linalg, 0, 1, cfg_,
                                 nullptr, &d_perp_m, &sigma_d_m, &distance_valid)) {
    return false;
  }

  SwfEstimate est{};
  est.initialized = true;
  est.timestamp_boottime_ns = t_ns;
  est.state = init_state;
  est.plane = init_plane;
  est.dt_clock_s = init_dt_clock_s;
  est.d_perp_m = d_perp_m;
  est.sigma_d_m = sigma_d_m;
  est.distance_valid = distance_valid;
  est.chi2_dof = 0.0;
  est.num_lm_iters = 0;
  est.acoustic_accepted = false;
  est.visual_inliers = 0;
  est.margin_strategy = MarginStrategy::kMarginOld;
  est.reset_triggered = false;
  est.reset_reason = ResetReason::kNone;
  est.window_len = 1;
  ws_->has_last_valid_distance = ws_->has_last_valid_distance || distance_valid;
  ws_->last_estimate = est;
  if (out != nullptr) {
    *out = est;
  }
  return true;
}

bool SwfBackend::PartialReset(ResetReason reason, const AcousticPacket* sonar_packet,
                              const PlaneState* new_plane_override) {
  if (!initialized_ || ws_ == nullptr || ws_->num_window <= 0) {
    return false;
  }

  ws_->SaveCheckpoint();
  if (sonar_packet != nullptr) {
    if (!sonar_packet->IsValid() ||
        sonar_packet->timestamp_boottime_ns <= ws_->last_seen_acoustic_t_ns) {
      sonar_packet = nullptr;
    } else {
      ws_->last_seen_acoustic_t_ns = sonar_packet->timestamp_boottime_ns;
    }
  }
  if (!PartialResetImpl(reason, sonar_packet, new_plane_override)) {
    ws_->RestoreCheckpoint();
    return false;
  }
  return true;
}

bool SwfBackend::PartialResetImpl(ResetReason reason, const AcousticPacket* sonar_packet,
                                  const PlaneState* new_plane_override) {
  const int n_win = ws_->num_window;
  const WindowFrame last_frame = ws_->window[static_cast<std::size_t>(n_win - 1)];
  const vio::PoseState st_k = last_frame.state;
  const double dt_k = ws_->dt_clock_s;
  const PlaneState prev_plane = ws_->plane;

  // Extract pre-reset 16x16 marginal covariance of (x_k[15], dt_clock[1]).
  const int off_k = kKeyframeStateDim * (n_win - 1);
  const int off_g = kKeyframeStateDim * n_win;
  const int expected_dim = off_g + kGlobalStateDim;
  std::array<int, 16> idx16{};
  for (int i = 0; i < kKeyframeStateDim; ++i) {
    idx16[static_cast<std::size_t>(i)] = off_k + i;
  }
  idx16[15] = off_g + 3;

  Eigen::Matrix<double, 16, 16> lambda_keep_16 = Eigen::Matrix<double, 16, 16>::Zero();
  if (ws_->has_last_cov && ws_->last_cov_dim == expected_dim) {
    Eigen::Matrix<double, 16, 16> p_keep;
    for (int c = 0; c < 16; ++c) {
      for (int r = 0; r < 16; ++r) {
        p_keep(r, c) =
            ws_->last_cov(idx16[static_cast<std::size_t>(r)], idx16[static_cast<std::size_t>(c)]);
      }
    }
    for (int j = 0; j < 16; ++j) {
      for (int i = j + 1; i < 16; ++i) {
        const double avg = 0.5 * (p_keep(i, j) + p_keep(j, i));
        p_keep(i, j) = avg;
        p_keep(j, i) = avg;
      }
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 16, 16>> eig16(p_keep);
    if (eig16.info() == Eigen::Success) {
      const auto& evals = eig16.eigenvalues();
      const auto& evecs = eig16.eigenvectors();
      for (int i = 0; i < 16; ++i) {
        if (evals(i) > 1.0e-12) {
          const double clamped = std::max(evals(i), kCovVarMinClamp);
          lambda_keep_16.noalias() += (1.0 / clamped) * (evecs.col(i) * evecs.col(i).transpose());
        }
      }
      for (int j = 0; j < 16; ++j) {
        for (int i = j + 1; i < 16; ++i) {
          const double avg = 0.5 * (lambda_keep_16(i, j) + lambda_keep_16(j, i));
          lambda_keep_16(i, j) = avg;
          lambda_keep_16(j, i) = avg;
        }
      }
    }
  }

  // Guarantee gauge anchor (p_k, yaw_k) and weak dt prior remain full-rank post-reset.
  const Eigen::Vector3d e_z(0.0, 0.0, 1.0);
  const Eigen::Vector3d u_yaw = st_k.rotation_wb.transpose() * e_z;
  const double w_yaw = 1.0 / (cfg_.gauge_yaw_sigma_rad * cfg_.gauge_yaw_sigma_rad);
  const double w_pos = 1.0 / (cfg_.gauge_pos_sigma_m * cfg_.gauge_pos_sigma_m);
  const double w_dt = 1.0 / (cfg_.sigma_dt_prior_s * cfg_.sigma_dt_prior_s);
  lambda_keep_16.block<3, 3>(0, 0) += w_yaw * (u_yaw * u_yaw.transpose());
  lambda_keep_16.block<3, 3>(3, 3) += w_pos * Eigen::Matrix3d::Identity();
  lambda_keep_16(15, 15) += w_dt;

  // Re-initialize plane pi_0 (strictly decoupled from old plane).
  PlaneState new_plane{};
  double d_prior_sigma_m = kDefaultResetDPriorSigmaM;
  if (new_plane_override != nullptr) {
    if (!new_plane_override->IsValid()) {
      return false;
    }
    new_plane = *new_plane_override;
    d_prior_sigma_m = kDefaultResetDPriorSigmaM;
  } else {
    const Eigen::Matrix3d r_c0 = st_k.rotation_wb * cfg_.r_bc;
    Eigen::Vector3d n_0 = r_c0.col(2);
    const double n_norm = n_0.norm();
    if (!std::isfinite(n_norm) || n_norm <= 0.0) {
      return false;
    }
    n_0 /= n_norm;

    AcousticCandidate best_cand{};
    double c_mps = 0.0;
    double var_s2 = 0.0;
    double d_0 = 0.0;
    if (SelectBestSonarCandidate(sonar_packet, cfg_, &best_cand, &c_mps, &var_s2)) {
      const Eigen::Vector3d p_a0 = st_k.position_w_m + st_k.rotation_wb * cfg_.PAcousticMidpoint();
      d_0 = 0.5 * c_mps * best_cand.tau_echo_s + n_0.dot(p_a0);
      d_prior_sigma_m = std::max(0.5 * c_mps * std::sqrt(var_s2), kMinBootstrapDPriorSigmaM);
    } else {
      const Eigen::Vector3d p_c0 = st_k.position_w_m + st_k.rotation_wb * cfg_.p_bc_m;
      const double prev_d_perp = prev_plane.d_m - prev_plane.normal_w.dot(p_c0);
      d_0 = std::max(prev_d_perp, cfg_.z_min_m) + n_0.dot(p_c0);
      d_prior_sigma_m = kDefaultFallbackDSigmaM;
    }

    Eigen::Matrix<double, 3, 2> b_0 = Eigen::Matrix<double, 3, 2>::Zero();
    if (!vio::S2TangentBasis(n_0, &b_0)) {
      return false;
    }
    new_plane.normal_w = n_0;
    new_plane.basis_bn = b_0;
    new_plane.d_m = d_0;
  }

  constexpr int kDimNew = kKeyframeStateDim + kGlobalStateDim;
  SolveMaxMat& lam_new = ws_->sys_bufs[0].hessian;
  lam_new.topLeftCorner<kDimNew, kDimNew>().setZero();
  const std::array<int, 16> idx16_new = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 18};
  for (int c = 0; c < 16; ++c) {
    for (int r = 0; r < 16; ++r) {
      lam_new(idx16_new[static_cast<std::size_t>(r)], idx16_new[static_cast<std::size_t>(c)]) =
          lambda_keep_16(r, c);
    }
  }
  const double w_n = 1.0 / (cfg_.init_normal_prior_sigma_rad * cfg_.init_normal_prior_sigma_rad);
  lam_new.block<2, 2>(15, 15) = w_n * Eigen::Matrix2d::Identity();
  lam_new(17, 17) = 1.0 / (d_prior_sigma_m * d_prior_sigma_m);

  SolveMaxVec& g_new = ws_->sys_bufs[0].gradient;
  g_new.head(kDimNew).setZero();
  if (!MarginalizeSchurFejCore(lam_new, g_new, kDimNew, 0, cfg_.fej_svd_eps, &ws_->linalg,
                               &ws_->schur_out)) {
    return false;
  }

  ws_->num_window = 1;
  ws_->window[0] = last_frame;
  ws_->window[0].is_keyframe = true;
  ws_->num_imu_links = 0U;
  ws_->num_visual_links = 0U;
  ws_->num_acoustic_links = 0U;
  ws_->plane = new_plane;
  ws_->dt_clock_s = dt_k;
  ws_->num_fej_states = 0;
  ws_->has_fej_plane = false;
  ws_->has_fej_dt = false;
  ws_->has_prev_accepted_tau = false;
  ws_->has_prev_accepted_t = false;
  ws_->ResetFailureCounters();

  StorePriorFromSchur(ws_->schur_out, &last_frame.frame_id, &st_k, 1, new_plane, dt_k,
                      ws_->schur_out.r_p0, ws_->schur_out.g_p_trunc, &ws_->ActivePrior());

  const PriorFactor& prior = ws_->ActivePrior();
  const double inv_eps = std::max(cfg_.fej_svd_eps, kEigenPinvRelFloor);
  if (!SafeSymInvInPlace(prior.lambda_p, prior.dim, inv_eps, &ws_->linalg, &ws_->last_cov)) {
    return false;
  }
  ws_->last_cov_dim = prior.dim;
  ws_->has_last_cov = true;

  double d_perp_m = 0.0;
  double sigma_d_m = 0.0;
  bool distance_valid = false;
  if (!ComputeWallDistanceOutput(st_k, new_plane, ws_->last_cov, ws_->linalg, 0, 1, cfg_,
                                 ws_->has_last_valid_distance ? &ws_->last_estimate : nullptr,
                                 &d_perp_m, &sigma_d_m, &distance_valid)) {
    return false;
  }

  SwfEstimate est{};
  est.initialized = true;
  est.timestamp_boottime_ns = last_frame.timestamp_boottime_ns;
  est.state = st_k;
  est.plane = new_plane;
  est.dt_clock_s = dt_k;
  est.d_perp_m = d_perp_m;
  est.sigma_d_m = sigma_d_m;
  est.distance_valid = distance_valid;
  est.chi2_dof = 0.0;
  est.num_lm_iters = 0;
  est.acoustic_accepted = false;
  est.visual_inliers = 0;
  est.margin_strategy = MarginStrategy::kMarginOld;
  est.reset_triggered = true;
  est.reset_reason = reason;
  est.window_len = 1;
  ws_->has_last_valid_distance = ws_->has_last_valid_distance || distance_valid;
  ws_->last_estimate = est;
  return true;
}

bool SwfBackend::ProcessKeyframe(const KeyframeInput& kf, SwfEstimate* out) {
  if (!initialized_ || ws_ == nullptr || ws_->num_window <= 0 || !kf.IsValid()) {
    return false;
  }
  if (ws_->num_window >= kMaxWinFrames) {
    return false;
  }

  const WindowFrame& previous = ws_->window[static_cast<std::size_t>(ws_->num_window - 1)];
  if (kf.frame_id <= previous.frame_id ||
      kf.timestamp_boottime_ns <= previous.timestamp_boottime_ns) {
    return false;
  }
  ws_->SaveCheckpoint();
  if (!ProcessKeyframeImpl(kf, out)) {
    ws_->RestoreCheckpoint();
    return false;
  }
  return true;
}

bool SwfBackend::ProcessKeyframeImpl(const KeyframeInput& kf, SwfEstimate* out) {
  const WindowFrame prev_frame = ws_->window[static_cast<std::size_t>(ws_->num_window - 1)];
  const vio::ImuPreintegrationResult* preint_ptr = kf.has_imu_preint ? &kf.imu_preint : nullptr;
  const vio::PoseState pred_state = PredictStateFromImu(cfg_, prev_frame.state, preint_ptr);
  const Eigen::Matrix<double, kEskfDim, kEskfDim> pred_cov_19 =
      PredictedGatingCov19(cfg_, *ws_, prev_frame, preint_ptr);
  if (!pred_state.IsFinite() || !pred_cov_19.allFinite()) {
    return false;
  }

  WindowFrame& new_frame = ws_->window[static_cast<std::size_t>(ws_->num_window)];
  new_frame.frame_id = kf.frame_id;
  new_frame.timestamp_boottime_ns = kf.timestamp_boottime_ns;
  new_frame.is_keyframe = kf.is_keyframe;
  new_frame.state = pred_state;
  new_frame.gyro_at_kf_rad_s = kf.gyro_at_kf_rad_s;
  ++ws_->num_window;

  // 1. Attach IMU preintegration link.
  if (preint_ptr != nullptr && preint_ptr->imu_valid && preint_ptr->dt_ij_s > 0.0 &&
      ws_->num_imu_links < kMaxImuLinks) {
    ImuLink& imu_lnk = ws_->imu_links[ws_->num_imu_links++];
    imu_lnk.frame_i_id = prev_frame.frame_id;
    imu_lnk.frame_j_id = new_frame.frame_id;
    imu_lnk.preint = *preint_ptr;
  }

  // 2. Attach visual observations (filtered by lambda_th).
  const bool has_ref = kf.has_ref_frame_id || ws_->num_window >= 2;
  const std::int64_t ref_id = kf.has_ref_frame_id ? kf.ref_frame_id : prev_frame.frame_id;
  if (has_ref && ref_id != new_frame.frame_id && FindWindowIndex(*ws_, ref_id) >= 0) {
    for (std::size_t i = 0U; i < kf.num_visual_obs; ++i) {
      if (kf.visual_obs[i].lambda_min >= cfg_.lambda_th &&
          ws_->num_visual_links < kMaxVisualLinks) {
        VisualLink& vis_lnk = ws_->visual_links[ws_->num_visual_links++];
        vis_lnk.frame_i_id = ref_id;
        vis_lnk.frame_j_id = new_frame.frame_id;
        vis_lnk.obs = kf.visual_obs[i];
      }
    }
  }

  // 3. Motion-Guided Ellipsoidal Gating for acoustic packet.
  bool has_gating = false;
  GatingResult gating{};
  const bool fresh_packet = kf.has_acoustic_packet &&
                            kf.acoustic_packet.timestamp_boottime_ns > ws_->last_seen_acoustic_t_ns;
  if (fresh_packet) {
    ws_->last_seen_acoustic_t_ns = kf.acoustic_packet.timestamp_boottime_ns;
    const double dt_ak_s =
        static_cast<double>(kf.acoustic_packet.timestamp_boottime_ns - kf.timestamp_boottime_ns) *
        kNsToSec;
    const double prev_dt_s = ws_->has_prev_accepted_t
                                 ? (static_cast<double>(kf.acoustic_packet.timestamp_boottime_ns -
                                                        ws_->prev_accepted_t_ns) *
                                    kNsToSec)
                                 : 0.0;
    if (!GateAcousticCandidates(new_frame.state, ws_->plane, ws_->dt_clock_s, pred_cov_19,
                                kf.acoustic_packet, dt_ak_s, kf.gyro_at_kf_rad_s,
                                ws_->has_prev_accepted_tau, ws_->prev_accepted_tau_s, prev_dt_s,
                                cfg_, &gating)) {
      return false;
    }
    has_gating = true;
    if (gating.accepted && ws_->num_acoustic_links < kMaxAcousticLinks) {
      AcousticLink& acou_lnk = ws_->acoustic_links[ws_->num_acoustic_links++];
      acou_lnk.frame_k_id = new_frame.frame_id;
      acou_lnk.packet = kf.acoustic_packet;
      acou_lnk.dt_ak_s = dt_ak_s;
      acou_lnk.gyro_meas_rad_s = kf.gyro_at_kf_rad_s;
      acou_lnk.candidate =
          kf.acoustic_packet.candidates[static_cast<std::size_t>(gating.candidate_idx)];
      acou_lnk.variance_s2 = gating.variance_s2;

      ws_->has_prev_accepted_tau = true;
      ws_->prev_accepted_tau_s = gating.tau_echo_s;
      ws_->has_prev_accepted_t = true;
      ws_->prev_accepted_t_ns = kf.acoustic_packet.timestamp_boottime_ns;
    }
  }

  // 4. IRLS + LM optimization with floored damping.
  int solved_idx = 0;
  int num_lm_iters = 0;
  if (!SolveLm(cfg_, ws_.get(), &solved_idx, &num_lm_iters)) {
    return false;
  }
  const SystemBuffer& solved = ws_->sys_bufs[static_cast<std::size_t>(solved_idx)];
  const double inv_eps = std::max(cfg_.fej_svd_eps, kEigenPinvRelFloor);
  if (!SafeSymInvInPlace(solved.hessian, solved.dim, inv_eps, &ws_->linalg, &ws_->last_cov)) {
    return false;
  }
  ws_->last_cov_dim = solved.dim;
  ws_->has_last_cov = true;

  // Save solved diagnostics before reset/marginalization overwrites sys_bufs.
  const double solved_chi2_dof = solved.chi2_dof;
  const int solved_visual_inliers = solved.visual_inliers;

  // 5. Monitor 3-criterion Plane-Switch detection (Spec §4.2).
  const ResetReason reset_reason =
      CheckPlaneSwitch(cfg_, ws_.get(), kf, has_gating, gating, solved_chi2_dof);
  const bool reset_triggered = (reset_reason != ResetReason::kNone);
  MarginStrategy margin_strategy = MarginStrategy::kMarginOld;

  if (reset_triggered) {
    const AcousticPacket* pkt_ptr = fresh_packet ? &kf.acoustic_packet : nullptr;
    if (!PartialResetImpl(reset_reason, pkt_ptr, nullptr)) {
      return false;
    }
  } else if (ws_->num_window > cfg_.window_size) {
    if (ws_->num_window >= 3 &&
        !ws_->window[static_cast<std::size_t>(ws_->num_window - 2)].is_keyframe) {
      margin_strategy = MarginStrategy::kMarginSecondNew;
      if (!MarginalizeSecondNew(cfg_, ws_.get())) {
        return false;
      }
    } else {
      margin_strategy = MarginStrategy::kMarginOld;
      if (!MarginalizeOld(cfg_, ws_.get())) {
        return false;
      }
    }

    for (int k = 0; k < ws_->num_window; ++k) {
      ws_->sub_frame_ids[static_cast<std::size_t>(k)] =
          ws_->window[static_cast<std::size_t>(k)].frame_id;
      ws_->tmp_states[static_cast<std::size_t>(k)] = ws_->window[static_cast<std::size_t>(k)].state;
    }
    SystemBuffer& post_eval = ws_->sys_bufs[0];
    if (!AssembleSystem(cfg_, ws_.get(), ws_->sub_frame_ids.data(), ws_->num_window,
                        ws_->tmp_states.data(), ws_->plane, ws_->dt_clock_s, ws_->imu_links.data(),
                        ws_->num_imu_links, ws_->visual_links.data(), ws_->num_visual_links,
                        ws_->acoustic_links.data(), ws_->num_acoustic_links, &ws_->ActivePrior(),
                        true, &post_eval)) {
      return false;
    }
    if (!SafeSymInvInPlace(post_eval.hessian, post_eval.dim, inv_eps, &ws_->linalg,
                           &ws_->last_cov)) {
      return false;
    }
    ws_->last_cov_dim = post_eval.dim;
    ws_->has_last_cov = true;
  }

  const int out_idx = ws_->num_window - 1;
  const WindowFrame& out_frame = ws_->window[static_cast<std::size_t>(out_idx)];
  double d_perp_m = 0.0;
  double sigma_d_m = 0.0;
  bool distance_valid = false;
  if (!ComputeWallDistanceOutput(out_frame.state, ws_->plane, ws_->last_cov, ws_->linalg, out_idx,
                                 ws_->num_window, cfg_,
                                 ws_->has_last_valid_distance ? &ws_->last_estimate : nullptr,
                                 &d_perp_m, &sigma_d_m, &distance_valid)) {
    return false;
  }

  SwfEstimate est{};
  est.initialized = true;
  est.timestamp_boottime_ns = kf.timestamp_boottime_ns;
  est.state = out_frame.state;
  est.plane = ws_->plane;
  est.dt_clock_s = ws_->dt_clock_s;
  est.d_perp_m = d_perp_m;
  est.sigma_d_m = sigma_d_m;
  est.distance_valid = distance_valid;
  est.chi2_dof = solved_chi2_dof;
  est.num_lm_iters = num_lm_iters;
  est.acoustic_accepted = has_gating && gating.accepted;
  est.acoustic_candidate_index = est.acoustic_accepted ? gating.candidate_idx : -1;
  est.visual_inliers = solved_visual_inliers;
  est.margin_strategy = margin_strategy;
  est.reset_triggered = reset_triggered;
  est.reset_reason = reset_reason;
  est.window_len = ws_->num_window;
  if (!est.IsValid()) {
    return false;
  }
  ws_->has_last_valid_distance = ws_->has_last_valid_distance || distance_valid;
  ws_->last_estimate = est;
  if (out != nullptr) {
    *out = est;
  }
  return true;
}

bool SwfBackend::CurrentEstimate(SwfEstimate* out) const {
  if (!initialized_ || ws_ == nullptr || out == nullptr) {
    return false;
  }
  *out = ws_->last_estimate;
  return true;
}

int SwfBackend::WindowSize() const {
  if (!initialized_ || ws_ == nullptr) {
    return 0;
  }
  return ws_->num_window;
}

}  // namespace dista::swf
