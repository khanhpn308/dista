#include "dista/swf/adaptive_eskf.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "dista/swf/swf_factors.hpp"
#include "dista/vio/so3.hpp"

namespace dista::swf {

namespace {

constexpr double kNsPerSec = 1.0e9;
constexpr double kMinCov2x2Eval = 1.0e-18;
// Same relative eigen noise floor as the SWF information eigendecomposition.
constexpr double kCovRelTol = 1.0e-13;

template <int N>
bool CovarianceIsValid(const Eigen::Matrix<double, N, N>& cov) {
  if (!cov.allFinite()) {
    return false;
  }
  const double tol = kCovRelTol * cov.cwiseAbs().maxCoeff();
  if ((cov - cov.transpose()).cwiseAbs().maxCoeff() > tol) {
    return false;
  }
  const Eigen::Matrix<double, N, N> symmetric = 0.5 * (cov + cov.transpose());
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, N, N>> solver(symmetric,
                                                                          Eigen::EigenvaluesOnly);
  return solver.info() == Eigen::Success && solver.eigenvalues().minCoeff() >= -tol;
}

bool AdvanceTimestamp(std::int64_t current, double dt_s, std::int64_t* next) {
  const double rounded = std::round(dt_s * kNsPerSec);
  // int64 max rounds up to 2^63 as double: the upper bound is exclusive.
  if (!std::isfinite(rounded) || rounded < 0.0 ||
      rounded >= static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
    return false;
  }
  const auto increment = static_cast<std::int64_t>(rounded);
  if (increment > std::numeric_limits<std::int64_t>::max() - current) {
    return false;
  }
  *next = current + increment;
  return true;
}

template <int N>
void SymmetrizeFixed(Eigen::Matrix<double, N, N>* mat) {
  for (int j = 0; j < N; ++j) {
    for (int i = j + 1; i < N; ++i) {
      const double avg = 0.5 * ((*mat)(i, j) + (*mat)(j, i));
      (*mat)(i, j) = avg;
      (*mat)(j, i) = avg;
    }
  }
}

bool InvertSpd2x2(const Eigen::Matrix2d& mat, Eigen::Matrix2d* out_inv) {
  const double a = mat(0, 0);
  const double b = 0.5 * (mat(0, 1) + mat(1, 0));
  const double d = mat(1, 1);
  const double det = a * d - b * b;
  const double scale = std::max({a, d, kMinCov2x2Eval});
  if (!std::isfinite(det) || a <= kMinCov2x2Eval || d <= kMinCov2x2Eval ||
      det <= kMinCov2x2Eval * scale) {
    return false;
  }
  const double inv_det = 1.0 / det;
  (*out_inv)(0, 0) = d * inv_det;
  (*out_inv)(0, 1) = -b * inv_det;
  (*out_inv)(1, 0) = -b * inv_det;
  (*out_inv)(1, 1) = a * inv_det;
  return out_inv->allFinite();
}

bool PreintIsFinite(const vio::ImuPreintegrationResult& preint) {
  return preint.delta_r.allFinite() && preint.delta_v_m_s.allFinite() &&
         preint.delta_p_m.allFinite() && std::isfinite(preint.dt_ij_s) &&
         preint.covariance_15x15.allFinite() && preint.bg_bar_rad_s.allFinite() &&
         preint.ba_bar_m_s2.allFinite() && preint.j_r_bg.allFinite() && preint.j_v_bg.allFinite() &&
         preint.j_v_ba.allFinite() && preint.j_p_bg.allFinite() && preint.j_p_ba.allFinite();
}

}  // namespace

struct AdaptiveEskf::Workspace {};

AdaptiveEskf::AdaptiveEskf() = default;
AdaptiveEskf::~AdaptiveEskf() = default;
AdaptiveEskf::AdaptiveEskf(AdaptiveEskf&&) noexcept = default;
AdaptiveEskf& AdaptiveEskf::operator=(AdaptiveEskf&&) noexcept = default;

bool AdaptiveEskf::Init(const EskfConfig& cfg) {
  if (!cfg.IsValid()) {
    return false;
  }
  cfg_ = cfg;
  ws_ = std::make_unique<Workspace>();
  initialized_ = false;
  clone_active_ = false;
  has_last_acoustic_ = false;
  last_acoustic_t_ns_ = 0;
  last_seen_acoustic_t_ns_ = -1;
  last_acoustic_tau_s_ = 0.0;
  last_acoustic_accepted_ = false;
  last_visual_inliers_ = 0;
  return true;
}

bool AdaptiveEskf::IsInitialized() const {
  return initialized_;
}

Eigen::Matrix<double, kEskfDim, kEskfDim> AdaptiveEskf::BuildDefaultCovariance() const {
  Eigen::Matrix<double, kEskfDim, kEskfDim> cov = Eigen::Matrix<double, kEskfDim, kEskfDim>::Zero();
  const double rot_var = cfg_.init_rot_sigma_rad * cfg_.init_rot_sigma_rad;
  const double pos_var = cfg_.init_pos_sigma_m * cfg_.init_pos_sigma_m;
  const double vel_var = cfg_.init_vel_sigma_mps * cfg_.init_vel_sigma_mps;
  const double bg_var = cfg_.init_bg_sigma_rad_s * cfg_.init_bg_sigma_rad_s;
  const double ba_var = cfg_.init_ba_sigma_m_s2 * cfg_.init_ba_sigma_m_s2;
  const double n_var = cfg_.init_normal_sigma_rad * cfg_.init_normal_sigma_rad;
  const double d_var = cfg_.init_d_sigma_m * cfg_.init_d_sigma_m;
  const double dt_var = cfg_.init_dt_sigma_s * cfg_.init_dt_sigma_s;

  for (int i = 0; i < 3; ++i) {
    cov(i, i) = rot_var;
    cov(3 + i, 3 + i) = pos_var;
    cov(6 + i, 6 + i) = vel_var;
    cov(9 + i, 9 + i) = bg_var;
    cov(12 + i, 12 + i) = ba_var;
  }
  cov(15, 15) = n_var;
  cov(16, 16) = n_var;
  cov(17, 17) = d_var;
  cov(18, 18) = dt_var;
  return cov;
}

bool AdaptiveEskf::Initialize(const vio::PoseState& init_state, const PlaneState& init_plane,
                              std::int64_t t_ns, double init_dt_clock_s,
                              const Eigen::Matrix<double, kEskfDim, kEskfDim>* cov_19x19,
                              EskfEstimate* out) {
  if (ws_ == nullptr) {
    return false;
  }
  if (t_ns < 0 || !init_state.IsFinite() || !init_plane.IsValid() ||
      !std::isfinite(init_dt_clock_s)) {
    return false;
  }

  Eigen::Matrix<double, kEskfDim, kEskfDim> cov;
  if (cov_19x19 == nullptr) {
    cov = BuildDefaultCovariance();
    if (!cov.allFinite()) {
      return false;
    }
  } else {
    if (!CovarianceIsValid(*cov_19x19)) {
      return false;
    }
    cov = *cov_19x19;
    SymmetrizeFixed(&cov);
  }

  state_ = init_state;
  plane_ = init_plane;
  dt_clock_s_ = init_dt_clock_s;
  timestamp_ns_ = t_ns;
  p19_ = cov;
  p25_.setZero();
  p25_.topLeftCorner<kEskfDim, kEskfDim>() = cov;

  clone_active_ = false;
  r_clone_.setIdentity();
  p_clone_.setZero();
  has_last_acoustic_ = false;
  last_acoustic_t_ns_ = 0;
  last_seen_acoustic_t_ns_ = -1;
  last_acoustic_tau_s_ = 0.0;
  last_acoustic_accepted_ = false;
  last_visual_inliers_ = 0;
  initialized_ = true;

  if (out != nullptr) {
    return CurrentEstimate(out);
  }
  return true;
}

bool AdaptiveEskf::PredictFromImuSample(const Eigen::Vector3d& gyro_rad_s,
                                        const Eigen::Vector3d& acc_m_s2, double dt_s) {
  if (!initialized_ || !gyro_rad_s.allFinite() || !acc_m_s2.allFinite() || !std::isfinite(dt_s) ||
      dt_s <= 0.0) {
    return false;
  }

  std::int64_t next_timestamp = 0;
  if (!AdvanceTimestamp(timestamp_ns_, dt_s, &next_timestamp)) {
    return false;
  }
  const ImuNoiseConfig& imu_cfg = cfg_.swf.imu;
  const Eigen::Vector3d g_w = imu_cfg.GravityWorldMS2();
  const Eigen::Matrix3d r_old = state_.rotation_wb;
  const Eigen::Vector3d p_old = state_.position_w_m;
  const Eigen::Vector3d v_old = state_.velocity_w_m_s;

  const Eigen::Vector3d omega_hat = gyro_rad_s - state_.gyro_bias_rad_s;
  const Eigen::Vector3d acc_hat = acc_m_s2 - state_.acc_bias_m_s2;
  const Eigen::Vector3d phi = omega_hat * dt_s;
  const Eigen::Matrix3d d_r = vio::ExpSo3(phi);
  const Eigen::Matrix3d j_r = vio::RightJacobianSo3(phi);
  const double dt2 = dt_s * dt_s;

  const Eigen::Vector3d acc_w = r_old * acc_hat + g_w;
  const Eigen::Vector3d p_new = p_old + v_old * dt_s + 0.5 * acc_w * dt2;
  const Eigen::Vector3d v_new = v_old + acc_w * dt_s;
  const Eigen::Matrix3d r_new = r_old * d_r;
  if (!p_new.allFinite() || !v_new.allFinite() || !r_new.allFinite()) {
    return false;
  }

  const Eigen::Matrix3d r_acc_skew = r_old * vio::Skew(acc_hat);
  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();

  Eigen::Matrix<double, kEskfDim, kEskfDim> f19 =
      Eigen::Matrix<double, kEskfDim, kEskfDim>::Identity();
  f19.block<3, 3>(0, 0) = d_r.transpose();
  f19.block<3, 3>(0, 9) = -j_r * dt_s;
  f19.block<3, 3>(3, 0) = -0.5 * r_acc_skew * dt2;
  f19.block<3, 3>(3, 6) = eye3 * dt_s;
  f19.block<3, 3>(3, 12) = -0.5 * r_old * dt2;
  f19.block<3, 3>(6, 0) = -r_acc_skew * dt_s;
  f19.block<3, 3>(6, 12) = -r_old * dt_s;

  Eigen::Matrix<double, kEskfDim, 13> g_mat = Eigen::Matrix<double, kEskfDim, 13>::Zero();
  g_mat.block<3, 3>(0, 0) = -j_r * dt_s;
  g_mat.block<3, 3>(3, 3) = -0.5 * r_old * dt2;
  g_mat.block<3, 3>(6, 3) = -r_old * dt_s;
  g_mat.block<3, 3>(9, 6) = eye3;
  g_mat.block<3, 3>(12, 9) = eye3;
  g_mat(18, 12) = 1.0;

  Eigen::Matrix<double, 13, 13> q_d = Eigen::Matrix<double, 13, 13>::Zero();
  const double qg = (imu_cfg.sigma_g_rad_s_sqrt_hz * imu_cfg.sigma_g_rad_s_sqrt_hz) / dt_s;
  const double qa = (imu_cfg.sigma_a_m_s2_sqrt_hz * imu_cfg.sigma_a_m_s2_sqrt_hz) / dt_s;
  const double qbg = (imu_cfg.sigma_bg_rad_s2_sqrt_hz * imu_cfg.sigma_bg_rad_s2_sqrt_hz) * dt_s;
  const double qba = (imu_cfg.sigma_ba_m_s3_sqrt_hz * imu_cfg.sigma_ba_m_s3_sqrt_hz) * dt_s;
  const double qdt = (cfg_.dt_random_walk_s_sqrt_hz * cfg_.dt_random_walk_s_sqrt_hz) * dt_s;
  for (int i = 0; i < 3; ++i) {
    q_d(i, i) = qg;
    q_d(3 + i, 3 + i) = qa;
    q_d(6 + i, 6 + i) = qbg;
    q_d(9 + i, 9 + i) = qba;
  }
  q_d(12, 12) = qdt;

  const Eigen::Matrix<double, kEskfDim, kEskfDim> q19 = g_mat * q_d * g_mat.transpose();
  if (clone_active_) {
    Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> p_next = p25_;
    const Eigen::Matrix<double, kEskfDim, kEskfDim> p_cc = p25_.topLeftCorner<kEskfDim, kEskfDim>();
    const Eigen::Matrix<double, kEskfDim, 6> p_cx = p25_.block<kEskfDim, 6>(0, kEskfDim);
    p_next.topLeftCorner<kEskfDim, kEskfDim>().noalias() = f19 * p_cc * f19.transpose() + q19;
    const Eigen::Matrix<double, kEskfDim, 6> p_cx_new = f19 * p_cx;
    p_next.block<kEskfDim, 6>(0, kEskfDim) = p_cx_new;
    p_next.block<6, kEskfDim>(kEskfDim, 0) = p_cx_new.transpose();
    SymmetrizeFixed(&p_next);
    if (!p_next.allFinite()) {
      return false;
    }
    p25_ = p_next;
    p19_ = p25_.topLeftCorner<kEskfDim, kEskfDim>();
  } else {
    Eigen::Matrix<double, kEskfDim, kEskfDim> p_next;
    p_next.noalias() = f19 * p19_ * f19.transpose() + q19;
    SymmetrizeFixed(&p_next);
    if (!p_next.allFinite()) {
      return false;
    }
    p19_ = p_next;
  }

  state_.rotation_wb = r_new;
  state_.position_w_m = p_new;
  state_.velocity_w_m_s = v_new;
  timestamp_ns_ = next_timestamp;
  return true;
}

bool AdaptiveEskf::PredictFromPreintegration(const vio::ImuPreintegrationResult& preint) {
  if (!initialized_ || !PreintIsFinite(preint) || preint.dt_ij_s < 0.0 ||
      !CovarianceIsValid(preint.covariance_15x15)) {
    return false;
  }
  const double dt = preint.dt_ij_s;
  if (dt == 0.0) {
    return true;
  }
  std::int64_t next_timestamp = 0;
  if (!AdvanceTimestamp(timestamp_ns_, dt, &next_timestamp)) {
    return false;
  }

  const Eigen::Vector3d g_w = cfg_.swf.imu.GravityWorldMS2();
  const Eigen::Matrix3d r_old = state_.rotation_wb;
  const Eigen::Vector3d p_old = state_.position_w_m;
  const Eigen::Vector3d v_old = state_.velocity_w_m_s;

  const Eigen::Vector3d dbg = state_.gyro_bias_rad_s - preint.bg_bar_rad_s;
  const Eigen::Vector3d dba = state_.acc_bias_m_s2 - preint.ba_bar_m_s2;
  const Eigen::Vector3d phi_bg = preint.j_r_bg * dbg;
  const Eigen::Matrix3d d_r_corr = preint.delta_r * vio::ExpSo3(phi_bg);
  const Eigen::Vector3d d_v_corr = preint.delta_v_m_s + preint.j_v_bg * dbg + preint.j_v_ba * dba;
  const Eigen::Vector3d d_p_corr = preint.delta_p_m + preint.j_p_bg * dbg + preint.j_p_ba * dba;
  const double dt2 = dt * dt;

  const Eigen::Matrix3d r_new = r_old * d_r_corr;
  const Eigen::Vector3d v_new = v_old + g_w * dt + r_old * d_v_corr;
  const Eigen::Vector3d p_new = p_old + v_old * dt + 0.5 * g_w * dt2 + r_old * d_p_corr;
  if (!r_new.allFinite() || !v_new.allFinite() || !p_new.allFinite()) {
    return false;
  }

  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, kEskfDim, kEskfDim> f19 =
      Eigen::Matrix<double, kEskfDim, kEskfDim>::Identity();
  f19.block<3, 3>(0, 0) = d_r_corr.transpose();
  f19.block<3, 3>(0, 9) = vio::RightJacobianSo3(phi_bg) * preint.j_r_bg;
  f19.block<3, 3>(3, 0) = -r_old * vio::Skew(d_p_corr);
  f19.block<3, 3>(3, 6) = eye3 * dt;
  f19.block<3, 3>(3, 9) = r_old * preint.j_p_bg;
  f19.block<3, 3>(3, 12) = r_old * preint.j_p_ba;
  f19.block<3, 3>(6, 0) = -r_old * vio::Skew(d_v_corr);
  f19.block<3, 3>(6, 9) = r_old * preint.j_v_bg;
  f19.block<3, 3>(6, 12) = r_old * preint.j_v_ba;

  // Reorder preint covariance [dphi, dv, dp, dbg, dba] -> ESKF [dphi, dp, dv, dbg, dba].
  Eigen::Matrix<double, kEskfDim, 15> g_map = Eigen::Matrix<double, kEskfDim, 15>::Zero();
  g_map.block<3, 3>(0, 0) = eye3;
  g_map.block<3, 3>(3, 6) = r_old;
  g_map.block<3, 3>(6, 3) = r_old;
  g_map.block<3, 3>(9, 9) = eye3;
  g_map.block<3, 3>(12, 12) = eye3;

  Eigen::Matrix<double, kEskfDim, kEskfDim> q19;
  q19.noalias() = g_map * preint.covariance_15x15 * g_map.transpose();
  q19(18, 18) += (cfg_.dt_random_walk_s_sqrt_hz * cfg_.dt_random_walk_s_sqrt_hz) * dt;

  if (clone_active_) {
    Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> p_next = p25_;
    const Eigen::Matrix<double, kEskfDim, kEskfDim> p_cc = p25_.topLeftCorner<kEskfDim, kEskfDim>();
    const Eigen::Matrix<double, kEskfDim, 6> p_cx = p25_.block<kEskfDim, 6>(0, kEskfDim);
    p_next.topLeftCorner<kEskfDim, kEskfDim>().noalias() = f19 * p_cc * f19.transpose() + q19;
    const Eigen::Matrix<double, kEskfDim, 6> p_cx_new = f19 * p_cx;
    p_next.block<kEskfDim, 6>(0, kEskfDim) = p_cx_new;
    p_next.block<6, kEskfDim>(kEskfDim, 0) = p_cx_new.transpose();
    SymmetrizeFixed(&p_next);
    if (!p_next.allFinite()) {
      return false;
    }
    p25_ = p_next;
    p19_ = p25_.topLeftCorner<kEskfDim, kEskfDim>();
  } else {
    Eigen::Matrix<double, kEskfDim, kEskfDim> p_next;
    p_next.noalias() = f19 * p19_ * f19.transpose() + q19;
    SymmetrizeFixed(&p_next);
    if (!p_next.allFinite()) {
      return false;
    }
    p19_ = p_next;
  }

  state_.rotation_wb = r_new;
  state_.velocity_w_m_s = v_new;
  state_.position_w_m = p_new;
  timestamp_ns_ = next_timestamp;
  return true;
}

bool AdaptiveEskf::ClonePose() {
  if (!initialized_) {
    return false;
  }
  if (!cfg_.enable_stochastic_cloning) {
    return true;
  }
  if (clone_active_) {
    MarginalizeClone();
  }

  p25_.topLeftCorner<kEskfDim, kEskfDim>() = p19_;
  p25_.block<kEskfDim, 6>(0, kEskfDim) = p19_.block<kEskfDim, 6>(0, 0);
  p25_.block<6, kEskfDim>(kEskfDim, 0) = p19_.block<6, kEskfDim>(0, 0);
  p25_.block<6, 6>(kEskfDim, kEskfDim) = p19_.block<6, 6>(0, 0);
  SymmetrizeFixed(&p25_);
  p19_ = p25_.topLeftCorner<kEskfDim, kEskfDim>();

  r_clone_ = state_.rotation_wb;
  p_clone_ = state_.position_w_m;
  clone_active_ = true;
  return true;
}

void AdaptiveEskf::MarginalizeClone() {
  if (!clone_active_) {
    return;
  }
  p19_ = p25_.topLeftCorner<kEskfDim, kEskfDim>();
  SymmetrizeFixed(&p19_);
  r_clone_.setIdentity();
  p_clone_.setZero();
  clone_active_ = false;
}

bool AdaptiveEskf::InjectAndReset(const Eigen::Matrix<double, kEskfCloneDim, 1>& dx,
                                  const Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>& p_upd,
                                  int dim) {
  if (!dx.head(dim).allFinite() || !p_upd.topLeftCorner(dim, dim).allFinite()) {
    return false;
  }

  const Eigen::Vector3d dphi = dx.segment<3>(0);
  const Eigen::Vector3d dp = dx.segment<3>(3);
  const Eigen::Vector3d dv = dx.segment<3>(6);
  const Eigen::Vector3d dbg = dx.segment<3>(9);
  const Eigen::Vector3d dba = dx.segment<3>(12);
  const Eigen::Vector2d dxi_pi = dx.segment<2>(15);
  const double dd = dx(17);
  const double ddt = dx(18);

  const Eigen::Vector3d n_old = plane_.normal_w;
  const Eigen::Matrix<double, 3, 2> b_old = plane_.basis_bn;

  const Eigen::Matrix3d r_new = state_.rotation_wb * vio::ExpSo3(dphi);
  const Eigen::Vector3d p_new_vec = state_.position_w_m + dp;
  const Eigen::Vector3d v_new = state_.velocity_w_m_s + dv;
  const Eigen::Vector3d bg_new = state_.gyro_bias_rad_s + dbg;
  const Eigen::Vector3d ba_new = state_.acc_bias_m_s2 + dba;

  Eigen::Vector3d n_new = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 3, 2> b_new = Eigen::Matrix<double, 3, 2>::Zero();
  double d_new = 0.0;
  if (!vio::PlaneBoxplus(n_old, b_old, plane_.d_m, dxi_pi, dd, &n_new, &b_new, &d_new)) {
    return false;
  }
  const double dt_new = dt_clock_s_ + ddt;

  Eigen::Matrix3d r_pt = Eigen::Matrix3d::Identity();
  if (!vio::ParallelTransportRotation(n_old, n_new, &r_pt)) {
    return false;
  }

  Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> g_reset =
      Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>::Identity();
  g_reset.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() - 0.5 * vio::Skew(dphi);
  g_reset.block<2, 2>(15, 15) = b_new.transpose() * r_pt * b_old;

  Eigen::Matrix3d r_clone_new = r_clone_;
  Eigen::Vector3d p_clone_new = p_clone_;
  if (clone_active_ && dim == kEskfCloneDim) {
    const Eigen::Vector3d dphi_clone = dx.segment<3>(19);
    const Eigen::Vector3d dp_clone = dx.segment<3>(22);
    r_clone_new = r_clone_ * vio::ExpSo3(dphi_clone);
    p_clone_new = p_clone_ + dp_clone;
    g_reset.block<3, 3>(19, 19) = Eigen::Matrix3d::Identity() - 0.5 * vio::Skew(dphi_clone);
  }

  if (!r_new.allFinite() || !p_new_vec.allFinite() || !v_new.allFinite() || !bg_new.allFinite() ||
      !ba_new.allFinite() || !n_new.allFinite() || !b_new.allFinite() || !std::isfinite(d_new) ||
      !std::isfinite(dt_new) || !r_clone_new.allFinite() || !p_clone_new.allFinite()) {
    return false;
  }

  if (clone_active_ && dim == kEskfCloneDim) {
    Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> p_new;
    p_new.noalias() = g_reset * p_upd * g_reset.transpose();
    SymmetrizeFixed(&p_new);
    if (!p_new.allFinite()) {
      return false;
    }
    p25_ = p_new;
    p19_ = p25_.topLeftCorner<kEskfDim, kEskfDim>();
    r_clone_ = r_clone_new;
    p_clone_ = p_clone_new;
  } else {
    Eigen::Matrix<double, kEskfDim, kEskfDim> p_new;
    const auto g19 = g_reset.topLeftCorner<kEskfDim, kEskfDim>();
    p_new.noalias() = g19 * p_upd.topLeftCorner<kEskfDim, kEskfDim>() * g19.transpose();
    SymmetrizeFixed(&p_new);
    if (!p_new.allFinite()) {
      return false;
    }
    p19_ = p_new;
  }

  state_.rotation_wb = r_new;
  state_.position_w_m = p_new_vec;
  state_.velocity_w_m_s = v_new;
  state_.gyro_bias_rad_s = bg_new;
  state_.acc_bias_m_s2 = ba_new;
  plane_.normal_w = n_new;
  plane_.basis_bn = b_new;
  plane_.d_m = d_new;
  dt_clock_s_ = dt_new;
  return true;
}

bool AdaptiveEskf::ApplyJosephUpdate1D(const Eigen::Matrix<double, 1, kEskfCloneDim>& h_row,
                                       int dim, double innov, double r_eff) {
  if (!std::isfinite(innov) || !std::isfinite(r_eff) || r_eff <= 0.0) {
    return false;
  }

  Eigen::Matrix<double, kEskfCloneDim, 1> ph_full = Eigen::Matrix<double, kEskfCloneDim, 1>::Zero();
  double s_val = 0.0;
  Eigen::Matrix<double, kEskfCloneDim, 1> k_full = Eigen::Matrix<double, kEskfCloneDim, 1>::Zero();
  Eigen::Matrix<double, kEskfCloneDim, 1> dx = Eigen::Matrix<double, kEskfCloneDim, 1>::Zero();
  Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> p_upd =
      Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>::Zero();

  if (dim == kEskfCloneDim) {
    ph_full.noalias() = p25_ * h_row.transpose();
    s_val = h_row.dot(ph_full) + r_eff;
    if (!std::isfinite(s_val) || s_val <= 0.0) {
      return false;
    }
    k_full = ph_full / s_val;
    if (!k_full.allFinite()) {
      return false;
    }
    dx = k_full * innov;
    if (!dx.allFinite()) {
      return false;
    }
    Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> ikh =
        Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>::Identity();
    ikh.noalias() -= k_full * h_row;
    p_upd.noalias() = ikh * p25_ * ikh.transpose() + r_eff * (k_full * k_full.transpose());
    if (!p_upd.allFinite()) {
      return false;
    }
  } else {
    const auto h19 = h_row.leftCols<kEskfDim>();
    ph_full.head<kEskfDim>().noalias() = p19_ * h19.transpose();
    s_val = h19.dot(ph_full.head<kEskfDim>()) + r_eff;
    if (!std::isfinite(s_val) || s_val <= 0.0) {
      return false;
    }
    k_full.head<kEskfDim>() = ph_full.head<kEskfDim>() / s_val;
    if (!k_full.head<kEskfDim>().allFinite()) {
      return false;
    }
    dx.head<kEskfDim>() = k_full.head<kEskfDim>() * innov;
    if (!dx.head<kEskfDim>().allFinite()) {
      return false;
    }
    Eigen::Matrix<double, kEskfDim, kEskfDim> ikh =
        Eigen::Matrix<double, kEskfDim, kEskfDim>::Identity();
    ikh.noalias() -= k_full.head<kEskfDim>() * h19;
    p_upd.topLeftCorner<kEskfDim, kEskfDim>().noalias() =
        ikh * p19_ * ikh.transpose() +
        r_eff * (k_full.head<kEskfDim>() * k_full.head<kEskfDim>().transpose());
    if (!p_upd.topLeftCorner<kEskfDim, kEskfDim>().allFinite()) {
      return false;
    }
  }

  return InjectAndReset(dx, p_upd, dim);
}

int AdaptiveEskf::UpdateVisual(const VisualObservation* observations, std::size_t count) {
  if (!initialized_ || ws_ == nullptr) {
    return 0;
  }
  if (!clone_active_ || observations == nullptr || count == 0U) {
    last_visual_inliers_ = 0;
    return 0;
  }

  vio::PoseState state_i{};
  state_i.rotation_wb = r_clone_;
  state_i.position_w_m = p_clone_;
  const SwfConfig& swf_cfg = cfg_.swf;

  const std::size_t max_count = std::min(count, kMaxVisualObsPerKf);
  int num_inliers = 0;

  // Decision Log D-14: exact 25x25 Information-Form Joseph update (Woodbury identity).
  // Avoids O(M^2) stack/heap innovation matrices while remaining exact for any PSD P25.
  Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> omega_z =
      Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>::Zero();
  Eigen::Matrix<double, kEskfCloneDim, 1> eta_z = Eigen::Matrix<double, kEskfCloneDim, 1>::Zero();

  for (std::size_t i = 0U; i < max_count; ++i) {
    const VisualObservation& obs = observations[i];
    if (!obs.IsValid() || obs.lambda_min < swf_cfg.lambda_th) {
      continue;
    }

    Eigen::Matrix2d cov;
    if (obs.has_covariance) {
      cov = obs.covariance_2x2;
      const double off = 0.5 * (cov(0, 1) + cov(1, 0));
      cov(0, 1) = off;
      cov(1, 0) = off;
      if (!cov.allFinite()) {
        continue;
      }
    } else {
      if (!ComputeVisualCovarianceNorm(obs.lambda_min, obs.fx_px, obs.fy_px, swf_cfg, &cov)) {
        continue;
      }
    }

    VisualFactorEval ev{};
    if (!EvaluateVisualFactor(state_i, state_, plane_, obs.u_bar_i, obs.u_bar_j, swf_cfg, nullptr,
                              nullptr, nullptr, &ev) ||
        !ev.valid) {
      continue;
    }

    // Decision Log D-07: r = z - h(X), so H = -J.
    Eigen::Matrix<double, 2, kEskfCloneDim> h_l = Eigen::Matrix<double, 2, kEskfCloneDim>::Zero();
    h_l.block<2, 3>(0, 0) = -ev.j_phi_j;
    h_l.block<2, 3>(0, 3) = -ev.j_p_j;
    h_l.block<2, 2>(0, 15) = -ev.j_xi_pi;
    h_l.block<2, 1>(0, 17) = -ev.j_d;
    h_l.block<2, 3>(0, 19) = -ev.j_phi_i;
    h_l.block<2, 3>(0, 22) = -ev.j_p_i;

    const Eigen::Vector2d& e_l = ev.residual;
    Eigen::Matrix2d s_l;
    s_l.noalias() = h_l * p25_ * h_l.transpose() + cov;
    const double s_off = 0.5 * (s_l(0, 1) + s_l(1, 0));
    s_l(0, 1) = s_off;
    s_l(1, 0) = s_off;
    if (!h_l.allFinite() || !e_l.allFinite() || !s_l.allFinite()) {
      continue;
    }

    Eigen::Matrix2d s_inv;
    Eigen::Matrix2d cov_inv;
    if (!InvertSpd2x2(s_l, &s_inv) || !InvertSpd2x2(cov, &cov_inv)) {
      continue;
    }

    const double maha2 = e_l.dot(s_inv * e_l);
    const double sq_norm_meas = e_l.dot(cov_inv * e_l);
    if (!std::isfinite(maha2) || !std::isfinite(sq_norm_meas) ||
        maha2 > swf_cfg.gating_chi2_threshold) {
      continue;
    }

    const RobustLossResult huber = HuberLossAndWeight(sq_norm_meas, swf_cfg.huber_delta);
    if (!std::isfinite(huber.weight) || huber.weight <= 0.0) {
      continue;
    }
    const Eigen::Matrix2d r_eff_inv = huber.weight * cov_inv;
    if (!r_eff_inv.allFinite()) {
      continue;
    }

    const Eigen::Matrix<double, kEskfCloneDim, 2> ht_r_inv = h_l.transpose() * r_eff_inv;
    omega_z.noalias() += ht_r_inv * h_l;
    eta_z.noalias() += ht_r_inv * e_l;
    ++num_inliers;
  }

  if (num_inliers == 0) {
    last_visual_inliers_ = 0;
    return 0;
  }

  SymmetrizeFixed(&omega_z);
  const Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> eye25 =
      Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>::Identity();
  Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> m_mat = eye25;
  m_mat.noalias() += p25_ * omega_z;
  if (!m_mat.allFinite() || !eta_z.allFinite()) {
    last_visual_inliers_ = 0;
    return 0;
  }

  Eigen::PartialPivLU<Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>> lu(m_mat);
  const Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> f_ikh = lu.solve(eye25);
  if (!f_ikh.allFinite()) {
    last_visual_inliers_ = 0;
    return 0;
  }

  Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> fp;
  fp.noalias() = f_ikh * p25_;
  Eigen::Matrix<double, kEskfCloneDim, 1> dx;
  dx.noalias() = fp * eta_z;
  if (!dx.allFinite()) {
    last_visual_inliers_ = 0;
    return 0;
  }

  Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> p_upd;
  p_upd.noalias() = f_ikh * p25_ * f_ikh.transpose() + fp * omega_z * fp.transpose();
  SymmetrizeFixed(&p_upd);
  const bool updated = InjectAndReset(dx, p_upd, kEskfCloneDim);
  last_visual_inliers_ = updated ? num_inliers : 0;
  return last_visual_inliers_;
}

bool AdaptiveEskf::UpdateAcoustic(const AcousticPacket& packet, double dt_ak_s,
                                  const Eigen::Vector3d& gyro_meas_rad_s) {
  if (!initialized_ || !gyro_meas_rad_s.allFinite() || !packet.IsValid()) {
    last_acoustic_accepted_ = false;
    return false;
  }
  if (packet.timestamp_boottime_ns <= last_seen_acoustic_t_ns_) {
    last_acoustic_accepted_ = false;
    return false;
  }
  last_seen_acoustic_t_ns_ = packet.timestamp_boottime_ns;
  if (!packet.is_unclipped || packet.num_candidates == 0U || !std::isfinite(dt_ak_s)) {
    last_acoustic_accepted_ = false;
    return false;
  }

  const SwfConfig& swf_cfg = cfg_.swf;
  const int dim = clone_active_ ? kEskfCloneDim : kEskfDim;
  const double v_r_pred = plane_.normal_w.dot(state_.velocity_w_m_s);
  const bool can_check_sign = std::fabs(v_r_pred) > swf_cfg.v_sign_deadzone_mps &&
                              has_last_acoustic_ &&
                              packet.timestamp_boottime_ns > last_acoustic_t_ns_;

  double best_nll = std::numeric_limits<double>::infinity();
  Eigen::Matrix<double, 1, kEskfCloneDim> best_h = Eigen::Matrix<double, 1, kEskfCloneDim>::Zero();
  double best_r = 0.0;
  double best_var_s2 = 0.0;
  double best_tau_s = 0.0;
  bool found = false;

  for (std::size_t i = 0U; i < packet.num_candidates; ++i) {
    const AcousticCandidate& cand = packet.candidates[i];
    const double var_s2 =
        ComputeAcousticVarianceS2(cand.tau_echo_s, cand.psr, packet.is_unclipped,
                                  packet.has_temperature, packet.temperature_c, swf_cfg);
    if (!std::isfinite(var_s2) || var_s2 <= 0.0) {
      continue;
    }

    if (std::fabs(cand.radial_vel_mps - v_r_pred) > swf_cfg.v_doppler_gate_mps) {
      continue;
    }

    if (can_check_sign) {
      const double delta_tau = cand.tau_echo_s - last_acoustic_tau_s_;
      if (delta_tau != 0.0 && delta_tau * (-v_r_pred) < 0.0) {
        continue;
      }
    }

    AcousticFactorEval ev{};
    if (!EvaluateAcousticFactor(state_, plane_, dt_clock_s_, cand.tau_echo_s, dt_ak_s,
                                gyro_meas_rad_s, packet.has_temperature, packet.temperature_c,
                                swf_cfg, nullptr, nullptr, nullptr, &ev) ||
        !ev.valid) {
      continue;
    }

    // Decision Log D-07: r = z - h(X), so H = -J.
    Eigen::Matrix<double, 1, kEskfCloneDim> h_row = Eigen::Matrix<double, 1, kEskfCloneDim>::Zero();
    h_row.segment<3>(0) = -ev.j_phi_k;
    h_row.segment<3>(3) = -ev.j_p_k;
    h_row.segment<3>(6) = -ev.j_v_k;
    h_row.segment<3>(9) = -ev.j_bg_k;
    h_row.segment<2>(15) = -ev.j_xi_pi;
    h_row(0, 17) = -ev.j_d(0, 0);
    h_row(0, 18) = -ev.j_dt(0, 0);

    const double p_proj =
        clone_active_
            ? (h_row * p25_ * h_row.transpose())(0, 0)
            : (h_row.leftCols<kEskfDim>() * p19_ * h_row.leftCols<kEskfDim>().transpose())(0, 0);
    const double s_innov = p_proj + var_s2;
    if (!std::isfinite(s_innov) || s_innov <= 0.0) {
      continue;
    }

    const double maha2 = (ev.residual * ev.residual) / s_innov;
    if (!std::isfinite(maha2) || maha2 > swf_cfg.gating_chi2_threshold) {
      continue;
    }

    const double nll = 0.5 * std::log(s_innov) + 0.5 * maha2;
    if (nll < best_nll) {
      best_nll = nll;
      best_h = h_row;
      best_r = ev.residual;
      best_var_s2 = var_s2;
      best_tau_s = cand.tau_echo_s;
      found = true;
    }
  }

  if (!found) {
    last_acoustic_accepted_ = false;
    return false;
  }

  const double sq_norm_meas = (best_r * best_r) / best_var_s2;
  const RobustLossResult cauchy = CauchyLossAndWeight(sq_norm_meas, swf_cfg.cauchy_delta);
  if (!std::isfinite(cauchy.weight) || cauchy.weight <= 0.0) {
    last_acoustic_accepted_ = false;
    return false;
  }
  const double r_eff = best_var_s2 / cauchy.weight;

  const bool accepted = ApplyJosephUpdate1D(best_h, dim, best_r, r_eff);
  last_acoustic_accepted_ = accepted;
  if (accepted) {
    has_last_acoustic_ = true;
    last_acoustic_t_ns_ = packet.timestamp_boottime_ns;
    last_acoustic_tau_s_ = best_tau_s;
  }
  return accepted;
}

bool AdaptiveEskf::CurrentEstimate(EskfEstimate* out) const {
  if (!initialized_ || out == nullptr) {
    return false;
  }

  constexpr std::array<int, 9> kDPerpIdx = {0, 1, 2, 3, 4, 5, 15, 16, 17};
  Eigen::Matrix<double, 9, 9> p_sub;
  for (int c = 0; c < 9; ++c) {
    for (int r = 0; r < 9; ++r) {
      p_sub(r, c) =
          p19_(kDPerpIdx[static_cast<std::size_t>(r)], kDPerpIdx[static_cast<std::size_t>(c)]);
    }
  }

  double d_perp_m = 0.0;
  Eigen::Matrix<double, 1, 9> j_d_perp = Eigen::Matrix<double, 1, 9>::Zero();
  if (!vio::WallDistanceAndJacobian(state_.rotation_wb, state_.position_w_m, cfg_.swf.p_bc_m,
                                    plane_.normal_w, plane_.basis_bn, plane_.d_m, &d_perp_m,
                                    &j_d_perp)) {
    return false;
  }

  double sigma_d_m = 0.0;
  if (!vio::GaugeInvariantDistanceSigma(j_d_perp, p_sub, &sigma_d_m)) {
    return false;
  }

  out->initialized = true;
  out->timestamp_boottime_ns = timestamp_ns_;
  out->state = state_;
  out->plane = plane_;
  out->dt_clock_s = dt_clock_s_;
  out->d_perp_m = d_perp_m;
  out->sigma_d_m = sigma_d_m;
  out->covariance_19x19 = p19_;
  out->acoustic_accepted = last_acoustic_accepted_;
  out->visual_inliers = last_visual_inliers_;
  out->clone_active = clone_active_;
  return true;
}

bool AdaptiveEskf::IsCloneActive() const {
  return clone_active_;
}

const Eigen::Matrix<double, kEskfDim, kEskfDim>& AdaptiveEskf::Covariance19x19() const {
  return p19_;
}

}  // namespace dista::swf
