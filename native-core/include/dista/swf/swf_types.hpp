#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "dista/vio/imu_preintegration.hpp"
#include "dista/vio/so3.hpp"
#include "dista/vio/vio_types.hpp"

namespace dista::swf {

constexpr int kMinSwfWindow = 1;
constexpr int kDefaultSwfWindow = 10;
constexpr int kMaxSwfWindow = 15;
constexpr int kKeyframeStateDim = 15;
constexpr int kGlobalStateDim = 4;
constexpr int kMaxSwfDim = kKeyframeStateDim * kMaxSwfWindow + kGlobalStateDim;
constexpr int kEskfDim = 19;
constexpr int kEskfCloneDim = 25;
constexpr std::size_t kMaxAcousticCandidates = 16U;
constexpr std::size_t kMaxVisualObsPerKf = 128U;
constexpr double kSpeedOfSound0CMps = 331.3;
constexpr double kSpeedOfSoundTempCoeff = 0.606;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

using dista::vio::ImuNoiseConfig;
using dista::vio::ImuPreintegrationResult;
using dista::vio::NominalRBc;
using dista::vio::PoseState;

enum class MarginStrategy : std::uint8_t {
  kMarginOld = 0,
  kMarginSecondNew = 1,
};

enum class ResetReason : std::uint8_t {
  kNone = 0,
  kVisualInlierDrop = 1,
  kSonarStepJump = 2,
  kChi2DofBlowup = 3,
  kFrontendFlag = 4,
};

inline Eigen::Matrix3d DefaultRBc() {
  Eigen::Matrix3d r_bc;
  r_bc << 0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0;
  return r_bc;
}

struct SwfConfig {
  int window_size = kDefaultSwfWindow;
  double sigma_tau_0_s = 1.0e-5;
  double psr_min = 5.0;
  double kappa_psr = 10.0;
  double temp_default_c = 25.0;
  double sigma_temp_c = 4.0;
  bool has_ambient_temp_sensor = false;
  double sigma_px = 1.0;
  double lambda_0 = 25000.0;
  double lambda_th = 2500.0;
  double huber_delta = 1.345;
  double cauchy_delta = 2.385;
  double gating_chi2_threshold = 9.21;
  double v_sign_deadzone_mps = 0.05;
  double v_doppler_gate_mps = 0.25;
  double sigma_dt_prior_s = 0.050;
  int lm_max_iters = 5;
  double lm_damp_floor = 1.0e-6;
  double lm_init_lambda = 1.0e-3;
  double lm_step_tol = 1.0e-7;
  double fej_svd_eps = 1.0e-8;
  double reset_inlier_ratio = 0.40;
  double reset_chi2_dof = 5.0;
  int reset_n_fail = 3;
  double reset_sonar_jump_tol_m = 0.05;
  double z_min_m = 0.15;
  double ray_normal_eps = 1.0e-3;
  double gauge_pos_sigma_m = 1.0e-4;
  double gauge_yaw_sigma_rad = 1.0e-4;
  double init_normal_prior_sigma_rad = 25.0 * kDegToRad;
  double init_min_translation_m = 0.05;
  bool use_collocated_approx = false;
  double collocated_min_range_m = 0.60;
  Eigen::Vector3d p_bs_m = Eigen::Vector3d(0.0, -0.07, 0.0);
  Eigen::Vector3d p_bm_m = Eigen::Vector3d(0.0, 0.07, 0.0);
  Eigen::Matrix3d r_bc = DefaultRBc();
  Eigen::Vector3d p_bc_m = Eigen::Vector3d::Zero();
  ImuNoiseConfig imu{};

  [[nodiscard]] int StateDim() const {
    return kKeyframeStateDim * window_size + kGlobalStateDim;
  }

  [[nodiscard]] Eigen::Vector3d PAcousticMidpoint() const {
    return 0.5 * (p_bs_m + p_bm_m);
  }

  [[nodiscard]] bool IsValid() const {
    if (window_size < kMinSwfWindow || window_size > kMaxSwfWindow) {
      return false;
    }
    if (lm_max_iters <= 0 || reset_n_fail <= 0) {
      return false;
    }
    if (!std::isfinite(reset_inlier_ratio) || reset_inlier_ratio <= 0.0 ||
        reset_inlier_ratio > 1.0) {
      return false;
    }
    if (!std::isfinite(temp_default_c) || !std::isfinite(sigma_temp_c) || sigma_temp_c < 0.0 ||
        !std::isfinite(kappa_psr) || kappa_psr < 0.0 || !std::isfinite(lambda_0) ||
        lambda_0 < 0.0) {
      return false;
    }
    const std::array<double, 23> pos_floats = {
        sigma_tau_0_s,
        psr_min,
        sigma_px,
        lambda_th,
        huber_delta,
        cauchy_delta,
        gating_chi2_threshold,
        v_sign_deadzone_mps,
        v_doppler_gate_mps,
        sigma_dt_prior_s,
        lm_damp_floor,
        lm_init_lambda,
        lm_step_tol,
        fej_svd_eps,
        reset_chi2_dof,
        reset_sonar_jump_tol_m,
        z_min_m,
        ray_normal_eps,
        gauge_pos_sigma_m,
        gauge_yaw_sigma_rad,
        init_normal_prior_sigma_rad,
        init_min_translation_m,
        collocated_min_range_m,
    };
    for (double v : pos_floats) {
      if (!std::isfinite(v) || v <= 0.0) {
        return false;
      }
    }
    return p_bs_m.allFinite() && p_bm_m.allFinite() && p_bc_m.allFinite() && r_bc.allFinite() &&
           imu.IsValid();
  }
};

struct EskfConfig {
  SwfConfig swf{};
  double dt_random_walk_s_sqrt_hz = 1.0e-5;
  double init_pos_sigma_m = 1.0e-4;
  double init_vel_sigma_mps = 0.05;
  double init_rot_sigma_rad = 0.02;
  double init_bg_sigma_rad_s = 0.01;
  double init_ba_sigma_m_s2 = 0.1;
  double init_d_sigma_m = 0.10;
  double init_normal_sigma_rad = 25.0 * kDegToRad;
  double init_dt_sigma_s = 0.050;
  bool enable_stochastic_cloning = true;

  [[nodiscard]] bool IsValid() const {
    if (!swf.IsValid()) {
      return false;
    }
    const std::array<double, 9> pos_floats = {
        dt_random_walk_s_sqrt_hz, init_pos_sigma_m,      init_vel_sigma_mps,
        init_rot_sigma_rad,       init_bg_sigma_rad_s,   init_ba_sigma_m_s2,
        init_d_sigma_m,           init_normal_sigma_rad, init_dt_sigma_s,
    };
    for (double v : pos_floats) {
      if (!std::isfinite(v) || v <= 0.0) {
        return false;
      }
    }
    return true;
  }
};

struct PlaneState {
  Eigen::Vector3d normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  Eigen::Matrix<double, 3, 2> basis_bn = Eigen::Matrix<double, 3, 2>::Zero();
  double d_m = 0.0;

  [[nodiscard]] bool IsValid() const {
    return normal_w.allFinite() && basis_bn.allFinite() && std::isfinite(d_m) &&
           std::fabs(normal_w.norm() - 1.0) <= 1e-6;
  }
};

struct AcousticCandidate {
  double tau_echo_s = 0.0;
  double psr = 0.0;
  double radial_vel_mps = 0.0;

  [[nodiscard]] bool IsValid() const {
    return std::isfinite(tau_echo_s) && std::isfinite(psr) && std::isfinite(radial_vel_mps);
  }
};

struct AcousticPacket {
  std::int64_t timestamp_boottime_ns = 0;
  bool is_unclipped = true;
  bool has_temperature = false;
  double temperature_c = 25.0;
  std::size_t num_candidates = 0U;
  std::array<AcousticCandidate, kMaxAcousticCandidates> candidates{};

  [[nodiscard]] bool IsValid() const {
    if (timestamp_boottime_ns < 0 || (has_temperature && !std::isfinite(temperature_c))) {
      return false;
    }
    if (num_candidates > kMaxAcousticCandidates) {
      return false;
    }
    for (std::size_t i = 0U; i < num_candidates; ++i) {
      if (!candidates[i].IsValid()) {
        return false;
      }
    }
    return true;
  }
};

struct VisualObservation {
  std::int64_t track_id = 0;
  Eigen::Vector2d u_bar_i = Eigen::Vector2d::Zero();
  Eigen::Vector2d u_bar_j = Eigen::Vector2d::Zero();
  double lambda_min = 0.0;
  double fx_px = 1.0;
  double fy_px = 1.0;
  bool has_covariance = false;
  Eigen::Matrix2d covariance_2x2 = Eigen::Matrix2d::Identity();

  [[nodiscard]] bool IsValid() const {
    if (!u_bar_i.allFinite() || !u_bar_j.allFinite()) {
      return false;
    }
    if (!std::isfinite(lambda_min) || lambda_min < 0.0) {
      return false;
    }
    if (!std::isfinite(fx_px) || fx_px <= 0.0 || !std::isfinite(fy_px) || fy_px <= 0.0) {
      return false;
    }
    if (has_covariance && !covariance_2x2.allFinite()) {
      return false;
    }
    return true;
  }
};

struct KeyframeInput {
  std::int64_t frame_id = 0;
  std::int64_t timestamp_boottime_ns = 0;
  bool is_keyframe = true;
  bool has_imu_preint = false;
  ImuPreintegrationResult imu_preint{};
  std::size_t num_visual_obs = 0U;
  std::array<VisualObservation, kMaxVisualObsPerKf> visual_obs{};
  bool has_ref_frame_id = false;
  std::int64_t ref_frame_id = 0;
  Eigen::Vector3d gyro_at_kf_rad_s = Eigen::Vector3d::Zero();
  double inlier_ratio_model = 1.0;
  bool plane_switch_detected_frontend = false;
  bool has_acoustic_packet = false;
  AcousticPacket acoustic_packet{};

  [[nodiscard]] bool IsValid() const {
    if (frame_id < 0 || timestamp_boottime_ns < 0 || !gyro_at_kf_rad_s.allFinite()) {
      return false;
    }
    if (!std::isfinite(inlier_ratio_model) || inlier_ratio_model < 0.0 ||
        inlier_ratio_model > 1.0) {
      return false;
    }
    if (has_imu_preint && imu_preint.imu_valid &&
        (!std::isfinite(imu_preint.dt_ij_s) || imu_preint.dt_ij_s <= 0.0 ||
         !imu_preint.delta_r.allFinite() || !imu_preint.delta_v_m_s.allFinite() ||
         !imu_preint.delta_p_m.allFinite() || !imu_preint.covariance_15x15.allFinite() ||
         !imu_preint.covariance_9x9.allFinite() || !imu_preint.bg_bar_rad_s.allFinite() ||
         !imu_preint.ba_bar_m_s2.allFinite() || !imu_preint.j_r_bg.allFinite() ||
         !imu_preint.j_v_bg.allFinite() || !imu_preint.j_v_ba.allFinite() ||
         !imu_preint.j_p_bg.allFinite() || !imu_preint.j_p_ba.allFinite())) {
      return false;
    }
    if (num_visual_obs > kMaxVisualObsPerKf) {
      return false;
    }
    for (std::size_t i = 0U; i < num_visual_obs; ++i) {
      if (!visual_obs[i].IsValid()) {
        return false;
      }
    }
    if (has_acoustic_packet && !acoustic_packet.IsValid()) {
      return false;
    }
    return true;
  }
};

struct WallDistanceResult {
  double d_perp_m = 0.0;
  double sigma_d_m = 0.0;
  bool valid = false;
};

struct SwfEstimate {
  bool initialized = false;
  std::int64_t timestamp_boottime_ns = 0;
  PoseState state{};
  PlaneState plane{};
  double dt_clock_s = 0.0;
  double d_perp_m = 0.0;
  double sigma_d_m = 0.0;
  double chi2_dof = 0.0;
  int num_lm_iters = 0;
  bool acoustic_accepted = false;
  int visual_inliers = 0;
  MarginStrategy margin_strategy = MarginStrategy::kMarginOld;
  bool reset_triggered = false;
  ResetReason reset_reason = ResetReason::kNone;
  int window_len = 0;
  // False: not a valid measurement; distance/sigma held from last observable result, if any.
  bool distance_valid = false;
  int acoustic_candidate_index = -1;  // Diagnostic index in the supplied packet, if accepted.

  [[nodiscard]] bool IsValid() const {
    return std::isfinite(dt_clock_s) && std::isfinite(d_perp_m) && std::isfinite(sigma_d_m) &&
           sigma_d_m >= 0.0 && std::isfinite(chi2_dof) && num_lm_iters >= 0 &&
           visual_inliers >= 0 && window_len >= 0 && state.IsFinite() && plane.IsValid();
  }
};

struct EskfEstimate {
  bool initialized = false;
  std::int64_t timestamp_boottime_ns = 0;
  PoseState state{};
  PlaneState plane{};
  double dt_clock_s = 0.0;
  double d_perp_m = 0.0;
  double sigma_d_m = 0.0;
  Eigen::Matrix<double, kEskfDim, kEskfDim> covariance_19x19 =
      Eigen::Matrix<double, kEskfDim, kEskfDim>::Zero();
  bool acoustic_accepted = false;
  int visual_inliers = 0;
  bool clone_active = false;

  [[nodiscard]] bool IsValid() const {
    return std::isfinite(dt_clock_s) && std::isfinite(d_perp_m) && std::isfinite(sigma_d_m) &&
           sigma_d_m >= 0.0 && visual_inliers >= 0 && state.IsFinite() && plane.IsValid() &&
           covariance_19x19.allFinite();
  }
};

}  // namespace dista::swf
