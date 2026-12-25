#pragma once

#include <Eigen/Core>

#include "dista/swf/swf_types.hpp"
#include "dista/vio/imu_preintegration.hpp"
#include "dista/vio/vio_types.hpp"

namespace dista::swf {

struct RobustLossResult {
  double loss = 0.0;
  double weight = 1.0;
};

struct AcousticFactorEval {
  double residual = 0.0;
  Eigen::Matrix<double, 1, 3> j_phi_k = Eigen::Matrix<double, 1, 3>::Zero();
  Eigen::Matrix<double, 1, 3> j_p_k = Eigen::Matrix<double, 1, 3>::Zero();
  Eigen::Matrix<double, 1, 3> j_v_k = Eigen::Matrix<double, 1, 3>::Zero();
  Eigen::Matrix<double, 1, 3> j_bg_k = Eigen::Matrix<double, 1, 3>::Zero();
  Eigen::Matrix<double, 1, 2> j_xi_pi = Eigen::Matrix<double, 1, 2>::Zero();
  Eigen::Matrix<double, 1, 1> j_d = Eigen::Matrix<double, 1, 1>::Zero();
  Eigen::Matrix<double, 1, 1> j_dt = Eigen::Matrix<double, 1, 1>::Zero();
  double tau_pred_s = 0.0;
  bool valid = false;
};

struct VisualFactorEval {
  Eigen::Vector2d residual = Eigen::Vector2d::Zero();
  Eigen::Matrix<double, 2, 3> j_phi_i = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Matrix<double, 2, 3> j_p_i = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Matrix<double, 2, 3> j_phi_j = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Matrix<double, 2, 3> j_p_j = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Matrix<double, 2, 2> j_xi_pi = Eigen::Matrix<double, 2, 2>::Zero();
  Eigen::Matrix<double, 2, 1> j_d = Eigen::Matrix<double, 2, 1>::Zero();
  double z_i_m = 0.0;
  double p_cj_z_m = 0.0;
  bool valid = false;
};

// Huber robust loss rho_H(s) and IRLS weight min(1, delta / sqrt(s)) (Spec §5.1).
// Returns {0.0, 0.0} on non-finite inputs or delta <= 0.
[[nodiscard]] RobustLossResult HuberLossAndWeight(double sq_norm, double delta);

// Cauchy robust loss rho_C(s) and IRLS weight 1 / (1 + s / delta^2) (Spec §5.1).
// Returns {0.0, 0.0} on non-finite inputs or delta <= 0.
[[nodiscard]] RobustLossResult CauchyLossAndWeight(double sq_norm, double delta);

// Speed of sound c(T) = 331.3 + 0.606 * T [m/s] (Proposal §1.2).
[[nodiscard]] double SpeedOfSoundMps(double temp_c);

// Adaptive acoustic measurement variance sigma_acou^2 [s^2] (Spec §3.1 Eq. 75).
// Returns +infinity on clipped/non-finite inputs, tau_echo_s <= 0, or psr <= cfg.psr_min.
[[nodiscard]] double ComputeAcousticVarianceS2(double tau_echo_s, double psr, bool is_unclipped,
                                               bool has_temperature, double temperature_c,
                                               const SwfConfig& cfg);

// Evaluate image-source acoustic residual at current state and all 7 analytic Jacobian blocks
// at FEJ linearization point (when non-null) (Spec §3.1, §6.1, D-08).
[[nodiscard]] bool EvaluateAcousticFactor(const vio::PoseState& state_k, const PlaneState& plane,
                                          double dt_clock_s, double tau_echo_s, double dt_ak_s,
                                          const Eigen::Vector3d& gyro_meas_rad_s,
                                          bool has_temperature, double temperature_c,
                                          const SwfConfig& cfg, const vio::PoseState* fej_state_k,
                                          const PlaneState* fej_plane, const double* fej_dt_clock_s,
                                          AcousticFactorEval* out);

// Normalized 2x2 visual covariance per ADR-002 §2 and Spec §3.2 Eq. (85).
// Returns false when inputs are non-finite, focal lengths <= 0, or lambda_min < cfg.lambda_th.
[[nodiscard]] bool ComputeVisualCovarianceNorm(double lambda_min, double fx_px, double fy_px,
                                               const SwfConfig& cfg, Eigen::Matrix2d* out_cov);

// Evaluate Structureless Homography residual at current states and all 6 analytic Jacobian blocks
// at FEJ linearization points (when non-null) using explicit parallel-transported plane.basis_bn.
// Strict cheirality guards are enforced at both current and FEJ points (Spec §3.2, §6.2).
[[nodiscard]] bool EvaluateVisualFactor(const vio::PoseState& state_i,
                                        const vio::PoseState& state_j, const PlaneState& plane,
                                        const Eigen::Vector2d& u_bar_i,
                                        const Eigen::Vector2d& uv_bar_j, const SwfConfig& cfg,
                                        const vio::PoseState* fej_state_i,
                                        const vio::PoseState* fej_state_j,
                                        const PlaneState* fej_plane, VisualFactorEval* out);

// Evaluate 15D IMU factor with optional FEJ linearization states (Spec §3.3, §5.2, §6.3).
[[nodiscard]] bool EvaluateImuFactorFej(const vio::PoseState& state_i,
                                        const vio::PoseState& state_j,
                                        const vio::ImuPreintegrationResult& preint,
                                        const Eigen::Vector3d& gravity_w,
                                        const vio::PoseState* fej_state_i,
                                        const vio::PoseState* fej_state_j,
                                        vio::ImuFactorEvaluation* out);

// Compose two consecutive IMU preintegration segments a -> b and b -> c into a -> c
// for MARGIN_SECOND_NEW marginalization (Forster et al. 2017, Spec §5.2).
[[nodiscard]] bool RechainImuPreintegration(const vio::ImuPreintegrationResult& preint_ab,
                                            const vio::ImuPreintegrationResult& preint_bc,
                                            const vio::ImuNoiseConfig& noise_cfg,
                                            vio::ImuPreintegrationResult* out);

}  // namespace dista::swf
