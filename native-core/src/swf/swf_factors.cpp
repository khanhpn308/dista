#include "dista/swf/swf_factors.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "dista/vio/so3.hpp"

namespace dista::swf {

namespace {

constexpr double kMinQNormM = 1.0e-12;
constexpr double kPsrMarginFloor = 1.0e-6;

struct ImageSourceGeometry {
  Eigen::Matrix3d r_dt = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d r_a = Eigen::Matrix3d::Identity();
  Eigen::Vector3d s_w = Eigen::Vector3d::Zero();
  Eigen::Vector3d q = Eigen::Vector3d::Zero();
  double q_norm = 0.0;
  double d_perp_s = 0.0;
  double d_perp_m = 0.0;
};

struct RayPlaneGeometry {
  Eigen::Matrix3d r_i = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_j = Eigen::Vector3d::Zero();
  Eigen::Matrix3d r_j = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d r_cj = Eigen::Matrix3d::Identity();
  Eigen::Vector3d v_i = Eigen::Vector3d::Zero();
  double denom = 0.0;
  double z_i = 0.0;
  Eigen::Vector3d p_w = Eigen::Vector3d::Zero();
  Eigen::Vector3d p_cj_pt = Eigen::Vector3d::Zero();
  double cz = 0.0;
};

bool PlaneIsFinite(const PlaneState& plane) {
  return plane.normal_w.allFinite() && plane.basis_bn.allFinite() && std::isfinite(plane.d_m);
}

bool ComputeImageSourceGeometry(const vio::PoseState& state, const PlaneState& plane,
                                double dt_eff_s, const Eigen::Vector3d& gyro_meas_rad_s,
                                const Eigen::Vector3d& p_bs, const Eigen::Vector3d& p_bm,
                                ImageSourceGeometry* out) {
  const Eigen::Vector3d omega_hat = gyro_meas_rad_s - state.gyro_bias_rad_s;
  const Eigen::Matrix3d r_dt = vio::ExpSo3(omega_hat * dt_eff_s);
  const Eigen::Matrix3d r_a = state.rotation_wb * r_dt;
  const Eigen::Vector3d p_a = state.position_w_m + state.velocity_w_m_s * dt_eff_s;
  const Eigen::Vector3d s_w = p_a + r_a * p_bs;
  const Eigen::Vector3d m_w = p_a + r_a * p_bm;

  const Eigen::Vector3d& n = plane.normal_w;
  const double d_perp_s = plane.d_m - n.dot(s_w);
  const double d_perp_m = plane.d_m - n.dot(m_w);
  const Eigen::Vector3d s_img = s_w + (2.0 * d_perp_s) * n;
  const Eigen::Vector3d q = s_img - m_w;
  const double q_norm = q.norm();

  if (!std::isfinite(q_norm) || q_norm <= kMinQNormM || !std::isfinite(d_perp_s) ||
      d_perp_s <= 0.0 || !std::isfinite(d_perp_m) || d_perp_m <= 0.0 || !q.allFinite()) {
    return false;
  }

  out->r_dt = r_dt;
  out->r_a = r_a;
  out->s_w = s_w;
  out->q = q;
  out->q_norm = q_norm;
  out->d_perp_s = d_perp_s;
  out->d_perp_m = d_perp_m;
  return true;
}

bool ComputeRayPlaneGeometry(const vio::PoseState& state_i, const vio::PoseState& state_j,
                             const PlaneState& plane, const Eigen::Vector3d& u_bar_i_hom,
                             const Eigen::Matrix3d& r_bc, const Eigen::Vector3d& p_bc,
                             const SwfConfig& cfg, RayPlaneGeometry* out) {
  const Eigen::Matrix3d& r_i = state_i.rotation_wb;
  const Eigen::Vector3d& p_i = state_i.position_w_m;
  const Eigen::Matrix3d& r_j = state_j.rotation_wb;
  const Eigen::Vector3d& p_j = state_j.position_w_m;
  const Eigen::Vector3d& n_w = plane.normal_w;

  const Eigen::Matrix3d r_ci = r_i * r_bc;
  const Eigen::Vector3d p_ci = p_i + r_i * p_bc;
  const Eigen::Matrix3d r_cj = r_j * r_bc;
  const Eigen::Vector3d p_cj = p_j + r_j * p_bc;

  const Eigen::Vector3d v_i = r_ci * u_bar_i_hom;
  const double denom = n_w.dot(v_i);
  if (!std::isfinite(denom) || std::fabs(denom) <= cfg.ray_normal_eps) {
    return false;
  }

  const double d_ci = plane.d_m - n_w.dot(p_ci);
  const double z_i = d_ci / denom;
  if (!std::isfinite(z_i) || z_i <= cfg.z_min_m) {
    return false;
  }

  const Eigen::Vector3d p_w = p_ci + z_i * v_i;
  const Eigen::Vector3d p_cj_pt = r_cj.transpose() * (p_w - p_cj);
  if (!p_cj_pt.allFinite()) {
    return false;
  }
  const double cz = p_cj_pt.z();
  if (!std::isfinite(cz) || cz <= cfg.z_min_m) {
    return false;
  }

  out->r_i = r_i;
  out->p_j = p_j;
  out->r_j = r_j;
  out->r_cj = r_cj;
  out->v_i = v_i;
  out->denom = denom;
  out->z_i = z_i;
  out->p_w = p_w;
  out->p_cj_pt = p_cj_pt;
  out->cz = cz;
  return true;
}

}  // namespace

RobustLossResult HuberLossAndWeight(double sq_norm, double delta) {
  if (!std::isfinite(sq_norm) || !std::isfinite(delta) || delta <= 0.0) {
    return RobustLossResult{0.0, 0.0};
  }
  const double s = std::max(sq_norm, 0.0);
  const double r = std::sqrt(s);
  if (r <= delta) {
    return RobustLossResult{s, 1.0};
  }
  return RobustLossResult{2.0 * delta * r - delta * delta, delta / r};
}

RobustLossResult CauchyLossAndWeight(double sq_norm, double delta) {
  if (!std::isfinite(sq_norm) || !std::isfinite(delta) || delta <= 0.0) {
    return RobustLossResult{0.0, 0.0};
  }
  const double s = std::max(sq_norm, 0.0);
  const double d2 = delta * delta;
  const double ratio = s / d2;
  return RobustLossResult{d2 * std::log1p(ratio), 1.0 / (1.0 + ratio)};
}

double SpeedOfSoundMps(double temp_c) {
  return kSpeedOfSound0CMps + kSpeedOfSoundTempCoeff * temp_c;
}

double ComputeAcousticVarianceS2(double tau_echo_s, double psr, bool is_unclipped,
                                 bool has_temperature, double temperature_c, const SwfConfig& cfg) {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  if (!is_unclipped || !std::isfinite(tau_echo_s) || tau_echo_s <= 0.0 || !std::isfinite(psr) ||
      psr <= cfg.psr_min) {
    return kInf;
  }

  const double t_eff =
      (!has_temperature || !std::isfinite(temperature_c)) ? cfg.temp_default_c : temperature_c;
  const double c_mps = SpeedOfSoundMps(t_eff);
  if (!std::isfinite(c_mps) || c_mps <= 0.0) {
    return kInf;
  }

  const double psr_margin = std::max(psr - cfg.psr_min, kPsrMarginFloor);
  const double sigma_psr2 =
      (cfg.sigma_tau_0_s * cfg.sigma_tau_0_s) * (1.0 + cfg.kappa_psr / (psr_margin * psr_margin));
  double sigma_t2 = 0.0;
  if (!cfg.has_ambient_temp_sensor) {
    const double temp_term = (tau_echo_s * kSpeedOfSoundTempCoeff * cfg.sigma_temp_c) / c_mps;
    sigma_t2 = temp_term * temp_term;
  }
  return sigma_psr2 + sigma_t2;
}

bool EvaluateAcousticFactor(const vio::PoseState& state_k, const PlaneState& plane,
                            double dt_clock_s, double tau_echo_s, double dt_ak_s,
                            const Eigen::Vector3d& gyro_meas_rad_s, bool has_temperature,
                            double temperature_c, const SwfConfig& cfg,
                            const vio::PoseState* fej_state_k, const PlaneState* fej_plane,
                            const double* fej_dt_clock_s, AcousticFactorEval* out) {
  if (out == nullptr) {
    return false;
  }
  *out = AcousticFactorEval{};

  if (!std::isfinite(tau_echo_s) || tau_echo_s <= 0.0 || !std::isfinite(dt_ak_s) ||
      !std::isfinite(dt_clock_s) || !gyro_meas_rad_s.allFinite() || !state_k.IsFinite() ||
      !PlaneIsFinite(plane) || !cfg.p_bs_m.allFinite() || !cfg.p_bm_m.allFinite()) {
    return false;
  }

  const double dt_j_clock = (fej_dt_clock_s == nullptr) ? dt_clock_s : *fej_dt_clock_s;
  if (!std::isfinite(dt_j_clock)) {
    return false;
  }

  const double t_eff =
      (!has_temperature || !std::isfinite(temperature_c)) ? cfg.temp_default_c : temperature_c;
  const double c_mps = SpeedOfSoundMps(t_eff);
  if (!std::isfinite(c_mps) || c_mps <= 0.0) {
    return false;
  }

  // Select collocated midpoint or physical (p_Bs, p_Bm) lever arms (Spec §3.1, D-08).
  const bool use_collocated =
      cfg.use_collocated_approx && (0.5 * c_mps * tau_echo_s >= cfg.collocated_min_range_m);
  const Eigen::Vector3d p_bs = use_collocated ? cfg.PAcousticMidpoint() : cfg.p_bs_m;
  const Eigen::Vector3d p_bm = use_collocated ? cfg.PAcousticMidpoint() : cfg.p_bm_m;

  // Residual at current state estimate.
  const double dt_eff_cur = dt_ak_s + dt_clock_s;
  if (!std::isfinite(dt_eff_cur)) {
    return false;
  }
  ImageSourceGeometry geom_cur{};
  if (!ComputeImageSourceGeometry(state_k, plane, dt_eff_cur, gyro_meas_rad_s, p_bs, p_bm,
                                  &geom_cur)) {
    return false;
  }
  const double tau_pred_s = geom_cur.q_norm / c_mps;
  const double residual = tau_echo_s - tau_pred_s;
  if (!std::isfinite(tau_pred_s) || !std::isfinite(residual)) {
    return false;
  }

  // Analytic Jacobians at FEJ linearization point (Spec §6.1 Eq. 180-188).
  const vio::PoseState& st_j = (fej_state_k == nullptr) ? state_k : *fej_state_k;
  const PlaneState& pl_j = (fej_plane == nullptr) ? plane : *fej_plane;
  if (!st_j.IsFinite() || !PlaneIsFinite(pl_j)) {
    return false;
  }

  const double dt_eff_j = dt_ak_s + dt_j_clock;
  if (!std::isfinite(dt_eff_j)) {
    return false;
  }
  ImageSourceGeometry geom_j{};
  if (!ComputeImageSourceGeometry(st_j, pl_j, dt_eff_j, gyro_meas_rad_s, p_bs, p_bm, &geom_j)) {
    return false;
  }

  const Eigen::Vector3d& n_j = pl_j.normal_w;
  const Eigen::Matrix<double, 3, 2>& b_n_j = pl_j.basis_bn;
  const Eigen::Vector3d e_q = geom_j.q / geom_j.q_norm;
  const double eq_dot_n = e_q.dot(n_j);
  const double inv_c = 1.0 / c_mps;

  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d m_pi_j = eye3 - 2.0 * (n_j * n_j.transpose());
  const Eigen::Matrix3d& r_k_j = st_j.rotation_wb;
  const Eigen::Vector3d omega_hat_j = gyro_meas_rad_s - st_j.gyro_bias_rad_s;
  const Eigen::Matrix3d omega_skew_j = vio::Skew(omega_hat_j);

  const Eigen::Matrix<double, 1, 3> j_p_k = (2.0 * inv_c * eq_dot_n) * n_j.transpose();
  const Eigen::Matrix<double, 1, 3> j_v_k = (2.0 * dt_eff_j * inv_c * eq_dot_n) * n_j.transpose();
  Eigen::Matrix<double, 1, 1> j_d;
  j_d(0, 0) = -2.0 * inv_c * eq_dot_n;

  const Eigen::Matrix<double, 1, 3> j_phi_k =
      inv_c * (e_q.transpose() * (m_pi_j * r_k_j * vio::Skew(geom_j.r_dt * p_bs) -
                                  r_k_j * vio::Skew(geom_j.r_dt * p_bm)));

  const Eigen::Vector3d s_dot = st_j.velocity_w_m_s + geom_j.r_a * (omega_skew_j * p_bs);
  const Eigen::Vector3d m_dot = st_j.velocity_w_m_s + geom_j.r_a * (omega_skew_j * p_bm);
  Eigen::Matrix<double, 1, 1> j_dt;
  j_dt(0, 0) = -inv_c * e_q.dot(m_pi_j * s_dot - m_dot);

  const Eigen::Matrix3d j_r_omega = vio::RightJacobianSo3(omega_hat_j * dt_eff_j);
  const Eigen::Matrix<double, 1, 3> j_bg_k =
      -dt_eff_j * inv_c *
      (e_q.transpose() * (m_pi_j * geom_j.r_a * vio::Skew(p_bs) - geom_j.r_a * vio::Skew(p_bm)) *
       j_r_omega);

  const Eigen::Matrix3d mat_xi = geom_j.d_perp_s * eye3 - (n_j * geom_j.s_w.transpose());
  const Eigen::Matrix<double, 1, 2> j_xi_pi = -2.0 * inv_c * (e_q.transpose() * mat_xi * b_n_j);

  if (!j_phi_k.allFinite() || !j_p_k.allFinite() || !j_v_k.allFinite() || !j_bg_k.allFinite() ||
      !j_xi_pi.allFinite() || !j_d.allFinite() || !j_dt.allFinite()) {
    return false;
  }

  out->residual = residual;
  out->j_phi_k = j_phi_k;
  out->j_p_k = j_p_k;
  out->j_v_k = j_v_k;
  out->j_bg_k = j_bg_k;
  out->j_xi_pi = j_xi_pi;
  out->j_d = j_d;
  out->j_dt = j_dt;
  out->tau_pred_s = tau_pred_s;
  out->valid = true;
  return true;
}

bool ComputeVisualCovarianceNorm(double lambda_min, double fx_px, double fy_px,
                                 const SwfConfig& cfg, Eigen::Matrix2d* out_cov) {
  if (out_cov == nullptr) {
    return false;
  }
  if (!std::isfinite(lambda_min) || !std::isfinite(fx_px) || !std::isfinite(fy_px)) {
    return false;
  }
  if (fx_px <= 0.0 || fy_px <= 0.0 || lambda_min < cfg.lambda_th) {
    return false;
  }

  const double scale = 1.0 + cfg.lambda_0 / lambda_min;
  const double sx = cfg.sigma_px / fx_px;
  const double sy = cfg.sigma_px / fy_px;
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  cov(0, 0) = scale * sx * sx;
  cov(1, 1) = scale * sy * sy;
  if (!cov.allFinite()) {
    return false;
  }
  *out_cov = cov;
  return true;
}

bool EvaluateVisualFactor(const vio::PoseState& state_i, const vio::PoseState& state_j,
                          const PlaneState& plane, const Eigen::Vector2d& u_bar_i,
                          const Eigen::Vector2d& uv_bar_j, const SwfConfig& cfg,
                          const vio::PoseState* fej_state_i, const vio::PoseState* fej_state_j,
                          const PlaneState* fej_plane, VisualFactorEval* out) {
  if (out == nullptr) {
    return false;
  }
  *out = VisualFactorEval{};

  const vio::PoseState& st_i_jac = (fej_state_i == nullptr) ? state_i : *fej_state_i;
  const vio::PoseState& st_j_jac = (fej_state_j == nullptr) ? state_j : *fej_state_j;
  const PlaneState& pl_jac = (fej_plane == nullptr) ? plane : *fej_plane;

  if (!u_bar_i.allFinite() || !uv_bar_j.allFinite() || !cfg.r_bc.allFinite() ||
      !cfg.p_bc_m.allFinite() || !state_i.IsFinite() || !state_j.IsFinite() ||
      !PlaneIsFinite(plane) || !st_i_jac.IsFinite() || !st_j_jac.IsFinite() ||
      !PlaneIsFinite(pl_jac)) {
    return false;
  }

  const Eigen::Vector3d u_bar_i_hom(u_bar_i.x(), u_bar_i.y(), 1.0);
  RayPlaneGeometry geom_cur{};
  if (!ComputeRayPlaneGeometry(state_i, state_j, plane, u_bar_i_hom, cfg.r_bc, cfg.p_bc_m, cfg,
                               &geom_cur)) {
    return false;
  }

  RayPlaneGeometry geom_jac{};
  if (fej_state_i == nullptr && fej_state_j == nullptr && fej_plane == nullptr) {
    geom_jac = geom_cur;
  } else if (!ComputeRayPlaneGeometry(st_i_jac, st_j_jac, pl_jac, u_bar_i_hom, cfg.r_bc, cfg.p_bc_m,
                                      cfg, &geom_jac)) {
    return false;
  }

  const double px_cur = geom_cur.p_cj_pt.x() / geom_cur.cz;
  const double py_cur = geom_cur.p_cj_pt.y() / geom_cur.cz;
  const Eigen::Vector2d residual(uv_bar_j.x() - px_cur, uv_bar_j.y() - py_cur);

  const double px_jac = geom_jac.p_cj_pt.x() / geom_jac.cz;
  const double py_jac = geom_jac.p_cj_pt.y() / geom_jac.cz;
  Eigen::Matrix<double, 2, 3> j_proj;
  j_proj << 1.0, 0.0, -px_jac, 0.0, 1.0, -py_jac;
  j_proj *= (1.0 / geom_jac.cz);

  const Eigen::Vector3d p_bi = cfg.p_bc_m + geom_jac.z_i * (cfg.r_bc * u_bar_i_hom);
  const Eigen::Matrix3d pi_i =
      Eigen::Matrix3d::Identity() - (geom_jac.v_i * pl_jac.normal_w.transpose()) / geom_jac.denom;
  const Eigen::Vector3d r_cj_t_vi = geom_jac.r_cj.transpose() * geom_jac.v_i;
  const Eigen::Matrix<double, 3, 2>& b_n = pl_jac.basis_bn;

  const Eigen::Matrix3d dp_dp_j = -geom_jac.r_cj.transpose();
  const Eigen::Matrix3d dp_dphi_j =
      cfg.r_bc.transpose() * vio::Skew(geom_jac.r_j.transpose() * (geom_jac.p_w - geom_jac.p_j));
  const Eigen::Matrix3d dp_dp_i = geom_jac.r_cj.transpose() * pi_i;
  const Eigen::Matrix3d dp_dphi_i =
      -geom_jac.r_cj.transpose() * pi_i * geom_jac.r_i * vio::Skew(p_bi);
  const Eigen::Vector3d dp_dd = r_cj_t_vi / geom_jac.denom;
  const Eigen::Matrix<double, 3, 2> dp_dxi_pi =
      -(r_cj_t_vi * (geom_jac.p_w.transpose() * b_n)) / geom_jac.denom;

  const Eigen::Matrix<double, 2, 3> j_phi_i = -j_proj * dp_dphi_i;
  const Eigen::Matrix<double, 2, 3> j_p_i = -j_proj * dp_dp_i;
  const Eigen::Matrix<double, 2, 3> j_phi_j = -j_proj * dp_dphi_j;
  const Eigen::Matrix<double, 2, 3> j_p_j = -j_proj * dp_dp_j;
  const Eigen::Matrix<double, 2, 2> j_xi_pi = -j_proj * dp_dxi_pi;
  const Eigen::Matrix<double, 2, 1> j_d = -j_proj * dp_dd;

  if (!residual.allFinite() || !j_phi_i.allFinite() || !j_p_i.allFinite() || !j_phi_j.allFinite() ||
      !j_p_j.allFinite() || !j_xi_pi.allFinite() || !j_d.allFinite()) {
    return false;
  }

  out->residual = residual;
  out->j_phi_i = j_phi_i;
  out->j_p_i = j_p_i;
  out->j_phi_j = j_phi_j;
  out->j_p_j = j_p_j;
  out->j_xi_pi = j_xi_pi;
  out->j_d = j_d;
  out->z_i_m = geom_cur.z_i;
  out->p_cj_z_m = geom_cur.cz;
  out->valid = true;
  return true;
}

bool EvaluateImuFactorFej(const vio::PoseState& state_i, const vio::PoseState& state_j,
                          const vio::ImuPreintegrationResult& preint,
                          const Eigen::Vector3d& gravity_w, const vio::PoseState* fej_state_i,
                          const vio::PoseState* fej_state_j, vio::ImuFactorEvaluation* out) {
  if (out == nullptr) {
    return false;
  }
  if (fej_state_i == nullptr && fej_state_j == nullptr) {
    return vio::EvaluateImuResidualAndJacobians(state_i, state_j, preint, gravity_w, out);
  }

  if (!vio::EvaluateImuResidualAndJacobians(state_i, state_j, preint, gravity_w, out)) {
    return false;
  }
  const vio::PoseState& jac_state_i = (fej_state_i == nullptr) ? state_i : *fej_state_i;
  const vio::PoseState& jac_state_j = (fej_state_j == nullptr) ? state_j : *fej_state_j;
  vio::ImuFactorEvaluation fej_eval{};
  if (!vio::EvaluateImuResidualAndJacobians(jac_state_i, jac_state_j, preint, gravity_w,
                                            &fej_eval)) {
    out->valid = false;
    return false;
  }

  out->j_phi_i = fej_eval.j_phi_i;
  out->j_p_i = fej_eval.j_p_i;
  out->j_v_i = fej_eval.j_v_i;
  out->j_bg_i = fej_eval.j_bg_i;
  out->j_ba_i = fej_eval.j_ba_i;
  out->j_phi_j = fej_eval.j_phi_j;
  out->j_p_j = fej_eval.j_p_j;
  out->j_v_j = fej_eval.j_v_j;
  out->j_bg_j = fej_eval.j_bg_j;
  out->j_ba_j = fej_eval.j_ba_j;
  out->valid = out->valid && fej_eval.valid;
  return true;
}

bool RechainImuPreintegration(const vio::ImuPreintegrationResult& preint_ab,
                              const vio::ImuPreintegrationResult& preint_bc,
                              const vio::ImuNoiseConfig& noise_cfg,
                              vio::ImuPreintegrationResult* out) {
  if (out == nullptr || !noise_cfg.IsValid()) {
    return false;
  }

  const double dt_ab = preint_ab.dt_ij_s;
  const double dt_bc = preint_bc.dt_ij_s;
  const double dt_ac = dt_ab + dt_bc;
  if (!std::isfinite(dt_ab) || !std::isfinite(dt_bc) || !std::isfinite(dt_ac) ||
      !preint_ab.bg_bar_rad_s.allFinite() || !preint_ab.ba_bar_m_s2.allFinite() ||
      !preint_bc.bg_bar_rad_s.allFinite() || !preint_bc.ba_bar_m_s2.allFinite() ||
      !preint_ab.delta_r.allFinite() || !preint_ab.delta_v_m_s.allFinite() ||
      !preint_ab.delta_p_m.allFinite() || !preint_bc.delta_r.allFinite() ||
      !preint_bc.delta_v_m_s.allFinite() || !preint_bc.delta_p_m.allFinite() ||
      !preint_ab.covariance_9x9.allFinite() || !preint_bc.covariance_9x9.allFinite() ||
      !preint_ab.j_r_bg.allFinite() || !preint_ab.j_v_bg.allFinite() ||
      !preint_ab.j_v_ba.allFinite() || !preint_ab.j_p_bg.allFinite() ||
      !preint_ab.j_p_ba.allFinite() || !preint_bc.j_r_bg.allFinite() ||
      !preint_bc.j_v_bg.allFinite() || !preint_bc.j_v_ba.allFinite() ||
      !preint_bc.j_p_bg.allFinite() || !preint_bc.j_p_ba.allFinite()) {
    return false;
  }

  const Eigen::Vector3d& bg_bar_ab = preint_ab.bg_bar_rad_s;
  const Eigen::Vector3d& ba_bar_ab = preint_ab.ba_bar_m_s2;
  const Eigen::Vector3d dbg = bg_bar_ab - preint_bc.bg_bar_rad_s;
  const Eigen::Vector3d dba = ba_bar_ab - preint_bc.ba_bar_m_s2;

  const Eigen::Vector3d phi_bc = preint_bc.j_r_bg * dbg;
  const Eigen::Matrix3d d_r_bc = preint_bc.delta_r * vio::ExpSo3(phi_bc);
  const Eigen::Vector3d d_v_bc =
      preint_bc.delta_v_m_s + preint_bc.j_v_bg * dbg + preint_bc.j_v_ba * dba;
  const Eigen::Vector3d d_p_bc =
      preint_bc.delta_p_m + preint_bc.j_p_bg * dbg + preint_bc.j_p_ba * dba;

  const Eigen::Matrix3d& d_r_ab = preint_ab.delta_r;
  const Eigen::Vector3d& d_v_ab = preint_ab.delta_v_m_s;
  const Eigen::Vector3d& d_p_ab = preint_ab.delta_p_m;

  // Nominal composition (Forster et al. 2017).
  const Eigen::Matrix3d d_r_ac = d_r_ab * d_r_bc;
  const Eigen::Vector3d d_v_ac = d_v_ab + d_r_ab * d_v_bc;
  const Eigen::Vector3d d_p_ac = d_p_ab + d_v_ab * dt_bc + d_r_ab * d_p_bc;

  // 9x9 error-state propagation [dphi, dv, dp] under right-perturbation dR <- dR * Exp(dphi).
  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d d_r_ab_dv_skew = d_r_ab * vio::Skew(d_v_bc);
  const Eigen::Matrix3d d_r_ab_dp_skew = d_r_ab * vio::Skew(d_p_bc);

  Eigen::Matrix<double, 9, 9> a_ab = Eigen::Matrix<double, 9, 9>::Identity();
  a_ab.block<3, 3>(0, 0) = d_r_bc.transpose();
  a_ab.block<3, 3>(3, 0) = -d_r_ab_dv_skew;
  a_ab.block<3, 3>(6, 0) = -d_r_ab_dp_skew;
  a_ab.block<3, 3>(6, 3) = dt_bc * eye3;

  Eigen::Matrix<double, 9, 9> b_bc = Eigen::Matrix<double, 9, 9>::Identity();
  b_bc.block<3, 3>(3, 3) = d_r_ab;
  b_bc.block<3, 3>(6, 6) = d_r_ab;

  Eigen::Matrix<double, 9, 9> cov_9_ac = a_ab * preint_ab.covariance_9x9 * a_ab.transpose() +
                                         b_bc * preint_bc.covariance_9x9 * b_bc.transpose();
  cov_9_ac = 0.5 * (cov_9_ac + cov_9_ac.transpose());

  Eigen::Matrix<double, 15, 15> cov_15_ac = Eigen::Matrix<double, 15, 15>::Zero();
  cov_15_ac.block<9, 9>(0, 0) = cov_9_ac;
  cov_15_ac.block<3, 3>(9, 9) =
      (noise_cfg.sigma_bg_rad_s2_sqrt_hz * noise_cfg.sigma_bg_rad_s2_sqrt_hz) * dt_ac * eye3;
  cov_15_ac.block<3, 3>(12, 12) =
      (noise_cfg.sigma_ba_m_s3_sqrt_hz * noise_cfg.sigma_ba_m_s3_sqrt_hz) * dt_ac * eye3;

  // Exact 5 bias Jacobians w.r.t. (bg_bar_ab, ba_bar_ab).
  const Eigen::Matrix3d j_r_bg_ac =
      d_r_bc.transpose() * preint_ab.j_r_bg + vio::RightJacobianSo3(phi_bc) * preint_bc.j_r_bg;
  const Eigen::Matrix3d j_v_bg_ac =
      preint_ab.j_v_bg - d_r_ab_dv_skew * preint_ab.j_r_bg + d_r_ab * preint_bc.j_v_bg;
  const Eigen::Matrix3d j_v_ba_ac = preint_ab.j_v_ba + d_r_ab * preint_bc.j_v_ba;
  const Eigen::Matrix3d j_p_bg_ac = preint_ab.j_p_bg + preint_ab.j_v_bg * dt_bc -
                                    d_r_ab_dp_skew * preint_ab.j_r_bg + d_r_ab * preint_bc.j_p_bg;
  const Eigen::Matrix3d j_p_ba_ac =
      preint_ab.j_p_ba + preint_ab.j_v_ba * dt_bc + d_r_ab * preint_bc.j_p_ba;

  out->delta_r = d_r_ac;
  out->delta_v_m_s = d_v_ac;
  out->delta_p_m = d_p_ac;
  out->dt_ij_s = dt_ac;
  out->covariance_15x15 = cov_15_ac;
  out->covariance_9x9 = cov_9_ac;
  out->bg_bar_rad_s = bg_bar_ab;
  out->ba_bar_m_s2 = ba_bar_ab;
  out->j_r_bg = j_r_bg_ac;
  out->j_v_bg = j_v_bg_ac;
  out->j_v_ba = j_v_ba_ac;
  out->j_p_bg = j_p_bg_ac;
  out->j_p_ba = j_p_ba_ac;
  out->imu_valid = preint_ab.imu_valid && preint_bc.imu_valid && d_r_ac.allFinite() &&
                   d_v_ac.allFinite() && d_p_ac.allFinite() && cov_15_ac.allFinite();
  out->num_steps = preint_ab.num_steps + preint_bc.num_steps;
  return true;
}

}  // namespace dista::swf
