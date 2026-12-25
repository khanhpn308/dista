#include "dista/vio/imu_preintegration.hpp"

#include <algorithm>
#include <cmath>

#include "dista/vio/so3.hpp"

namespace dista::vio {

namespace {

void SanitizeStream(const std::vector<RawImuSample>& samples, std::vector<RawImuSample>* scratch,
                    std::vector<std::int64_t>* out_t_ns, std::vector<Eigen::Vector3d>* out_v) {
  scratch->clear();
  out_t_ns->clear();
  out_v->clear();

  for (const auto& s : samples) {
    if (s.xyz.allFinite()) {
      scratch->push_back(s);
    }
  }
  if (scratch->empty()) {
    return;
  }

  std::stable_sort(scratch->begin(), scratch->end(),
                   [](const RawImuSample& a, const RawImuSample& b) { return a.t_ns < b.t_ns; });

  // Deduplicate identical timestamps (SensorManager monotonic gate uses >=); keep last.
  for (const auto& s : *scratch) {
    if (!out_t_ns->empty() && s.t_ns == out_t_ns->back()) {
      out_v->back() = s.xyz;
    } else {
      out_t_ns->push_back(s.t_ns);
      out_v->push_back(s.xyz);
    }
  }
}

Eigen::Vector3d InterpClamped(std::int64_t t_query_ns, const std::vector<std::int64_t>& times_ns,
                              const std::vector<Eigen::Vector3d>& values) {
  if (times_ns.size() == 1U || t_query_ns <= times_ns.front()) {
    return values.front();
  }
  if (t_query_ns >= times_ns.back()) {
    return values.back();
  }
  const auto it = std::upper_bound(times_ns.begin(), times_ns.end(), t_query_ns);
  const auto hi = static_cast<std::size_t>(it - times_ns.begin());
  const std::size_t lo = hi - 1U;
  const std::int64_t t0 = times_ns[lo];
  const std::int64_t t1 = times_ns[hi];
  const std::int64_t denom_ns = t1 - t0;
  if (denom_ns <= 0) {
    return values[hi];
  }
  const double alpha = static_cast<double>(t_query_ns - t0) / static_cast<double>(denom_ns);
  return (1.0 - alpha) * values[lo] + alpha * values[hi];
}

}  // namespace

bool MergeAndClipImuSamples(const std::vector<RawImuSample>& gyro_samples,
                            const std::vector<RawImuSample>& acc_samples, std::int64_t t_i_ns,
                            std::int64_t t_j_ns, double max_gap_s, ImuMergeWorkspace* workspace,
                            std::vector<MergedImuSample>* out_merged) {
  if (workspace == nullptr || out_merged == nullptr) {
    return false;
  }
  out_merged->clear();
  if (t_j_ns <= t_i_ns || !std::isfinite(max_gap_s) || max_gap_s <= 0.0) {
    return false;
  }

  SanitizeStream(gyro_samples, &workspace->gyro_finite, &workspace->gyro_t_ns, &workspace->gyro_v);
  SanitizeStream(acc_samples, &workspace->acc_finite, &workspace->acc_t_ns, &workspace->acc_v);
  if (workspace->gyro_t_ns.empty() || workspace->acc_t_ns.empty()) {
    return false;
  }

  workspace->merged_times_ns.clear();
  workspace->merged_times_ns.push_back(t_i_ns);
  for (std::int64_t t_ns : workspace->gyro_t_ns) {
    if (t_ns > t_i_ns && t_ns < t_j_ns) {
      workspace->merged_times_ns.push_back(t_ns);
    }
  }
  workspace->merged_times_ns.push_back(t_j_ns);

  bool imu_valid = true;
  bool has_prev = false;
  std::int64_t prev_t_ns = 0;

  for (std::int64_t t_ns : workspace->merged_times_ns) {
    if (has_prev) {
      const double dt_s = static_cast<double>(t_ns - prev_t_ns) * 1e-9;
      if (dt_s <= 0.0) {
        continue;
      }
      if (dt_s > max_gap_s) {
        imu_valid = false;
      }
    }
    const Eigen::Vector3d gyro_xyz = InterpClamped(t_ns, workspace->gyro_t_ns, workspace->gyro_v);
    const Eigen::Vector3d acc_xyz = InterpClamped(t_ns, workspace->acc_t_ns, workspace->acc_v);
    if (!gyro_xyz.allFinite() || !acc_xyz.allFinite()) {
      imu_valid = false;
      continue;
    }
    MergedImuSample m;
    m.t_s = static_cast<double>(t_ns - t_i_ns) * 1e-9;
    m.gyro_rad_s = gyro_xyz;
    m.acc_m_s2 = acc_xyz;
    out_merged->push_back(m);
    prev_t_ns = t_ns;
    has_prev = true;
  }

  if (out_merged->size() < 2U) {
    imu_valid = false;
  }
  return imu_valid;
}

bool NeedsRepropagation(const Eigen::Vector3d& bg, const Eigen::Vector3d& ba,
                        const Eigen::Vector3d& bg_bar, const Eigen::Vector3d& ba_bar,
                        const ImuNoiseConfig& cfg) {
  if (!bg.allFinite() || !ba.allFinite() || !bg_bar.allFinite() || !ba_bar.allFinite()) {
    return false;
  }
  return (bg - bg_bar).norm() > cfg.reprop_bg_thresh_rad_s ||
         (ba - ba_bar).norm() > cfg.reprop_ba_thresh_m_s2;
}

bool ImuPreintegrator::Init(const ImuNoiseConfig& cfg, std::size_t max_merged_samples) {
  if (!cfg.IsValid()) {
    initialized_ = false;
    return false;
  }
  cfg_ = cfg;
  last_samples_.clear();
  last_samples_.reserve(max_merged_samples);
  last_imu_valid_ = false;
  initialized_ = true;
  return true;
}

bool ImuPreintegrator::Integrate(const std::vector<MergedImuSample>& samples,
                                 const Eigen::Vector3d& bg_bar, const Eigen::Vector3d& ba_bar,
                                 bool imu_valid_in, ImuPreintegrationResult* out) {
  if (!initialized_ || out == nullptr || !bg_bar.allFinite() || !ba_bar.allFinite()) {
    return false;
  }
  if (samples.size() > last_samples_.capacity()) {
    last_samples_.clear();
    last_imu_valid_ = false;
    return IntegrateInternal(samples, bg_bar, ba_bar, false, out);
  }
  // Copy into preallocated buffer without heap allocation (within reserved capacity).
  last_samples_.assign(samples.begin(), samples.end());
  last_imu_valid_ = imu_valid_in;
  return IntegrateInternal(last_samples_, bg_bar, ba_bar, imu_valid_in, out);
}

bool ImuPreintegrator::Repropagate(const Eigen::Vector3d& new_bg, const Eigen::Vector3d& new_ba,
                                   ImuPreintegrationResult* out) {
  if (!initialized_ || out == nullptr || !new_bg.allFinite() || !new_ba.allFinite()) {
    return false;
  }
  return IntegrateInternal(last_samples_, new_bg, new_ba, last_imu_valid_, out);
}

bool ImuPreintegrator::IntegrateInternal(const std::vector<MergedImuSample>& samples,
                                         const Eigen::Vector3d& bg_bar,
                                         const Eigen::Vector3d& ba_bar, bool imu_valid_in,
                                         ImuPreintegrationResult* out) const {
  Eigen::Matrix3d d_r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d d_v = Eigen::Vector3d::Zero();
  Eigen::Vector3d d_p = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 9, 9> sigma_9 = Eigen::Matrix<double, 9, 9>::Zero();

  Eigen::Matrix3d j_r_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d j_v_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d j_v_ba = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d j_p_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d j_p_ba = Eigen::Matrix3d::Zero();

  bool imu_valid = imu_valid_in && samples.size() >= 2U;
  double dt_ij = 0.0;
  int num_steps = 0;
  const double sigma_g2 = cfg_.sigma_g_rad_s_sqrt_hz * cfg_.sigma_g_rad_s_sqrt_hz;
  const double sigma_a2 = cfg_.sigma_a_m_s2_sqrt_hz * cfg_.sigma_a_m_s2_sqrt_hz;
  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();

  for (std::size_t m = 0; m + 1U < samples.size(); ++m) {
    const auto& s0 = samples[m];
    const auto& s1 = samples[m + 1U];
    const double dt = s1.t_s - s0.t_s;
    if (!std::isfinite(dt) || dt <= 0.0) {
      continue;
    }
    if (!s0.gyro_rad_s.allFinite() || !s0.acc_m_s2.allFinite()) {
      imu_valid = false;
      continue;
    }
    if (dt > cfg_.imu_max_gap_s) {
      imu_valid = false;
    }

    const Eigen::Vector3d omega_hat = s0.gyro_rad_s - bg_bar;
    const Eigen::Vector3d acc_hat = s0.acc_m_s2 - ba_bar;
    const Eigen::Vector3d phi_m = omega_hat * dt;
    const Eigen::Matrix3d d_r_m = ExpSo3(phi_m);
    const Eigen::Matrix3d j_r_m = RightJacobianSo3(phi_m);
    const Eigen::Matrix3d acc_skew = Skew(acc_hat);
    const Eigen::Matrix3d d_r_acc_skew = d_r * acc_skew;
    const double dt2 = dt * dt;

    // 1. Propagate 9x9 covariance [dphi, dv, dp] using pre-step d_r.
    Eigen::Matrix<double, 9, 9> a_mat = Eigen::Matrix<double, 9, 9>::Identity();
    a_mat.block<3, 3>(0, 0) = d_r_m.transpose();
    a_mat.block<3, 3>(3, 0) = -d_r_acc_skew * dt;
    a_mat.block<3, 3>(6, 0) = -0.5 * d_r_acc_skew * dt2;
    a_mat.block<3, 3>(6, 3) = eye3 * dt;

    Eigen::Matrix<double, 9, 6> b_mat = Eigen::Matrix<double, 9, 6>::Zero();
    b_mat.block<3, 3>(0, 0) = -j_r_m * dt;
    b_mat.block<3, 3>(3, 3) = -d_r * dt;
    b_mat.block<3, 3>(6, 3) = -0.5 * d_r * dt2;

    Eigen::Matrix<double, 6, 6> q_d = Eigen::Matrix<double, 6, 6>::Zero();
    q_d.block<3, 3>(0, 0) = (sigma_g2 / dt) * eye3;
    q_d.block<3, 3>(3, 3) = (sigma_a2 / dt) * eye3;

    sigma_9 = a_mat * sigma_9 * a_mat.transpose() + b_mat * q_d * b_mat.transpose();

    // 2. Update 5 bias Jacobians in mandatory order: p -> v -> R.
    j_p_bg = j_p_bg + j_v_bg * dt - 0.5 * d_r_acc_skew * j_r_bg * dt2;
    j_p_ba = j_p_ba + j_v_ba * dt - 0.5 * d_r * dt2;
    j_v_bg = j_v_bg - d_r_acc_skew * j_r_bg * dt;
    j_v_ba = j_v_ba - d_r * dt;
    j_r_bg = d_r_m.transpose() * j_r_bg - j_r_m * dt;

    // 3. Advance preintegrated state in order: p -> v -> R.
    const Eigen::Vector3d d_r_acc = d_r * acc_hat;
    d_p = d_p + d_v * dt + 0.5 * d_r_acc * dt2;
    d_v = d_v + d_r_acc * dt;
    d_r = d_r * d_r_m;

    dt_ij += dt;
    ++num_steps;
  }

  if (num_steps == 0) {
    imu_valid = false;
  }

  // Symmetrize 9x9 covariance and assemble 15x15 [dphi, dv, dp, dbg, dba].
  sigma_9 = 0.5 * (sigma_9 + sigma_9.transpose());
  Eigen::Matrix<double, 15, 15> sigma_15 = Eigen::Matrix<double, 15, 15>::Zero();
  sigma_15.block<9, 9>(0, 0) = sigma_9;
  sigma_15.block<3, 3>(9, 9) =
      (cfg_.sigma_bg_rad_s2_sqrt_hz * cfg_.sigma_bg_rad_s2_sqrt_hz) * dt_ij * eye3;
  sigma_15.block<3, 3>(12, 12) =
      (cfg_.sigma_ba_m_s3_sqrt_hz * cfg_.sigma_ba_m_s3_sqrt_hz) * dt_ij * eye3;

  out->delta_r = d_r;
  out->delta_v_m_s = d_v;
  out->delta_p_m = d_p;
  out->dt_ij_s = dt_ij;
  out->covariance_15x15 = sigma_15;
  out->covariance_9x9 = sigma_9;
  out->bg_bar_rad_s = bg_bar;
  out->ba_bar_m_s2 = ba_bar;
  out->j_r_bg = j_r_bg;
  out->j_v_bg = j_v_bg;
  out->j_v_ba = j_v_ba;
  out->j_p_bg = j_p_bg;
  out->j_p_ba = j_p_ba;
  out->imu_valid =
      imu_valid && d_r.allFinite() && d_v.allFinite() && d_p.allFinite() && sigma_15.allFinite();
  out->num_steps = num_steps;
  return true;
}

bool EvaluateImuResidualAndJacobians(const PoseState& state_i, const PoseState& state_j,
                                     const ImuPreintegrationResult& preint,
                                     const Eigen::Vector3d& gravity_w, ImuFactorEvaluation* out) {
  if (out == nullptr || !state_i.IsFinite() || !state_j.IsFinite() || !gravity_w.allFinite() ||
      !std::isfinite(preint.dt_ij_s)) {
    return false;
  }

  const Eigen::Matrix3d& r_i = state_i.rotation_wb;
  const Eigen::Vector3d& p_i = state_i.position_w_m;
  const Eigen::Vector3d& v_i = state_i.velocity_w_m_s;
  const Eigen::Vector3d& bg_i = state_i.gyro_bias_rad_s;
  const Eigen::Vector3d& ba_i = state_i.acc_bias_m_s2;

  const Eigen::Matrix3d& r_j = state_j.rotation_wb;
  const Eigen::Vector3d& p_j = state_j.position_w_m;
  const Eigen::Vector3d& v_j = state_j.velocity_w_m_s;
  const Eigen::Vector3d& bg_j = state_j.gyro_bias_rad_s;
  const Eigen::Vector3d& ba_j = state_j.acc_bias_m_s2;

  const double dt = preint.dt_ij_s;
  const Eigen::Vector3d dbg_i = bg_i - preint.bg_bar_rad_s;
  const Eigen::Vector3d dba_i = ba_i - preint.ba_bar_m_s2;

  const Eigen::Vector3d phi_bg = preint.j_r_bg * dbg_i;
  const Eigen::Matrix3d d_r_corr = preint.delta_r * ExpSo3(phi_bg);
  const Eigen::Matrix3d e_r = d_r_corr.transpose() * r_i.transpose() * r_j;
  const Eigen::Vector3d r_dr = LogSo3(e_r);

  const Eigen::Vector3d dv_world_in_i = r_i.transpose() * (v_j - v_i - gravity_w * dt);
  const Eigen::Vector3d r_dv =
      dv_world_in_i - (preint.delta_v_m_s + preint.j_v_bg * dbg_i + preint.j_v_ba * dba_i);

  const Eigen::Vector3d dp_world_in_i =
      r_i.transpose() * (p_j - p_i - v_i * dt - 0.5 * gravity_w * dt * dt);
  const Eigen::Vector3d r_dp =
      dp_world_in_i - (preint.delta_p_m + preint.j_p_bg * dbg_i + preint.j_p_ba * dba_i);

  const Eigen::Vector3d r_bg = bg_j - bg_i;
  const Eigen::Vector3d r_ba = ba_j - ba_i;

  out->residual.segment<3>(0) = r_dr;
  out->residual.segment<3>(3) = r_dv;
  out->residual.segment<3>(6) = r_dp;
  out->residual.segment<3>(9) = r_bg;
  out->residual.segment<3>(12) = r_ba;

  Eigen::Matrix3d j_r_inv_rdr;
  if (!RightJacobianInvSo3(r_dr, &j_r_inv_rdr)) {
    out->valid = false;
    return false;
  }
  const Eigen::Matrix3d j_r_phibg = RightJacobianSo3(phi_bg);
  const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();

  out->j_phi_i.setZero();
  out->j_phi_i.block<3, 3>(0, 0) = -j_r_inv_rdr * r_j.transpose() * r_i;
  out->j_phi_i.block<3, 3>(3, 0) = Skew(dv_world_in_i);
  out->j_phi_i.block<3, 3>(6, 0) = Skew(dp_world_in_i);

  out->j_p_i.setZero();
  out->j_p_i.block<3, 3>(6, 0) = -r_i.transpose();

  out->j_v_i.setZero();
  out->j_v_i.block<3, 3>(3, 0) = -r_i.transpose();
  out->j_v_i.block<3, 3>(6, 0) = -r_i.transpose() * dt;

  out->j_bg_i.setZero();
  out->j_bg_i.block<3, 3>(0, 0) = -j_r_inv_rdr * e_r.transpose() * j_r_phibg * preint.j_r_bg;
  out->j_bg_i.block<3, 3>(3, 0) = -preint.j_v_bg;
  out->j_bg_i.block<3, 3>(6, 0) = -preint.j_p_bg;
  out->j_bg_i.block<3, 3>(9, 0) = -eye3;

  out->j_ba_i.setZero();
  out->j_ba_i.block<3, 3>(3, 0) = -preint.j_v_ba;
  out->j_ba_i.block<3, 3>(6, 0) = -preint.j_p_ba;
  out->j_ba_i.block<3, 3>(12, 0) = -eye3;

  out->j_phi_j.setZero();
  out->j_phi_j.block<3, 3>(0, 0) = j_r_inv_rdr;

  out->j_p_j.setZero();
  out->j_p_j.block<3, 3>(6, 0) = r_i.transpose();

  out->j_v_j.setZero();
  out->j_v_j.block<3, 3>(3, 0) = r_i.transpose();

  out->j_bg_j.setZero();
  out->j_bg_j.block<3, 3>(9, 0) = eye3;

  out->j_ba_j.setZero();
  out->j_ba_j.block<3, 3>(12, 0) = eye3;

  out->valid = out->residual.allFinite();
  return out->valid;
}

}  // namespace dista::vio
