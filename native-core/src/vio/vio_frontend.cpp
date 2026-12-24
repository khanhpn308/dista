#include "dista/vio/vio_frontend.hpp"

#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <utility>

#include "dista/vio/so3.hpp"

namespace dista::vio {

namespace {

double ComputeMedianInPlace(std::vector<double>* vals) {
  if (vals->empty()) {
    return 0.0;
  }
  const std::size_t n = vals->size();
  const std::size_t mid = n / 2U;
  std::nth_element(vals->begin(), vals->begin() + static_cast<std::ptrdiff_t>(mid), vals->end());
  const double upper = (*vals)[mid];
  if ((n % 2U) == 1U) {
    return upper;
  }
  const double lower =
      *std::max_element(vals->begin(), vals->begin() + static_cast<std::ptrdiff_t>(mid));
  return 0.5 * (lower + upper);
}

Eigen::Vector3d ComputeMean(const std::vector<Eigen::Vector3d>& samples) {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const auto& s : samples) {
    sum += s;
  }
  return sum / static_cast<double>(samples.size());
}

double ComputeMaxAxisStd(const std::vector<Eigen::Vector3d>& samples, const Eigen::Vector3d& mean) {
  Eigen::Vector3d var = Eigen::Vector3d::Zero();
  for (const auto& s : samples) {
    const Eigen::Vector3d d = s - mean;
    var += d.cwiseProduct(d);
  }
  var /= static_cast<double>(samples.size());
  return std::sqrt(var.maxCoeff());
}

}  // namespace

bool InitializeImuQuasiStatic(const std::vector<Eigen::Vector3d>& acc_samples,
                              const std::vector<Eigen::Vector3d>& gyro_samples,
                              const InitializationConfig& cfg, double gravity_m_s2,
                              InertialInitResult* out) {
  if (out == nullptr || !std::isfinite(gravity_m_s2) || gravity_m_s2 <= 0.0) {
    return false;
  }
  out->rotation_wb0 = Eigen::Matrix3d::Identity();
  out->gyro_bias_rad_s.setZero();
  out->valid = false;
  out->is_quasi_static = false;

  if (static_cast<int>(acc_samples.size()) < cfg.init_min_imu_samples ||
      static_cast<int>(gyro_samples.size()) < cfg.init_min_imu_samples) {
    return true;
  }
  for (const auto& a : acc_samples) {
    if (!a.allFinite()) {
      return true;
    }
  }
  for (const auto& g : gyro_samples) {
    if (!g.allFinite()) {
      return true;
    }
  }

  const Eigen::Vector3d gyro_mean = ComputeMean(gyro_samples);
  const double gyro_std_max = ComputeMaxAxisStd(gyro_samples, gyro_mean);
  const double gyro_mean_norm = gyro_mean.norm();

  const Eigen::Vector3d acc_mean = ComputeMean(acc_samples);
  const double acc_std_max = ComputeMaxAxisStd(acc_samples, acc_mean);
  const double acc_mean_norm = acc_mean.norm();

  const bool is_static = gyro_std_max < cfg.init_gyro_std_th_rad_s &&
                         gyro_mean_norm < cfg.init_gyro_mean_th_rad_s &&
                         acc_std_max < cfg.init_acc_std_th_m_s2 &&
                         std::fabs(acc_mean_norm - gravity_m_s2) < cfg.init_acc_norm_th_m_s2;
  if (!is_static) {
    return true;
  }

  Eigen::Matrix3d r_0;
  if (!GravityAlignedRotation(acc_mean, &r_0)) {
    return true;
  }
  out->rotation_wb0 = r_0;
  out->gyro_bias_rad_s = gyro_mean;
  out->valid = true;
  out->is_quasi_static = true;
  return true;
}

bool CalibrateGyroBiasMoving(const std::vector<Eigen::Matrix3d>& pairs_r_ckp1_ck,
                             const std::vector<ImuPreintegrationResult>& pairs_preint,
                             const Eigen::Matrix3d& r_bc, GyroBiasCalibrationResult* out) {
  if (out == nullptr || !r_bc.allFinite()) {
    return false;
  }
  out->delta_bg_rad_s.setZero();
  out->bg0_est_rad_s.setZero();
  out->valid = false;

  if (pairs_r_ckp1_ck.empty() || pairs_r_ckp1_ck.size() != pairs_preint.size()) {
    return true;
  }

  Eigen::Matrix3d lhs = Eigen::Matrix3d::Zero();
  Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
  const Eigen::Vector3d bg_bar_ref = pairs_preint.front().bg_bar_rad_s;
  int valid_pairs = 0;

  for (std::size_t k = 0U; k < pairs_r_ckp1_ck.size(); ++k) {
    const auto& preint = pairs_preint[k];
    if (!preint.imu_valid || !pairs_r_ckp1_ck[k].allFinite()) {
      continue;
    }
    const Eigen::Matrix3d r_vis_body = r_bc * pairs_r_ckp1_ck[k].transpose() * r_bc.transpose();
    const Eigen::Vector3d err = LogSo3(preint.delta_r.transpose() * r_vis_body);
    const Eigen::Matrix3d& j_mat = preint.j_r_bg;
    const Eigen::Vector3d dbg_offset = preint.bg_bar_rad_s - bg_bar_ref;
    const Eigen::Vector3d err_adj = err + j_mat * dbg_offset;
    lhs += j_mat.transpose() * j_mat;
    rhs += j_mat.transpose() * err_adj;
    ++valid_pairs;
  }

  if (valid_pairs == 0) {
    out->bg0_est_rad_s = bg_bar_ref;
    return true;
  }

  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(lhs);
  if (svd.singularValues()(2) < 1e-12) {
    lhs += 1e-9 * Eigen::Matrix3d::Identity();
  }
  const Eigen::Vector3d delta_bg = lhs.ldlt().solve(rhs);
  if (!delta_bg.allFinite()) {
    out->bg0_est_rad_s = bg_bar_ref;
    return true;
  }
  out->delta_bg_rad_s = delta_bg;
  out->bg0_est_rad_s = bg_bar_ref + delta_bg;
  out->valid = true;
  return true;
}

bool InitializePlane(const std::vector<Eigen::Vector2d>& u_bar_i,
                     const std::vector<Eigen::Vector2d>& u_bar_j,
                     const std::vector<double>& lambdas, double fx_px, double fy_px,
                     const Eigen::Matrix3d& r_0, const Eigen::Vector3d& p_0,
                     const Eigen::Matrix3d& r_bc, const Eigen::Vector3d& p_bc,
                     const Eigen::Matrix3d& d_r_cj_ci_imu, const VioFrontendConfig& cfg,
                     std::uint64_t seed, const SonarScalePrior* sonar_prior,
                     const Eigen::Vector3d* p_ba, HomographyWorkspace* ws, PlaneEstimate* out) {
  if (out == nullptr || ws == nullptr || u_bar_i.size() != u_bar_j.size() ||
      u_bar_i.size() != lambdas.size() || !r_0.allFinite() || !p_0.allFinite() ||
      !r_bc.allFinite() || !p_bc.allFinite() || !d_r_cj_ci_imu.allFinite()) {
    return false;
  }
  const Eigen::Matrix3d r_c0 = r_0 * r_bc;
  const Eigen::Vector3d p_c0 = p_0 + r_0 * p_bc;
  Eigen::Vector3d n_0 = r_c0.col(2).normalized();
  double prior_sigma = cfg.init.init_normal_prior_sigma_rad;
  bool used_h_init = false;

  std::vector<Eigen::Vector2d> ui_t;
  std::vector<Eigen::Vector2d> uj_t;
  std::vector<double> disps;
  ui_t.reserve(u_bar_i.size());
  uj_t.reserve(u_bar_i.size());
  disps.reserve(u_bar_i.size());

  const double f_eff = std::sqrt(fx_px * fy_px);
  for (std::size_t k = 0U; k < u_bar_i.size(); ++k) {
    if (lambdas[k] < cfg.klt.structure_tensor.lambda_th || !u_bar_i[k].allFinite() ||
        !u_bar_j[k].allFinite()) {
      continue;
    }
    const Eigen::Vector3d rot_hom =
        d_r_cj_ci_imu * Eigen::Vector3d(u_bar_i[k].x(), u_bar_i[k].y(), 1.0);
    if (rot_hom.z() <= 1e-6) {
      continue;
    }
    const Eigen::Vector2d u_rot(rot_hom.x() / rot_hom.z(), rot_hom.y() / rot_hom.z());
    ui_t.push_back(u_bar_i[k]);
    uj_t.push_back(u_bar_j[k]);
    disps.push_back((u_bar_j[k] - u_rot).norm() * f_eff);
  }

  if (static_cast<int>(ui_t.size()) >= cfg.init.init_min_inliers) {
    const double med_parallax_px = ComputeMedianInPlace(&disps);
    if (med_parallax_px >= cfg.init.init_min_parallax_px) {
      HomographyRansacResult ransac;
      if (EstimateHomographyRansac(ui_t, uj_t, fx_px, fy_px, cfg.init, seed, ws, &ransac) &&
          ransac.valid && ransac.num_inliers >= cfg.init.init_min_inliers &&
          ransac.inlier_ratio >= cfg.init.init_min_inlier_ratio) {
        std::vector<Eigen::Vector2d> inliers_i;
        inliers_i.reserve(static_cast<std::size_t>(ransac.num_inliers));
        for (std::size_t k = 0U; k < ui_t.size(); ++k) {
          if (ransac.inlier_mask[k] != 0U) {
            inliers_i.push_back(ui_t[k]);
          }
        }
        HomographyDecompositionResult decomp;
        if (DecomposeHomographyMalisVargas(ransac.homography, inliers_i, d_r_cj_ci_imu, cfg.init,
                                           &decomp) &&
            decomp.valid) {
          const Eigen::Vector3d n_cand = (r_c0 * decomp.n_ci).normalized();
          if (n_cand.allFinite()) {
            n_0 = n_cand;
            prior_sigma = 0.0;
            used_h_init = true;
          }
        }
      }
    }
  }

  double d_0 = 0.0;
  bool metric_scale = false;
  if (sonar_prior != nullptr && sonar_prior->IsValid()) {
    const Eigen::Vector3d p_a0 =
        (p_ba != nullptr && p_ba->allFinite()) ? (p_0 + r_0 * (*p_ba)) : p_c0;
    d_0 = 0.5 * sonar_prior->speed_of_sound_m_s * sonar_prior->tau_echo_s + n_0.dot(p_a0);
    metric_scale = std::isfinite(d_0);
  }

  out->normal_w = n_0;
  out->offset_m = d_0;
  out->normal_prior_sigma_rad = prior_sigma;
  out->metric_scale_initialized = metric_scale;
  out->used_homography_init = used_h_init;
  return out->IsValid();
}

bool EvaluatePlaneSwitchModel(const std::vector<Eigen::Vector2d>& u_bar_i,
                              const std::vector<Eigen::Vector2d>& u_bar_j,
                              const std::vector<double>& lambdas, const Eigen::Matrix3d& r_i,
                              const Eigen::Vector3d& p_i, const Eigen::Matrix3d& r_j,
                              const Eigen::Vector3d& p_j, const Eigen::Matrix3d& r_bc,
                              const Eigen::Vector3d& p_bc, const Eigen::Vector3d& n_hat,
                              double d_hat, double fx_px, double fy_px, int prev_fail_count,
                              const PlaneSwitchConfig& cfg, double lambda_th,
                              PlaneSwitchEvalResult* out) {
  if (out == nullptr || u_bar_i.size() != u_bar_j.size() || u_bar_i.size() != lambdas.size()) {
    return false;
  }
  out->inlier_ratio = 1.0;
  out->num_inliers = 0;
  out->new_fail_count = prev_fail_count;
  out->plane_switch_detected = false;

  int n_tex = 0;
  for (std::size_t k = 0U; k < u_bar_i.size(); ++k) {
    if (lambdas[k] >= lambda_th && u_bar_i[k].allFinite() && u_bar_j[k].allFinite()) {
      ++n_tex;
    }
  }
  // Textureless frames neither increment nor reset the consecutive failure counter.
  if (n_tex < cfg.plane_switch_min_inliers) {
    return true;
  }

  Eigen::Matrix3d h_pred;
  if (!ComputePlanarHomography(r_i, p_i, r_j, p_j, r_bc, p_bc, n_hat, d_hat, &h_pred)) {
    return false;
  }

  int inliers = 0;
  for (std::size_t k = 0U; k < u_bar_i.size(); ++k) {
    if (lambdas[k] < lambda_th || !u_bar_i[k].allFinite() || !u_bar_j[k].allFinite()) {
      continue;
    }
    const Eigen::Vector3d proj_h = h_pred * Eigen::Vector3d(u_bar_i[k].x(), u_bar_i[k].y(), 1.0);
    if (proj_h.z() <= 1e-6) {
      continue;
    }
    const double dx = u_bar_j[k].x() - proj_h.x() / proj_h.z();
    const double dy = u_bar_j[k].y() - proj_h.y() / proj_h.z();
    const double err_px = std::hypot(dx * fx_px, dy * fy_px);
    if (err_px <= cfg.plane_switch_reproj_px) {
      ++inliers;
    }
  }

  const double rho = static_cast<double>(inliers) / static_cast<double>(n_tex);
  const bool failed = rho < cfg.plane_switch_min_ratio || inliers < cfg.plane_switch_min_inliers;
  const int new_fail_count = failed ? (prev_fail_count + 1) : 0;

  out->inlier_ratio = rho;
  out->num_inliers = inliers;
  out->new_fail_count = new_fail_count;
  out->plane_switch_detected = new_fail_count >= cfg.plane_switch_fail_count;
  return true;
}

bool ShouldCreateKeyframe(double median_derotated_parallax_px, double dt_ij_s,
                          int valid_track_count, bool has_texture, const VioFrontendConfig& cfg) {
  if (median_derotated_parallax_px >= cfg.klt.kf_parallax_px) {
    return true;
  }
  if (dt_ij_s >= cfg.klt.kf_max_dt_s) {
    return true;
  }
  return has_texture && valid_track_count < cfg.klt.k_min;
}

bool VioFrontend::Init(const VioFrontendConfig& cfg, std::uint64_t seed,
                       std::size_t max_imu_samples_per_kf) {
  initialized_ = false;
  if (!cfg.IsValid()) {
    return false;
  }
  if (!camera_.Init(cfg.camera)) {
    return false;
  }
  if (cfg.extrinsics.has_r_bc) {
    r_bc_ = cfg.extrinsics.r_bc;
  } else if (!NominalRBc(cfg.extrinsics.sensor_orientation_deg, &r_bc_)) {
    return false;
  }
  p_bc_ = cfg.extrinsics.p_bc_m;
  if (!preintegrator_.Init(cfg.imu, max_imu_samples_per_kf + 2U)) {
    return false;
  }
  if (!klt_ws_.Init(cfg.camera.output_width_px, cfg.camera.output_height_px, cfg.klt)) {
    return false;
  }

  cfg_ = cfg;
  seed_ = seed;
  next_track_id_ = 1;
  has_keyframe_ = false;
  kf_frame_id_ = 0;
  kf_t_ns_ = 0;
  fail_count_ = 0;

  const int w = cfg.camera.output_width_px;
  const int h = cfg.camera.output_height_px;
  const auto max_feat = static_cast<std::size_t>(cfg.klt.max_features);

  kf_pyr_.Init(w, h, cfg.klt.num_pyramid_levels);
  curr_pyr_.Init(w, h, cfg.klt.num_pyramid_levels);
  kf_tracks_.clear();
  kf_tracks_.reserve(max_feat);
  kept_tracks_.clear();
  kept_tracks_.reserve(max_feat);
  new_tracks_.clear();
  new_tracks_.reserve(max_feat);

  imu_ws_.Reserve(max_imu_samples_per_kf);
  hom_ws_.Init(max_feat);
  merged_imu_.clear();
  merged_imu_.reserve(max_imu_samples_per_kf + 2U);
  pts_i_.clear();
  pts_i_.reserve(max_feat);
  init_j_.clear();
  init_j_.reserve(max_feat);
  track_res_.Reserve(max_feat);
  u_bar_i_.clear();
  u_bar_i_.reserve(max_feat);
  u_bar_j_.clear();
  u_bar_j_.reserve(max_feat);
  lam_valid_.clear();
  lam_valid_.reserve(max_feat);
  ids_valid_.clear();
  ids_valid_.reserve(max_feat);
  inlier_mask_.clear();
  inlier_mask_.reserve(max_feat);
  ransac_res_.Reserve(max_feat);
  disp_sorted_.clear();
  disp_sorted_.reserve(max_feat);

  initialized_ = true;
  return true;
}

void VioFrontend::ComputeGyroGuessPixels(const std::vector<FeatureTrack>& tracks,
                                         const Eigen::Matrix3d& d_r_cj_ci,
                                         std::vector<Eigen::Vector2f>* out_guess) const {
  out_guess->clear();
  for (const auto& t : tracks) {
    const Eigen::Vector2d uv_i(static_cast<double>(t.u_px), static_cast<double>(t.v_px));
    Eigen::Vector2d u_bar;
    if (!camera_.PixelToNormalized(uv_i, &u_bar)) {
      out_guess->emplace_back(t.u_px, t.v_px);
      continue;
    }
    const Eigen::Vector3d rot_hom = d_r_cj_ci * Eigen::Vector3d(u_bar.x(), u_bar.y(), 1.0);
    if (rot_hom.z() <= 1e-6) {
      out_guess->emplace_back(t.u_px, t.v_px);
      continue;
    }
    Eigen::Vector2d uv_rot;
    const Eigen::Vector2d u_rot(rot_hom.x() / rot_hom.z(), rot_hom.y() / rot_hom.z());
    if (camera_.NormalizedToPixelDistorted(u_rot, &uv_rot)) {
      out_guess->emplace_back(static_cast<float>(uv_rot.x()), static_cast<float>(uv_rot.y()));
    } else {
      out_guess->emplace_back(t.u_px, t.v_px);
    }
  }
}

bool VioFrontend::ProcessFrame(std::int64_t frame_id, std::int64_t t_boottime_ns,
                               const std::uint8_t* luma_u8,
                               const std::vector<RawImuSample>& gyro_samples,
                               const std::vector<RawImuSample>& acc_samples,
                               const Eigen::Vector3d& bg_bar, const Eigen::Vector3d& ba_bar,
                               const PoseState* state_i_opt, const PoseState* state_j_opt,
                               const PlaneEstimate* plane_hat_opt, FrontendFrameOutput* out) {
  if (!initialized_ || luma_u8 == nullptr || out == nullptr || !bg_bar.allFinite() ||
      !ba_bar.allFinite()) {
    return false;
  }
  out->frame_id = frame_id;
  out->t_boottime_ns = t_boottime_ns;
  out->is_keyframe = false;
  out->has_imu_preint = false;
  out->visual_factors.clear();
  out->has_flow = false;
  out->median_derotated_parallax_px = 0.0;
  out->inlier_ratio_ransac = 1.0;
  out->inlier_ratio_model = 1.0;
  out->plane_switch_fail_count = fail_count_;
  out->plane_switch_detected = false;
  out->num_valid_tracks = 0;

  if (!BuildImagePyramid(luma_u8, cfg_.camera.output_width_px, cfg_.camera.output_height_px,
                         cfg_.klt.num_pyramid_levels, &curr_pyr_)) {
    return false;
  }

  // First frame bootstraps the keyframe.
  if (!has_keyframe_) {
    kf_tracks_.clear();
    new_tracks_.clear();
    DetectFeaturesShiTomasiGrid(curr_pyr_.levels[0], kf_tracks_, cfg_.klt, &klt_ws_, &new_tracks_,
                                &next_track_id_);
    std::swap(kf_pyr_, curr_pyr_);
    std::swap(kf_tracks_, new_tracks_);
    has_keyframe_ = true;
    kf_frame_id_ = frame_id;
    kf_t_ns_ = t_boottime_ns;
    out->is_keyframe = true;
    out->num_valid_tracks = static_cast<int>(kf_tracks_.size());
    return true;
  }

  const bool imu_valid = MergeAndClipImuSamples(gyro_samples, acc_samples, kf_t_ns_, t_boottime_ns,
                                                cfg_.imu.imu_max_gap_s, &imu_ws_, &merged_imu_);
  if (!preintegrator_.Integrate(merged_imu_, bg_bar, ba_bar, imu_valid, &out->imu_preint)) {
    return false;
  }
  out->has_imu_preint = true;
  const Eigen::Matrix3d d_r_cj_ci = r_bc_.transpose() * out->imu_preint.delta_r.transpose() * r_bc_;
  const double dt_ij = static_cast<double>(t_boottime_ns - kf_t_ns_) * 1e-9;

  pts_i_.clear();
  init_j_.clear();
  kept_tracks_.clear();
  u_bar_i_.clear();
  u_bar_j_.clear();
  lam_valid_.clear();
  ids_valid_.clear();

  if (!kf_tracks_.empty()) {
    for (const auto& t : kf_tracks_) {
      pts_i_.emplace_back(t.u_px, t.v_px);
    }
    if (out->imu_preint.imu_valid) {
      ComputeGyroGuessPixels(kf_tracks_, d_r_cj_ci, &init_j_);
    } else {
      init_j_.assign(pts_i_.begin(), pts_i_.end());
    }
    if (!TrackIcKltPyramid(kf_pyr_, curr_pyr_, pts_i_, init_j_, cfg_.klt, true, &klt_ws_,
                           &track_res_)) {
      return false;
    }
    for (std::size_t i = 0U; i < kf_tracks_.size(); ++i) {
      if (track_res_.valid_mask[i] == 0U) {
        continue;
      }
      const Eigen::Vector2f pj = track_res_.pts_j_px[i];
      const float lmin = track_res_.lambda_min[i];
      Eigen::Vector2d ui_norm;
      Eigen::Vector2d uj_norm;
      if (!camera_.PixelToNormalized(Eigen::Vector2d(static_cast<double>(pts_i_[i].x()),
                                                     static_cast<double>(pts_i_[i].y())),
                                     &ui_norm) ||
          !camera_.PixelToNormalized(
              Eigen::Vector2d(static_cast<double>(pj.x()), static_cast<double>(pj.y())),
              &uj_norm)) {
        continue;
      }
      FeatureTrack kt;
      kt.track_id = kf_tracks_[i].track_id;
      kt.u_px = pj.x();
      kt.v_px = pj.y();
      kt.lambda_min = lmin;
      kept_tracks_.push_back(kt);
      u_bar_i_.push_back(ui_norm);
      u_bar_j_.push_back(uj_norm);
      lam_valid_.push_back(static_cast<double>(lmin));
      ids_valid_.push_back(kf_tracks_[i].track_id);
    }
  }

  if (!ComputeDerotatedFlowAndExpansion(u_bar_i_, u_bar_j_, d_r_cj_ci, dt_ij, cfg_.klt, &klt_ws_,
                                        &out->flow)) {
    return false;
  }
  out->has_flow = true;

  const double f_eff = std::sqrt(camera_.FxPx() * camera_.FyPx());
  double med_parallax_px = 0.0;
  if (!out->flow.derotated_disp_norm.empty()) {
    disp_sorted_.assign(out->flow.derotated_disp_norm.begin(), out->flow.derotated_disp_norm.end());
    med_parallax_px = ComputeMedianInPlace(&disp_sorted_) * f_eff;
  }
  out->median_derotated_parallax_px = med_parallax_px;

  const bool has_texture =
      static_cast<int>(kf_tracks_.size()) >= cfg_.plane_switch.plane_switch_min_inliers;
  const bool is_kf = ShouldCreateKeyframe(med_parallax_px, dt_ij,
                                          static_cast<int>(kept_tracks_.size()), has_texture, cfg_);
  out->is_keyframe = is_kf;

  if (is_kf) {
    inlier_mask_.assign(ids_valid_.size(), 1U);
    if (static_cast<int>(ids_valid_.size()) >= cfg_.init.init_min_inliers) {
      const auto seed_k = seed_ + static_cast<std::uint64_t>(std::max<std::int64_t>(frame_id, 0));
      if (EstimateHomographyRansac(u_bar_i_, u_bar_j_, camera_.FxPx(), camera_.FyPx(), cfg_.init,
                                   seed_k, &hom_ws_, &ransac_res_) &&
          ransac_res_.valid) {
        inlier_mask_.assign(ransac_res_.inlier_mask.begin(), ransac_res_.inlier_mask.end());
        out->inlier_ratio_ransac = ransac_res_.inlier_ratio;
      }
    }

    for (std::size_t k = 0U; k < ids_valid_.size(); ++k) {
      if (inlier_mask_[k] == 0U) {
        continue;
      }
      Eigen::Matrix2d cov;
      if (ComputeVisualCovariance(lam_valid_[k], camera_.FxPx(), camera_.FyPx(),
                                  cfg_.klt.structure_tensor, &cov)) {
        VisualFactorMeasurement meas;
        meas.track_id = ids_valid_[k];
        meas.u_bar_i = u_bar_i_[k];
        meas.u_bar_j = u_bar_j_[k];
        meas.lambda_min = lam_valid_[k];
        meas.covariance_2x2 = cov;
        out->visual_factors.push_back(meas);
      }
    }

    if (state_i_opt != nullptr && state_j_opt != nullptr && plane_hat_opt != nullptr &&
        state_i_opt->IsFinite() && state_j_opt->IsFinite() && plane_hat_opt->IsValid()) {
      PlaneSwitchEvalResult ps_res;
      if (EvaluatePlaneSwitchModel(
              u_bar_i_, u_bar_j_, lam_valid_, state_i_opt->rotation_wb, state_i_opt->position_w_m,
              state_j_opt->rotation_wb, state_j_opt->position_w_m, r_bc_, p_bc_,
              plane_hat_opt->normal_w, plane_hat_opt->offset_m, camera_.FxPx(), camera_.FyPx(),
              fail_count_, cfg_.plane_switch, cfg_.klt.structure_tensor.lambda_th, &ps_res)) {
        out->inlier_ratio_model = ps_res.inlier_ratio;
        fail_count_ = ps_res.new_fail_count;
        out->plane_switch_detected = ps_res.plane_switch_detected;
      }
    }

    new_tracks_.clear();
    DetectFeaturesShiTomasiGrid(curr_pyr_.levels[0], kept_tracks_, cfg_.klt, &klt_ws_, &new_tracks_,
                                &next_track_id_);
    std::swap(kf_pyr_, curr_pyr_);
    std::swap(kf_tracks_, new_tracks_);
    kf_frame_id_ = frame_id;
    kf_t_ns_ = t_boottime_ns;
    out->num_valid_tracks = static_cast<int>(kf_tracks_.size());
  } else {
    if (static_cast<int>(kept_tracks_.size()) < cfg_.klt.k_replenish) {
      new_tracks_.clear();
      DetectFeaturesShiTomasiGrid(curr_pyr_.levels[0], kept_tracks_, cfg_.klt, &klt_ws_,
                                  &new_tracks_, &next_track_id_);
      std::swap(kept_tracks_, new_tracks_);
    }
    out->num_valid_tracks = static_cast<int>(kept_tracks_.size());
  }

  out->plane_switch_fail_count = fail_count_;
  return true;
}

}  // namespace dista::vio
