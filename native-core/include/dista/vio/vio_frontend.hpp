#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "dista/vio/camera_model.hpp"
#include "dista/vio/imu_preintegration.hpp"
#include "dista/vio/planar_homography.hpp"
#include "dista/vio/vio_types.hpp"
#include "dista/vio/vision_klt.hpp"

namespace dista::vio {

struct InertialInitResult {
  Eigen::Matrix3d rotation_wb0 = Eigen::Matrix3d::Identity();
  Eigen::Vector3d gyro_bias_rad_s = Eigen::Vector3d::Zero();
  bool valid = false;
  bool is_quasi_static = false;
};

struct GyroBiasCalibrationResult {
  Eigen::Vector3d delta_bg_rad_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg0_est_rad_s = Eigen::Vector3d::Zero();
  bool valid = false;
};

struct VisualFactorMeasurement {
  std::int64_t track_id = 0;
  Eigen::Vector2d u_bar_i = Eigen::Vector2d::Zero();
  Eigen::Vector2d u_bar_j = Eigen::Vector2d::Zero();
  double lambda_min = 0.0;
  Eigen::Matrix2d covariance_2x2 = Eigen::Matrix2d::Zero();
};

struct FrontendFrameOutput {
  std::int64_t frame_id = 0;
  std::int64_t t_boottime_ns = 0;
  bool is_keyframe = false;
  bool has_imu_preint = false;
  ImuPreintegrationResult imu_preint{};
  std::vector<VisualFactorMeasurement> visual_factors;
  bool has_flow = false;
  FlowExpansionResult flow{};
  double median_derotated_parallax_px = 0.0;
  double inlier_ratio_ransac = 1.0;
  double inlier_ratio_model = 1.0;
  int plane_switch_fail_count = 0;
  bool plane_switch_detected = false;
  int num_valid_tracks = 0;

  void Reserve(std::size_t max_features) {
    visual_factors.reserve(max_features);
    flow.Reserve(max_features);
  }
};

// Step 1 quasi-static inertial initialization: R_0 and b_{g,0} (Spec §5.1).
[[nodiscard]] bool InitializeImuQuasiStatic(const std::vector<Eigen::Vector3d>& acc_samples,
                                            const std::vector<Eigen::Vector3d>& gyro_samples,
                                            const InitializationConfig& cfg, double gravity_m_s2,
                                            InertialInitResult* out);

// Linearized least-squares gyro bias calibration from visual/IMU rotations (Spec §5.1).
[[nodiscard]] bool CalibrateGyroBiasMoving(const std::vector<Eigen::Matrix3d>& pairs_r_ckp1_ck,
                                           const std::vector<ImuPreintegrationResult>& pairs_preint,
                                           const Eigen::Matrix3d& r_bc,
                                           GyroBiasCalibrationResult* out);

// Step 2 planar initialization with parallax/texture degeneracy fallback (Spec §5.1).
[[nodiscard]] bool InitializePlane(const std::vector<Eigen::Vector2d>& u_bar_i,
                                   const std::vector<Eigen::Vector2d>& u_bar_j,
                                   const std::vector<double>& lambdas, double fx_px, double fy_px,
                                   const Eigen::Matrix3d& r_0, const Eigen::Vector3d& p_0,
                                   const Eigen::Matrix3d& r_bc, const Eigen::Vector3d& p_bc,
                                   const Eigen::Matrix3d& d_r_cj_ci_imu,
                                   const VioFrontendConfig& cfg, std::uint64_t seed,
                                   const SonarScalePrior* sonar_prior, const Eigen::Vector3d* p_ba,
                                   HomographyWorkspace* ws, PlaneEstimate* out);

// Model-based plane-switch monitor on predicted H_ji(X_hat) (Spec §5.2).
// Textureless frames neither increment nor reset the consecutive failure counter.
struct PlaneSwitchEvalResult {
  double inlier_ratio = 1.0;
  int num_inliers = 0;
  int new_fail_count = 0;
  bool plane_switch_detected = false;
};

[[nodiscard]] bool EvaluatePlaneSwitchModel(
    const std::vector<Eigen::Vector2d>& u_bar_i, const std::vector<Eigen::Vector2d>& u_bar_j,
    const std::vector<double>& lambdas, const Eigen::Matrix3d& r_i, const Eigen::Vector3d& p_i,
    const Eigen::Matrix3d& r_j, const Eigen::Vector3d& p_j, const Eigen::Matrix3d& r_bc,
    const Eigen::Vector3d& p_bc, const Eigen::Vector3d& n_hat, double d_hat, double fx_px,
    double fy_px, int prev_fail_count, const PlaneSwitchConfig& cfg, double lambda_th,
    PlaneSwitchEvalResult* out);

[[nodiscard]] bool ShouldCreateKeyframe(double median_derotated_parallax_px, double dt_ij_s,
                                        int valid_track_count, bool has_texture,
                                        const VioFrontendConfig& cfg);

// Stateful zero-allocation (after Init) Module B VIO frontend.
class VioFrontend {
 public:
  VioFrontend() = default;
  [[nodiscard]] bool Init(const VioFrontendConfig& cfg, std::uint64_t seed = 0U,
                          std::size_t max_imu_samples_per_kf = 512U);

  [[nodiscard]] bool IsInitialized() const {
    return initialized_;
  }
  [[nodiscard]] const CameraModel& Camera() const {
    return camera_;
  }
  [[nodiscard]] const Eigen::Matrix3d& RBc() const {
    return r_bc_;
  }
  [[nodiscard]] const Eigen::Vector3d& PBc() const {
    return p_bc_;
  }
  [[nodiscard]] std::int64_t KeyframeFrameId() const {
    return kf_frame_id_;
  }
  [[nodiscard]] std::int64_t KeyframeTimestampNs() const noexcept {
    return kf_t_ns_;
  }

  [[nodiscard]] bool ProcessFrame(std::int64_t frame_id, std::int64_t t_boottime_ns,
                                  const std::uint8_t* luma_u8,
                                  const std::vector<RawImuSample>& gyro_samples,
                                  const std::vector<RawImuSample>& acc_samples,
                                  const Eigen::Vector3d& bg_bar, const Eigen::Vector3d& ba_bar,
                                  const PoseState* state_i_opt, const PoseState* state_j_opt,
                                  const PlaneEstimate* plane_hat_opt, FrontendFrameOutput* out);

 private:
  void ComputeGyroGuessPixels(const std::vector<FeatureTrack>& tracks,
                              const Eigen::Matrix3d& d_r_cj_ci,
                              std::vector<Eigen::Vector2f>* out_guess) const;

  bool initialized_ = false;
  VioFrontendConfig cfg_{};
  std::uint64_t seed_ = 0U;
  CameraModel camera_{};
  Eigen::Matrix3d r_bc_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_bc_ = Eigen::Vector3d::Zero();
  ImuPreintegrator preintegrator_{};

  std::int64_t next_track_id_ = 1;
  bool has_keyframe_ = false;
  std::int64_t kf_frame_id_ = 0;
  std::int64_t kf_t_ns_ = 0;
  int fail_count_ = 0;

  // Double-buffered pyramids swapped in O(1) on keyframe promotion (zero allocation).
  ImagePyramid kf_pyr_{};
  ImagePyramid curr_pyr_{};
  std::vector<FeatureTrack> kf_tracks_;
  std::vector<FeatureTrack> kept_tracks_;
  std::vector<FeatureTrack> new_tracks_;

  // Preallocated workspaces and scratch vectors.
  KltWorkspace klt_ws_{};
  ImuMergeWorkspace imu_ws_{};
  HomographyWorkspace hom_ws_{};
  std::vector<MergedImuSample> merged_imu_;
  std::vector<Eigen::Vector2f> pts_i_;
  std::vector<Eigen::Vector2f> init_j_;
  KltTrackResult track_res_{};
  std::vector<Eigen::Vector2d> u_bar_i_;
  std::vector<Eigen::Vector2d> u_bar_j_;
  std::vector<double> lam_valid_;
  std::vector<std::int64_t> ids_valid_;
  std::vector<std::uint8_t> inlier_mask_;
  HomographyRansacResult ransac_res_{};
  std::vector<double> disp_sorted_;
};

}  // namespace dista::vio
