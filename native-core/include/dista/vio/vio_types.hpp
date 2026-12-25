#pragma once

#include <Eigen/Core>
#include <array>
#include <cmath>
#include <cstdint>

namespace dista::vio {

constexpr double kStandardGravityMS2 = 9.80665;
constexpr int kDefaultRmx3461PreWidthPx = 4000;
constexpr int kDefaultRmx3461PreHeightPx = 3000;
constexpr int kDefaultRmx3461SensorOrientationDeg = 90;

enum class TimestampSource : std::uint8_t {
  kRealtime = 0,
  kUnknown = 1,
};

enum class DistortionCorrectionMode : std::uint8_t {
  kOff = 0,
  kFast = 1,
  kHighQuality = 2,
};

enum class ImuSensorType : std::uint8_t {
  kAcc = 0,
  kGyro = 1,
};

struct IntSize2D {
  int width = 0;
  int height = 0;
};

struct IntRect {
  int x = 0;
  int y = 0;
  int width = 0;
  int height = 0;
};

struct CameraIntrinsicsConfig {
  int output_width_px = 640;
  int output_height_px = 480;
  IntSize2D pre_correction_active_array_size_px = {kDefaultRmx3461PreWidthPx,
                                                   kDefaultRmx3461PreHeightPx};
  bool has_active_array_size = false;
  IntSize2D active_array_size_px{};
  bool has_scaler_crop_region = false;
  IntRect scaler_crop_region_px{};
  // [fx, fy, cx, cy, s] in pre-correction active array coordinates.
  bool has_lens_intrinsic_calibration = false;
  std::array<double, 5> lens_intrinsic_calibration = {0.0, 0.0, 0.0, 0.0, 0.0};
  bool has_focal_physical_fallback = false;
  double focal_length_mm = 0.0;
  double physical_width_mm = 0.0;
  double physical_height_mm = 0.0;
  // Android forward Brown-Conrady [k1, k2, k3, k4, k5] (API 28+).
  std::array<double, 5> lens_distortion = {0.0, 0.0, 0.0, 0.0, 0.0};
  DistortionCorrectionMode distortion_correction_mode = DistortionCorrectionMode::kOff;
  int sensor_orientation_deg = kDefaultRmx3461SensorOrientationDeg;
  TimestampSource timestamp_source = TimestampSource::kRealtime;
  int undistort_max_iters = 10;
  double undistort_tol_rad = 1e-9;

  [[nodiscard]] bool IsValid() const;
};

struct ExtrinsicConfig {
  bool has_r_bc = false;
  Eigen::Matrix3d r_bc = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_bc_m = Eigen::Vector3d::Zero();
  bool has_p_ba = false;
  Eigen::Vector3d p_ba_m = Eigen::Vector3d::Zero();
  int sensor_orientation_deg = kDefaultRmx3461SensorOrientationDeg;

  [[nodiscard]] bool IsValid() const;
};

struct StructureTensorConfig {
  double sigma_px = 1.0;
  double lambda_th = 2500.0;
  double lambda_0 = 25000.0;

  [[nodiscard]] bool IsValid() const;
};

struct KltConfig {
  int border_margin_px = 32;
  int grid_cols = 8;
  int grid_rows = 6;
  int min_feature_dist_px = 24;
  int max_features = 100;
  int k_replenish = 75;
  int k_min = 50;
  int window_radius_px = 7;
  int num_pyramid_levels = 3;
  int max_iters_per_level = 10;
  double convergence_eps_px = 1e-2;
  double tau_fb_px = 1.0;
  int flow_huber_iters = 5;
  double flow_huber_delta_rad_s = 0.02;
  int min_flow_tracks = 6;
  double kf_parallax_px = 12.0;
  double kf_max_dt_s = 0.160;
  StructureTensorConfig structure_tensor{};

  [[nodiscard]] bool IsValid() const;
};

struct ImuNoiseConfig {
  double gravity_m_s2 = kStandardGravityMS2;
  double sigma_g_rad_s_sqrt_hz = 2.0e-3;
  double sigma_a_m_s2_sqrt_hz = 2.0e-2;
  double sigma_bg_rad_s2_sqrt_hz = 2.0e-4;
  double sigma_ba_m_s3_sqrt_hz = 2.0e-3;
  double reprop_bg_thresh_rad_s = 0.05;
  double reprop_ba_thresh_m_s2 = 0.5;
  double imu_max_gap_s = 0.050;

  [[nodiscard]] bool IsValid() const;
  [[nodiscard]] Eigen::Vector3d GravityWorldMS2() const {
    return Eigen::Vector3d(0.0, 0.0, -gravity_m_s2);
  }
};

struct InitializationConfig {
  int init_min_imu_samples = 50;
  double init_gyro_std_th_rad_s = 0.02;
  double init_gyro_mean_th_rad_s = 0.10;
  double init_acc_std_th_m_s2 = 0.15;
  double init_acc_norm_th_m_s2 = 0.50;
  double init_min_parallax_px = 8.0;
  int init_min_inliers = 12;
  double init_min_inlier_ratio = 0.6;
  double svd_sep_eps = 1e-3;
  double init_normal_prior_sigma_rad = 20.0 * 3.14159265358979323846 / 180.0;
  int ransac_max_iters = 200;
  double ransac_reproj_thresh_px = 2.5;

  [[nodiscard]] bool IsValid() const;
};

struct PlaneSwitchConfig {
  double plane_switch_reproj_px = 3.0;
  int plane_switch_min_inliers = 12;
  double plane_switch_min_ratio = 0.4;
  int plane_switch_fail_count = 3;

  [[nodiscard]] bool IsValid() const;
};

struct VioFrontendConfig {
  CameraIntrinsicsConfig camera{};
  ExtrinsicConfig extrinsics{};
  KltConfig klt{};
  ImuNoiseConfig imu{};
  InitializationConfig init{};
  PlaneSwitchConfig plane_switch{};

  [[nodiscard]] bool IsValid() const;
};

struct SonarScalePrior {
  double tau_echo_s = 0.0;
  double speed_of_sound_m_s = 0.0;
  double psr = 0.0;
  double psr_min = 5.0;
  bool is_unclipped = true;

  [[nodiscard]] bool IsValid() const {
    return is_unclipped && std::isfinite(tau_echo_s) && std::isfinite(speed_of_sound_m_s) &&
           std::isfinite(psr) && std::isfinite(psr_min) && tau_echo_s > 0.0 &&
           speed_of_sound_m_s > 0.0 && psr > psr_min;
  }
};

struct PlaneEstimate {
  Eigen::Vector3d normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  double offset_m = 0.0;
  double normal_prior_sigma_rad = 0.0;
  bool metric_scale_initialized = false;
  bool used_homography_init = false;

  [[nodiscard]] bool IsValid() const {
    return normal_w.allFinite() && std::isfinite(offset_m) &&
           std::isfinite(normal_prior_sigma_rad) && normal_prior_sigma_rad >= 0.0 &&
           std::fabs(normal_w.norm() - 1.0) <= 1e-6;
  }
};

struct PoseState {
  Eigen::Matrix3d rotation_wb = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position_w_m = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_w_m_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias_rad_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d acc_bias_m_s2 = Eigen::Vector3d::Zero();

  [[nodiscard]] bool IsFinite() const {
    return rotation_wb.allFinite() && position_w_m.allFinite() && velocity_w_m_s.allFinite() &&
           gyro_bias_rad_s.allFinite() && acc_bias_m_s2.allFinite();
  }
};

inline bool IsValidSensorOrientation(int deg) {
  return deg == 0 || deg == 90 || deg == 180 || deg == 270;
}

inline bool CameraIntrinsicsConfig::IsValid() const {
  if (output_width_px <= 0 || output_height_px <= 0) {
    return false;
  }
  if (pre_correction_active_array_size_px.width <= 0 ||
      pre_correction_active_array_size_px.height <= 0) {
    return false;
  }
  if (has_active_array_size &&
      (active_array_size_px.width <= 0 || active_array_size_px.height <= 0)) {
    return false;
  }
  if (has_scaler_crop_region &&
      (scaler_crop_region_px.x < 0 || scaler_crop_region_px.y < 0 ||
       scaler_crop_region_px.width <= 0 || scaler_crop_region_px.height <= 0)) {
    return false;
  }
  if (has_lens_intrinsic_calibration) {
    for (double v : lens_intrinsic_calibration) {
      if (!std::isfinite(v)) {
        return false;
      }
    }
    if (lens_intrinsic_calibration[0] <= 0.0 || lens_intrinsic_calibration[1] <= 0.0) {
      return false;
    }
  } else if (has_focal_physical_fallback) {
    if (!std::isfinite(focal_length_mm) || focal_length_mm <= 0.0 ||
        !std::isfinite(physical_width_mm) || physical_width_mm <= 0.0 ||
        !std::isfinite(physical_height_mm) || physical_height_mm <= 0.0) {
      return false;
    }
  } else {
    return false;
  }
  for (double k : lens_distortion) {
    if (!std::isfinite(k)) {
      return false;
    }
  }
  return IsValidSensorOrientation(sensor_orientation_deg) && undistort_max_iters > 0 &&
         std::isfinite(undistort_tol_rad) && undistort_tol_rad > 0.0;
}

inline bool ExtrinsicConfig::IsValid() const {
  if (!IsValidSensorOrientation(sensor_orientation_deg)) {
    return false;
  }
  if (has_r_bc && !r_bc.allFinite()) {
    return false;
  }
  if (!p_bc_m.allFinite()) {
    return false;
  }
  if (has_p_ba && !p_ba_m.allFinite()) {
    return false;
  }
  return true;
}

inline bool StructureTensorConfig::IsValid() const {
  return std::isfinite(sigma_px) && sigma_px > 0.0 && std::isfinite(lambda_th) && lambda_th > 0.0 &&
         std::isfinite(lambda_0) && lambda_0 >= 0.0;
}

inline bool KltConfig::IsValid() const {
  return border_margin_px >= 0 && grid_cols > 0 && grid_rows > 0 && min_feature_dist_px >= 0 &&
         max_features > 0 && k_replenish >= 0 && k_min >= 0 && window_radius_px > 0 &&
         num_pyramid_levels > 0 && max_iters_per_level > 0 && std::isfinite(convergence_eps_px) &&
         convergence_eps_px > 0.0 && std::isfinite(tau_fb_px) && tau_fb_px > 0.0 &&
         flow_huber_iters > 0 && min_flow_tracks >= 3 && std::isfinite(flow_huber_delta_rad_s) &&
         flow_huber_delta_rad_s > 0.0 && std::isfinite(kf_parallax_px) && kf_parallax_px > 0.0 &&
         std::isfinite(kf_max_dt_s) && kf_max_dt_s > 0.0 && structure_tensor.IsValid();
}

inline bool ImuNoiseConfig::IsValid() const {
  return std::isfinite(gravity_m_s2) && gravity_m_s2 > 0.0 &&
         std::isfinite(sigma_g_rad_s_sqrt_hz) && sigma_g_rad_s_sqrt_hz > 0.0 &&
         std::isfinite(sigma_a_m_s2_sqrt_hz) && sigma_a_m_s2_sqrt_hz > 0.0 &&
         std::isfinite(sigma_bg_rad_s2_sqrt_hz) && sigma_bg_rad_s2_sqrt_hz > 0.0 &&
         std::isfinite(sigma_ba_m_s3_sqrt_hz) && sigma_ba_m_s3_sqrt_hz > 0.0 &&
         std::isfinite(reprop_bg_thresh_rad_s) && reprop_bg_thresh_rad_s > 0.0 &&
         std::isfinite(reprop_ba_thresh_m_s2) && reprop_ba_thresh_m_s2 > 0.0 &&
         std::isfinite(imu_max_gap_s) && imu_max_gap_s > 0.0;
}

inline bool InitializationConfig::IsValid() const {
  return init_min_imu_samples >= 2 && init_min_inliers >= 4 &&
         std::isfinite(init_min_inlier_ratio) && init_min_inlier_ratio > 0.0 &&
         init_min_inlier_ratio <= 1.0 && ransac_max_iters > 0 &&
         std::isfinite(init_gyro_std_th_rad_s) && init_gyro_std_th_rad_s > 0.0 &&
         std::isfinite(init_gyro_mean_th_rad_s) && init_gyro_mean_th_rad_s > 0.0 &&
         std::isfinite(init_acc_std_th_m_s2) && init_acc_std_th_m_s2 > 0.0 &&
         std::isfinite(init_acc_norm_th_m_s2) && init_acc_norm_th_m_s2 > 0.0 &&
         std::isfinite(init_min_parallax_px) && init_min_parallax_px > 0.0 &&
         std::isfinite(svd_sep_eps) && svd_sep_eps > 0.0 &&
         std::isfinite(init_normal_prior_sigma_rad) && init_normal_prior_sigma_rad > 0.0 &&
         std::isfinite(ransac_reproj_thresh_px) && ransac_reproj_thresh_px > 0.0;
}

inline bool PlaneSwitchConfig::IsValid() const {
  return std::isfinite(plane_switch_reproj_px) && plane_switch_reproj_px > 0.0 &&
         plane_switch_min_inliers >= 4 && std::isfinite(plane_switch_min_ratio) &&
         plane_switch_min_ratio > 0.0 && plane_switch_min_ratio <= 1.0 &&
         plane_switch_fail_count > 0;
}

inline bool VioFrontendConfig::IsValid() const {
  return camera.IsValid() && extrinsics.IsValid() && klt.IsValid() && imu.IsValid() &&
         init.IsValid() && plane_switch.IsValid();
}

}  // namespace dista::vio
