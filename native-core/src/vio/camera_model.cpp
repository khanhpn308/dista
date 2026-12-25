#include "dista/vio/camera_model.hpp"

#include <cmath>

namespace dista::vio {

Eigen::Matrix3d ScaledIntrinsics::AsMatrix() const {
  Eigen::Matrix3d k;
  k << fx_px, skew_px, cx_px, 0.0, fy_px, cy_px, 0.0, 0.0, 1.0;
  return k;
}

bool ScaleCameraIntrinsics(const CameraIntrinsicsConfig& cfg, ScaledIntrinsics* out) {
  if (out == nullptr || !cfg.IsValid()) {
    return false;
  }
  const double w_pre = static_cast<double>(cfg.pre_correction_active_array_size_px.width);
  const double h_pre = static_cast<double>(cfg.pre_correction_active_array_size_px.height);
  const double w_out = static_cast<double>(cfg.output_width_px);
  const double h_out = static_cast<double>(cfg.output_height_px);

  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double skew_s = 0.0;
  if (cfg.has_lens_intrinsic_calibration) {
    fx = cfg.lens_intrinsic_calibration[0];
    fy = cfg.lens_intrinsic_calibration[1];
    cx = cfg.lens_intrinsic_calibration[2];
    cy = cfg.lens_intrinsic_calibration[3];
    skew_s = cfg.lens_intrinsic_calibration[4];
  } else {
    fx = cfg.focal_length_mm * w_pre / cfg.physical_width_mm;
    fy = cfg.focal_length_mm * h_pre / cfg.physical_height_mm;
    cx = 0.5 * w_pre;
    cy = 0.5 * h_pre;
    skew_s = 0.0;
  }

  double x_crop = 0.0;
  double y_crop = 0.0;
  double w_crop = w_pre;
  double h_crop = h_pre;
  if (cfg.has_scaler_crop_region) {
    x_crop = static_cast<double>(cfg.scaler_crop_region_px.x);
    y_crop = static_cast<double>(cfg.scaler_crop_region_px.y);
    w_crop = static_cast<double>(cfg.scaler_crop_region_px.width);
    h_crop = static_cast<double>(cfg.scaler_crop_region_px.height);
  } else if (cfg.has_active_array_size) {
    w_crop = static_cast<double>(cfg.active_array_size_px.width);
    h_crop = static_cast<double>(cfg.active_array_size_px.height);
  }

  const double crop_aspect = w_crop / h_crop;
  const double out_aspect = w_out / h_out;
  if (std::fabs(crop_aspect - out_aspect) > 1e-6) {
    if (crop_aspect > out_aspect) {
      const double new_w = h_crop * out_aspect;
      x_crop += 0.5 * (w_crop - new_w);
      w_crop = new_w;
    } else {
      const double new_h = w_crop / out_aspect;
      y_crop += 0.5 * (h_crop - new_h);
      h_crop = new_h;
    }
  }

  const double s_x = w_out / w_crop;
  const double s_y = h_out / h_crop;
  out->fx_px = fx * s_x;
  out->fy_px = fy * s_y;
  out->cx_px = (cx - x_crop) * s_x;
  out->cy_px = (cy - y_crop) * s_y;
  out->skew_px = skew_s * s_x;
  out->width_px = cfg.output_width_px;
  out->height_px = cfg.output_height_px;
  out->crop_region_px = {x_crop, y_crop, w_crop, h_crop};
  return std::isfinite(out->fx_px) && std::isfinite(out->fy_px) && std::isfinite(out->cx_px) &&
         std::isfinite(out->cy_px) && std::isfinite(out->skew_px) && out->fx_px > 0.0 &&
         out->fy_px > 0.0;
}

std::int64_t NormalizeCameraTimestampNs(std::int64_t t_cam_raw_ns, TimestampSource timestamp_source,
                                        std::int64_t clock_offset_boottime_minus_monotonic_ns) {
  if (timestamp_source == TimestampSource::kRealtime) {
    return t_cam_raw_ns;
  }
  return t_cam_raw_ns + clock_offset_boottime_minus_monotonic_ns;
}

bool CameraModel::Init(const CameraIntrinsicsConfig& cfg) {
  if (!ScaleCameraIntrinsics(cfg, &intrinsics_)) {
    initialized_ = false;
    return false;
  }
  cfg_ = cfg;
  distortion_ = cfg.lens_distortion;
  double max_abs_k = 0.0;
  for (double k : distortion_) {
    const double ak = std::fabs(k);
    if (ak > max_abs_k) {
      max_abs_k = ak;
    }
  }
  identity_distortion_ =
      cfg.distortion_correction_mode != DistortionCorrectionMode::kOff || max_abs_k == 0.0;
  initialized_ = true;
  return true;
}

bool CameraModel::PixelToDistortedNormalized(const Eigen::Vector2d& uv_px,
                                             Eigen::Vector2d* xy_d) const {
  if (!initialized_ || xy_d == nullptr || !uv_px.allFinite()) {
    return false;
  }
  const double y_d = (uv_px.y() - intrinsics_.cy_px) / intrinsics_.fy_px;
  const double x_d =
      (uv_px.x() - intrinsics_.cx_px - intrinsics_.skew_px * y_d) / intrinsics_.fx_px;
  *xy_d = Eigen::Vector2d(x_d, y_d);
  return xy_d->allFinite();
}

void CameraModel::DistortPointAndJacobian(double x_u, double y_u, double* x_d, double* y_d,
                                          double* j00, double* j01, double* j10,
                                          double* j11) const {
  const double k1 = distortion_[0];
  const double k2 = distortion_[1];
  const double k3 = distortion_[2];
  const double k4 = distortion_[3];
  const double k5 = distortion_[4];

  const double r2 = x_u * x_u + y_u * y_u;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
  const double dradial_dr2 = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4;
  const double dr_dx = 2.0 * x_u * dradial_dr2;
  const double dr_dy = 2.0 * y_u * dradial_dr2;

  *x_d = x_u * radial + 2.0 * k4 * x_u * y_u + k5 * (r2 + 2.0 * x_u * x_u);
  *y_d = y_u * radial + k4 * (r2 + 2.0 * y_u * y_u) + 2.0 * k5 * x_u * y_u;

  *j00 = radial + x_u * dr_dx + 2.0 * k4 * y_u + 6.0 * k5 * x_u;
  *j01 = x_u * dr_dy + 2.0 * k4 * x_u + 2.0 * k5 * y_u;
  *j10 = y_u * dr_dx + 2.0 * k4 * x_u + 2.0 * k5 * y_u;
  *j11 = radial + y_u * dr_dy + 6.0 * k4 * y_u + 2.0 * k5 * x_u;
}

bool CameraModel::DistortNormalized(const Eigen::Vector2d& xy_u, Eigen::Vector2d* xy_d) const {
  if (!initialized_ || xy_d == nullptr || !xy_u.allFinite()) {
    return false;
  }
  if (identity_distortion_) {
    *xy_d = xy_u;
    return true;
  }
  const double k1 = distortion_[0];
  const double k2 = distortion_[1];
  const double k3 = distortion_[2];
  const double k4 = distortion_[3];
  const double k5 = distortion_[4];

  const double x = xy_u.x();
  const double y = xy_u.y();
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
  const double x_d = x * radial + 2.0 * k4 * x * y + k5 * (r2 + 2.0 * x * x);
  const double y_d = y * radial + k4 * (r2 + 2.0 * y * y) + 2.0 * k5 * x * y;
  *xy_d = Eigen::Vector2d(x_d, y_d);
  return xy_d->allFinite();
}

bool CameraModel::UndistortNormalized(const Eigen::Vector2d& xy_d, Eigen::Vector2d* xy_u) const {
  if (!initialized_ || xy_u == nullptr || !xy_d.allFinite()) {
    return false;
  }
  if (identity_distortion_) {
    *xy_u = xy_d;
    return true;
  }
  const double xd_tgt = xy_d.x();
  const double yd_tgt = xy_d.y();
  double xu = xd_tgt;
  double yu = yd_tgt;
  for (int iter = 0; iter < cfg_.undistort_max_iters; ++iter) {
    double xd_est = 0.0;
    double yd_est = 0.0;
    double j00 = 0.0;
    double j01 = 0.0;
    double j10 = 0.0;
    double j11 = 0.0;
    DistortPointAndJacobian(xu, yu, &xd_est, &yd_est, &j00, &j01, &j10, &j11);
    const double ex = xd_est - xd_tgt;
    const double ey = yd_est - yd_tgt;
    const double det = j00 * j11 - j01 * j10;
    if (std::fabs(det) < 1e-15) {
      break;
    }
    const double dx = (j11 * ex - j01 * ey) / det;
    const double dy = (-j10 * ex + j00 * ey) / det;
    xu -= dx;
    yu -= dy;
    if (std::hypot(dx, dy) < cfg_.undistort_tol_rad) {
      break;
    }
  }
  *xy_u = Eigen::Vector2d(xu, yu);
  return xy_u->allFinite();
}

bool CameraModel::PixelToNormalized(const Eigen::Vector2d& uv_px, Eigen::Vector2d* xy_u) const {
  Eigen::Vector2d xy_d;
  if (!PixelToDistortedNormalized(uv_px, &xy_d)) {
    return false;
  }
  return UndistortNormalized(xy_d, xy_u);
}

bool CameraModel::NormalizedToPixelDistorted(const Eigen::Vector2d& xy_u,
                                             Eigen::Vector2d* uv_px) const {
  if (uv_px == nullptr) {
    return false;
  }
  Eigen::Vector2d xy_d;
  if (!DistortNormalized(xy_u, &xy_d)) {
    return false;
  }
  const double u =
      intrinsics_.fx_px * xy_d.x() + intrinsics_.skew_px * xy_d.y() + intrinsics_.cx_px;
  const double v = intrinsics_.fy_px * xy_d.y() + intrinsics_.cy_px;
  *uv_px = Eigen::Vector2d(u, v);
  return uv_px->allFinite();
}

}  // namespace dista::vio
