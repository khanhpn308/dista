#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>

#include "dista/vio/vio_types.hpp"

namespace dista::vio {

struct ScaledIntrinsics {
  double fx_px = 0.0;
  double fy_px = 0.0;
  double cx_px = 0.0;
  double cy_px = 0.0;
  double skew_px = 0.0;
  int width_px = 0;
  int height_px = 0;
  std::array<double, 4> crop_region_px = {0.0, 0.0, 0.0, 0.0};

  [[nodiscard]] Eigen::Matrix3d AsMatrix() const;
};

// Scale Camera2 sensor-array intrinsics to output stream resolution (ADR-002 §4).
[[nodiscard]] bool ScaleCameraIntrinsics(const CameraIntrinsicsConfig& cfg, ScaledIntrinsics* out);

// Map Camera2 SENSOR_TIMESTAMP into unified CLOCK_BOOTTIME ns (ADR-001 §4).
[[nodiscard]] std::int64_t NormalizeCameraTimestampNs(
    std::int64_t t_cam_raw_ns, TimestampSource timestamp_source,
    std::int64_t clock_offset_boottime_minus_monotonic_ns = 0);

// Skew-aware pinhole + Android forward Brown-Conrady distortion model (ADR-002 §4.2).
class CameraModel {
 public:
  CameraModel() = default;
  [[nodiscard]] bool Init(const CameraIntrinsicsConfig& cfg);

  [[nodiscard]] bool IsInitialized() const {
    return initialized_;
  }
  [[nodiscard]] const ScaledIntrinsics& Intrinsics() const {
    return intrinsics_;
  }
  [[nodiscard]] double FxPx() const {
    return intrinsics_.fx_px;
  }
  [[nodiscard]] double FyPx() const {
    return intrinsics_.fy_px;
  }
  [[nodiscard]] double CxPx() const {
    return intrinsics_.cx_px;
  }
  [[nodiscard]] double CyPx() const {
    return intrinsics_.cy_px;
  }
  [[nodiscard]] double SkewPx() const {
    return intrinsics_.skew_px;
  }
  [[nodiscard]] bool IsIdentityDistortion() const {
    return identity_distortion_;
  }

  [[nodiscard]] bool PixelToDistortedNormalized(const Eigen::Vector2d& uv_px,
                                                Eigen::Vector2d* xy_d) const;
  [[nodiscard]] bool DistortNormalized(const Eigen::Vector2d& xy_u, Eigen::Vector2d* xy_d) const;
  [[nodiscard]] bool UndistortNormalized(const Eigen::Vector2d& xy_d, Eigen::Vector2d* xy_u) const;
  [[nodiscard]] bool PixelToNormalized(const Eigen::Vector2d& uv_px, Eigen::Vector2d* xy_u) const;
  [[nodiscard]] bool NormalizedToPixelDistorted(const Eigen::Vector2d& xy_u,
                                                Eigen::Vector2d* uv_px) const;

 private:
  void DistortPointAndJacobian(double x_u, double y_u, double* x_d, double* y_d, double* j00,
                               double* j01, double* j10, double* j11) const;

  bool initialized_ = false;
  CameraIntrinsicsConfig cfg_{};
  ScaledIntrinsics intrinsics_{};
  std::array<double, 5> distortion_ = {0.0, 0.0, 0.0, 0.0, 0.0};
  bool identity_distortion_ = true;
};

}  // namespace dista::vio
