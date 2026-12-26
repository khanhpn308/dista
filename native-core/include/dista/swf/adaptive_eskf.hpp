#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "dista/swf/swf_types.hpp"
#include "dista/vio/imu_preintegration.hpp"
#include "dista/vio/vio_types.hpp"

namespace dista::swf {

// Adaptive Error-State EKF (19D + 25D Stochastic Cloning) baseline B4 for Module C.
// Error-state ordering (D-05):
//   19D: [dphi(3), dp(3), dv(3), dbg(3), dba(3), dxi_pi(2), dd(1), ddt(1)]
//   25D: [0:19] + [dphi_clone(3), dp_clone(3)]
// Sign convention (D-07): factor residuals use r = z - h(X), so H = -J.
// Zero heap allocations occur after Init().
class AdaptiveEskf {
 public:
  struct Workspace;

  AdaptiveEskf();
  ~AdaptiveEskf();
  AdaptiveEskf(const AdaptiveEskf&) = delete;
  AdaptiveEskf& operator=(const AdaptiveEskf&) = delete;
  AdaptiveEskf(AdaptiveEskf&&) noexcept;
  AdaptiveEskf& operator=(AdaptiveEskf&&) noexcept;

  // Allocate fixed-max visual update workspace once and validate configuration.
  [[nodiscard]] bool Init(const EskfConfig& cfg);
  [[nodiscard]] bool IsInitialized() const;

  // Initialize nominal state, plane, clock offset, and 19x19 error covariance.
  [[nodiscard]] bool Initialize(const vio::PoseState& init_state, const PlaneState& init_plane,
                                std::int64_t t_ns, double init_dt_clock_s,
                                const Eigen::Matrix<double, kEskfDim, kEskfDim>* cov_19x19,
                                EskfEstimate* out);

  // Propagate nominal state and covariance from a single IMU measurement.
  [[nodiscard]] bool PredictFromImuSample(const Eigen::Vector3d& gyro_rad_s,
                                          const Eigen::Vector3d& acc_m_s2, double dt_s);

  // Propagate nominal state and covariance from a preintegrated IMU factor.
  [[nodiscard]] bool PredictFromPreintegration(const vio::ImuPreintegrationResult& preint);

  // Augment current (R, p) into stochastic clone slot [19:25] with exact cross-covariance.
  [[nodiscard]] bool ClonePose();

  // Drop clone state rows/cols [19:25] and return covariance to 19x19.
  void MarginalizeClone();

  // Stacked 25D Stochastic-Cloning visual update with Huber IRLS and H = -J.
  // Returns number of accepted visual inliers applied (0 on skip/rejection/failure).
  [[nodiscard]] int UpdateVisual(const VisualObservation* observations, std::size_t count);

  // Motion-guided gated acoustic update with Cauchy IRLS and H = -J.
  [[nodiscard]] bool UpdateAcoustic(const AcousticPacket& packet, double dt_ak_s,
                                    const Eigen::Vector3d& gyro_meas_rad_s);

  [[nodiscard]] bool CurrentEstimate(EskfEstimate* out) const;
  [[nodiscard]] bool IsCloneActive() const;
  [[nodiscard]] const Eigen::Matrix<double, kEskfDim, kEskfDim>& Covariance19x19() const;

 private:
  [[nodiscard]] Eigen::Matrix<double, kEskfDim, kEskfDim> BuildDefaultCovariance() const;
  [[nodiscard]] bool ApplyJosephUpdate1D(const Eigen::Matrix<double, 1, kEskfCloneDim>& h_row,
                                         int dim, double innov, double r_eff);
  [[nodiscard]] bool InjectAndReset(
      const Eigen::Matrix<double, kEskfCloneDim, 1>& dx,
      const Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>& p_upd, int dim);

  EskfConfig cfg_{};
  bool initialized_ = false;
  std::int64_t timestamp_ns_ = 0;

  vio::PoseState state_{};
  PlaneState plane_{};
  double dt_clock_s_ = 0.0;

  Eigen::Matrix<double, kEskfDim, kEskfDim> p19_ =
      Eigen::Matrix<double, kEskfDim, kEskfDim>::Identity();
  Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim> p25_ =
      Eigen::Matrix<double, kEskfCloneDim, kEskfCloneDim>::Identity();

  bool clone_active_ = false;
  Eigen::Matrix3d r_clone_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_clone_ = Eigen::Vector3d::Zero();

  bool has_last_acoustic_ = false;
  std::int64_t last_acoustic_t_ns_ = 0;
  std::int64_t last_seen_acoustic_t_ns_ = -1;
  double last_acoustic_tau_s_ = 0.0;
  bool last_acoustic_accepted_ = false;
  int last_visual_inliers_ = 0;

  std::unique_ptr<Workspace> ws_;
};

}  // namespace dista::swf
