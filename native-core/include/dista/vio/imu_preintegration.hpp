#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "dista/vio/vio_types.hpp"

namespace dista::vio {

struct RawImuSample {
  std::int64_t t_ns = 0;
  ImuSensorType sensor_type = ImuSensorType::kGyro;
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
};

struct MergedImuSample {
  double t_s = 0.0;
  Eigen::Vector3d gyro_rad_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d acc_m_s2 = Eigen::Vector3d::Zero();
};

struct ImuPreintegrationResult {
  Eigen::Matrix3d delta_r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d delta_v_m_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d delta_p_m = Eigen::Vector3d::Zero();
  double dt_ij_s = 0.0;
  Eigen::Matrix<double, 15, 15> covariance_15x15 = Eigen::Matrix<double, 15, 15>::Zero();
  Eigen::Matrix<double, 9, 9> covariance_9x9 = Eigen::Matrix<double, 9, 9>::Zero();
  Eigen::Vector3d bg_bar_rad_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba_bar_m_s2 = Eigen::Vector3d::Zero();
  Eigen::Matrix3d j_r_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d j_v_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d j_v_ba = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d j_p_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d j_p_ba = Eigen::Matrix3d::Zero();
  bool imu_valid = false;
  int num_steps = 0;
};

struct ImuFactorEvaluation {
  Eigen::Matrix<double, 15, 1> residual = Eigen::Matrix<double, 15, 1>::Zero();
  Eigen::Matrix<double, 15, 3> j_phi_i = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_p_i = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_v_i = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_bg_i = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_ba_i = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_phi_j = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_p_j = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_v_j = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_bg_j = Eigen::Matrix<double, 15, 3>::Zero();
  Eigen::Matrix<double, 15, 3> j_ba_j = Eigen::Matrix<double, 15, 3>::Zero();
  bool valid = false;
};

// Preallocated scratch buffers for zero-allocation async IMU merging.
struct ImuMergeWorkspace {
  std::vector<RawImuSample> gyro_finite;
  std::vector<RawImuSample> acc_finite;
  std::vector<std::int64_t> gyro_t_ns;
  std::vector<Eigen::Vector3d> gyro_v;
  std::vector<std::int64_t> acc_t_ns;
  std::vector<Eigen::Vector3d> acc_v;
  std::vector<std::int64_t> merged_times_ns;

  void Reserve(std::size_t max_raw_per_stream) {
    gyro_finite.reserve(max_raw_per_stream);
    acc_finite.reserve(max_raw_per_stream);
    gyro_t_ns.reserve(max_raw_per_stream);
    gyro_v.reserve(max_raw_per_stream);
    acc_t_ns.reserve(max_raw_per_stream);
    acc_v.reserve(max_raw_per_stream);
    merged_times_ns.reserve(max_raw_per_stream + 2U);
  }
};

// Merge async gyro/acc streams and clip exactly to [t_i_ns, t_j_ns] (Spec §4.1).
// Returns imu_valid.
[[nodiscard]] bool MergeAndClipImuSamples(const std::vector<RawImuSample>& gyro_samples,
                                          const std::vector<RawImuSample>& acc_samples,
                                          std::int64_t t_i_ns, std::int64_t t_j_ns,
                                          double max_gap_s, ImuMergeWorkspace* workspace,
                                          std::vector<MergedImuSample>* out_merged);

[[nodiscard]] bool NeedsRepropagation(const Eigen::Vector3d& bg, const Eigen::Vector3d& ba,
                                      const Eigen::Vector3d& bg_bar, const Eigen::Vector3d& ba_bar,
                                      const ImuNoiseConfig& cfg);

// On-manifold SO(3) IMU preintegrator storing buffered samples for re-propagation (Spec §4.2).
class ImuPreintegrator {
 public:
  ImuPreintegrator() = default;
  [[nodiscard]] bool Init(const ImuNoiseConfig& cfg, std::size_t max_merged_samples = 512U);

  [[nodiscard]] bool Integrate(const std::vector<MergedImuSample>& samples,
                               const Eigen::Vector3d& bg_bar, const Eigen::Vector3d& ba_bar,
                               bool imu_valid_in, ImuPreintegrationResult* out);

  [[nodiscard]] bool Repropagate(const Eigen::Vector3d& new_bg, const Eigen::Vector3d& new_ba,
                                 ImuPreintegrationResult* out);

  [[nodiscard]] const ImuNoiseConfig& Config() const {
    return cfg_;
  }

 private:
  [[nodiscard]] bool IntegrateInternal(const std::vector<MergedImuSample>& samples,
                                       const Eigen::Vector3d& bg_bar, const Eigen::Vector3d& ba_bar,
                                       bool imu_valid_in, ImuPreintegrationResult* out) const;

  ImuNoiseConfig cfg_{};
  std::vector<MergedImuSample> last_samples_;
  bool last_imu_valid_ = false;
  bool initialized_ = false;
};

// Evaluate 15-dim IMU residual and all 10 analytic Jacobian blocks (Proposal §1.7).
[[nodiscard]] bool EvaluateImuResidualAndJacobians(const PoseState& state_i,
                                                   const PoseState& state_j,
                                                   const ImuPreintegrationResult& preint,
                                                   const Eigen::Vector3d& gravity_w,
                                                   ImuFactorEvaluation* out);

}  // namespace dista::vio
