#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <limits>
#include <memory>

#include "dista/swf/swf_types.hpp"
#include "dista/vio/vio_types.hpp"

namespace dista::swf {

using SwfMaxMat = Eigen::MatrixXd;
using SwfMaxVec = Eigen::VectorXd;

enum class GatingRejectReason : std::uint8_t {
  kNone = 0,
  kClipped = 1,
  kNoCandidates = 2,
  kLowPsr = 3,
  kInvalidFactor = 4,
  kMahaGate = 5,
  kSignMismatch = 6,
  kDopplerGate = 7,
};

struct PriorFactor {
  SwfMaxMat lambda_p = SwfMaxMat();
  SwfMaxVec g_p = SwfMaxVec();
  SwfMaxMat h_p = SwfMaxMat();
  SwfMaxVec r_p0 = SwfMaxVec();
  SwfMaxVec eigenvalues = SwfMaxVec();
  int num_zeroed = 0;
  int dim = 0;
  int num_kept = 0;
  int num_lin_frames = 0;
  std::array<std::int64_t, kMaxSwfWindow> lin_frame_ids{};
  std::array<vio::PoseState, kMaxSwfWindow> lin_states{};
  bool has_lin_plane = false;
  PlaneState lin_plane{};
  bool has_lin_dt = false;
  double lin_dt_clock_s = 0.0;
  bool includes_global = true;
  bool valid = false;
};

struct GatingResult {
  bool accepted = false;
  int candidate_idx = -1;
  double tau_echo_s = 0.0;
  double psr = 0.0;
  double radial_vel_mps = 0.0;
  double variance_s2 = std::numeric_limits<double>::infinity();
  double innovation_s2 = std::numeric_limits<double>::infinity();
  double mahalanobis_sq = std::numeric_limits<double>::infinity();
  double nll = std::numeric_limits<double>::infinity();
  GatingRejectReason reject_reason = GatingRejectReason::kNone;
};

struct SchurFejOutput {
  SwfMaxMat lambda_p_trunc = SwfMaxMat();
  SwfMaxVec g_p_trunc = SwfMaxVec();
  SwfMaxMat h_p = SwfMaxMat();
  SwfMaxVec r_p0 = SwfMaxVec();
  SwfMaxVec eigenvalues = SwfMaxVec();
  int num_zeroed = 0;
  int r_dim = 0;
  int num_kept = 0;
  bool valid = false;
};

// Schur complement marginalization with strict eigenvalue nullspace truncation (Spec §5.2).
// Partitions indices [0, m_dim) (marginalized) and [m_dim, dim) (kept).
[[nodiscard]] bool MarginalizeSchurFej(const Eigen::Ref<const Eigen::MatrixXd>& lambda_full,
                                       const Eigen::Ref<const Eigen::VectorXd>& g_full, int m_dim,
                                       double svd_eps, SchurFejOutput* out);

// Build (15*W + 4, 4) basis for the 3D translation + 1D world-z yaw nullspace (D-06).
[[nodiscard]] bool BuildGaugeNullspace(const vio::PoseState* states, int num_states,
                                       const PlaneState& plane, Eigen::MatrixXd* out_n);

// Motion-Guided Ellipsoidal Gating with sign, Doppler, and NLL tie-break (Spec §5.1).
// p_sub is ordered [dphi(3), dp(3), dv(3), dbg(3), dba(3), dxi_pi(2), dd(1), ddt(1)].
[[nodiscard]] bool GateAcousticCandidates(const vio::PoseState& state_k, const PlaneState& plane,
                                          double dt_clock_s,
                                          const Eigen::Matrix<double, kEskfDim, kEskfDim>& p_sub,
                                          const AcousticPacket& packet, double dt_ak_s,
                                          const Eigen::Vector3d& gyro_meas_rad_s, bool has_prev_tau,
                                          double prev_accepted_tau_s, double prev_accepted_dt_s,
                                          const SwfConfig& cfg, GatingResult* out);

// Sliding-Window Factor Graph (SWF) backend with strict FEJ Schur marginalization.
// Zero heap allocations occur after Init().
class SwfBackend {
 public:
  struct Workspace;

  SwfBackend();
  ~SwfBackend();
  SwfBackend(const SwfBackend&) = delete;
  SwfBackend& operator=(const SwfBackend&) = delete;
  SwfBackend(SwfBackend&&) noexcept;
  SwfBackend& operator=(SwfBackend&&) noexcept;

  // Allocate internal fixed-max workspace once and validate configuration.
  [[nodiscard]] bool Init(const SwfConfig& cfg);
  [[nodiscard]] bool IsInitialized() const;

  // Initialize the SWF backend with an explicit state, plane, and gauge anchor prior.
  [[nodiscard]] bool InitializeStatic(const vio::PoseState& init_state,
                                      const PlaneState& init_plane, std::int64_t t_ns,
                                      std::int64_t frame_id, double init_dt_clock_s,
                                      bool has_normal_prior_sigma, double normal_prior_sigma_rad,
                                      double d_prior_sigma_m, SwfEstimate* out);

  // Ingest one frame/keyframe, gate sonar, solve IRLS+LM, check reset, and marginalize.
  [[nodiscard]] bool ProcessKeyframe(const KeyframeInput& kf, SwfEstimate* out);

  // Reset plane and old window while preserving converged kinematics and dt_clock (Spec §4.2).
  [[nodiscard]] bool PartialReset(ResetReason reason, const AcousticPacket* sonar_packet,
                                  const PlaneState* new_plane_override);

  [[nodiscard]] bool CurrentEstimate(SwfEstimate* out) const;
  [[nodiscard]] int WindowSize() const;

 private:
  [[nodiscard]] bool ProcessKeyframeImpl(const KeyframeInput& kf, SwfEstimate* out);
  [[nodiscard]] bool PartialResetImpl(ResetReason reason, const AcousticPacket* sonar_packet,
                                      const PlaneState* new_plane_override);
  SwfConfig cfg_{};
  bool initialized_ = false;
  std::unique_ptr<Workspace> ws_;
};

}  // namespace dista::swf
