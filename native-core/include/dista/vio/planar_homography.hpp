#pragma once

#include <Eigen/Core>
#include <Eigen/SVD>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "dista/vio/vio_types.hpp"

namespace dista::vio {

struct VisualFactorEvaluation {
  Eigen::Vector2d residual = Eigen::Vector2d::Zero();
  Eigen::Matrix<double, 2, 3> j_p_j = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Matrix<double, 2, 3> j_phi_j = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Matrix<double, 2, 3> j_p_i = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Matrix<double, 2, 3> j_phi_i = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Matrix<double, 2, 1> j_d = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 2, 2> j_xi_pi = Eigen::Matrix<double, 2, 2>::Zero();
  bool valid = false;
};

struct HomographyRansacResult {
  Eigen::Matrix3d homography = Eigen::Matrix3d::Identity();
  std::vector<std::uint8_t> inlier_mask;
  int num_inliers = 0;
  double inlier_ratio = 0.0;
  bool valid = false;

  void Reserve(std::size_t max_pts) {
    inlier_mask.reserve(max_pts);
  }
};

struct HomographyDecompositionResult {
  Eigen::Matrix3d r_cj_ci = Eigen::Matrix3d::Identity();
  Eigen::Vector3d n_ci = Eigen::Vector3d::Zero();
  Eigen::Vector3d t_over_d = Eigen::Vector3d::Zero();
  double rot_error_rad = 0.0;
  double sigma_sep = 0.0;
  bool valid = false;
};

// Preallocated workspace for zero-allocation Hartley DLT and RANSAC.
struct HomographyWorkspace {
  std::vector<Eigen::Vector2d> norm_i;
  std::vector<Eigen::Vector2d> norm_j;
  std::vector<Eigen::Vector2d> sample_i;
  std::vector<Eigen::Vector2d> sample_j;
  std::vector<Eigen::Vector2d> inlier_i;
  std::vector<Eigen::Vector2d> inlier_j;
  std::vector<double> errors_px;
  std::vector<std::uint8_t> cand_inliers;
  std::vector<std::uint8_t> refit_inliers;
  std::vector<std::size_t> indices;
  Eigen::Matrix<double, Eigen::Dynamic, 9> dlt_a;
  Eigen::JacobiSVD<Eigen::Matrix<double, Eigen::Dynamic, 9>, Eigen::ComputeFullV> svd_dyn;

  void Init(std::size_t max_pts) {
    norm_i.reserve(max_pts);
    norm_j.reserve(max_pts);
    sample_i.resize(4U);
    sample_j.resize(4U);
    inlier_i.reserve(max_pts);
    inlier_j.reserve(max_pts);
    errors_px.reserve(max_pts);
    cand_inliers.reserve(max_pts);
    refit_inliers.reserve(max_pts);
    indices.reserve(max_pts);
    const auto rows = static_cast<Eigen::Index>(2U * std::max<std::size_t>(max_pts, 4U));
    dlt_a.resize(rows, 9);
    svd_dyn =
        Eigen::JacobiSVD<Eigen::Matrix<double, Eigen::Dynamic, 9>, Eigen::ComputeFullV>(rows, 9);
  }
};

// Plane-induced homography H_ji = R_CjCi + t_CjCi n_Ci^T / d_Ci (ADR-002 §1, PLUS sign).
[[nodiscard]] bool ComputePlanarHomography(const Eigen::Matrix3d& r_i, const Eigen::Vector3d& p_i,
                                           const Eigen::Matrix3d& r_j, const Eigen::Vector3d& p_j,
                                           const Eigen::Matrix3d& r_bc, const Eigen::Vector3d& p_bc,
                                           const Eigen::Vector3d& normal_w, double d_m,
                                           Eigen::Matrix3d* out_h);

// Proposal §1.7 ray-plane visual residual and all 6 analytic Jacobian blocks.
[[nodiscard]] bool EvaluateVisualResidualAndJacobians(
    const Eigen::Matrix3d& r_i, const Eigen::Vector3d& p_i, const Eigen::Matrix3d& r_j,
    const Eigen::Vector3d& p_j, const Eigen::Matrix3d& r_bc, const Eigen::Vector3d& p_bc,
    const Eigen::Vector3d& normal_w, double d_m, const Eigen::Vector3d& u_bar_i,
    const Eigen::Vector2d& uv_bar_j, VisualFactorEvaluation* out);

// Hartley-normalized DLT homography estimation (4+ points).
[[nodiscard]] bool EstimateHomographyDlt(const std::vector<Eigen::Vector2d>& u_bar_i,
                                         const std::vector<Eigen::Vector2d>& u_bar_j,
                                         HomographyWorkspace* ws, Eigen::Matrix3d* out_h);

// Deterministic 4-point Hartley DLT RANSAC with symmetric transfer error in px (Spec §5.1).
[[nodiscard]] bool EstimateHomographyRansac(const std::vector<Eigen::Vector2d>& u_bar_i,
                                            const std::vector<Eigen::Vector2d>& u_bar_j,
                                            double fx_px, double fy_px,
                                            const InitializationConfig& cfg, std::uint64_t seed,
                                            HomographyWorkspace* ws, HomographyRansacResult* out);

// Exact Malis-Vargas SVD decomposition selecting n_Ci^T e3 > 0 and min IMU angle error.
[[nodiscard]] bool DecomposeHomographyMalisVargas(
    const Eigen::Matrix3d& homography, const std::vector<Eigen::Vector2d>& u_bar_i_inliers,
    const Eigen::Matrix3d& d_r_cj_ci_imu, const InitializationConfig& cfg,
    HomographyDecompositionResult* out);

}  // namespace dista::vio
