#pragma once

#include <Eigen/Core>

namespace dista::vio {

constexpr double kSmallAngleRad = 1e-7;
constexpr double kNearPiMarginRad = 1e-5;
constexpr double kPi = 3.14159265358979323846;

// SO(3) and S^2 manifold utilities in float64 matching research/src/dista_research/so3.py.
[[nodiscard]] Eigen::Matrix3d Skew(const Eigen::Vector3d& v);
[[nodiscard]] Eigen::Vector3d Vee(const Eigen::Matrix3d& mat);
[[nodiscard]] Eigen::Matrix3d ExpSo3(const Eigen::Vector3d& phi);
[[nodiscard]] Eigen::Vector3d LogSo3(const Eigen::Matrix3d& rot);
[[nodiscard]] Eigen::Matrix3d RightJacobianSo3(const Eigen::Vector3d& phi);
// Returns false if singular at theta == pi.
[[nodiscard]] bool RightJacobianInvSo3(const Eigen::Vector3d& phi, Eigen::Matrix3d* out);

[[nodiscard]] bool S2TangentBasis(const Eigen::Vector3d& normal, Eigen::Matrix<double, 3, 2>* out);
[[nodiscard]] bool ExpS2(const Eigen::Vector3d& normal, const Eigen::Vector3d& omega,
                         Eigen::Vector3d* out);

[[nodiscard]] Eigen::Matrix3d RotX(double angle_rad);
[[nodiscard]] Eigen::Matrix3d RotY(double angle_rad);
[[nodiscard]] Eigen::Matrix3d RotZ(double angle_rad);

// Nominal back-camera-to-IMU rotation R_BC = diag(1, -1, -1) * R_z(+theta_s) (ADR-002 §4).
[[nodiscard]] bool NominalRBc(int sensor_orientation_deg, Eigen::Matrix3d* out);
// Yaw-zero R_0 such that R_0 * (a_mean / ||a_mean||) = [0, 0, 1]^T (Spec §5.1).
[[nodiscard]] bool GravityAlignedRotation(const Eigen::Vector3d& a_mean, Eigen::Matrix3d* out);

}  // namespace dista::vio
