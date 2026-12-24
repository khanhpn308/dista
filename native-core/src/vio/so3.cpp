#include "dista/vio/so3.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace dista::vio {

Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

Eigen::Vector3d Vee(const Eigen::Matrix3d& mat) {
  return 0.5 * Eigen::Vector3d(mat(2, 1) - mat(1, 2), mat(0, 2) - mat(2, 0), mat(1, 0) - mat(0, 1));
}

Eigen::Matrix3d ExpSo3(const Eigen::Vector3d& phi) {
  if (!phi.allFinite()) {
    return Eigen::Matrix3d::Identity();
  }
  const Eigen::Matrix3d k_mat = Skew(phi);
  const double theta = phi.norm();
  const double t2 = theta * theta;
  double a = 0.0;
  double b = 0.0;
  if (theta < kSmallAngleRad) {
    a = 1.0 - t2 / 6.0;
    b = 0.5 - t2 / 24.0;
  } else {
    a = std::sin(theta) / theta;
    b = (1.0 - std::cos(theta)) / t2;
  }
  return Eigen::Matrix3d::Identity() + a * k_mat + b * (k_mat * k_mat);
}

Eigen::Vector3d LogSo3(const Eigen::Matrix3d& rot) {
  if (!rot.allFinite()) {
    return Eigen::Vector3d::Zero();
  }
  const double cos_theta = std::clamp(0.5 * (rot.trace() - 1.0), -1.0, 1.0);
  const Eigen::Vector3d skew_vec = Vee(rot);
  // atan2 preserves full float64 precision near both 0 and pi (unlike acos).
  const double theta = std::atan2(skew_vec.norm(), cos_theta);

  if (theta < kSmallAngleRad) {
    return skew_vec;
  }

  if (theta > kPi - kNearPiMarginRad) {
    const Eigen::Matrix3d r_sym = 0.5 * (rot + rot.transpose());
    Eigen::Vector3d diag;
    diag << 0.5 * (r_sym(0, 0) + 1.0), 0.5 * (r_sym(1, 1) + 1.0), 0.5 * (r_sym(2, 2) + 1.0);
    int idx = 0;
    if (diag(1) > diag(idx)) {
      idx = 1;
    }
    if (diag(2) > diag(idx)) {
      idx = 2;
    }
    Eigen::Vector3d axis = Eigen::Vector3d::Zero();
    const double axis_i = std::sqrt(std::max(diag(idx), 0.0));
    if (axis_i < 1e-12) {
      return Eigen::Vector3d(theta, 0.0, 0.0);
    }
    axis(idx) = axis_i;
    for (int j = 0; j < 3; ++j) {
      if (j != idx) {
        axis(j) = 0.5 * r_sym(idx, j) / axis_i;
      }
    }
    const double axis_norm = axis.norm();
    if (axis_norm > 0.0) {
      axis /= axis_norm;
    }
    if (skew_vec.dot(axis) < 0.0) {
      axis = -axis;
    }
    return theta * axis;
  }

  const double factor = theta / (2.0 * std::sin(theta));
  return factor *
         Eigen::Vector3d(rot(2, 1) - rot(1, 2), rot(0, 2) - rot(2, 0), rot(1, 0) - rot(0, 1));
}

Eigen::Matrix3d RightJacobianSo3(const Eigen::Vector3d& phi) {
  if (!phi.allFinite()) {
    return Eigen::Matrix3d::Identity();
  }
  const Eigen::Matrix3d k_mat = Skew(phi);
  const double theta = phi.norm();
  if (theta < kSmallAngleRad) {
    return Eigen::Matrix3d::Identity() - 0.5 * k_mat + (1.0 / 6.0) * (k_mat * k_mat);
  }
  const double t2 = theta * theta;
  const double c1 = (1.0 - std::cos(theta)) / t2;
  const double c2 = (theta - std::sin(theta)) / (t2 * theta);
  return Eigen::Matrix3d::Identity() - c1 * k_mat + c2 * (k_mat * k_mat);
}

bool RightJacobianInvSo3(const Eigen::Vector3d& phi, Eigen::Matrix3d* out) {
  if (out == nullptr || !phi.allFinite()) {
    return false;
  }
  const Eigen::Matrix3d k_mat = Skew(phi);
  const double theta = phi.norm();
  if (theta < kSmallAngleRad) {
    *out = Eigen::Matrix3d::Identity() + 0.5 * k_mat + (1.0 / 12.0) * (k_mat * k_mat);
    return true;
  }
  const double t2 = theta * theta;
  const double sin_t = std::sin(theta);
  if (std::fabs(sin_t) < 1e-12) {
    return false;
  }
  const double c2 = (1.0 / t2) - (1.0 + std::cos(theta)) / (2.0 * theta * sin_t);
  *out = Eigen::Matrix3d::Identity() + 0.5 * k_mat + c2 * (k_mat * k_mat);
  return out->allFinite();
}

bool S2TangentBasis(const Eigen::Vector3d& normal, Eigen::Matrix<double, 3, 2>* out) {
  if (out == nullptr || !normal.allFinite()) {
    return false;
  }
  const double norm = normal.norm();
  if (norm <= 1e-12) {
    return false;
  }
  const Eigen::Vector3d n_unit = normal / norm;
  const Eigen::Vector3d anchor =
      std::fabs(n_unit.x()) < 0.9 ? Eigen::Vector3d(1.0, 0.0, 0.0) : Eigen::Vector3d(0.0, 1.0, 0.0);
  Eigen::Vector3d b1 = anchor - anchor.dot(n_unit) * n_unit;
  const double b1_norm = b1.norm();
  if (b1_norm <= 1e-12) {
    return false;
  }
  b1 /= b1_norm;
  Eigen::Vector3d b2 = n_unit.cross(b1);
  const double b2_norm = b2.norm();
  if (b2_norm <= 1e-12) {
    return false;
  }
  b2 /= b2_norm;
  out->col(0) = b1;
  out->col(1) = b2;
  return out->allFinite();
}

bool ExpS2(const Eigen::Vector3d& normal, const Eigen::Vector3d& omega, Eigen::Vector3d* out) {
  if (out == nullptr || !normal.allFinite() || !omega.allFinite()) {
    return false;
  }
  const double n_norm = normal.norm();
  if (n_norm <= 1e-12) {
    return false;
  }
  const Eigen::Vector3d n_unit = normal / n_norm;
  const double theta = omega.norm();
  double sinc = 0.0;
  double cos_t = 0.0;
  if (theta < kSmallAngleRad) {
    const double t2 = theta * theta;
    sinc = 1.0 - t2 / 6.0;
    cos_t = 1.0 - 0.5 * t2;
  } else {
    sinc = std::sin(theta) / theta;
    cos_t = std::cos(theta);
  }
  Eigen::Vector3d res = cos_t * n_unit + sinc * omega;
  const double res_norm = res.norm();
  if (res_norm <= 1e-12) {
    return false;
  }
  res /= res_norm;
  *out = res;
  return out->allFinite();
}

Eigen::Matrix3d RotX(double angle_rad) {
  const double c = std::cos(angle_rad);
  const double s = std::sin(angle_rad);
  Eigen::Matrix3d r;
  r << 1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c;
  return r;
}

Eigen::Matrix3d RotY(double angle_rad) {
  const double c = std::cos(angle_rad);
  const double s = std::sin(angle_rad);
  Eigen::Matrix3d r;
  r << c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c;
  return r;
}

Eigen::Matrix3d RotZ(double angle_rad) {
  const double c = std::cos(angle_rad);
  const double s = std::sin(angle_rad);
  Eigen::Matrix3d r;
  r << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
  return r;
}

bool NominalRBc(int sensor_orientation_deg, Eigen::Matrix3d* out) {
  if (out == nullptr) {
    return false;
  }
  if (sensor_orientation_deg != 0 && sensor_orientation_deg != 90 &&
      sensor_orientation_deg != 180 && sensor_orientation_deg != 270) {
    return false;
  }
  const Eigen::Vector3d flip(1.0, -1.0, -1.0);
  const double rad = static_cast<double>(sensor_orientation_deg) * kPi / 180.0;
  *out = flip.asDiagonal() * RotZ(rad);
  return true;
}

bool GravityAlignedRotation(const Eigen::Vector3d& a_mean, Eigen::Matrix3d* out) {
  if (out == nullptr || !a_mean.allFinite()) {
    return false;
  }
  const double norm = a_mean.norm();
  if (norm <= 1e-12) {
    return false;
  }
  const Eigen::Vector3d u = a_mean / norm;
  const double roll = std::atan2(u.y(), u.z());
  const double pitch = std::atan2(-u.x(), std::hypot(u.y(), u.z()));
  *out = RotY(pitch) * RotX(roll);
  return out->allFinite();
}

}  // namespace dista::vio
