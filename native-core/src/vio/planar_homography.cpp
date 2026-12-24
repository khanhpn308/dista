#include "dista/vio/planar_homography.hpp"

#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>

#include "dista/vio/so3.hpp"

namespace dista::vio {

namespace {

bool HartleyNormalize(const std::vector<Eigen::Vector2d>& pts, std::vector<Eigen::Vector2d>* out,
                      Eigen::Matrix3d* out_t) {
  out->clear();
  const std::size_t n = pts.size();
  if (n == 0U) {
    return false;
  }
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto& p : pts) {
    mean += p;
  }
  mean /= static_cast<double>(n);

  double dist_sum = 0.0;
  for (const auto& p : pts) {
    dist_sum += (p - mean).norm();
  }
  const double mean_dist = dist_sum / static_cast<double>(n);
  if (!std::isfinite(mean_dist) || mean_dist <= 1e-12) {
    out->assign(pts.begin(), pts.end());
    *out_t = Eigen::Matrix3d::Identity();
    return true;
  }
  const double scale = std::sqrt(2.0) / mean_dist;
  *out_t << scale, 0.0, -scale * mean.x(), 0.0, scale, -scale * mean.y(), 0.0, 0.0, 1.0;
  for (const auto& p : pts) {
    out->push_back((p - mean) * scale);
  }
  return true;
}

bool EstimateDlt4Pt(const std::array<Eigen::Vector2d, 4>& pts_i,
                    const std::array<Eigen::Vector2d, 4>& pts_j, HomographyWorkspace* ws,
                    Eigen::Matrix3d* out_h) {
  Eigen::Vector2d mean_i = Eigen::Vector2d::Zero();
  Eigen::Vector2d mean_j = Eigen::Vector2d::Zero();
  for (std::size_t k = 0U; k < 4U; ++k) {
    if (!pts_i[k].allFinite() || !pts_j[k].allFinite()) {
      return false;
    }
    mean_i += pts_i[k];
    mean_j += pts_j[k];
  }
  mean_i *= 0.25;
  mean_j *= 0.25;

  double dist_i = 0.0;
  double dist_j = 0.0;
  for (std::size_t k = 0U; k < 4U; ++k) {
    dist_i += (pts_i[k] - mean_i).norm();
    dist_j += (pts_j[k] - mean_j).norm();
  }
  dist_i *= 0.25;
  dist_j *= 0.25;

  Eigen::Matrix3d t_i = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d t_j = Eigen::Matrix3d::Identity();
  double s_i = 1.0;
  double s_j = 1.0;
  if (std::isfinite(dist_i) && dist_i > 1e-12) {
    s_i = std::sqrt(2.0) / dist_i;
    t_i << s_i, 0.0, -s_i * mean_i.x(), 0.0, s_i, -s_i * mean_i.y(), 0.0, 0.0, 1.0;
  } else {
    mean_i.setZero();
  }
  if (std::isfinite(dist_j) && dist_j > 1e-12) {
    s_j = std::sqrt(2.0) / dist_j;
    t_j << s_j, 0.0, -s_j * mean_j.x(), 0.0, s_j, -s_j * mean_j.y(), 0.0, 0.0, 1.0;
  } else {
    mean_j.setZero();
  }

  if (ws->dlt_a.rows() < 8) {
    ws->dlt_a.resize(8, 9);
    ws->svd_dyn =
        Eigen::JacobiSVD<Eigen::Matrix<double, Eigen::Dynamic, 9>, Eigen::ComputeFullV>(8, 9);
  }
  auto a_block = ws->dlt_a.topRows(8);
  for (int k = 0; k < 4; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    const double xi = (pts_i[uk].x() - mean_i.x()) * s_i;
    const double yi = (pts_i[uk].y() - mean_i.y()) * s_i;
    const double xj = (pts_j[uk].x() - mean_j.x()) * s_j;
    const double yj = (pts_j[uk].y() - mean_j.y()) * s_j;
    const int r0 = 2 * k;
    const int r1 = r0 + 1;
    a_block.row(r0) << -xi, -yi, -1.0, 0.0, 0.0, 0.0, xj * xi, xj * yi, xj;
    a_block.row(r1) << 0.0, 0.0, 0.0, -xi, -yi, -1.0, yj * xi, yj * yi, yj;
  }

  ws->svd_dyn.compute(a_block);
  const Eigen::Matrix<double, 9, 1> h_vec = ws->svd_dyn.matrixV().col(8);
  Eigen::Matrix3d h_norm;
  h_norm << h_vec(0), h_vec(1), h_vec(2), h_vec(3), h_vec(4), h_vec(5), h_vec(6), h_vec(7),
      h_vec(8);

  const Eigen::Matrix3d h_mat = t_j.partialPivLu().solve(h_norm * t_i);
  if (!h_mat.allFinite()) {
    return false;
  }
  const double h_scale = h_mat(2, 2);
  if (std::fabs(h_scale) > 1e-12) {
    *out_h = h_mat / h_scale;
  } else {
    const double frob = h_mat.norm();
    if (frob <= 1e-12) {
      return false;
    }
    *out_h = h_mat / frob;
  }
  return out_h->allFinite();
}

void SymmetricTransferErrorsPx(const Eigen::Matrix3d& h_mat,
                               const std::vector<Eigen::Vector2d>& u_bar_i,
                               const std::vector<Eigen::Vector2d>& u_bar_j, double fx_px,
                               double fy_px, std::vector<double>* out_errors) {
  const std::size_t n = u_bar_i.size();
  out_errors->assign(n, std::numeric_limits<double>::infinity());
  Eigen::FullPivLU<Eigen::Matrix3d> lu(h_mat);
  if (!lu.isInvertible()) {
    return;
  }
  const Eigen::Matrix3d h_inv = lu.inverse();
  if (!h_inv.allFinite()) {
    return;
  }
  for (std::size_t k = 0U; k < n; ++k) {
    const Eigen::Vector3d ui_h(u_bar_i[k].x(), u_bar_i[k].y(), 1.0);
    const Eigen::Vector3d uj_h(u_bar_j[k].x(), u_bar_j[k].y(), 1.0);
    const Eigen::Vector3d proj_j = h_mat * ui_h;
    const Eigen::Vector3d proj_i = h_inv * uj_h;
    if (std::fabs(proj_j.z()) <= 1e-9 || std::fabs(proj_i.z()) <= 1e-9) {
      continue;
    }
    const double dx_j = u_bar_j[k].x() - proj_j.x() / proj_j.z();
    const double dy_j = u_bar_j[k].y() - proj_j.y() / proj_j.z();
    const double dx_i = u_bar_i[k].x() - proj_i.x() / proj_i.z();
    const double dy_i = u_bar_i[k].y() - proj_i.y() / proj_i.z();
    const double ej = std::hypot(dx_j * fx_px, dy_j * fy_px);
    const double ei = std::hypot(dx_i * fx_px, dy_i * fy_px);
    (*out_errors)[k] = std::sqrt(0.5 * (ej * ej + ei * ei));
  }
}

}  // namespace

bool ComputePlanarHomography(const Eigen::Matrix3d& r_i, const Eigen::Vector3d& p_i,
                             const Eigen::Matrix3d& r_j, const Eigen::Vector3d& p_j,
                             const Eigen::Matrix3d& r_bc, const Eigen::Vector3d& p_bc,
                             const Eigen::Vector3d& normal_w, double d_m, Eigen::Matrix3d* out_h) {
  if (out_h == nullptr || !r_i.allFinite() || !p_i.allFinite() || !r_j.allFinite() ||
      !p_j.allFinite() || !r_bc.allFinite() || !p_bc.allFinite() || !normal_w.allFinite() ||
      !std::isfinite(d_m)) {
    return false;
  }
  const Eigen::Matrix3d r_ci = r_i * r_bc;
  const Eigen::Vector3d p_ci = p_i + r_i * p_bc;
  const Eigen::Matrix3d r_cj = r_j * r_bc;
  const Eigen::Vector3d p_cj = p_j + r_j * p_bc;

  const Eigen::Matrix3d r_cj_ci = r_cj.transpose() * r_ci;
  const Eigen::Vector3d t_cj_ci = r_cj.transpose() * (p_ci - p_cj);
  const Eigen::Vector3d n_ci = r_ci.transpose() * normal_w;
  const double d_ci = d_m - normal_w.dot(p_ci);
  if (!std::isfinite(d_ci) || std::fabs(d_ci) <= 1e-12) {
    return false;
  }
  *out_h = r_cj_ci + (t_cj_ci * n_ci.transpose()) / d_ci;
  return out_h->allFinite();
}

bool EvaluateVisualResidualAndJacobians(const Eigen::Matrix3d& r_i, const Eigen::Vector3d& p_i,
                                        const Eigen::Matrix3d& r_j, const Eigen::Vector3d& p_j,
                                        const Eigen::Matrix3d& r_bc, const Eigen::Vector3d& p_bc,
                                        const Eigen::Vector3d& normal_w, double d_m,
                                        const Eigen::Vector3d& u_bar_i,
                                        const Eigen::Vector2d& uv_bar_j,
                                        VisualFactorEvaluation* out) {
  if (out == nullptr) {
    return false;
  }
  out->residual.setZero();
  out->j_p_j.setZero();
  out->j_phi_j.setZero();
  out->j_p_i.setZero();
  out->j_phi_i.setZero();
  out->j_d.setZero();
  out->j_xi_pi.setZero();
  out->valid = false;

  if (!r_i.allFinite() || !p_i.allFinite() || !r_j.allFinite() || !p_j.allFinite() ||
      !r_bc.allFinite() || !p_bc.allFinite() || !normal_w.allFinite() || !std::isfinite(d_m) ||
      !u_bar_i.allFinite() || !uv_bar_j.allFinite()) {
    return false;
  }

  const Eigen::Matrix3d r_ci = r_i * r_bc;
  const Eigen::Vector3d p_ci = p_i + r_i * p_bc;
  const Eigen::Matrix3d r_cj = r_j * r_bc;
  const Eigen::Vector3d p_cj = p_j + r_j * p_bc;

  const Eigen::Vector3d v_i = r_ci * u_bar_i;
  const double denom = normal_w.dot(v_i);
  if (!std::isfinite(denom) || std::fabs(denom) <= 1e-9) {
    return false;
  }

  const double d_ci = d_m - normal_w.dot(p_ci);
  const double z_i = d_ci / denom;
  if (!std::isfinite(z_i) || z_i <= 1e-6) {
    return false;
  }

  const Eigen::Vector3d p_w = p_ci + z_i * v_i;
  const Eigen::Vector3d p_cj_pt = r_cj.transpose() * (p_w - p_cj);
  const double cz = p_cj_pt.z();
  if (!std::isfinite(cz) || cz <= 1e-6) {
    return false;
  }

  const double px_proj = p_cj_pt.x() / cz;
  const double py_proj = p_cj_pt.y() / cz;
  out->residual = Eigen::Vector2d(uv_bar_j.x() - px_proj, uv_bar_j.y() - py_proj);

  Eigen::Matrix<double, 2, 3> j_proj;
  j_proj << 1.0, 0.0, -px_proj, 0.0, 1.0, -py_proj;
  j_proj *= (1.0 / cz);

  const Eigen::Vector3d p_bi = p_bc + z_i * (r_bc * u_bar_i);
  const Eigen::Matrix3d pi_i = Eigen::Matrix3d::Identity() - (v_i * normal_w.transpose()) / denom;
  const Eigen::Vector3d r_cj_t_vi = r_cj.transpose() * v_i;
  Eigen::Matrix<double, 3, 2> b_n;
  if (!S2TangentBasis(normal_w, &b_n)) {
    return false;
  }

  const Eigen::Matrix3d dp_dp_j = -r_cj.transpose();
  const Eigen::Matrix3d dp_dphi_j = r_bc.transpose() * Skew(r_j.transpose() * (p_w - p_j));
  const Eigen::Matrix3d dp_dp_i = r_cj.transpose() * pi_i;
  const Eigen::Matrix3d dp_dphi_i = -r_cj.transpose() * pi_i * r_i * Skew(p_bi);
  const Eigen::Vector3d dp_dd = r_cj_t_vi / denom;
  const Eigen::Matrix<double, 3, 2> dp_dxi_pi = -(r_cj_t_vi * (p_w.transpose() * b_n)) / denom;

  out->j_p_j = -j_proj * dp_dp_j;
  out->j_phi_j = -j_proj * dp_dphi_j;
  out->j_p_i = -j_proj * dp_dp_i;
  out->j_phi_i = -j_proj * dp_dphi_i;
  out->j_d = -j_proj * dp_dd;
  out->j_xi_pi = -j_proj * dp_dxi_pi;
  out->valid = out->residual.allFinite();
  return out->valid;
}

bool EstimateHomographyDlt(const std::vector<Eigen::Vector2d>& u_bar_i,
                           const std::vector<Eigen::Vector2d>& u_bar_j, HomographyWorkspace* ws,
                           Eigen::Matrix3d* out_h) {
  if (ws == nullptr || out_h == nullptr || u_bar_i.size() != u_bar_j.size()) {
    return false;
  }
  const std::size_t n_pts = u_bar_i.size();
  if (n_pts < 4U) {
    return false;
  }
  for (std::size_t k = 0U; k < n_pts; ++k) {
    if (!u_bar_i[k].allFinite() || !u_bar_j[k].allFinite()) {
      return false;
    }
  }

  Eigen::Matrix3d t_i;
  Eigen::Matrix3d t_j;
  if (!HartleyNormalize(u_bar_i, &ws->norm_i, &t_i) ||
      !HartleyNormalize(u_bar_j, &ws->norm_j, &t_j)) {
    return false;
  }

  const auto rows = static_cast<Eigen::Index>(2U * n_pts);
  if (ws->dlt_a.rows() < rows) {
    ws->dlt_a.resize(rows, 9);
    ws->svd_dyn =
        Eigen::JacobiSVD<Eigen::Matrix<double, Eigen::Dynamic, 9>, Eigen::ComputeFullV>(rows, 9);
  }
  auto a_block = ws->dlt_a.topRows(rows);
  for (std::size_t k = 0U; k < n_pts; ++k) {
    const double xi = ws->norm_i[k].x();
    const double yi = ws->norm_i[k].y();
    const double xj = ws->norm_j[k].x();
    const double yj = ws->norm_j[k].y();
    const auto r0 = static_cast<Eigen::Index>(2U * k);
    a_block.row(r0) << -xi, -yi, -1.0, 0.0, 0.0, 0.0, xj * xi, xj * yi, xj;
    a_block.row(r0 + 1) << 0.0, 0.0, 0.0, -xi, -yi, -1.0, yj * xi, yj * yi, yj;
  }

  ws->svd_dyn.compute(a_block);
  const Eigen::Matrix<double, 9, 1> h_vec = ws->svd_dyn.matrixV().col(8);
  Eigen::Matrix3d h_norm;
  h_norm << h_vec(0), h_vec(1), h_vec(2), h_vec(3), h_vec(4), h_vec(5), h_vec(6), h_vec(7),
      h_vec(8);

  const Eigen::Matrix3d h_mat = t_j.partialPivLu().solve(h_norm * t_i);
  if (!h_mat.allFinite()) {
    return false;
  }
  const double h_scale = h_mat(2, 2);
  if (std::fabs(h_scale) > 1e-12) {
    *out_h = h_mat / h_scale;
  } else {
    const double frob = h_mat.norm();
    if (frob <= 1e-12) {
      return false;
    }
    *out_h = h_mat / frob;
  }
  return out_h->allFinite();
}

bool EstimateHomographyRansac(const std::vector<Eigen::Vector2d>& u_bar_i,
                              const std::vector<Eigen::Vector2d>& u_bar_j, double fx_px,
                              double fy_px, const InitializationConfig& cfg, std::uint64_t seed,
                              HomographyWorkspace* ws, HomographyRansacResult* out) {
  if (ws == nullptr || out == nullptr || u_bar_i.size() != u_bar_j.size()) {
    return false;
  }
  const std::size_t n_pts = u_bar_i.size();
  out->homography = Eigen::Matrix3d::Identity();
  out->inlier_mask.assign(n_pts, 0U);
  out->num_inliers = 0;
  out->inlier_ratio = 0.0;
  out->valid = false;
  if (n_pts < 4U) {
    return true;
  }

  std::mt19937_64 rng(seed);
  ws->indices.clear();
  for (std::size_t i = 0U; i < n_pts; ++i) {
    ws->indices.push_back(i);
  }

  const double thresh_px = cfg.ransac_reproj_thresh_px;
  int best_count = 0;
  double best_err_sum = std::numeric_limits<double>::infinity();
  Eigen::Matrix3d best_h = Eigen::Matrix3d::Identity();
  ws->cand_inliers.assign(n_pts, 0U);
  std::array<Eigen::Vector2d, 4> pts4_i{};
  std::array<Eigen::Vector2d, 4> pts4_j{};

  for (int iter = 0; iter < cfg.ransac_max_iters; ++iter) {
    // Partial Fisher-Yates shuffle for deterministic 4-point sampling without replacement.
    for (std::size_t k = 0U; k < 4U; ++k) {
      std::uniform_int_distribution<std::size_t> dist(k, n_pts - 1U);
      const std::size_t j = dist(rng);
      std::swap(ws->indices[k], ws->indices[j]);
      pts4_i[k] = u_bar_i[ws->indices[k]];
      pts4_j[k] = u_bar_j[ws->indices[k]];
    }
    Eigen::Matrix3d h_cand;
    if (!EstimateDlt4Pt(pts4_i, pts4_j, ws, &h_cand)) {
      continue;
    }
    SymmetricTransferErrorsPx(h_cand, u_bar_i, u_bar_j, fx_px, fy_px, &ws->errors_px);
    int count = 0;
    double err_sum = 0.0;
    for (std::size_t k = 0U; k < n_pts; ++k) {
      if (ws->errors_px[k] <= thresh_px) {
        ws->cand_inliers[k] = 1U;
        ++count;
        err_sum += ws->errors_px[k];
      } else {
        ws->cand_inliers[k] = 0U;
      }
    }
    if (count == 0) {
      err_sum = std::numeric_limits<double>::infinity();
    }
    if (count > best_count || (count == best_count && err_sum < best_err_sum)) {
      best_count = count;
      out->inlier_mask.assign(ws->cand_inliers.begin(), ws->cand_inliers.end());
      best_err_sum = err_sum;
      best_h = h_cand;
    }
  }

  if (best_count >= 4) {
    ws->inlier_i.clear();
    ws->inlier_j.clear();
    for (std::size_t k = 0U; k < n_pts; ++k) {
      if (out->inlier_mask[k] != 0U) {
        ws->inlier_i.push_back(u_bar_i[k]);
        ws->inlier_j.push_back(u_bar_j[k]);
      }
    }
    Eigen::Matrix3d h_refit;
    if (EstimateHomographyDlt(ws->inlier_i, ws->inlier_j, ws, &h_refit)) {
      SymmetricTransferErrorsPx(h_refit, u_bar_i, u_bar_j, fx_px, fy_px, &ws->errors_px);
      ws->refit_inliers.assign(n_pts, 0U);
      int count_refit = 0;
      for (std::size_t k = 0U; k < n_pts; ++k) {
        if (ws->errors_px[k] <= thresh_px) {
          ws->refit_inliers[k] = 1U;
          ++count_refit;
        }
      }
      if (count_refit >= best_count) {
        best_h = h_refit;
        out->inlier_mask.assign(ws->refit_inliers.begin(), ws->refit_inliers.end());
        best_count = count_refit;
      }
    }
  }

  out->homography = best_h;
  out->num_inliers = best_count;
  out->inlier_ratio = static_cast<double>(best_count) / static_cast<double>(n_pts);
  out->valid = best_count >= 4;
  return true;
}

bool DecomposeHomographyMalisVargas(const Eigen::Matrix3d& homography,
                                    const std::vector<Eigen::Vector2d>& u_bar_i_inliers,
                                    const Eigen::Matrix3d& d_r_cj_ci_imu,
                                    const InitializationConfig& cfg,
                                    HomographyDecompositionResult* out) {
  if (out == nullptr || !homography.allFinite() || !d_r_cj_ci_imu.allFinite() ||
      u_bar_i_inliers.empty()) {
    return false;
  }
  out->r_cj_ci = Eigen::Matrix3d::Identity();
  out->n_ci.setZero();
  out->t_over_d.setZero();
  out->rot_error_rad = std::numeric_limits<double>::infinity();
  out->sigma_sep = 0.0;
  out->valid = false;

  Eigen::Matrix3d h_mat = homography;
  const double det_h = h_mat.determinant();
  if (!std::isfinite(det_h) || std::fabs(det_h) <= 1e-12) {
    return true;
  }
  if (det_h < 0.0) {
    h_mat = -h_mat;
  }

  const Eigen::JacobiSVD<Eigen::Matrix3d, Eigen::ComputeFullU | Eigen::ComputeFullV> svd(h_mat);
  Eigen::Matrix3d u_mat = svd.matrixU();
  Eigen::Matrix3d v_mat = svd.matrixV();
  const Eigen::Vector3d sing = svd.singularValues();
  if (sing(1) <= 1e-12) {
    return true;
  }

  const double d1 = sing(0) / sing(1);
  const double d3 = sing(2) / sing(1);
  const double sigma_sep = d1 - d3;
  out->sigma_sep = sigma_sep;
  if (sigma_sep <= cfg.svd_sep_eps) {
    return true;
  }

  if (u_mat.determinant() < 0.0) {
    u_mat.col(2) *= -1.0;
    v_mat.col(2) *= -1.0;
  }
  if (v_mat.determinant() < 0.0) {
    v_mat.col(2) *= -1.0;
  }

  const double denom = d1 * d1 - d3 * d3;
  const double x1 = std::sqrt(std::max(d1 * d1 - 1.0, 0.0) / denom);
  const double x3 = std::sqrt(std::max(1.0 - d3 * d3, 0.0) / denom);
  const double cos_t = (1.0 + d1 * d3) / (d1 + d3);

  double best_err = std::numeric_limits<double>::infinity();
  Eigen::Matrix3d best_r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d best_n = Eigen::Vector3d::Zero();
  Eigen::Vector3d best_t = Eigen::Vector3d::Zero();
  bool found = false;

  constexpr std::array<double, 2> kSigns = {1.0, -1.0};
  for (double e1 : kSigns) {
    for (double e3 : kSigns) {
      const double sin_t = (d1 - d3) * e1 * e3 * x1 * x3;
      Eigen::Matrix3d r_prime;
      r_prime << cos_t, 0.0, -sin_t, 0.0, 1.0, 0.0, sin_t, 0.0, cos_t;
      const Eigen::Vector3d n_prime(e1 * x1, 0.0, e3 * x3);
      const Eigen::Vector3d t_prime = (d1 - d3) * Eigen::Vector3d(e1 * x1, 0.0, -e3 * x3);

      const Eigen::Matrix3d r_cand = u_mat * r_prime * v_mat.transpose();
      Eigen::Vector3d n_cand = v_mat * n_prime;
      const Eigen::Vector3d t_cand = u_mat * t_prime;
      const double n_norm = n_cand.norm();
      if (n_norm <= 1e-12) {
        continue;
      }
      n_cand /= n_norm;

      // ADR-002 §1: room-to-wall normal points into forward half-space (n_Ci^T e3 > 0).
      if (n_cand.z() <= 0.0) {
        continue;
      }

      // Positive depth in both frame i (n_Ci^T u_i > 0) and frame j (Z_j > 0).
      bool all_pos = true;
      for (const auto& pt : u_bar_i_inliers) {
        const Eigen::Vector3d u_hom(pt.x(), pt.y(), 1.0);
        const double inv_z_i = u_hom.dot(n_cand);
        if (inv_z_i <= 1e-6) {
          all_pos = false;
          break;
        }
        const double z_i = 1.0 / inv_z_i;
        const Eigen::Vector3d p_cj = (r_cand * u_hom) * z_i + t_cand;
        if (p_cj.z() <= 1e-6) {
          all_pos = false;
          break;
        }
      }
      if (!all_pos) {
        continue;
      }

      const double rot_err = LogSo3(r_cand.transpose() * d_r_cj_ci_imu).norm();
      if (rot_err < best_err) {
        best_err = rot_err;
        best_r = r_cand;
        best_n = n_cand;
        best_t = t_cand;
        found = true;
      }
    }
  }

  out->r_cj_ci = best_r;
  out->n_ci = best_n;
  out->t_over_d = best_t;
  out->rot_error_rad = best_err;
  out->valid = found;
  return true;
}

}  // namespace dista::vio
