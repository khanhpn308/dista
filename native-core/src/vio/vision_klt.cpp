#include "dista/vio/vision_klt.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>

namespace dista::vio {

namespace {

int ClampInt(int v, int lo, int hi) {
  return std::min(std::max(v, lo), hi);
}

void SamplePatchBilinear(const FloatImage& img, float cx, float cy, int radius,
                         std::vector<float>* out_patch) {
  const int w = img.width;
  const int h = img.height;
  const int side = 2 * radius + 1;
  const float max_x = static_cast<float>(w - 1);
  const float max_y = static_cast<float>(h - 1);
  std::size_t k = 0U;

  for (int dy = -radius; dy <= radius; ++dy) {
    const float y = std::min(std::max(cy + static_cast<float>(dy), 0.0F), max_y);
    const int y0 = static_cast<int>(std::floor(y));
    const int y1 = std::min(y0 + 1, h - 1);
    const float fy = y - static_cast<float>(y0);
    const std::size_t row0 = static_cast<std::size_t>(y0) * static_cast<std::size_t>(w);
    const std::size_t row1 = static_cast<std::size_t>(y1) * static_cast<std::size_t>(w);

    for (int dx = -radius; dx <= radius; ++dx) {
      const float x = std::min(std::max(cx + static_cast<float>(dx), 0.0F), max_x);
      const int x0 = static_cast<int>(std::floor(x));
      const int x1 = std::min(x0 + 1, w - 1);
      const float fx = x - static_cast<float>(x0);
      const float v00 = img.data[row0 + static_cast<std::size_t>(x0)];
      const float v10 = img.data[row0 + static_cast<std::size_t>(x1)];
      const float v01 = img.data[row1 + static_cast<std::size_t>(x0)];
      const float v11 = img.data[row1 + static_cast<std::size_t>(x1)];
      const float top = v00 + fx * (v10 - v00);
      const float bot = v01 + fx * (v11 - v01);
      (*out_patch)[k] = top + fy * (bot - top);
      ++k;
    }
  }
  (void)side;
}

double LambdaMin2x2(double m_xx, double m_xy, double m_yy) {
  const double disc = std::hypot(m_xx - m_yy, 2.0 * m_xy);
  return 0.5 * (m_xx + m_yy - disc);
}

bool IsInsideSafeBorder(double x, double y, int w, int h, int radius) {
  const auto lo = static_cast<double>(radius + 1);
  const auto hi_x = static_cast<double>(w - 2 - radius);
  const auto hi_y = static_cast<double>(h - 2 - radius);
  return x >= lo && x <= hi_x && y >= lo && y <= hi_y;
}

void ComputeStructureTensorMap(const FloatImage& ix, const FloatImage& iy, int radius,
                               KltWorkspace* ws) {
  const int w = ix.width;
  const int h = ix.height;
  const int side = 2 * radius + 1;
  std::fill(ws->lmin_map.data.begin(), ws->lmin_map.data.end(), 0.0F);
  if (h < side || w < side) {
    return;
  }

  const auto stride = static_cast<std::size_t>(w) + 1U;
  std::fill(ws->integral_xx.begin(), ws->integral_xx.end(), 0.0);
  std::fill(ws->integral_xy.begin(), ws->integral_xy.end(), 0.0);
  std::fill(ws->integral_yy.begin(), ws->integral_yy.end(), 0.0);

  for (int y = 0; y < h; ++y) {
    double row_xx = 0.0;
    double row_xy = 0.0;
    double row_yy = 0.0;
    const std::size_t src_row = static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
    const std::size_t prev_int = static_cast<std::size_t>(y) * stride;
    const std::size_t curr_int = static_cast<std::size_t>(y + 1) * stride;
    for (int x = 0; x < w; ++x) {
      const auto ux = static_cast<std::size_t>(x);
      const double gx = static_cast<double>(ix.data[src_row + ux]);
      const double gy = static_cast<double>(iy.data[src_row + ux]);
      row_xx += gx * gx;
      row_xy += gx * gy;
      row_yy += gy * gy;
      ws->integral_xx[curr_int + ux + 1U] = ws->integral_xx[prev_int + ux + 1U] + row_xx;
      ws->integral_xy[curr_int + ux + 1U] = ws->integral_xy[prev_int + ux + 1U] + row_xy;
      ws->integral_yy[curr_int + ux + 1U] = ws->integral_yy[prev_int + ux + 1U] + row_yy;
    }
  }

  for (int y = radius; y < h - radius; ++y) {
    const std::size_t r0 = static_cast<std::size_t>(y - radius) * stride;
    const std::size_t r1 = static_cast<std::size_t>(y - radius + side) * stride;
    const std::size_t dst_row = static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
    for (int x = radius; x < w - radius; ++x) {
      const auto c0 = static_cast<std::size_t>(x - radius);
      const auto c1 = static_cast<std::size_t>(x - radius) + static_cast<std::size_t>(side);
      const double m_xx = ws->integral_xx[r1 + c1] - ws->integral_xx[r0 + c1] -
                          ws->integral_xx[r1 + c0] + ws->integral_xx[r0 + c0];
      const double m_xy = ws->integral_xy[r1 + c1] - ws->integral_xy[r0 + c1] -
                          ws->integral_xy[r1 + c0] + ws->integral_xy[r0 + c0];
      const double m_yy = ws->integral_yy[r1 + c1] - ws->integral_yy[r0 + c1] -
                          ws->integral_yy[r1 + c0] + ws->integral_yy[r0 + c0];
      ws->lmin_map.data[dst_row + static_cast<std::size_t>(x)] =
          static_cast<float>(LambdaMin2x2(m_xx, m_xy, m_yy));
    }
  }
}

void TrackSingleDirection(const ImagePyramid& pyr_src, const GradientPyramid& grads_src,
                          const ImagePyramid& pyr_dst, const std::vector<Eigen::Vector2f>& pts_src,
                          const std::vector<Eigen::Vector2f>& init_pts_dst, const KltConfig& cfg,
                          KltWorkspace* ws, std::vector<Eigen::Vector2f>* out_pts,
                          std::vector<std::uint8_t>* out_valid, std::vector<float>* out_lmin_l0) {
  const std::size_t n_pts = pts_src.size();
  const int num_levels = static_cast<int>(pyr_src.levels.size());
  const int radius = cfg.window_radius_px;
  const std::size_t n_patch =
      static_cast<std::size_t>(2 * radius + 1) * static_cast<std::size_t>(2 * radius + 1);
  const float inv_n_patch = 1.0F / static_cast<float>(n_patch);
  const double eps = cfg.convergence_eps_px;
  const double lambda_th_0 = cfg.structure_tensor.lambda_th;

  out_pts->assign(init_pts_dst.begin(), init_pts_dst.end());
  out_valid->assign(n_pts, 1U);
  out_lmin_l0->assign(n_pts, 0.0F);

  for (std::size_t idx = 0U; idx < n_pts; ++idx) {
    const double u0 = static_cast<double>(pts_src[idx].x());
    const double v0 = static_cast<double>(pts_src[idx].y());
    double uj = static_cast<double>(init_pts_dst[idx].x());
    double vj = static_cast<double>(init_pts_dst[idx].y());
    if (!std::isfinite(u0) || !std::isfinite(v0) || !std::isfinite(uj) || !std::isfinite(vj)) {
      (*out_valid)[idx] = 0U;
      continue;
    }

    bool ok = true;
    for (int lvl = num_levels - 1; lvl >= 0; --lvl) {
      const auto ulvl = static_cast<std::size_t>(lvl);
      const auto scale = static_cast<double>(1U << static_cast<unsigned>(lvl));
      const double inv_scale = 1.0 / scale;
      const FloatImage& src_img = pyr_src.levels[ulvl];
      const FloatImage& dst_img = pyr_dst.levels[ulvl];
      const FloatImage& ix_img = grads_src.ix[ulvl];
      const FloatImage& iy_img = grads_src.iy[ulvl];
      const int w_l = src_img.width;
      const int h_l = src_img.height;

      const double ul = u0 * inv_scale;
      const double vl = v0 * inv_scale;
      double ql_x = uj * inv_scale - ul;
      double ql_y = vj * inv_scale - vl;

      if (!IsInsideSafeBorder(ul, vl, w_l, h_l, radius)) {
        ok = false;
        break;
      }

      SamplePatchBilinear(src_img, static_cast<float>(ul), static_cast<float>(vl), radius,
                          &ws->t_patch);
      SamplePatchBilinear(ix_img, static_cast<float>(ul), static_cast<float>(vl), radius,
                          &ws->gx_patch);
      SamplePatchBilinear(iy_img, static_cast<float>(ul), static_cast<float>(vl), radius,
                          &ws->gy_patch);

      float t_sum = 0.0F;
      for (std::size_t k = 0U; k < n_patch; ++k) {
        t_sum += ws->t_patch[k];
      }
      const float t_mean = t_sum * inv_n_patch;
      float t_var_sum = 0.0F;
      float h_xx_f = 0.0F;
      float h_xy_f = 0.0F;
      float h_yy_f = 0.0F;
      for (std::size_t k = 0U; k < n_patch; ++k) {
        const float tzm = ws->t_patch[k] - t_mean;
        ws->t_zm[k] = tzm;
        t_var_sum += tzm * tzm;
        const float gx = ws->gx_patch[k];
        const float gy = ws->gy_patch[k];
        h_xx_f += gx * gx;
        h_xy_f += gx * gy;
        h_yy_f += gy * gy;
      }
      const double s_t = std::sqrt(static_cast<double>(t_var_sum * inv_n_patch));
      const double h_xx = static_cast<double>(h_xx_f);
      const double h_xy = static_cast<double>(h_xy_f);
      const double h_yy = static_cast<double>(h_yy_f);
      const double lmin = LambdaMin2x2(h_xx, h_xy, h_yy);
      if (lvl == 0) {
        (*out_lmin_l0)[idx] = static_cast<float>(lmin);
      }
      const double lambda_th_lvl = lambda_th_0 * std::pow(0.25, static_cast<double>(lvl));
      const double det = h_xx * h_yy - h_xy * h_xy;
      if (s_t < 1e-3 || lmin < lambda_th_lvl || det <= 1e-12) {
        ok = false;
        break;
      }

      const double inv_det = 1.0 / det;
      for (int iter = 0; iter < cfg.max_iters_per_level; ++iter) {
        const double px = ul + ql_x;
        const double py = vl + ql_y;
        if (!IsInsideSafeBorder(px, py, w_l, h_l, radius)) {
          ok = false;
          break;
        }
        SamplePatchBilinear(dst_img, static_cast<float>(px), static_cast<float>(py), radius,
                            &ws->i_patch);
        float i_sum = 0.0F;
        for (std::size_t k = 0U; k < n_patch; ++k) {
          i_sum += ws->i_patch[k];
        }
        const float i_mean = i_sum * inv_n_patch;
        float i_var_sum = 0.0F;
        for (std::size_t k = 0U; k < n_patch; ++k) {
          const float izm = ws->i_patch[k] - i_mean;
          ws->i_zm[k] = izm;
          i_var_sum += izm * izm;
        }
        const double s_i = std::sqrt(static_cast<double>(i_var_sum * inv_n_patch));
        if (s_i < 1e-3 || !std::isfinite(s_i)) {
          ok = false;
          break;
        }
        const float gamma = static_cast<float>(s_t / s_i);
        float bx_f = 0.0F;
        float by_f = 0.0F;
        for (std::size_t k = 0U; k < n_patch; ++k) {
          const float err = gamma * ws->i_zm[k] - ws->t_zm[k];
          bx_f += ws->gx_patch[k] * err;
          by_f += ws->gy_patch[k] * err;
        }
        const double bx = static_cast<double>(bx_f);
        const double by = static_cast<double>(by_f);
        const double dq_x = (h_yy * bx - h_xy * by) * inv_det;
        const double dq_y = (-h_xy * bx + h_xx * by) * inv_det;
        if (!std::isfinite(dq_x) || !std::isfinite(dq_y)) {
          ok = false;
          break;
        }
        ql_x -= dq_x;
        ql_y -= dq_y;
        if (std::hypot(dq_x, dq_y) < eps) {
          break;
        }
      }

      if (!ok) {
        break;
      }
      const double final_px = ul + ql_x;
      const double final_py = vl + ql_y;
      if (!IsInsideSafeBorder(final_px, final_py, w_l, h_l, radius)) {
        ok = false;
        break;
      }
      uj = final_px * scale;
      vj = final_py * scale;
    }

    (*out_valid)[idx] = ok ? 1U : 0U;
    (*out_pts)[idx] = Eigen::Vector2f(static_cast<float>(uj), static_cast<float>(vj));
  }
}

}  // namespace

void ImagePyramid::Init(int width, int height, int num_levels) {
  levels.resize(static_cast<std::size_t>(num_levels));
  blur_scratch.resize(static_cast<std::size_t>(num_levels));
  int w = width;
  int h = height;
  for (int lvl = 0; lvl < num_levels; ++lvl) {
    levels[static_cast<std::size_t>(lvl)].Resize(w, h);
    blur_scratch[static_cast<std::size_t>(lvl)].Resize(w, h);
    w = (w + 1) / 2;
    h = (h + 1) / 2;
  }
}

void GradientPyramid::Init(int width, int height, int num_levels) {
  ix.resize(static_cast<std::size_t>(num_levels));
  iy.resize(static_cast<std::size_t>(num_levels));
  int w = width;
  int h = height;
  for (int lvl = 0; lvl < num_levels; ++lvl) {
    ix[static_cast<std::size_t>(lvl)].Resize(w, h);
    iy[static_cast<std::size_t>(lvl)].Resize(w, h);
    w = (w + 1) / 2;
    h = (h + 1) / 2;
  }
}

bool KltWorkspace::Init(int width, int height, const KltConfig& cfg) {
  if (width <= 0 || height <= 0 || !cfg.IsValid()) {
    return false;
  }
  max_width = width;
  max_height = height;
  patch_side = 2 * cfg.window_radius_px + 1;
  const std::size_t n_patch =
      static_cast<std::size_t>(patch_side) * static_cast<std::size_t>(patch_side);
  const std::size_t n_int =
      static_cast<std::size_t>(width + 1) * static_cast<std::size_t>(height + 1);
  const std::size_t n_max_feat = static_cast<std::size_t>(cfg.max_features);
  const std::size_t n_cells =
      static_cast<std::size_t>(cfg.grid_rows) * static_cast<std::size_t>(cfg.grid_cols);

  ix_det.Resize(width, height);
  iy_det.Resize(width, height);
  lmin_map.Resize(width, height);
  integral_xx.assign(n_int, 0.0);
  integral_xy.assign(n_int, 0.0);
  integral_yy.assign(n_int, 0.0);
  candidates.clear();
  candidates.reserve(static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
  cell_counts.assign(n_cells, 0);
  selected_coords.clear();
  selected_coords.reserve(n_max_feat);

  grads_i.Init(width, height, cfg.num_pyramid_levels);
  grads_j.Init(width, height, cfg.num_pyramid_levels);
  t_patch.assign(n_patch, 0.0F);
  t_zm.assign(n_patch, 0.0F);
  gx_patch.assign(n_patch, 0.0F);
  gy_patch.assign(n_patch, 0.0F);
  i_patch.assign(n_patch, 0.0F);
  i_zm.assign(n_patch, 0.0F);
  pts_back.clear();
  pts_back.reserve(n_max_feat);
  valid_fwd.clear();
  valid_fwd.reserve(n_max_feat);
  valid_bwd.clear();
  valid_bwd.reserve(n_max_feat);
  lmin_bwd.clear();
  lmin_bwd.reserve(n_max_feat);

  flow_ui.clear();
  flow_ui.reserve(n_max_feat);
  flow_uj.clear();
  flow_uj.reserve(n_max_feat);
  flow_udot.clear();
  flow_udot.reserve(n_max_feat);
  flow_weights.clear();
  flow_weights.reserve(n_max_feat);
  return true;
}

namespace {

void BlurAndDecimateRemainingLevels(int num_levels, ImagePyramid* out_pyr) {
  constexpr float kInv16 = 1.0F / 16.0F;
  for (int lvl = 1; lvl < num_levels; ++lvl) {
    const auto prev = static_cast<std::size_t>(lvl - 1);
    const auto curr = static_cast<std::size_t>(lvl);
    const FloatImage& src = out_pyr->levels[prev];
    FloatImage& scratch = out_pyr->blur_scratch[prev];
    FloatImage& dst = out_pyr->levels[curr];
    const int w_prev = src.width;
    const int h_prev = src.height;
    const int w_curr = dst.width;
    const int h_curr = dst.height;

    // Horizontal 5-tap Gaussian [1, 4, 6, 4, 1] / 16 with replicate border clamping.
    for (int y = 0; y < h_prev; ++y) {
      const std::size_t row = static_cast<std::size_t>(y) * static_cast<std::size_t>(w_prev);
      for (int x = 0; x < w_prev; ++x) {
        const float v0 = src.data[row + static_cast<std::size_t>(ClampInt(x - 2, 0, w_prev - 1))];
        const float v1 = src.data[row + static_cast<std::size_t>(ClampInt(x - 1, 0, w_prev - 1))];
        const float v2 = src.data[row + static_cast<std::size_t>(x)];
        const float v3 = src.data[row + static_cast<std::size_t>(ClampInt(x + 1, 0, w_prev - 1))];
        const float v4 = src.data[row + static_cast<std::size_t>(ClampInt(x + 2, 0, w_prev - 1))];
        scratch.data[row + static_cast<std::size_t>(x)] =
            (v0 + 4.0F * v1 + 6.0F * v2 + 4.0F * v3 + v4) * kInv16;
      }
    }
    // Vertical 5-tap Gaussian fused with even-index 2x decimation.
    for (int y = 0; y < h_curr; ++y) {
      const int sy = 2 * y;
      const std::size_t r0 = static_cast<std::size_t>(ClampInt(sy - 2, 0, h_prev - 1)) *
                             static_cast<std::size_t>(w_prev);
      const std::size_t r1 = static_cast<std::size_t>(ClampInt(sy - 1, 0, h_prev - 1)) *
                             static_cast<std::size_t>(w_prev);
      const std::size_t r2 = static_cast<std::size_t>(sy) * static_cast<std::size_t>(w_prev);
      const std::size_t r3 = static_cast<std::size_t>(ClampInt(sy + 1, 0, h_prev - 1)) *
                             static_cast<std::size_t>(w_prev);
      const std::size_t r4 = static_cast<std::size_t>(ClampInt(sy + 2, 0, h_prev - 1)) *
                             static_cast<std::size_t>(w_prev);
      const std::size_t drow = static_cast<std::size_t>(y) * static_cast<std::size_t>(w_curr);
      for (int x = 0; x < w_curr; ++x) {
        const auto sx = 2U * static_cast<std::size_t>(x);
        const float v0 = scratch.data[r0 + sx];
        const float v1 = scratch.data[r1 + sx];
        const float v2 = scratch.data[r2 + sx];
        const float v3 = scratch.data[r3 + sx];
        const float v4 = scratch.data[r4 + sx];
        dst.data[drow + static_cast<std::size_t>(x)] =
            (v0 + 4.0F * v1 + 6.0F * v2 + 4.0F * v3 + v4) * kInv16;
      }
    }
  }
}

bool ValidatePyramidShape(int width, int height, int num_levels, const ImagePyramid& pyr) {
  if (width <= 0 || height <= 0 || num_levels <= 0) {
    return false;
  }
  if (static_cast<int>(pyr.levels.size()) != num_levels ||
      static_cast<int>(pyr.blur_scratch.size()) != num_levels || pyr.levels[0].width != width ||
      pyr.levels[0].height != height) {
    return false;
  }
  for (int lvl = 1; lvl < num_levels; ++lvl) {
    const auto prev = static_cast<std::size_t>(lvl - 1);
    const auto curr = static_cast<std::size_t>(lvl);
    if (pyr.levels[curr].width != (pyr.levels[prev].width + 1) / 2 ||
        pyr.levels[curr].height != (pyr.levels[prev].height + 1) / 2 ||
        pyr.blur_scratch[prev].width != pyr.levels[prev].width ||
        pyr.blur_scratch[prev].height != pyr.levels[prev].height) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool BuildImagePyramid(const std::uint8_t* luma_u8, int width, int height, int num_levels,
                       ImagePyramid* out_pyr) {
  if (luma_u8 == nullptr || out_pyr == nullptr ||
      !ValidatePyramidShape(width, height, num_levels, *out_pyr)) {
    return false;
  }
  const std::size_t n_px = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  for (std::size_t i = 0U; i < n_px; ++i) {
    out_pyr->levels[0].data[i] = static_cast<float>(luma_u8[i]);
  }
  BlurAndDecimateRemainingLevels(num_levels, out_pyr);
  return true;
}

bool BuildImagePyramid(const float* luma_f32, int width, int height, int num_levels,
                       ImagePyramid* out_pyr) {
  if (luma_f32 == nullptr || out_pyr == nullptr ||
      !ValidatePyramidShape(width, height, num_levels, *out_pyr)) {
    return false;
  }
  const std::size_t n_px = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  for (std::size_t i = 0U; i < n_px; ++i) {
    if (!std::isfinite(luma_f32[i])) {
      return false;
    }
    out_pyr->levels[0].data[i] = luma_f32[i];
  }
  BlurAndDecimateRemainingLevels(num_levels, out_pyr);
  return true;
}

void ComputeGradients(const FloatImage& img, FloatImage* out_ix, FloatImage* out_iy) {
  const int w = img.width;
  const int h = img.height;
  for (int y = 0; y < h; ++y) {
    const std::size_t row = static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
    const std::size_t row_m =
        static_cast<std::size_t>(ClampInt(y - 1, 0, h - 1)) * static_cast<std::size_t>(w);
    const std::size_t row_p =
        static_cast<std::size_t>(ClampInt(y + 1, 0, h - 1)) * static_cast<std::size_t>(w);
    for (int x = 0; x < w; ++x) {
      const auto ux = static_cast<std::size_t>(x);
      const auto xm = static_cast<std::size_t>(ClampInt(x - 1, 0, w - 1));
      const auto xp = static_cast<std::size_t>(ClampInt(x + 1, 0, w - 1));
      out_ix->data[row + ux] = 0.5F * (img.data[row + xp] - img.data[row + xm]);
      out_iy->data[row + ux] = 0.5F * (img.data[row_p + ux] - img.data[row_m + ux]);
    }
  }
}

float SampleBilinear(const FloatImage& img, float x, float y) {
  const int w = img.width;
  const int h = img.height;
  const float xc = std::min(std::max(x, 0.0F), static_cast<float>(w - 1));
  const float yc = std::min(std::max(y, 0.0F), static_cast<float>(h - 1));
  const int x0 = static_cast<int>(std::floor(xc));
  const int y0 = static_cast<int>(std::floor(yc));
  const int x1 = std::min(x0 + 1, w - 1);
  const int y1 = std::min(y0 + 1, h - 1);
  const float fx = xc - static_cast<float>(x0);
  const float fy = yc - static_cast<float>(y0);
  const float v00 = img.At(x0, y0);
  const float v10 = img.At(x1, y0);
  const float v01 = img.At(x0, y1);
  const float v11 = img.At(x1, y1);
  const float top = v00 + fx * (v10 - v00);
  const float bot = v01 + fx * (v11 - v01);
  return top + fy * (bot - top);
}

void ComputeStructureTensor(const FloatImage& ix, const FloatImage& iy, float u, float v,
                            int radius, Eigen::Matrix2f* out_m, float* out_lambda_min,
                            std::vector<float>* scratch_gx, std::vector<float>* scratch_gy) {
  const std::size_t n_patch =
      static_cast<std::size_t>(2 * radius + 1) * static_cast<std::size_t>(2 * radius + 1);
  SamplePatchBilinear(ix, u, v, radius, scratch_gx);
  SamplePatchBilinear(iy, u, v, radius, scratch_gy);

  float m_xx = 0.0F;
  float m_xy = 0.0F;
  float m_yy = 0.0F;
  for (std::size_t k = 0U; k < n_patch; ++k) {
    const float gx = (*scratch_gx)[k];
    const float gy = (*scratch_gy)[k];
    m_xx += gx * gx;
    m_xy += gx * gy;
    m_yy += gy * gy;
  }
  (*out_m)(0, 0) = m_xx;
  (*out_m)(0, 1) = m_xy;
  (*out_m)(1, 0) = m_xy;
  (*out_m)(1, 1) = m_yy;
  *out_lambda_min = static_cast<float>(LambdaMin2x2(
      static_cast<double>(m_xx), static_cast<double>(m_xy), static_cast<double>(m_yy)));
}

bool ComputeVisualCovariance(double lambda_min, double fx_px, double fy_px,
                             const StructureTensorConfig& cfg, Eigen::Matrix2d* out_cov) {
  if (out_cov == nullptr || !std::isfinite(lambda_min) || !std::isfinite(fx_px) ||
      !std::isfinite(fy_px) || fx_px <= 0.0 || fy_px <= 0.0) {
    return false;
  }
  if (lambda_min < cfg.lambda_th) {
    return false;
  }
  const double scale = 1.0 + cfg.lambda_0 / lambda_min;
  const double sigma2 = cfg.sigma_px * cfg.sigma_px;
  out_cov->setZero();
  (*out_cov)(0, 0) = scale * sigma2 / (fx_px * fx_px);
  (*out_cov)(1, 1) = scale * sigma2 / (fy_px * fy_px);
  return out_cov->allFinite();
}

void DetectFeaturesShiTomasiGrid(const FloatImage& pyr_level0,
                                 const std::vector<FeatureTrack>& existing_pts,
                                 const KltConfig& cfg, KltWorkspace* ws,
                                 std::vector<FeatureTrack>* out_tracks,
                                 std::int64_t* next_track_id) {
  out_tracks->assign(existing_pts.begin(), existing_pts.end());
  if (static_cast<int>(out_tracks->size()) >= cfg.max_features) {
    return;
  }
  const int w = pyr_level0.width;
  const int h = pyr_level0.height;
  const int margin = std::max(cfg.border_margin_px, cfg.window_radius_px + 1);
  if (w <= 2 * margin || h <= 2 * margin) {
    return;
  }

  ComputeGradients(pyr_level0, &ws->ix_det, &ws->iy_det);
  ComputeStructureTensorMap(ws->ix_det, ws->iy_det, cfg.window_radius_px, ws);

  const int num_cells = cfg.grid_rows * cfg.grid_cols;
  const int max_per_cell = (cfg.max_features + num_cells - 1) / num_cells + 1;
  const double cell_w = static_cast<double>(w) / static_cast<double>(cfg.grid_cols);
  const double cell_h = static_cast<double>(h) / static_cast<double>(cfg.grid_rows);
  const double min_dist2 = static_cast<double>(cfg.min_feature_dist_px * cfg.min_feature_dist_px);

  std::fill(ws->cell_counts.begin(), ws->cell_counts.end(), 0);
  ws->selected_coords.clear();
  for (const auto& ft : existing_pts) {
    ws->selected_coords.emplace_back(ft.u_px, ft.v_px);
    const int cx =
        ClampInt(static_cast<int>(static_cast<double>(ft.u_px) / cell_w), 0, cfg.grid_cols - 1);
    const int cy =
        ClampInt(static_cast<int>(static_cast<double>(ft.v_px) / cell_h), 0, cfg.grid_rows - 1);
    ws->cell_counts[static_cast<std::size_t>(cy) * static_cast<std::size_t>(cfg.grid_cols) +
                    static_cast<std::size_t>(cx)] += 1;
  }

  ws->candidates.clear();
  const auto lambda_th_f = static_cast<float>(cfg.structure_tensor.lambda_th);
  for (int y = margin; y < h - margin; ++y) {
    const std::size_t row = static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
    for (int x = margin; x < w - margin; ++x) {
      const float score = ws->lmin_map.data[row + static_cast<std::size_t>(x)];
      if (score >= lambda_th_f) {
        ws->candidates.push_back(KltWorkspace::Candidate{score, x, y});
      }
    }
  }
  if (ws->candidates.empty()) {
    return;
  }

  std::stable_sort(ws->candidates.begin(), ws->candidates.end(),
                   [](const KltWorkspace::Candidate& a, const KltWorkspace::Candidate& b) {
                     return a.score > b.score;
                   });

  for (const auto& cand : ws->candidates) {
    if (static_cast<int>(out_tracks->size()) >= cfg.max_features) {
      break;
    }
    const auto u = static_cast<float>(cand.x);
    const auto v = static_cast<float>(cand.y);
    const int cx =
        ClampInt(static_cast<int>(static_cast<double>(cand.x) / cell_w), 0, cfg.grid_cols - 1);
    const int cy =
        ClampInt(static_cast<int>(static_cast<double>(cand.y) / cell_h), 0, cfg.grid_rows - 1);
    const auto cell_id = static_cast<std::size_t>(cy) * static_cast<std::size_t>(cfg.grid_cols) +
                         static_cast<std::size_t>(cx);
    if (ws->cell_counts[cell_id] >= max_per_cell) {
      continue;
    }
    bool too_close = false;
    for (const auto& sc : ws->selected_coords) {
      const double du = static_cast<double>(u - sc.x());
      const double dv = static_cast<double>(v - sc.y());
      if (du * du + dv * dv < min_dist2) {
        too_close = true;
        break;
      }
    }
    if (too_close) {
      continue;
    }
    FeatureTrack ft;
    ft.track_id = *next_track_id;
    ft.u_px = u;
    ft.v_px = v;
    ft.lambda_min = cand.score;
    out_tracks->push_back(ft);
    ws->selected_coords.emplace_back(u, v);
    ws->cell_counts[cell_id] += 1;
    *next_track_id += 1;
  }
}

bool TrackIcKltPyramid(const ImagePyramid& pyr_i, const ImagePyramid& pyr_j,
                       const std::vector<Eigen::Vector2f>& pts_i,
                       const std::vector<Eigen::Vector2f>& init_pts_j, const KltConfig& cfg,
                       bool run_fb_check, KltWorkspace* ws, KltTrackResult* out_result) {
  if (ws == nullptr || out_result == nullptr || pyr_i.levels.empty() ||
      pyr_i.levels.size() != pyr_j.levels.size() || pts_i.size() != init_pts_j.size()) {
    return false;
  }
  const std::size_t n_pts = pts_i.size();
  out_result->pts_j_px.clear();
  out_result->valid_mask.clear();
  out_result->fb_error_px.clear();
  out_result->lambda_min.clear();
  if (n_pts == 0U) {
    return true;
  }

  for (std::size_t lvl = 0U; lvl < pyr_i.levels.size(); ++lvl) {
    ComputeGradients(pyr_i.levels[lvl], &ws->grads_i.ix[lvl], &ws->grads_i.iy[lvl]);
  }
  TrackSingleDirection(pyr_i, ws->grads_i, pyr_j, pts_i, init_pts_j, cfg, ws, &out_result->pts_j_px,
                       &ws->valid_fwd, &out_result->lambda_min);

  out_result->fb_error_px.assign(n_pts, std::numeric_limits<float>::infinity());
  out_result->valid_mask.assign(n_pts, 0U);
  if (run_fb_check) {
    for (std::size_t lvl = 0U; lvl < pyr_j.levels.size(); ++lvl) {
      ComputeGradients(pyr_j.levels[lvl], &ws->grads_j.ix[lvl], &ws->grads_j.iy[lvl]);
    }
    TrackSingleDirection(pyr_j, ws->grads_j, pyr_i, out_result->pts_j_px, pts_i, cfg, ws,
                         &ws->pts_back, &ws->valid_bwd, &ws->lmin_bwd);
    const auto tau_fb = static_cast<float>(cfg.tau_fb_px);
    for (std::size_t i = 0U; i < n_pts; ++i) {
      const float dx = pts_i[i].x() - ws->pts_back[i].x();
      const float dy = pts_i[i].y() - ws->pts_back[i].y();
      const float err = std::sqrt(dx * dx + dy * dy);
      out_result->fb_error_px[i] = err;
      out_result->valid_mask[i] =
          (ws->valid_fwd[i] != 0U && ws->valid_bwd[i] != 0U && err <= tau_fb) ? 1U : 0U;
    }
  } else {
    for (std::size_t i = 0U; i < n_pts; ++i) {
      out_result->valid_mask[i] = ws->valid_fwd[i];
      if (ws->valid_fwd[i] != 0U) {
        out_result->fb_error_px[i] = 0.0F;
      }
    }
  }
  return true;
}

bool ComputeDerotatedFlowAndExpansion(const std::vector<Eigen::Vector2d>& u_bar_i,
                                      const std::vector<Eigen::Vector2d>& u_bar_j,
                                      const Eigen::Matrix3d& d_r_cj_ci, double dt_ij_s,
                                      const KltConfig& cfg, KltWorkspace* ws,
                                      FlowExpansionResult* out) {
  if (ws == nullptr || out == nullptr || u_bar_i.size() != u_bar_j.size() ||
      !d_r_cj_ci.allFinite()) {
    return false;
  }
  out->alpha_x_s_inv = 0.0;
  out->alpha_y_s_inv = 0.0;
  out->alpha_z_s_inv = 0.0;
  out->expansion_rate_s_inv = 0.0;
  out->z_dot_over_z_s_inv = 0.0;
  out->residual_flow_s_inv.clear();
  out->derotated_disp_norm.clear();
  out->valid = false;
  out->num_tracks = 0;

  if (!std::isfinite(dt_ij_s) || dt_ij_s <= 0.0) {
    return true;
  }

  ws->flow_ui.clear();
  ws->flow_uj.clear();
  ws->flow_udot.clear();
  for (std::size_t k = 0U; k < u_bar_i.size(); ++k) {
    if (!u_bar_i[k].allFinite() || !u_bar_j[k].allFinite()) {
      continue;
    }
    const Eigen::Vector3d u_hom(u_bar_i[k].x(), u_bar_i[k].y(), 1.0);
    const Eigen::Vector3d rot_hom = d_r_cj_ci * u_hom;
    if (rot_hom.z() <= 1e-6) {
      continue;
    }
    const Eigen::Vector2d u_rot(rot_hom.x() / rot_hom.z(), rot_hom.y() / rot_hom.z());
    const Eigen::Vector2d disp = u_bar_j[k] - u_rot;
    ws->flow_ui.push_back(u_bar_i[k]);
    ws->flow_uj.push_back(u_bar_j[k]);
    ws->flow_udot.push_back(disp / dt_ij_s);
    out->derotated_disp_norm.push_back(disp.norm());
  }

  const std::size_t n_valid = ws->flow_ui.size();
  out->num_tracks = static_cast<int>(n_valid);
  if (static_cast<int>(n_valid) < cfg.min_flow_tracks) {
    out->residual_flow_s_inv.assign(ws->flow_udot.begin(), ws->flow_udot.end());
    return true;
  }

  ws->flow_weights.assign(n_valid, 1.0);
  Eigen::Vector3d alpha = Eigen::Vector3d::Zero();
  const double delta = cfg.flow_huber_delta_rad_s;
  const Eigen::Matrix3d reg = 1e-12 * Eigen::Matrix3d::Identity();

  for (int iter = 0; iter < cfg.flow_huber_iters; ++iter) {
    Eigen::Matrix3d lhs = reg;
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    for (std::size_t k = 0U; k < n_valid; ++k) {
      const double w = ws->flow_weights[k];
      const double x = ws->flow_ui[k].x();
      const double y = ws->flow_ui[k].y();
      const double bx = ws->flow_udot[k].x();
      const double by = ws->flow_udot[k].y();
      // Row 0: [-1, 0, x], Row 1: [0, -1, y]
      lhs(0, 0) += w;
      lhs(0, 2) += -w * x;
      lhs(1, 1) += w;
      lhs(1, 2) += -w * y;
      lhs(2, 0) += -w * x;
      lhs(2, 1) += -w * y;
      lhs(2, 2) += w * (x * x + y * y);
      rhs(0) += -w * bx;
      rhs(1) += -w * by;
      rhs(2) += w * (x * bx + y * by);
    }
    alpha = lhs.ldlt().solve(rhs);
    if (!alpha.allFinite()) {
      return true;
    }
    for (std::size_t k = 0U; k < n_valid; ++k) {
      const double x = ws->flow_ui[k].x();
      const double y = ws->flow_ui[k].y();
      const double rx = ws->flow_udot[k].x() - (-alpha(0) + x * alpha(2));
      const double ry = ws->flow_udot[k].y() - (-alpha(1) + y * alpha(2));
      const double r_norm = std::hypot(rx, ry);
      ws->flow_weights[k] = (r_norm <= delta) ? 1.0 : (delta / std::max(r_norm, 1e-15));
    }
  }

  out->residual_flow_s_inv.clear();
  for (std::size_t k = 0U; k < n_valid; ++k) {
    const double x = ws->flow_ui[k].x();
    const double y = ws->flow_ui[k].y();
    out->residual_flow_s_inv.emplace_back(ws->flow_udot[k].x() - (-alpha(0) + x * alpha(2)),
                                          ws->flow_udot[k].y() - (-alpha(1) + y * alpha(2)));
  }
  out->alpha_x_s_inv = alpha(0);
  out->alpha_y_s_inv = alpha(1);
  out->alpha_z_s_inv = alpha(2);
  out->expansion_rate_s_inv = alpha(2);
  out->z_dot_over_z_s_inv = -alpha(2);
  out->valid = alpha.allFinite();
  return true;
}

}  // namespace dista::vio
