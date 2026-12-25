#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "dista/vio/vio_types.hpp"

namespace dista::vio {

struct FloatImage {
  int width = 0;
  int height = 0;
  std::vector<float> data;

  void Resize(int w, int h) {
    width = w;
    height = h;
    data.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), 0.0F);
  }

  [[nodiscard]] float At(int x, int y) const {
    return data[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                static_cast<std::size_t>(x)];
  }
  float& At(int x, int y) {
    return data[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                static_cast<std::size_t>(x)];
  }
};

struct ImagePyramid {
  std::vector<FloatImage> levels;
  std::vector<FloatImage> blur_scratch;

  void Init(int width, int height, int num_levels);
};

struct GradientPyramid {
  std::vector<FloatImage> ix;
  std::vector<FloatImage> iy;

  void Init(int width, int height, int num_levels);
};

struct FeatureTrack {
  std::int64_t track_id = 0;
  float u_px = 0.0F;
  float v_px = 0.0F;
  float lambda_min = 0.0F;
};

struct KltTrackResult {
  std::vector<Eigen::Vector2f> pts_j_px;
  std::vector<std::uint8_t> valid_mask;
  std::vector<float> fb_error_px;
  std::vector<float> lambda_min;

  void Reserve(std::size_t max_features) {
    pts_j_px.reserve(max_features);
    valid_mask.reserve(max_features);
    fb_error_px.reserve(max_features);
    lambda_min.reserve(max_features);
  }
};

struct FlowExpansionResult {
  double alpha_x_s_inv = 0.0;
  double alpha_y_s_inv = 0.0;
  double alpha_z_s_inv = 0.0;
  double expansion_rate_s_inv = 0.0;
  double z_dot_over_z_s_inv = 0.0;
  std::vector<Eigen::Vector2d> residual_flow_s_inv;
  std::vector<double> derotated_disp_norm;
  bool valid = false;
  int num_tracks = 0;

  void Reserve(std::size_t max_features) {
    residual_flow_s_inv.reserve(max_features);
    derotated_disp_norm.reserve(max_features);
  }
};

// Preallocated workspace ensuring zero heap allocations per frame after Init().
struct KltWorkspace {
  int max_width = 0;
  int max_height = 0;
  int patch_side = 15;

  // Detection buffers (level 0).
  FloatImage ix_det;
  FloatImage iy_det;
  FloatImage lmin_map;
  std::vector<double> integral_xx;
  std::vector<double> integral_xy;
  std::vector<double> integral_yy;
  struct Candidate {
    float score = 0.0F;
    int x = 0;
    int y = 0;
  };
  std::vector<Candidate> candidates;
  std::vector<int> cell_counts;
  std::vector<Eigen::Vector2f> selected_coords;

  // Pyramidal KLT scratch buffers.
  GradientPyramid grads_i;
  GradientPyramid grads_j;
  std::vector<float> t_patch;
  std::vector<float> t_zm;
  std::vector<float> gx_patch;
  std::vector<float> gy_patch;
  std::vector<float> i_patch;
  std::vector<float> i_zm;
  std::vector<Eigen::Vector2f> pts_back;
  std::vector<std::uint8_t> valid_fwd;
  std::vector<std::uint8_t> valid_bwd;
  std::vector<float> lmin_bwd;

  // Flow Huber-IRLS scratch buffers.
  std::vector<Eigen::Vector2d> flow_ui;
  std::vector<Eigen::Vector2d> flow_uj;
  std::vector<Eigen::Vector2d> flow_udot;
  std::vector<double> flow_weights;

  [[nodiscard]] bool Init(int width, int height, const KltConfig& cfg);
};

// Build float32 [0, 255] image pyramid with separable 5-tap Gaussian and 2x even decimation.
[[nodiscard]] bool BuildImagePyramid(const std::uint8_t* luma_u8, int width, int height,
                                     int num_levels, ImagePyramid* out_pyr);
[[nodiscard]] bool BuildImagePyramid(const float* luma_f32, int width, int height, int num_levels,
                                     ImagePyramid* out_pyr);

// Central-difference gradients Ix, Iy with replicate border clamping (Spec §3.1).
void ComputeGradients(const FloatImage& img, FloatImage* out_ix, FloatImage* out_iy);

// Bilinear sample at (x=col, y=row) with edge clamping.
[[nodiscard]] float SampleBilinear(const FloatImage& img, float x, float y);

// Structure Tensor M and lambda_min over (2r+1)x(2r+1) window (Spec §3.4).
void ComputeStructureTensor(const FloatImage& ix, const FloatImage& iy, float u, float v,
                            int radius, Eigen::Matrix2f* out_m, float* out_lambda_min,
                            std::vector<float>* scratch_gx, std::vector<float>* scratch_gy);

// Texture-scaled visual covariance in normalized coordinates (ADR-002 §2).
// Returns false when lambda_min < lambda_th (point rejected; I_vis = 0).
[[nodiscard]] bool ComputeVisualCovariance(double lambda_min, double fx_px, double fy_px,
                                           const StructureTensorConfig& cfg,
                                           Eigen::Matrix2d* out_cov);

// Shi-Tomasi detection with 8x6 grid bucketing and min-distance exclusion (Spec §3.1).
void DetectFeaturesShiTomasiGrid(const FloatImage& pyr_level0,
                                 const std::vector<FeatureTrack>& existing_pts,
                                 const KltConfig& cfg, KltWorkspace* ws,
                                 std::vector<FeatureTrack>* out_tracks,
                                 std::int64_t* next_track_id);

// Option B: Affine-invariant zero-mean contrast-normalized 2-DoF IC-KLT (float32).
[[nodiscard]] bool TrackIcKltPyramid(const ImagePyramid& pyr_i, const ImagePyramid& pyr_j,
                                     const std::vector<Eigen::Vector2f>& pts_i,
                                     const std::vector<Eigen::Vector2f>& init_pts_j,
                                     const KltConfig& cfg, bool run_fb_check, KltWorkspace* ws,
                                     KltTrackResult* out_result);

// Finite-rotation gyro derotation and 5-iter Huber-IRLS expansion rate alpha_z (Spec §3.2).
[[nodiscard]] bool ComputeDerotatedFlowAndExpansion(const std::vector<Eigen::Vector2d>& u_bar_i,
                                                    const std::vector<Eigen::Vector2d>& u_bar_j,
                                                    const Eigen::Matrix3d& d_r_cj_ci,
                                                    double dt_ij_s, const KltConfig& cfg,
                                                    KltWorkspace* ws, FlowExpansionResult* out);

}  // namespace dista::vio
