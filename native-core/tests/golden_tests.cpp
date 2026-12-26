#include <gtest/gtest.h>

#include <Eigen/Core>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "dista/dsp/chirp_generator.hpp"
#include "dista/dsp/sonar_dsp.hpp"
#include "dista/swf/adaptive_eskf.hpp"
#include "dista/swf/swf_backend.hpp"
#include "dista/swf/swf_factors.hpp"
#include "dista/swf/swf_types.hpp"
#include "dista/vio/camera_model.hpp"
#include "dista/vio/imu_preintegration.hpp"
#include "dista/vio/planar_homography.hpp"
#include "dista/vio/so3.hpp"
#include "dista/vio/vio_types.hpp"
#include "dista/vio/vision_klt.hpp"

namespace {

std::string LoadFile(const char* path) {
  std::ifstream ifs(path);
  EXPECT_TRUE(ifs.is_open()) << "Failed to open golden vector file: " << path;
  std::ostringstream oss;
  oss << ifs.rdbuf();
  return oss.str();
}

std::vector<float> ExtractFloatArray(const std::string& json, const std::string& key) {
  const std::string needle = "\"" + key + "\"";
  const auto key_pos = json.find(needle);
  EXPECT_NE(key_pos, std::string::npos) << "Missing key: " << key;
  if (key_pos == std::string::npos) {
    return {};
  }
  const auto start = json.find('[', key_pos);
  const auto end = json.find(']', start);
  EXPECT_NE(start, std::string::npos);
  EXPECT_NE(end, std::string::npos);
  if (start == std::string::npos || end == std::string::npos) {
    return {};
  }

  std::vector<float> out;
  const char* p = json.c_str() + start + 1;
  const char* limit = json.c_str() + end;
  while (p < limit) {
    while (p < limit && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ',')) {
      ++p;
    }
    if (p >= limit) {
      break;
    }
    char* next = nullptr;
    const float val = std::strtof(p, &next);
    if (next == p) {
      break;
    }
    out.push_back(val);
    p = next;
  }
  return out;
}

void ExpectVectorsClose(const std::vector<float>& actual, const std::vector<float>& expected,
                        float atol, float rtol, const char* label) {
  ASSERT_EQ(actual.size(), expected.size()) << label << " length mismatch";
  ASSERT_FALSE(actual.empty()) << label << " is empty";
  for (std::size_t i = 0; i < actual.size(); ++i) {
    const float diff = std::fabs(actual[i] - expected[i]);
    const float tol = atol + rtol * std::fabs(expected[i]);
    EXPECT_LE(diff, tol) << label << " mismatch at index " << i << " actual=" << actual[i]
                         << " expected=" << expected[i];
  }
}

// Minimal deterministic JSON DOM parser for Module B golden vector tests (zero external deps).
struct JsonValue {
  using Array = std::vector<JsonValue>;
  using Object = std::map<std::string, JsonValue>;
  std::variant<std::nullptr_t, bool, double, std::string, Array, Object> data;

  [[nodiscard]] bool IsNull() const {
    return std::holds_alternative<std::nullptr_t>(data);
  }
  [[nodiscard]] bool AsBool() const {
    return std::get<bool>(data);
  }
  [[nodiscard]] double AsDouble() const {
    return std::get<double>(data);
  }
  [[nodiscard]] std::int64_t AsInt64() const {
    return static_cast<std::int64_t>(std::llround(std::get<double>(data)));
  }
  [[nodiscard]] int AsInt() const {
    return static_cast<int>(AsInt64());
  }
  [[nodiscard]] const std::string& AsString() const {
    return std::get<std::string>(data);
  }
  [[nodiscard]] const Array& AsArray() const {
    return std::get<Array>(data);
  }
  [[nodiscard]] const Object& AsObject() const {
    return std::get<Object>(data);
  }
  [[nodiscard]] const JsonValue& At(const std::string& key) const {
    const auto& obj = AsObject();
    const auto it = obj.find(key);
    if (it == obj.end()) {
      throw std::runtime_error("Missing JSON key: " + key);
    }
    return it->second;
  }
};

class JsonParser {
 public:
  explicit JsonParser(const std::string& src) : src_(src) {}

  JsonValue Parse() {
    SkipWs();
    return ParseValue();
  }

 private:
  void SkipWs() {
    while (pos_ < src_.size() && std::isspace(static_cast<unsigned char>(src_[pos_])) != 0) {
      ++pos_;
    }
  }

  JsonValue ParseValue() {
    SkipWs();
    if (pos_ >= src_.size()) {
      throw std::runtime_error("Unexpected end of JSON");
    }
    const char c = src_[pos_];
    if (c == '{') {
      return ParseObject();
    }
    if (c == '[') {
      return ParseArray();
    }
    if (c == '"') {
      return JsonValue{ParseString()};
    }
    if (c == 't') {
      pos_ += 4U;
      return JsonValue{true};
    }
    if (c == 'f') {
      pos_ += 5U;
      return JsonValue{false};
    }
    if (c == 'n') {
      pos_ += 4U;
      return JsonValue{nullptr};
    }
    return ParseNumber();
  }

  std::string ParseString() {
    if (src_[pos_] != '"') {
      throw std::runtime_error("Expected '\"'");
    }
    ++pos_;
    std::string out;
    while (pos_ < src_.size() && src_[pos_] != '"') {
      if (src_[pos_] == '\\' && pos_ + 1U < src_.size()) {
        ++pos_;
        out.push_back(src_[pos_]);
      } else {
        out.push_back(src_[pos_]);
      }
      ++pos_;
    }
    ++pos_;
    return out;
  }

  JsonValue ParseNumber() {
    char* end = nullptr;
    const double v = std::strtod(src_.c_str() + pos_, &end);
    if (end == src_.c_str() + pos_) {
      throw std::runtime_error("Invalid JSON number");
    }
    pos_ = static_cast<std::size_t>(end - src_.c_str());
    return JsonValue{v};
  }

  JsonValue ParseArray() {
    ++pos_;  // '['
    JsonValue::Array arr;
    SkipWs();
    if (pos_ < src_.size() && src_[pos_] == ']') {
      ++pos_;
      return JsonValue{std::move(arr)};
    }
    while (pos_ < src_.size()) {
      arr.push_back(ParseValue());
      SkipWs();
      if (src_[pos_] == ']') {
        ++pos_;
        return JsonValue{std::move(arr)};
      }
      if (src_[pos_] == ',') {
        ++pos_;
      }
    }
    throw std::runtime_error("Unterminated JSON array");
  }

  JsonValue ParseObject() {
    ++pos_;  // '{'
    JsonValue::Object obj;
    SkipWs();
    if (pos_ < src_.size() && src_[pos_] == '}') {
      ++pos_;
      return JsonValue{std::move(obj)};
    }
    while (pos_ < src_.size()) {
      SkipWs();
      std::string key = ParseString();
      SkipWs();
      if (src_[pos_] == ':') {
        ++pos_;
      }
      obj.emplace(std::move(key), ParseValue());
      SkipWs();
      if (src_[pos_] == '}') {
        ++pos_;
        return JsonValue{std::move(obj)};
      }
      if (src_[pos_] == ',') {
        ++pos_;
      }
    }
    throw std::runtime_error("Unterminated JSON object");
  }

  const std::string& src_;
  std::size_t pos_ = 0U;
};

template <int Rows, int Cols>
Eigen::Matrix<double, Rows, Cols> ParseMatrix(const JsonValue& val) {
  Eigen::Matrix<double, Rows, Cols> out;
  const auto& rows = val.AsArray();
  EXPECT_EQ(static_cast<int>(rows.size()), Rows);
  for (int r = 0; r < Rows; ++r) {
    const auto& cols = rows[static_cast<std::size_t>(r)].AsArray();
    EXPECT_EQ(static_cast<int>(cols.size()), Cols);
    for (int c = 0; c < Cols; ++c) {
      out(r, c) = cols[static_cast<std::size_t>(c)].AsDouble();
    }
  }
  return out;
}

template <int Dim>
Eigen::Matrix<double, Dim, 1> ParseVector(const JsonValue& val) {
  Eigen::Matrix<double, Dim, 1> out;
  const auto& arr = val.AsArray();
  EXPECT_EQ(static_cast<int>(arr.size()), Dim);
  for (int i = 0; i < Dim; ++i) {
    out(i) = arr[static_cast<std::size_t>(i)].AsDouble();
  }
  return out;
}

template <typename DerivedA, typename DerivedB>
void TrackMatrixClose(const Eigen::MatrixBase<DerivedA>& actual,
                      const Eigen::MatrixBase<DerivedB>& expected, double atol, double rtol,
                      double* max_abs, double* max_rel, const char* label) {
  ASSERT_EQ(actual.rows(), expected.rows()) << label;
  ASSERT_EQ(actual.cols(), expected.cols()) << label;
  for (Eigen::Index r = 0; r < actual.rows(); ++r) {
    for (Eigen::Index c = 0; c < actual.cols(); ++c) {
      const double a = actual(r, c);
      const double e = expected(r, c);
      const double diff = std::fabs(a - e);
      const double tol = atol + rtol * std::fabs(e);
      *max_abs = std::max(*max_abs, diff);
      if (std::fabs(e) > 1e-15) {
        *max_rel = std::max(*max_rel, diff / std::fabs(e));
      }
      EXPECT_LE(diff, tol) << label << "(" << r << "," << c << ") actual=" << a
                           << " expected=" << e;
    }
  }
}

void TrackScalarClose(double actual, double expected, double atol, double rtol, double* max_abs,
                      double* max_rel, const char* label) {
  const double diff = std::fabs(actual - expected);
  const double tol = atol + rtol * std::fabs(expected);
  *max_abs = std::max(*max_abs, diff);
  if (std::fabs(expected) > 1e-15) {
    *max_rel = std::max(*max_rel, diff / std::fabs(expected));
  }
  EXPECT_LE(diff, tol) << label << " actual=" << actual << " expected=" << expected;
}

dista::vio::PoseState ParsePoseState(const JsonValue& j) {
  dista::vio::PoseState s;
  s.rotation_wb = ParseMatrix<3, 3>(j.At("rotation_wb"));
  s.position_w_m = ParseVector<3>(j.At("position_w_m"));
  s.velocity_w_m_s = ParseVector<3>(j.At("velocity_w_m_s"));
  s.gyro_bias_rad_s = ParseVector<3>(j.At("gyro_bias_rad_s"));
  s.acc_bias_m_s2 = ParseVector<3>(j.At("acc_bias_m_s2"));
  return s;
}

TEST(GoldenEquivalenceTest, MatchesPythonModuleDChirpAndSweepVectors) {
  const std::string json = LoadFile(DISTA_GOLDEN_PATH);
  constexpr float kAtol = 1e-6F;
  constexpr float kRtol = 1e-5F;

  dista::dsp::ChirpConfig chirp_cfg;
  chirp_cfg.sample_rate_hz = 48000;
  chirp_cfg.f0_hz = 16000.0;
  chirp_cfg.bandwidth_hz = 4000.0;
  chirp_cfg.chirp_duration_s = 0.005;
  chirp_cfg.inter_chirp_gap_s = 0.025;
  chirp_cfg.amplitude = 0.8;
  chirp_cfg.window_type = dista::dsp::WindowType::kHann;
  chirp_cfg.tukey_alpha = 0.25;

  dista::dsp::ProfilingConfig prof_cfg;
  prof_cfg.sample_rate_hz = 48000;
  prof_cfg.f_start_hz = 15000.0;
  prof_cfg.f_end_hz = 22000.0;
  prof_cfg.sweep_duration_s = 0.010;
  prof_cfg.amplitude = 0.8;
  prof_cfg.tukey_alpha = 0.10;

  ExpectVectorsClose(dista::dsp::GenerateUpChirp(chirp_cfg), ExtractFloatArray(json, "up_chirp"),
                     kAtol, kRtol, "up_chirp");
  ExpectVectorsClose(dista::dsp::GenerateDownChirp(chirp_cfg),
                     ExtractFloatArray(json, "down_chirp"), kAtol, kRtol, "down_chirp");
  ExpectVectorsClose(dista::dsp::GenerateProfilingSweep(prof_cfg),
                     ExtractFloatArray(json, "profiling_sweep"), kAtol, kRtol, "profiling_sweep");
}

std::string ExtractObjectSection(const std::string& json, const std::string& key) {
  const std::string needle = "\"" + key + "\"";
  const auto key_pos = json.find(needle);
  EXPECT_NE(key_pos, std::string::npos) << "Missing object key: " << key;
  if (key_pos == std::string::npos) {
    return {};
  }
  const auto brace_start = json.find('{', key_pos);
  EXPECT_NE(brace_start, std::string::npos);
  if (brace_start == std::string::npos) {
    return {};
  }
  int depth = 0;
  for (std::size_t i = brace_start; i < json.size(); ++i) {
    if (json[i] == '{') {
      ++depth;
    } else if (json[i] == '}') {
      --depth;
      if (depth == 0) {
        return json.substr(brace_start, i - brace_start + 1U);
      }
    }
  }
  return {};
}

double ExtractDouble(const std::string& json, const std::string& key) {
  const std::string needle = "\"" + key + "\":";
  const auto pos = json.find(needle);
  EXPECT_NE(pos, std::string::npos) << "Missing scalar key: " << key;
  if (pos == std::string::npos) {
    return 0.0;
  }
  return std::strtod(json.c_str() + pos + needle.size(), nullptr);
}

std::vector<double> ExtractDoubleArrayFromObject(const std::string& obj_json,
                                                 const std::string& key) {
  const auto arr = ExtractFloatArray(obj_json, key);
  return std::vector<double>(arr.begin(), arr.end());
}

TEST(GoldenEquivalenceTest, MatchesPythonModuleADspPipeline) {
  const std::string json = LoadFile(DISTA_MODULE_A_GOLDEN_PATH);
  ASSERT_FALSE(json.empty());

  dista::dsp::SonarDspConfig cfg;
  dista::dsp::FftMatchedFilter mf(cfg);
  ASSERT_TRUE(mf.IsInitialized());

  const double expected_fwhm = ExtractDouble(json, "reference_fwhm_samples");
  EXPECT_NEAR(mf.ReferenceFwhmSamples(), expected_fwhm, 1e-2);

  // 1. Static + strong clutter case (FFT envelope + OS-CFAR + paired candidates).
  const std::string static_sec = ExtractObjectSection(json, "static_clutter_case");
  const auto static_rx = ExtractFloatArray(static_sec, "rx_samples");
  const auto sample_indices = ExtractFloatArray(static_sec, "sample_indices");
  const auto expected_env_up = ExtractDoubleArrayFromObject(static_sec, "env_up_at_indices");
  const auto expected_env_down = ExtractDoubleArrayFromObject(static_sec, "env_down_at_indices");
  const int s_dp_up = static_cast<int>(ExtractDouble(static_sec, "dp_up_hint"));
  const int s_dp_down = static_cast<int>(ExtractDouble(static_sec, "dp_down_hint"));

  ASSERT_EQ(sample_indices.size(), expected_env_up.size());
  ASSERT_EQ(sample_indices.size(), expected_env_down.size());

  std::vector<std::complex<float>> cmf_up(cfg.fft_size);
  std::vector<std::complex<float>> cmf_down(cfg.fft_size);
  std::vector<double> env_up(cfg.fft_size, 0.0);
  std::vector<double> env_down(cfg.fft_size, 0.0);
  const std::size_t n_up = mf.CorrelateAnalyticInto(static_rx.data(), static_rx.size(), true,
                                                    cmf_up.data(), env_up.data(), env_up.size());
  const std::size_t n_dn = mf.CorrelateAnalyticInto(
      static_rx.data(), static_rx.size(), false, cmf_down.data(), env_down.data(), env_down.size());
  ASSERT_GT(n_up, 0U);
  ASSERT_GT(n_dn, 0U);

  for (std::size_t i = 0; i < sample_indices.size(); ++i) {
    const auto idx = static_cast<std::size_t>(std::llround(sample_indices[i]));
    ASSERT_LT(idx, n_up);
    EXPECT_NEAR(env_up[idx], expected_env_up[i], 1e-2 + 1e-3 * std::fabs(expected_env_up[i]))
        << "env_up mismatch at idx=" << idx;
    EXPECT_NEAR(env_down[idx], expected_env_down[i], 1e-2 + 1e-3 * std::fabs(expected_env_down[i]))
        << "env_down mismatch at idx=" << idx;
  }

  dista::dsp::SonarDspPipeline static_pipe(cfg);
  const auto static_out = static_pipe.ProcessFrame(
      static_rx.data(), static_rx.size(), 123456789000LL, std::nullopt, s_dp_up, s_dp_down, false);
  EXPECT_TRUE(static_out.is_unclipped);
  ASSERT_GE(static_out.num_candidates, 2U);
  // Extract first paired distance from JSON array for direct comparison.
  const auto first_dist_pos = static_sec.find("\"distance_m\":");
  ASSERT_NE(first_dist_pos, std::string::npos);
  const double expected_first_dist =
      std::strtod(static_sec.c_str() + first_dist_pos + std::strlen("\"distance_m\":"), nullptr);
  bool matched_first = false;
  for (std::size_t i = 0; i < static_out.num_candidates; ++i) {
    if (std::fabs(static_out.candidates[i].distance_m - expected_first_dist) < 5e-4) {
      matched_first = true;
    }
  }
  EXPECT_TRUE(matched_first) << "Expected distance " << expected_first_dist;

  // 2. Doppler case (+0.40 m/s at 1.50 m).
  const std::string dop_sec = ExtractObjectSection(json, "doppler_case");
  const auto dop_rx = ExtractFloatArray(dop_sec, "rx_samples");
  const int d_dp_up = static_cast<int>(ExtractDouble(dop_sec, "dp_up_hint"));
  const int d_dp_down = static_cast<int>(ExtractDouble(dop_sec, "dp_down_hint"));
  const double expected_dop_dist = ExtractDouble(dop_sec, "distance_m");
  const double expected_dop_vr = ExtractDouble(dop_sec, "radial_vel_mps");

  dista::dsp::SonarDspPipeline dop_pipe(cfg);
  const auto dop_out = dop_pipe.ProcessFrame(dop_rx.data(), dop_rx.size(), 234567890000LL,
                                             std::nullopt, d_dp_up, d_dp_down, false);
  ASSERT_GE(dop_out.num_candidates, 1U);
  EXPECT_NEAR(dop_out.candidates[0].distance_m, expected_dop_dist, 1e-3);
  EXPECT_NEAR(dop_out.candidates[0].radial_vel_mps, expected_dop_vr, 1e-2);

  // 3. Complex OMP case (2 paths 6.0 cm apart, 90-degree phase shift).
  const std::string omp_sec = ExtractObjectSection(json, "omp_case");
  const auto gate_re = ExtractFloatArray(omp_sec, "gate_re");
  const auto gate_im = ExtractFloatArray(omp_sec, "gate_im");
  const auto peak_idx = static_cast<std::size_t>(ExtractDouble(omp_sec, "peak_idx"));
  ASSERT_EQ(gate_re.size(), gate_im.size());
  std::vector<std::complex<float>> gate(gate_re.size());
  for (std::size_t i = 0; i < gate.size(); ++i) {
    gate[i] = {gate_re[i], gate_im[i]};
  }
  const auto paths =
      dista::dsp::ComplexOmpResolve(gate.data(), gate.size(), peak_idx, mf.AutoCorrUp().data(),
                                    mf.AutoCorrUp().size(), mf.AutoCorrUpCenter(), cfg);
  ASSERT_GE(paths.size(), 2U);
  const auto p0_pos = omp_sec.find("\"sub_sample_idx\":");
  ASSERT_NE(p0_pos, std::string::npos);
  const double exp_p0 =
      std::strtod(omp_sec.c_str() + p0_pos + std::strlen("\"sub_sample_idx\":"), nullptr);
  const auto p1_pos = omp_sec.find("\"sub_sample_idx\":", p0_pos + 1U);
  ASSERT_NE(p1_pos, std::string::npos);
  const double exp_p1 =
      std::strtod(omp_sec.c_str() + p1_pos + std::strlen("\"sub_sample_idx\":"), nullptr);
  EXPECT_NEAR(paths[0].sub_sample_idx, exp_p0, 0.51);
  EXPECT_NEAR(paths[1].sub_sample_idx, exp_p1, 0.51);

  // 4. Clipping gate case.
  const std::string clip_sec = ExtractObjectSection(json, "clipping_case");
  const auto clip_rx = ExtractFloatArray(clip_sec, "rx_samples");
  const auto clip_out = static_pipe.ProcessFrame(clip_rx.data(), clip_rx.size());
  EXPECT_FALSE(clip_out.is_unclipped);
  EXPECT_EQ(clip_out.num_candidates, 0U);
}

TEST(ModuleBGoldenTest, MatchesPythonCameraModel) {
  const std::string raw = LoadFile(DISTA_MODULE_B_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const JsonValue& sec = root.At("camera_model");
  const double atol = sec.At("atol").AsDouble();
  const double rtol = sec.At("rtol").AsDouble();
  double max_abs = 0.0;
  double max_rel = 0.0;

  const JsonValue& cfg_j = sec.At("config");
  dista::vio::CameraIntrinsicsConfig cfg;
  cfg.output_width_px = cfg_j.At("output_width_px").AsInt();
  cfg.output_height_px = cfg_j.At("output_height_px").AsInt();
  const auto& pre = cfg_j.At("pre_correction_active_array_size_px").AsArray();
  cfg.pre_correction_active_array_size_px = {pre[0].AsInt(), pre[1].AsInt()};
  cfg.has_lens_intrinsic_calibration = true;
  const auto& intr = cfg_j.At("lens_intrinsic_calibration").AsArray();
  for (std::size_t i = 0U; i < 5U; ++i) {
    cfg.lens_intrinsic_calibration[i] = intr[i].AsDouble();
  }
  const auto& dist = cfg_j.At("lens_distortion").AsArray();
  for (std::size_t i = 0U; i < 5U; ++i) {
    cfg.lens_distortion[i] = dist[i].AsDouble();
  }
  cfg.distortion_correction_mode = dista::vio::DistortionCorrectionMode::kOff;
  cfg.sensor_orientation_deg = cfg_j.At("sensor_orientation_deg").AsInt();
  cfg.timestamp_source = cfg_j.At("timestamp_source").AsString() == "REALTIME"
                             ? dista::vio::TimestampSource::kRealtime
                             : dista::vio::TimestampSource::kUnknown;
  cfg.undistort_max_iters = cfg_j.At("undistort_max_iters").AsInt();
  cfg.undistort_tol_rad = cfg_j.At("undistort_tol_rad").AsDouble();

  EXPECT_EQ(dista::vio::NormalizeCameraTimestampNs(
                sec.At("raw_cam_ts_ns").AsInt64(), cfg.timestamp_source,
                sec.At("clock_offset_boottime_minus_monotonic_ns").AsInt64()),
            sec.At("expected_normalized_ts_ns").AsInt64());

  dista::vio::ScaledIntrinsics scaled;
  ASSERT_TRUE(dista::vio::ScaleCameraIntrinsics(cfg, &scaled));
  const JsonValue& exp_s = sec.At("expected_scaled_intrinsics");
  TrackScalarClose(scaled.fx_px, exp_s.At("fx_px").AsDouble(), atol, rtol, &max_abs, &max_rel,
                   "fx");
  TrackScalarClose(scaled.fy_px, exp_s.At("fy_px").AsDouble(), atol, rtol, &max_abs, &max_rel,
                   "fy");
  TrackScalarClose(scaled.cx_px, exp_s.At("cx_px").AsDouble(), atol, rtol, &max_abs, &max_rel,
                   "cx");
  TrackScalarClose(scaled.cy_px, exp_s.At("cy_px").AsDouble(), atol, rtol, &max_abs, &max_rel,
                   "cy");
  TrackScalarClose(scaled.skew_px, exp_s.At("skew_px").AsDouble(), atol, rtol, &max_abs, &max_rel,
                   "skew");

  dista::vio::CameraModel cam;
  ASSERT_TRUE(cam.Init(cfg));
  const auto& uvs = sec.At("uv_pixels_in").AsArray();
  const auto& exp_xyd = sec.At("expected_xy_distorted").AsArray();
  const auto& exp_xyu = sec.At("expected_xy_undistorted").AsArray();
  const auto& exp_uvrt = sec.At("expected_uv_roundtrip").AsArray();
  for (std::size_t i = 0U; i < uvs.size(); ++i) {
    const Eigen::Vector2d uv = ParseVector<2>(uvs[i]);
    Eigen::Vector2d xy_d;
    Eigen::Vector2d xy_u;
    Eigen::Vector2d uv_rt;
    ASSERT_TRUE(cam.PixelToDistortedNormalized(uv, &xy_d));
    ASSERT_TRUE(cam.UndistortNormalized(xy_d, &xy_u));
    ASSERT_TRUE(cam.NormalizedToPixelDistorted(xy_u, &uv_rt));
    TrackMatrixClose(xy_d, ParseVector<2>(exp_xyd[i]), atol, rtol, &max_abs, &max_rel, "xy_d");
    TrackMatrixClose(xy_u, ParseVector<2>(exp_xyu[i]), atol, rtol, &max_abs, &max_rel, "xy_u");
    TrackMatrixClose(uv_rt, ParseVector<2>(exp_uvrt[i]), atol, rtol, &max_abs, &max_rel, "uv_rt");
  }
  std::cout << "[GOLDEN camera_model] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

TEST(ModuleBGoldenTest, MatchesPythonSo3AndS2) {
  const std::string raw = LoadFile(DISTA_MODULE_B_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const JsonValue& sec = root.At("so3_s2");
  const double atol = sec.At("atol").AsDouble();
  const double rtol = sec.At("rtol").AsDouble();
  double max_abs = 0.0;
  double max_rel = 0.0;

  const auto& phis = sec.At("phis").AsArray();
  const auto& exp_mats = sec.At("expected_exp_so3").AsArray();
  const auto& exp_logs = sec.At("expected_log_of_exp").AsArray();
  for (std::size_t i = 0U; i < phis.size(); ++i) {
    const Eigen::Vector3d phi = ParseVector<3>(phis[i]);
    const Eigen::Matrix3d r = dista::vio::ExpSo3(phi);
    TrackMatrixClose(r, ParseMatrix<3, 3>(exp_mats[i]), atol, rtol, &max_abs, &max_rel, "exp_so3");
    const Eigen::Vector3d log_r = dista::vio::LogSo3(r);
    TrackMatrixClose(log_r, ParseVector<3>(exp_logs[i]), atol, rtol, &max_abs, &max_rel, "log_so3");
  }

  const auto& exp_jr = sec.At("expected_jr").AsArray();
  const auto& exp_jri = sec.At("expected_jr_inv").AsArray();
  for (std::size_t i = 0U; i < exp_jr.size(); ++i) {
    const Eigen::Vector3d phi = ParseVector<3>(phis[i]);
    TrackMatrixClose(dista::vio::RightJacobianSo3(phi), ParseMatrix<3, 3>(exp_jr[i]), atol, rtol,
                     &max_abs, &max_rel, "jr");
    Eigen::Matrix3d jr_inv;
    ASSERT_TRUE(dista::vio::RightJacobianInvSo3(phi, &jr_inv));
    TrackMatrixClose(jr_inv, ParseMatrix<3, 3>(exp_jri[i]), atol, rtol, &max_abs, &max_rel,
                     "jr_inv");
  }

  const auto& normals = sec.At("s2_normals").AsArray();
  const auto& xis = sec.At("s2_xi").AsArray();
  const auto& exp_bases = sec.At("expected_s2_bases").AsArray();
  const auto& exp_s2 = sec.At("expected_exp_s2").AsArray();
  for (std::size_t i = 0U; i < normals.size(); ++i) {
    const Eigen::Vector3d n = ParseVector<3>(normals[i]);
    const Eigen::Vector2d xi = ParseVector<2>(xis[i]);
    Eigen::Matrix<double, 3, 2> b;
    ASSERT_TRUE(dista::vio::S2TangentBasis(n, &b));
    TrackMatrixClose(b, ParseMatrix<3, 2>(exp_bases[i]), atol, rtol, &max_abs, &max_rel,
                     "s2_basis");
    Eigen::Vector3d n_out;
    ASSERT_TRUE(dista::vio::ExpS2(n, b * xi, &n_out));
    TrackMatrixClose(n_out, ParseVector<3>(exp_s2[i]), atol, rtol, &max_abs, &max_rel, "exp_s2");
  }

  const auto& nom_map = sec.At("nominal_r_bc_by_deg").AsObject();
  for (const auto& [deg_str, mat_val] : nom_map) {
    Eigen::Matrix3d r_bc;
    ASSERT_TRUE(dista::vio::NominalRBc(std::stoi(deg_str), &r_bc));
    TrackMatrixClose(r_bc, ParseMatrix<3, 3>(mat_val), atol, rtol, &max_abs, &max_rel,
                     "nominal_r_bc");
  }

  const auto& a_means = sec.At("gravity_a_means").AsArray();
  const auto& exp_g = sec.At("expected_gravity_aligned_rotations").AsArray();
  for (std::size_t i = 0U; i < a_means.size(); ++i) {
    Eigen::Matrix3d r0;
    ASSERT_TRUE(dista::vio::GravityAlignedRotation(ParseVector<3>(a_means[i]), &r0));
    TrackMatrixClose(r0, ParseMatrix<3, 3>(exp_g[i]), atol, rtol, &max_abs, &max_rel, "grav_rot");
  }
  std::cout << "[GOLDEN so3_s2] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

TEST(ModuleBGoldenTest, MatchesPythonImuPreintegration) {
  const std::string raw = LoadFile(DISTA_MODULE_B_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const JsonValue& sec = root.At("imu_preintegration");
  const double atol = sec.At("atol").AsDouble();
  const double rtol = sec.At("rtol").AsDouble();
  double max_abs = 0.0;
  double max_rel = 0.0;

  const JsonValue& cfg_j = sec.At("config");
  dista::vio::ImuNoiseConfig cfg;
  cfg.gravity_m_s2 = cfg_j.At("gravity_m_s2").AsDouble();
  cfg.sigma_g_rad_s_sqrt_hz = cfg_j.At("sigma_g_rad_s_sqrt_hz").AsDouble();
  cfg.sigma_a_m_s2_sqrt_hz = cfg_j.At("sigma_a_m_s2_sqrt_hz").AsDouble();
  cfg.sigma_bg_rad_s2_sqrt_hz = cfg_j.At("sigma_bg_rad_s2_sqrt_hz").AsDouble();
  cfg.sigma_ba_m_s3_sqrt_hz = cfg_j.At("sigma_ba_m_s3_sqrt_hz").AsDouble();
  cfg.reprop_bg_thresh_rad_s = cfg_j.At("reprop_bg_thresh_rad_s").AsDouble();
  cfg.reprop_ba_thresh_m_s2 = cfg_j.At("reprop_ba_thresh_m_s2").AsDouble();
  cfg.imu_max_gap_s = cfg_j.At("imu_max_gap_s").AsDouble();

  std::vector<dista::vio::RawImuSample> gyro;
  for (const auto& s : sec.At("gyro_samples").AsArray()) {
    gyro.push_back(
        {s.At("t_ns").AsInt64(), dista::vio::ImuSensorType::kGyro, ParseVector<3>(s.At("xyz"))});
  }
  std::vector<dista::vio::RawImuSample> acc;
  for (const auto& s : sec.At("acc_samples").AsArray()) {
    acc.push_back(
        {s.At("t_ns").AsInt64(), dista::vio::ImuSensorType::kAcc, ParseVector<3>(s.At("xyz"))});
  }

  dista::vio::ImuMergeWorkspace ws;
  ws.Reserve(gyro.size() + acc.size());
  std::vector<dista::vio::MergedImuSample> merged;
  const bool valid = dista::vio::MergeAndClipImuSamples(gyro, acc, sec.At("t_i_ns").AsInt64(),
                                                        sec.At("t_j_ns").AsInt64(),
                                                        cfg.imu_max_gap_s, &ws, &merged);

  dista::vio::ImuPreintegrator preint_obj;
  ASSERT_TRUE(preint_obj.Init(cfg, 128U));
  dista::vio::ImuPreintegrationResult res;
  ASSERT_TRUE(preint_obj.Integrate(merged, ParseVector<3>(sec.At("bg_bar_rad_s")),
                                   ParseVector<3>(sec.At("ba_bar_m_s2")), valid, &res));

  EXPECT_EQ(res.imu_valid, sec.At("expected_imu_valid").AsBool());
  EXPECT_EQ(res.num_steps, sec.At("expected_num_steps").AsInt());
  TrackScalarClose(res.dt_ij_s, sec.At("expected_dt_ij_s").AsDouble(), atol, rtol, &max_abs,
                   &max_rel, "dt_ij_s");
  TrackMatrixClose(res.delta_r, ParseMatrix<3, 3>(sec.At("expected_delta_r")), atol, rtol, &max_abs,
                   &max_rel, "delta_r");
  TrackMatrixClose(res.delta_v_m_s, ParseVector<3>(sec.At("expected_delta_v_m_s")), atol, rtol,
                   &max_abs, &max_rel, "delta_v");
  TrackMatrixClose(res.delta_p_m, ParseVector<3>(sec.At("expected_delta_p_m")), atol, rtol,
                   &max_abs, &max_rel, "delta_p");
  TrackMatrixClose(res.covariance_15x15, ParseMatrix<15, 15>(sec.At("expected_cov_15x15")), atol,
                   rtol, &max_abs, &max_rel, "cov_15x15");
  TrackMatrixClose(res.j_r_bg, ParseMatrix<3, 3>(sec.At("expected_j_r_bg")), atol, rtol, &max_abs,
                   &max_rel, "j_r_bg");
  TrackMatrixClose(res.j_v_bg, ParseMatrix<3, 3>(sec.At("expected_j_v_bg")), atol, rtol, &max_abs,
                   &max_rel, "j_v_bg");
  TrackMatrixClose(res.j_v_ba, ParseMatrix<3, 3>(sec.At("expected_j_v_ba")), atol, rtol, &max_abs,
                   &max_rel, "j_v_ba");
  TrackMatrixClose(res.j_p_bg, ParseMatrix<3, 3>(sec.At("expected_j_p_bg")), atol, rtol, &max_abs,
                   &max_rel, "j_p_bg");
  TrackMatrixClose(res.j_p_ba, ParseMatrix<3, 3>(sec.At("expected_j_p_ba")), atol, rtol, &max_abs,
                   &max_rel, "j_p_ba");

  const dista::vio::PoseState si = ParsePoseState(sec.At("state_i"));
  const dista::vio::PoseState sj = ParsePoseState(sec.At("state_j"));
  dista::vio::ImuFactorEvaluation fac;
  ASSERT_TRUE(
      dista::vio::EvaluateImuResidualAndJacobians(si, sj, res, cfg.GravityWorldMS2(), &fac));
  TrackMatrixClose(fac.residual, ParseVector<15>(sec.At("expected_factor_residual")), atol, rtol,
                   &max_abs, &max_rel, "imu_residual");
  const JsonValue& jacs = sec.At("expected_factor_jacobians");
  TrackMatrixClose(fac.j_phi_i, ParseMatrix<15, 3>(jacs.At("j_phi_i")), atol, rtol, &max_abs,
                   &max_rel, "j_phi_i");
  TrackMatrixClose(fac.j_p_i, ParseMatrix<15, 3>(jacs.At("j_p_i")), atol, rtol, &max_abs, &max_rel,
                   "j_p_i");
  TrackMatrixClose(fac.j_v_i, ParseMatrix<15, 3>(jacs.At("j_v_i")), atol, rtol, &max_abs, &max_rel,
                   "j_v_i");
  TrackMatrixClose(fac.j_bg_i, ParseMatrix<15, 3>(jacs.At("j_bg_i")), atol, rtol, &max_abs,
                   &max_rel, "j_bg_i");
  TrackMatrixClose(fac.j_ba_i, ParseMatrix<15, 3>(jacs.At("j_ba_i")), atol, rtol, &max_abs,
                   &max_rel, "j_ba_i");
  TrackMatrixClose(fac.j_phi_j, ParseMatrix<15, 3>(jacs.At("j_phi_j")), atol, rtol, &max_abs,
                   &max_rel, "j_phi_j");
  TrackMatrixClose(fac.j_p_j, ParseMatrix<15, 3>(jacs.At("j_p_j")), atol, rtol, &max_abs, &max_rel,
                   "j_p_j");
  TrackMatrixClose(fac.j_v_j, ParseMatrix<15, 3>(jacs.At("j_v_j")), atol, rtol, &max_abs, &max_rel,
                   "j_v_j");
  TrackMatrixClose(fac.j_bg_j, ParseMatrix<15, 3>(jacs.At("j_bg_j")), atol, rtol, &max_abs,
                   &max_rel, "j_bg_j");
  TrackMatrixClose(fac.j_ba_j, ParseMatrix<15, 3>(jacs.At("j_ba_j")), atol, rtol, &max_abs,
                   &max_rel, "j_ba_j");

  std::cout << "[GOLDEN imu_preintegration] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

TEST(ModuleBGoldenTest, MatchesPythonVisionKltAndFlow) {
  const std::string raw = LoadFile(DISTA_MODULE_B_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const JsonValue& sec = root.At("vision_klt");
  const double coord_atol = sec.At("float32_coord_atol_px").AsDouble();
  const double lambda_rtol = sec.At("float32_lambda_rtol").AsDouble();
  const double f64_atol = sec.At("float64_atol").AsDouble();
  const double f64_rtol = sec.At("float64_rtol").AsDouble();

  const int w = sec.At("width_px").AsInt();
  const int h = sec.At("height_px").AsInt();
  const int num_levels = sec.At("num_levels").AsInt();
  const int radius = sec.At("window_radius_px").AsInt();

  std::vector<std::uint8_t> img_i;
  for (const auto& v : sec.At("image_i_u8").AsArray()) {
    img_i.push_back(static_cast<std::uint8_t>(v.AsInt()));
  }
  std::vector<std::uint8_t> img_j;
  for (const auto& v : sec.At("image_j_u8").AsArray()) {
    img_j.push_back(static_cast<std::uint8_t>(v.AsInt()));
  }

  dista::vio::KltConfig klt_cfg;
  klt_cfg.border_margin_px = 8;
  klt_cfg.num_pyramid_levels = num_levels;
  klt_cfg.window_radius_px = radius;
  const JsonValue& st_cfg_j = sec.At("structure_tensor_cfg");
  klt_cfg.structure_tensor.sigma_px = st_cfg_j.At("sigma_px").AsDouble();
  klt_cfg.structure_tensor.lambda_th = st_cfg_j.At("lambda_th").AsDouble();
  klt_cfg.structure_tensor.lambda_0 = st_cfg_j.At("lambda_0").AsDouble();

  dista::vio::ImagePyramid pyr_i;
  dista::vio::ImagePyramid pyr_j;
  pyr_i.Init(w, h, num_levels);
  pyr_j.Init(w, h, num_levels);
  ASSERT_TRUE(dista::vio::BuildImagePyramid(img_i.data(), w, h, num_levels, &pyr_i));
  ASSERT_TRUE(dista::vio::BuildImagePyramid(img_j.data(), w, h, num_levels, &pyr_j));

  double max_pyr_rel = 0.0;
  const auto& exp_shapes = sec.At("expected_pyramid_shapes").AsArray();
  const auto& exp_sums = sec.At("expected_pyramid_sums").AsArray();
  const auto& exp_samps = sec.At("expected_pyramid_samples").AsArray();
  for (int lvl = 0; lvl < num_levels; ++lvl) {
    const auto ul = static_cast<std::size_t>(lvl);
    const auto& lvl_img = pyr_i.levels[ul];
    EXPECT_EQ(lvl_img.height, exp_shapes[ul].AsArray()[0].AsInt());
    EXPECT_EQ(lvl_img.width, exp_shapes[ul].AsArray()[1].AsInt());
    double sum = 0.0;
    for (float px : lvl_img.data) {
      sum += static_cast<double>(px);
    }
    const double exp_sum = exp_sums[ul].AsDouble();
    max_pyr_rel = std::max(max_pyr_rel, std::fabs(sum - exp_sum) / std::fabs(exp_sum));
    EXPECT_LE(std::fabs(sum - exp_sum), 1e-3 * std::fabs(exp_sum));

    const auto& s = exp_samps[ul].AsArray();
    EXPECT_NEAR(lvl_img.At(0, 0), s[0].AsDouble(), 1e-4);
    EXPECT_NEAR(lvl_img.At(lvl_img.width / 2, lvl_img.height / 2), s[1].AsDouble(), 1e-4);
    EXPECT_NEAR(lvl_img.At(lvl_img.width - 1, lvl_img.height - 1), s[2].AsDouble(), 1e-4);
  }

  dista::vio::KltWorkspace ws;
  ASSERT_TRUE(ws.Init(w, h, klt_cfg));
  dista::vio::ComputeGradients(pyr_i.levels[0], &ws.ix_det, &ws.iy_det);

  const auto& fx_fy = sec.At("structure_tensor_fx_fy_px").AsArray();
  const double fx = fx_fy[0].AsDouble();
  const double fy = fx_fy[1].AsDouble();
  double max_lmin_rel = 0.0;
  double max_cov_rel = 0.0;
  for (const auto& q : sec.At("structure_tensor_queries").AsArray()) {
    const Eigen::Vector2d uv = ParseVector<2>(q.At("uv_px"));
    Eigen::Matrix2f m;
    float lmin = 0.0F;
    dista::vio::ComputeStructureTensor(ws.ix_det, ws.iy_det, static_cast<float>(uv.x()),
                                       static_cast<float>(uv.y()), radius, &m, &lmin, &ws.gx_patch,
                                       &ws.gy_patch);
    const double exp_lmin = q.At("expected_lambda_min").AsDouble();
    const double lrel = std::fabs(static_cast<double>(lmin) - exp_lmin) / std::fabs(exp_lmin);
    max_lmin_rel = std::max(max_lmin_rel, lrel);
    EXPECT_LE(lrel, lambda_rtol);
    const Eigen::Matrix2d exp_m = ParseMatrix<2, 2>(q.At("expected_M"));
    for (int r = 0; r < 2; ++r) {
      for (int c = 0; c < 2; ++c) {
        const double mr = std::fabs(static_cast<double>(m(r, c)) - exp_m(r, c)) /
                          std::max(std::fabs(exp_m(r, c)), 1.0);
        EXPECT_LE(mr, lambda_rtol);
      }
    }
    Eigen::Matrix2d cov;
    const bool has_cov =
        dista::vio::ComputeVisualCovariance(lmin, fx, fy, klt_cfg.structure_tensor, &cov);
    ASSERT_EQ(has_cov, !q.At("expected_cov_2x2").IsNull());
    if (has_cov) {
      double cov_abs = 0.0;
      TrackMatrixClose(cov, ParseMatrix<2, 2>(q.At("expected_cov_2x2")), 1e-12, lambda_rtol,
                       &cov_abs, &max_cov_rel, "vis_cov");
    }
  }

  std::vector<Eigen::Vector2f> pts_i;
  for (const auto& p : sec.At("klt_pts_i_px").AsArray()) {
    const auto v = ParseVector<2>(p);
    pts_i.emplace_back(static_cast<float>(v.x()), static_cast<float>(v.y()));
  }
  std::vector<Eigen::Vector2f> init_j;
  for (const auto& p : sec.At("klt_init_pts_j_px").AsArray()) {
    const auto v = ParseVector<2>(p);
    init_j.emplace_back(static_cast<float>(v.x()), static_cast<float>(v.y()));
  }

  dista::vio::KltTrackResult track_res;
  ASSERT_TRUE(
      dista::vio::TrackIcKltPyramid(pyr_i, pyr_j, pts_i, init_j, klt_cfg, true, &ws, &track_res));

  const auto& exp_pts_j = sec.At("expected_klt_pts_j_px").AsArray();
  const auto& exp_valid = sec.At("expected_klt_valid_mask").AsArray();
  const auto& exp_fb = sec.At("expected_klt_fb_error_px").AsArray();
  const auto& exp_klt_lmin = sec.At("expected_klt_lambda_min").AsArray();
  double max_coord_abs = 0.0;
  double max_fb_abs = 0.0;
  for (std::size_t i = 0U; i < pts_i.size(); ++i) {
    EXPECT_EQ(track_res.valid_mask[i] != 0U, exp_valid[i].AsBool());
    const Eigen::Vector2d ep = ParseVector<2>(exp_pts_j[i]);
    const double err_x = std::fabs(static_cast<double>(track_res.pts_j_px[i].x()) - ep.x());
    const double err_y = std::fabs(static_cast<double>(track_res.pts_j_px[i].y()) - ep.y());
    max_coord_abs = std::max(max_coord_abs, std::max(err_x, err_y));
    EXPECT_LE(err_x, coord_atol);
    EXPECT_LE(err_y, coord_atol);

    const double fb_diff =
        std::fabs(static_cast<double>(track_res.fb_error_px[i]) - exp_fb[i].AsDouble());
    max_fb_abs = std::max(max_fb_abs, fb_diff);
    EXPECT_LE(fb_diff, coord_atol);

    const double el = exp_klt_lmin[i].AsDouble();
    if (el > 0.0) {
      const double lr =
          std::fabs(static_cast<double>(track_res.lambda_min[i]) - el) / std::fabs(el);
      max_lmin_rel = std::max(max_lmin_rel, lr);
      EXPECT_LE(lr, lambda_rtol);
    } else {
      EXPECT_DOUBLE_EQ(static_cast<double>(track_res.lambda_min[i]), 0.0);
    }
  }

  const JsonValue& fl = sec.At("derotated_flow");
  klt_cfg.flow_huber_iters = fl.At("huber_iters").AsInt();
  klt_cfg.flow_huber_delta_rad_s = fl.At("huber_delta_rad_s").AsDouble();
  std::vector<Eigen::Vector2d> u_i;
  for (const auto& p : fl.At("u_bar_i").AsArray()) {
    u_i.push_back(ParseVector<2>(p));
  }
  std::vector<Eigen::Vector2d> u_j;
  for (const auto& p : fl.At("u_bar_j").AsArray()) {
    u_j.push_back(ParseVector<2>(p));
  }
  dista::vio::FlowExpansionResult flow_res;
  ASSERT_TRUE(dista::vio::ComputeDerotatedFlowAndExpansion(
      u_i, u_j, ParseMatrix<3, 3>(fl.At("d_r_cj_ci")), fl.At("dt_ij_s").AsDouble(), klt_cfg, &ws,
      &flow_res));
  double flow_abs = 0.0;
  double flow_rel = 0.0;
  EXPECT_EQ(flow_res.valid, fl.At("expected_valid").AsBool());
  TrackScalarClose(flow_res.alpha_x_s_inv, fl.At("expected_alpha_x_s_inv").AsDouble(), f64_atol,
                   f64_rtol, &flow_abs, &flow_rel, "alpha_x");
  TrackScalarClose(flow_res.alpha_y_s_inv, fl.At("expected_alpha_y_s_inv").AsDouble(), f64_atol,
                   f64_rtol, &flow_abs, &flow_rel, "alpha_y");
  TrackScalarClose(flow_res.alpha_z_s_inv, fl.At("expected_alpha_z_s_inv").AsDouble(), f64_atol,
                   f64_rtol, &flow_abs, &flow_rel, "alpha_z");
  TrackScalarClose(flow_res.expansion_rate_s_inv, fl.At("expected_expansion_rate_s_inv").AsDouble(),
                   f64_atol, f64_rtol, &flow_abs, &flow_rel, "expansion_rate");
  TrackScalarClose(flow_res.z_dot_over_z_s_inv, fl.At("expected_z_dot_over_z_s_inv").AsDouble(),
                   f64_atol, f64_rtol, &flow_abs, &flow_rel, "z_dot_over_z");
  const auto& exp_rf = fl.At("expected_residual_flow_s_inv").AsArray();
  ASSERT_EQ(flow_res.residual_flow_s_inv.size(), exp_rf.size());
  for (std::size_t i = 0U; i < exp_rf.size(); ++i) {
    TrackMatrixClose(flow_res.residual_flow_s_inv[i], ParseVector<2>(exp_rf[i]), f64_atol, f64_rtol,
                     &flow_abs, &flow_rel, "residual_flow");
  }

  std::cout << "[GOLDEN vision_klt] max_pyr_rel=" << max_pyr_rel
            << " max_coord_abs_px=" << max_coord_abs << " max_fb_abs_px=" << max_fb_abs
            << " max_lmin_rel=" << max_lmin_rel << " max_cov_rel=" << max_cov_rel
            << " flow_max_abs=" << flow_abs << " flow_max_rel=" << flow_rel << "\n";
}

TEST(ModuleBGoldenTest, MatchesPythonPlanarHomography) {
  const std::string raw = LoadFile(DISTA_MODULE_B_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const JsonValue& sec = root.At("planar_homography");
  const double atol = sec.At("atol").AsDouble();
  const double rtol = sec.At("rtol").AsDouble();
  double max_abs = 0.0;
  double max_rel = 0.0;

  const Eigen::Matrix3d r_bc = ParseMatrix<3, 3>(sec.At("r_bc"));
  const Eigen::Vector3d p_bc = ParseVector<3>(sec.At("p_bc"));
  const Eigen::Matrix3d r_i = ParseMatrix<3, 3>(sec.At("r_i"));
  const Eigen::Vector3d p_i = ParseVector<3>(sec.At("p_i"));
  const Eigen::Matrix3d r_j = ParseMatrix<3, 3>(sec.At("r_j"));
  const Eigen::Vector3d p_j = ParseVector<3>(sec.At("p_j"));
  const Eigen::Vector3d normal_w = ParseVector<3>(sec.At("normal_w"));
  const double d_m = sec.At("d_m").AsDouble();

  Eigen::Matrix3d h_ji;
  ASSERT_TRUE(
      dista::vio::ComputePlanarHomography(r_i, p_i, r_j, p_j, r_bc, p_bc, normal_w, d_m, &h_ji));
  TrackMatrixClose(h_ji, ParseMatrix<3, 3>(sec.At("expected_H_ji")), atol, rtol, &max_abs, &max_rel,
                   "H_ji");

  dista::vio::VisualFactorEvaluation vis;
  ASSERT_TRUE(dista::vio::EvaluateVisualResidualAndJacobians(
      r_i, p_i, r_j, p_j, r_bc, p_bc, normal_w, d_m, ParseVector<3>(sec.At("u_bar_i")),
      ParseVector<2>(sec.At("uv_bar_j")), &vis));
  TrackMatrixClose(vis.residual, ParseVector<2>(sec.At("expected_visual_residual")), atol, rtol,
                   &max_abs, &max_rel, "vis_residual");
  const JsonValue& jacs = sec.At("expected_visual_jacobians");
  TrackMatrixClose(vis.j_p_j, ParseMatrix<2, 3>(jacs.At("j_p_j")), atol, rtol, &max_abs, &max_rel,
                   "j_p_j");
  TrackMatrixClose(vis.j_phi_j, ParseMatrix<2, 3>(jacs.At("j_phi_j")), atol, rtol, &max_abs,
                   &max_rel, "j_phi_j");
  TrackMatrixClose(vis.j_p_i, ParseMatrix<2, 3>(jacs.At("j_p_i")), atol, rtol, &max_abs, &max_rel,
                   "j_p_i");
  TrackMatrixClose(vis.j_phi_i, ParseMatrix<2, 3>(jacs.At("j_phi_i")), atol, rtol, &max_abs,
                   &max_rel, "j_phi_i");
  TrackMatrixClose(vis.j_d, ParseMatrix<2, 1>(jacs.At("j_d")), atol, rtol, &max_abs, &max_rel,
                   "j_d");
  TrackMatrixClose(vis.j_xi_pi, ParseMatrix<2, 2>(jacs.At("j_xi_pi")), atol, rtol, &max_abs,
                   &max_rel, "j_xi_pi");

  std::vector<Eigen::Vector2d> inliers;
  for (const auto& p : sec.At("svd_inliers_u_bar_i").AsArray()) {
    inliers.push_back(ParseVector<2>(p));
  }
  dista::vio::HomographyDecompositionResult decomp;
  ASSERT_TRUE(dista::vio::DecomposeHomographyMalisVargas(
      h_ji, inliers, ParseMatrix<3, 3>(sec.At("d_r_cj_ci_imu")), dista::vio::InitializationConfig{},
      &decomp));
  EXPECT_EQ(decomp.valid, sec.At("expected_svd_valid").AsBool());
  TrackMatrixClose(decomp.r_cj_ci, ParseMatrix<3, 3>(sec.At("expected_svd_r_cj_ci")), atol, rtol,
                   &max_abs, &max_rel, "svd_r_cj_ci");
  TrackMatrixClose(decomp.n_ci, ParseVector<3>(sec.At("expected_svd_n_ci")), atol, rtol, &max_abs,
                   &max_rel, "svd_n_ci");
  TrackMatrixClose(decomp.t_over_d, ParseVector<3>(sec.At("expected_svd_t_over_d")), atol, rtol,
                   &max_abs, &max_rel, "svd_t_over_d");

  std::cout << "[GOLDEN planar_homography] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

dista::swf::PlaneState ParsePlaneState(const JsonValue& j) {
  dista::swf::PlaneState p;
  p.normal_w = ParseVector<3>(j.At("normal_w"));
  p.basis_bn = ParseMatrix<3, 2>(j.At("basis_bn"));
  p.d_m = j.At("d_m").AsDouble();
  return p;
}

dista::vio::ImuPreintegrationResult ParsePreintResult(const JsonValue& j) {
  dista::vio::ImuPreintegrationResult r;
  r.delta_r = ParseMatrix<3, 3>(j.At("delta_r"));
  r.delta_v_m_s = ParseVector<3>(j.At("delta_v_m_s"));
  r.delta_p_m = ParseVector<3>(j.At("delta_p_m"));
  r.dt_ij_s = j.At("dt_ij_s").AsDouble();
  r.covariance_15x15 = ParseMatrix<15, 15>(j.At("covariance_15x15"));
  r.covariance_9x9 = ParseMatrix<9, 9>(j.At("covariance_9x9"));
  r.bg_bar_rad_s = ParseVector<3>(j.At("bg_bar_rad_s"));
  r.ba_bar_m_s2 = ParseVector<3>(j.At("ba_bar_m_s2"));
  r.j_r_bg = ParseMatrix<3, 3>(j.At("j_r_bg"));
  r.j_v_bg = ParseMatrix<3, 3>(j.At("j_v_bg"));
  r.j_v_ba = ParseMatrix<3, 3>(j.At("j_v_ba"));
  r.j_p_bg = ParseMatrix<3, 3>(j.At("j_p_bg"));
  r.j_p_ba = ParseMatrix<3, 3>(j.At("j_p_ba"));
  r.imu_valid = j.At("imu_valid").AsBool();
  r.num_steps = j.At("num_steps").AsInt();
  return r;
}

Eigen::MatrixXd ParseDynamicMatrix(const JsonValue& val) {
  const auto& rows = val.AsArray();
  const auto r_cnt = static_cast<Eigen::Index>(rows.size());
  const auto c_cnt = r_cnt > 0 ? static_cast<Eigen::Index>(rows[0].AsArray().size()) : 0;
  Eigen::MatrixXd out(r_cnt, c_cnt);
  for (Eigen::Index r = 0; r < r_cnt; ++r) {
    const auto& cols = rows[static_cast<std::size_t>(r)].AsArray();
    for (Eigen::Index c = 0; c < c_cnt; ++c) {
      out(r, c) = cols[static_cast<std::size_t>(c)].AsDouble();
    }
  }
  return out;
}

Eigen::VectorXd ParseDynamicVector(const JsonValue& val) {
  const auto& arr = val.AsArray();
  Eigen::VectorXd out(static_cast<Eigen::Index>(arr.size()));
  for (Eigen::Index i = 0; i < out.size(); ++i) {
    out(i) = arr[static_cast<std::size_t>(i)].AsDouble();
  }
  return out;
}

std::string MarginStrategyToStr(dista::swf::MarginStrategy s) {
  return s == dista::swf::MarginStrategy::kMarginOld ? "MARGIN_OLD" : "MARGIN_SECOND_NEW";
}

std::string ResetReasonToStr(dista::swf::ResetReason r) {
  switch (r) {
    case dista::swf::ResetReason::kNone:
      return "NONE";
    case dista::swf::ResetReason::kVisualInlierDrop:
      return "VISUAL_INLIER_DROP";
    case dista::swf::ResetReason::kSonarStepJump:
      return "SONAR_STEP_JUMP";
    case dista::swf::ResetReason::kChi2DofBlowup:
      return "CHI2_DOF_BLOWUP";
    case dista::swf::ResetReason::kFrontendFlag:
      return "FRONTEND_FLAG";
  }
  return "UNKNOWN";
}

std::string GatingRejectReasonToStr(dista::swf::GatingRejectReason r) {
  switch (r) {
    case dista::swf::GatingRejectReason::kNone:
      return "";
    case dista::swf::GatingRejectReason::kClipped:
      return "CLIPPED";
    case dista::swf::GatingRejectReason::kNoCandidates:
      return "NO_CANDIDATES";
    case dista::swf::GatingRejectReason::kLowPsr:
      return "LOW_PSR";
    case dista::swf::GatingRejectReason::kInvalidFactor:
      return "INVALID_FACTOR";
    case dista::swf::GatingRejectReason::kMahaGate:
      return "MAHA_GATE";
    case dista::swf::GatingRejectReason::kSignMismatch:
      return "SIGN_MISMATCH";
    case dista::swf::GatingRejectReason::kDopplerGate:
      return "DOPPLER_GATE";
  }
  return "UNKNOWN";
}

void CheckPoseState(const dista::vio::PoseState& actual, const JsonValue& exp, double atol,
                    double rtol, double* max_abs, double* max_rel, const char* label) {
  const auto e = ParsePoseState(exp);
  TrackMatrixClose(actual.rotation_wb, e.rotation_wb, atol, rtol, max_abs, max_rel, label);
  TrackMatrixClose(actual.position_w_m, e.position_w_m, atol, rtol, max_abs, max_rel, label);
  TrackMatrixClose(actual.velocity_w_m_s, e.velocity_w_m_s, atol, rtol, max_abs, max_rel, label);
  TrackMatrixClose(actual.gyro_bias_rad_s, e.gyro_bias_rad_s, atol, rtol, max_abs, max_rel, label);
  TrackMatrixClose(actual.acc_bias_m_s2, e.acc_bias_m_s2, atol, rtol, max_abs, max_rel, label);
}

void CheckPlaneState(const dista::swf::PlaneState& actual, const JsonValue& exp, double atol,
                     double rtol, double* max_abs, double* max_rel, const char* label) {
  const auto e = ParsePlaneState(exp);
  TrackMatrixClose(actual.normal_w, e.normal_w, atol, rtol, max_abs, max_rel, label);
  TrackMatrixClose(actual.basis_bn, e.basis_bn, atol, rtol, max_abs, max_rel, label);
  TrackScalarClose(actual.d_m, e.d_m, atol, rtol, max_abs, max_rel, label);
}

void CheckSwfEstimate(const dista::swf::SwfEstimate& actual, const JsonValue& exp, double atol,
                      double rtol, double* max_abs, double* max_rel, const char* label) {
  EXPECT_EQ(actual.initialized, exp.At("initialized").AsBool()) << label;
  EXPECT_EQ(actual.distance_valid, exp.At("distance_valid").AsBool()) << label;
  EXPECT_EQ(actual.timestamp_boottime_ns, exp.At("timestamp_boottime_ns").AsInt64()) << label;
  EXPECT_EQ(actual.acoustic_accepted, exp.At("acoustic_accepted").AsBool()) << label;
  EXPECT_EQ(actual.visual_inliers, exp.At("visual_inliers").AsInt()) << label;
  EXPECT_EQ(actual.num_lm_iters, exp.At("num_lm_iters").AsInt()) << label;
  EXPECT_EQ(actual.window_len, exp.At("window_len").AsInt()) << label;
  EXPECT_EQ(actual.reset_triggered, exp.At("reset_triggered").AsBool()) << label;
  EXPECT_EQ(MarginStrategyToStr(actual.margin_strategy), exp.At("margin_strategy").AsString())
      << label;
  EXPECT_EQ(ResetReasonToStr(actual.reset_reason), exp.At("reset_reason").AsString()) << label;
  CheckPoseState(actual.state, exp.At("state"), atol, rtol, max_abs, max_rel, label);
  CheckPlaneState(actual.plane, exp.At("plane"), atol, rtol, max_abs, max_rel, label);
  TrackScalarClose(actual.dt_clock_s, exp.At("dt_clock_s").AsDouble(), atol, rtol, max_abs, max_rel,
                   label);
  TrackScalarClose(actual.d_perp_m, exp.At("d_perp_m").AsDouble(), atol, rtol, max_abs, max_rel,
                   label);
  // Decision Log D-15: sigma_d_m reflects sqrt(j^T H^{-1} j) with cond(H) * eps_mach ~ 1.35e-6
  // between LAPACK dsyevd and Householder tred2/tql2 (measured abs=3.09e-10, rel=1.46e-8).
  const double sigma_atol = std::max(atol, 1e-8);
  const double sigma_rtol = std::max(rtol, 1e-7);
  TrackScalarClose(actual.sigma_d_m, exp.At("sigma_d_m").AsDouble(), sigma_atol, sigma_rtol,
                   max_abs, max_rel, label);
  TrackScalarClose(actual.chi2_dof, exp.At("chi2_dof").AsDouble(), atol, rtol, max_abs, max_rel,
                   label);
}

void CheckEskfEstimate(const dista::swf::EskfEstimate& actual, const JsonValue& exp, double atol,
                       double rtol, double* max_abs, double* max_rel, const char* label) {
  EXPECT_EQ(actual.initialized, exp.At("initialized").AsBool()) << label;
  EXPECT_EQ(actual.timestamp_boottime_ns, exp.At("timestamp_boottime_ns").AsInt64()) << label;
  EXPECT_EQ(actual.acoustic_accepted, exp.At("acoustic_accepted").AsBool()) << label;
  EXPECT_EQ(actual.visual_inliers, exp.At("visual_inliers").AsInt()) << label;
  EXPECT_EQ(actual.clone_active, exp.At("clone_active").AsBool()) << label;
  CheckPoseState(actual.state, exp.At("state"), atol, rtol, max_abs, max_rel, label);
  CheckPlaneState(actual.plane, exp.At("plane"), atol, rtol, max_abs, max_rel, label);
  TrackScalarClose(actual.dt_clock_s, exp.At("dt_clock_s").AsDouble(), atol, rtol, max_abs, max_rel,
                   label);
  TrackScalarClose(actual.d_perp_m, exp.At("d_perp_m").AsDouble(), atol, rtol, max_abs, max_rel,
                   label);
  TrackScalarClose(actual.sigma_d_m, exp.At("sigma_d_m").AsDouble(), atol, rtol, max_abs, max_rel,
                   label);
  if (exp.AsObject().count("covariance_19x19") > 0U) {
    TrackMatrixClose(actual.covariance_19x19, ParseMatrix<19, 19>(exp.At("covariance_19x19")), atol,
                     rtol, max_abs, max_rel, label);
  }
}

dista::swf::KeyframeInput ParseSwfKeyframe(const JsonValue& j) {
  dista::swf::KeyframeInput kf;
  kf.frame_id = j.At("frame_id").AsInt64();
  kf.timestamp_boottime_ns = j.At("timestamp_boottime_ns").AsInt64();
  kf.gyro_at_kf_rad_s = ParseVector<3>(j.At("gyro_at_kf_rad_s"));
  if (!j.At("ref_frame_id").IsNull()) {
    kf.has_ref_frame_id = true;
    kf.ref_frame_id = j.At("ref_frame_id").AsInt64();
  }
  if (!j.At("imu_preint").IsNull()) {
    kf.has_imu_preint = true;
    kf.imu_preint = ParsePreintResult(j.At("imu_preint"));
  }
  const auto& vis_arr = j.At("visual_observations").AsArray();
  kf.num_visual_obs = vis_arr.size();
  for (std::size_t i = 0U; i < vis_arr.size(); ++i) {
    const auto& v = vis_arr[i];
    kf.visual_obs[i].track_id = v.At("track_id").AsInt64();
    kf.visual_obs[i].u_bar_i = ParseVector<2>(v.At("u_bar_i"));
    kf.visual_obs[i].u_bar_j = ParseVector<2>(v.At("u_bar_j"));
    kf.visual_obs[i].lambda_min = v.At("lambda_min").AsDouble();
    kf.visual_obs[i].fx_px = v.At("fx_px").AsDouble();
    kf.visual_obs[i].fy_px = v.At("fy_px").AsDouble();
  }
  const auto& ac_arr = j.At("acoustic_candidates").AsArray();
  if (!ac_arr.empty()) {
    kf.has_acoustic_packet = true;
    kf.acoustic_packet.timestamp_boottime_ns = kf.timestamp_boottime_ns;
    kf.acoustic_packet.is_unclipped = true;
    kf.acoustic_packet.has_temperature = true;
    kf.acoustic_packet.temperature_c = 25.0;
    kf.acoustic_packet.num_candidates = ac_arr.size();
    for (std::size_t i = 0U; i < ac_arr.size(); ++i) {
      kf.acoustic_packet.candidates[i].tau_echo_s = ac_arr[i].At("tau_echo_s").AsDouble();
      kf.acoustic_packet.candidates[i].psr = ac_arr[i].At("psr").AsDouble();
      kf.acoustic_packet.candidates[i].radial_vel_mps = ac_arr[i].At("radial_vel_mps").AsDouble();
    }
  }
  return kf;
}

TEST(ModuleCGolden, ManifoldAndParallelTransport) {
  const std::string raw = LoadFile(DISTA_MODULE_C_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const double atol = root.At("atol").AsDouble();
  const double rtol = root.At("rtol").AsDouble();
  const JsonValue& sec = root.At("manifold_and_pt");
  double max_abs = 0.0;
  double max_rel = 0.0;

  for (const char* name : {"small", "general", "antipodal"}) {
    const auto& c = sec.At("log_s2").At(name);
    Eigen::Vector3d out;
    ASSERT_TRUE(
        dista::vio::LogS2(ParseVector<3>(c.At("n_bar")), ParseVector<3>(c.At("n_hat")), &out));
    TrackMatrixClose(out, ParseVector<3>(c.At("expected")), atol, rtol, &max_abs, &max_rel, name);
  }
  for (const char* name : {"general", "antipodal"}) {
    const auto& c = sec.At("parallel_transport_rotation").At(name);
    Eigen::Matrix3d out;
    ASSERT_TRUE(dista::vio::ParallelTransportRotation(ParseVector<3>(c.At("n_old")),
                                                      ParseVector<3>(c.At("n_new")), &out));
    TrackMatrixClose(out, ParseMatrix<3, 3>(c.At("expected")), atol, rtol, &max_abs, &max_rel,
                     name);
  }
  {
    const auto& c = sec.At("parallel_transport_basis").At("general");
    Eigen::Matrix<double, 3, 2> out;
    ASSERT_TRUE(dista::vio::ParallelTransportBasis(ParseVector<3>(c.At("n_old")),
                                                   ParseVector<3>(c.At("n_new")),
                                                   ParseMatrix<3, 2>(c.At("b_old")), &out));
    TrackMatrixClose(out, ParseMatrix<3, 2>(c.At("expected")), atol, rtol, &max_abs, &max_rel,
                     "pt_basis_general");
  }
  {
    const auto& c = sec.At("parallel_transport_basis").At("multi_step");
    const auto& seq = c.At("n_seq").AsArray();
    const auto& exp_steps = c.At("expected_b_steps").AsArray();
    Eigen::Matrix<double, 3, 2> b_cur = ParseMatrix<3, 2>(c.At("b_init"));
    for (std::size_t i = 0U; i < exp_steps.size(); ++i) {
      Eigen::Matrix<double, 3, 2> b_next;
      ASSERT_TRUE(dista::vio::ParallelTransportBasis(ParseVector<3>(seq[i]),
                                                     ParseVector<3>(seq[i + 1U]), b_cur, &b_next));
      TrackMatrixClose(b_next, ParseMatrix<3, 2>(exp_steps[i]), atol, rtol, &max_abs, &max_rel,
                       "pt_basis_step");
      b_cur = b_next;
    }
  }
  {
    const auto& c = sec.At("plane_boxplus");
    Eigen::Vector3d n_out;
    Eigen::Matrix<double, 3, 2> b_out;
    double d_out = 0.0;
    ASSERT_TRUE(dista::vio::PlaneBoxplus(ParseVector<3>(c.At("normal_w")),
                                         ParseMatrix<3, 2>(c.At("basis_bn")),
                                         c.At("d_m").AsDouble(), ParseVector<2>(c.At("dxi_pi")),
                                         c.At("dd").AsDouble(), &n_out, &b_out, &d_out));
    TrackMatrixClose(n_out, ParseVector<3>(c.At("expected_normal_w")), atol, rtol, &max_abs,
                     &max_rel, "boxplus_n");
    TrackMatrixClose(b_out, ParseMatrix<3, 2>(c.At("expected_basis_bn")), atol, rtol, &max_abs,
                     &max_rel, "boxplus_b");
    TrackScalarClose(d_out, c.At("expected_d_m").AsDouble(), atol, rtol, &max_abs, &max_rel,
                     "boxplus_d");
  }
  {
    const auto& c = sec.At("plane_boxminus");
    Eigen::Vector2d dxi;
    double dd = 0.0;
    ASSERT_TRUE(dista::vio::PlaneBoxminus(
        ParseVector<3>(c.At("n_bar")), ParseMatrix<3, 2>(c.At("b_bar")), c.At("d_bar").AsDouble(),
        ParseVector<3>(c.At("n_hat")), c.At("d_hat").AsDouble(), &dxi, &dd));
    TrackMatrixClose(dxi, ParseVector<2>(c.At("expected_dxi_pi")), atol, rtol, &max_abs, &max_rel,
                     "boxminus_dxi");
    TrackScalarClose(dd, c.At("expected_dd").AsDouble(), atol, rtol, &max_abs, &max_rel,
                     "boxminus_dd");
  }
  {
    const auto& c = sec.At("wall_distance_and_jacobian");
    double d_perp = 0.0;
    Eigen::Matrix<double, 1, 9> j;
    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(
        ParseMatrix<3, 3>(c.At("r_wb")), ParseVector<3>(c.At("p_w")), ParseVector<3>(c.At("p_bc")),
        ParseVector<3>(c.At("normal_w")), ParseMatrix<3, 2>(c.At("basis_bn")),
        c.At("d_m").AsDouble(), &d_perp, &j));
    TrackScalarClose(d_perp, c.At("expected_d_perp_m").AsDouble(), atol, rtol, &max_abs, &max_rel,
                     "wall_d_perp");
    TrackMatrixClose(j, ParseMatrix<1, 9>(c.At("expected_j_d_perp_1x9")), atol, rtol, &max_abs,
                     &max_rel, "wall_j");
  }
  {
    const auto& c = sec.At("gauge_invariant_distance_sigma");
    double sigma = 0.0;
    ASSERT_TRUE(dista::vio::GaugeInvariantDistanceSigma(
        ParseMatrix<1, 9>(c.At("j_d_perp_1x9")), ParseMatrix<9, 9>(c.At("p_sub_9x9")), &sigma));
    TrackScalarClose(sigma, c.At("expected_sigma_d_m").AsDouble(), atol, rtol, &max_abs, &max_rel,
                     "gauge_sigma");
  }
  std::cout << "[GOLDEN modC_manifold] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

TEST(ModuleCGolden, FactorsAndJacobians) {
  const std::string raw = LoadFile(DISTA_MODULE_C_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const double atol = root.At("atol").AsDouble();
  const double rtol = root.At("rtol").AsDouble();
  const JsonValue& sec = root.At("factors_jacobians");
  double max_abs = 0.0;
  double max_rel = 0.0;

  // Huber & Cauchy.
  {
    const auto& hc = sec.At("huber_cauchy");
    const double hd = hc.At("huber_delta").AsDouble();
    for (const char* name : {"huber_inside", "huber_outside"}) {
      const auto& c = hc.At(name);
      const auto r = dista::swf::HuberLossAndWeight(c.At("sq_norm").AsDouble(), hd);
      TrackScalarClose(r.loss, c.At("loss").AsDouble(), atol, rtol, &max_abs, &max_rel, name);
      TrackScalarClose(r.weight, c.At("weight").AsDouble(), atol, rtol, &max_abs, &max_rel, name);
    }
    const double cd = hc.At("cauchy_delta").AsDouble();
    for (const char* name : {"cauchy_inside", "cauchy_outside"}) {
      const auto& c = hc.At(name);
      const auto r = dista::swf::CauchyLossAndWeight(c.At("sq_norm").AsDouble(), cd);
      TrackScalarClose(r.loss, c.At("loss").AsDouble(), atol, rtol, &max_abs, &max_rel, name);
      TrackScalarClose(r.weight, c.At("weight").AsDouble(), atol, rtol, &max_abs, &max_rel, name);
    }
  }

  // Acoustic variance.
  {
    const auto& av = sec.At("acoustic_variance");
    for (const char* name :
         {"valid_with_temp", "valid_no_temp", "clipped_reject", "low_psr_reject"}) {
      const auto& c = av.At(name);
      dista::swf::SwfConfig cfg;
      cfg.has_ambient_temp_sensor = c.At("has_ambient_temp_sensor").AsBool();
      const bool has_temp = !c.At("temp_c").IsNull();
      const double temp = has_temp ? c.At("temp_c").AsDouble() : 25.0;
      const double var = dista::swf::ComputeAcousticVarianceS2(
          c.At("tau_echo_s").AsDouble(), c.At("psr").AsDouble(), c.At("is_unclipped").AsBool(),
          has_temp, temp, cfg);
      if (c.AsObject().count("expected_is_inf") > 0U && c.At("expected_is_inf").AsBool()) {
        EXPECT_TRUE(std::isinf(var)) << name;
      } else {
        TrackScalarClose(var, c.At("expected_var_s2").AsDouble(), atol, rtol, &max_abs, &max_rel,
                         name);
      }
    }
  }

  // Acoustic exact, collocated, FEJ.
  const auto& ae = sec.At("acoustic_exact");
  const auto state_k = ParsePoseState(ae.At("state_k"));
  const auto plane_ac = ParsePlaneState(ae.At("plane"));
  const double dt_clock = ae.At("dt_clock_s").AsDouble();
  const double tau_echo = ae.At("tau_echo_s").AsDouble();
  const double dt_ak = ae.At("dt_ak_s").AsDouble();
  const Eigen::Vector3d gyro = ParseVector<3>(ae.At("gyro_meas_rad_s"));
  const double temp_c = ae.At("temp_c").AsDouble();

  auto check_ac = [&](const dista::swf::AcousticFactorEval& ev, const JsonValue& exp,
                      const char* label) {
    EXPECT_EQ(ev.valid, exp.At("valid").AsBool()) << label;
    TrackScalarClose(ev.residual, exp.At("residual").AsDouble(), atol, rtol, &max_abs, &max_rel,
                     label);
    TrackScalarClose(ev.tau_pred_s, exp.At("tau_pred_s").AsDouble(), atol, rtol, &max_abs, &max_rel,
                     label);
    TrackMatrixClose(ev.j_phi_k, ParseMatrix<1, 3>(exp.At("j_phi_k")), atol, rtol, &max_abs,
                     &max_rel, label);
    TrackMatrixClose(ev.j_p_k, ParseMatrix<1, 3>(exp.At("j_p_k")), atol, rtol, &max_abs, &max_rel,
                     label);
    TrackMatrixClose(ev.j_v_k, ParseMatrix<1, 3>(exp.At("j_v_k")), atol, rtol, &max_abs, &max_rel,
                     label);
    TrackMatrixClose(ev.j_bg_k, ParseMatrix<1, 3>(exp.At("j_bg_k")), atol, rtol, &max_abs, &max_rel,
                     label);
    TrackMatrixClose(ev.j_xi_pi, ParseMatrix<1, 2>(exp.At("j_xi_pi")), atol, rtol, &max_abs,
                     &max_rel, label);
    TrackMatrixClose(ev.j_d, ParseMatrix<1, 1>(exp.At("j_d")), atol, rtol, &max_abs, &max_rel,
                     label);
    TrackMatrixClose(ev.j_dt, ParseMatrix<1, 1>(exp.At("j_dt")), atol, rtol, &max_abs, &max_rel,
                     label);
  };

  {
    dista::swf::SwfConfig cfg;
    cfg.p_bs_m = ParseVector<3>(ae.At("p_bs_m"));
    cfg.p_bm_m = ParseVector<3>(ae.At("p_bm_m"));
    cfg.has_ambient_temp_sensor = true;
    dista::swf::AcousticFactorEval ev;
    ASSERT_TRUE(dista::swf::EvaluateAcousticFactor(state_k, plane_ac, dt_clock, tau_echo, dt_ak,
                                                   gyro, true, temp_c, cfg, nullptr, nullptr,
                                                   nullptr, &ev));
    check_ac(ev, ae.At("expected"), "acoustic_exact");

    const auto& af = sec.At("acoustic_fej");
    const auto fej_s = ParsePoseState(af.At("fej_state_k"));
    const auto fej_pl = ParsePlaneState(af.At("fej_plane"));
    const double fej_dt = af.At("fej_dt_clock_s").AsDouble();
    ASSERT_TRUE(dista::swf::EvaluateAcousticFactor(state_k, plane_ac, dt_clock, tau_echo, dt_ak,
                                                   gyro, true, temp_c, cfg, &fej_s, &fej_pl,
                                                   &fej_dt, &ev));
    check_ac(ev, af.At("expected"), "acoustic_fej");
  }
  {
    const auto& ac = sec.At("acoustic_collocated");
    dista::swf::SwfConfig cfg;
    const Eigen::Vector3d p_ba = ParseVector<3>(ac.At("p_ba_m"));
    cfg.p_bs_m = p_ba;
    cfg.p_bm_m = p_ba;
    cfg.use_collocated_approx = ac.At("use_collocated_approx").AsBool();
    cfg.collocated_min_range_m = ac.At("collocated_min_range_m").AsDouble();
    cfg.has_ambient_temp_sensor = true;
    dista::swf::AcousticFactorEval ev;
    ASSERT_TRUE(dista::swf::EvaluateAcousticFactor(state_k, plane_ac, dt_clock, tau_echo, dt_ak,
                                                   gyro, true, temp_c, cfg, nullptr, nullptr,
                                                   nullptr, &ev));
    check_ac(ev, ac.At("expected"), "acoustic_collocated");
  }

  // Visual normalized covariance.
  {
    const auto& vc = sec.At("visual_norm_cov");
    dista::swf::SwfConfig cfg;
    cfg.sigma_px = vc.At("sigma_px").AsDouble();
    cfg.lambda_0 = vc.At("lambda_0").AsDouble();
    cfg.lambda_th = vc.At("lambda_th").AsDouble();
    const double fx = vc.At("fx_px").AsDouble();
    const double fy = vc.At("fy_px").AsDouble();
    Eigen::Matrix2d cov;
    ASSERT_TRUE(dista::swf::ComputeVisualCovarianceNorm(vc.At("valid").At("lambda_min").AsDouble(),
                                                        fx, fy, cfg, &cov));
    TrackMatrixClose(cov, ParseMatrix<2, 2>(vc.At("valid").At("expected_cov_2x2")), atol, rtol,
                     &max_abs, &max_rel, "vis_norm_cov");
    EXPECT_FALSE(dista::swf::ComputeVisualCovarianceNorm(
        vc.At("below_lambda_th_reject").At("lambda_min").AsDouble(), fx, fy, cfg, &cov));
  }

  // Visual factor.
  {
    const auto& vf = sec.At("visual_factor");
    dista::swf::SwfConfig cfg;
    cfg.r_bc = ParseMatrix<3, 3>(vf.At("r_bc"));
    cfg.p_bc_m = ParseVector<3>(vf.At("p_bc_m"));
    dista::swf::VisualFactorEval ev;
    ASSERT_TRUE(dista::swf::EvaluateVisualFactor(
        ParsePoseState(vf.At("state_i")), ParsePoseState(vf.At("state_j")),
        ParsePlaneState(vf.At("plane")), ParseVector<2>(vf.At("u_bar_i")),
        ParseVector<2>(vf.At("uv_bar_j")), cfg, nullptr, nullptr, nullptr, &ev));
    const auto& e = vf.At("expected");
    EXPECT_EQ(ev.valid, e.At("valid").AsBool());
    TrackScalarClose(ev.z_i_m, e.At("z_i_m").AsDouble(), atol, rtol, &max_abs, &max_rel, "vis_zi");
    TrackScalarClose(ev.p_cj_z_m, e.At("p_cj_z_m").AsDouble(), atol, rtol, &max_abs, &max_rel,
                     "vis_pcjz");
    TrackMatrixClose(ev.residual, ParseVector<2>(e.At("residual")), atol, rtol, &max_abs, &max_rel,
                     "vis_res");
    TrackMatrixClose(ev.j_phi_i, ParseMatrix<2, 3>(e.At("j_phi_i")), atol, rtol, &max_abs, &max_rel,
                     "vis_j_phi_i");
    TrackMatrixClose(ev.j_p_i, ParseMatrix<2, 3>(e.At("j_p_i")), atol, rtol, &max_abs, &max_rel,
                     "vis_j_p_i");
    TrackMatrixClose(ev.j_phi_j, ParseMatrix<2, 3>(e.At("j_phi_j")), atol, rtol, &max_abs, &max_rel,
                     "vis_j_phi_j");
    TrackMatrixClose(ev.j_p_j, ParseMatrix<2, 3>(e.At("j_p_j")), atol, rtol, &max_abs, &max_rel,
                     "vis_j_p_j");
    TrackMatrixClose(ev.j_xi_pi, ParseMatrix<2, 2>(e.At("j_xi_pi")), atol, rtol, &max_abs, &max_rel,
                     "vis_j_xi_pi");
    TrackMatrixClose(ev.j_d, ParseMatrix<2, 1>(e.At("j_d")), atol, rtol, &max_abs, &max_rel,
                     "vis_j_d");
  }

  // IMU factor FEJ.
  {
    const auto& im = sec.At("imu_factor_fej");
    const auto fej_i = ParsePoseState(im.At("fej_state_i"));
    const auto fej_j = ParsePoseState(im.At("fej_state_j"));
    dista::vio::ImuFactorEvaluation ev;
    ASSERT_TRUE(dista::swf::EvaluateImuFactorFej(
        ParsePoseState(im.At("state_i")), ParsePoseState(im.At("state_j")),
        ParsePreintResult(im.At("preint")), ParseVector<3>(im.At("gravity_w")), &fej_i, &fej_j,
        &ev));
    const auto& e = im.At("expected");
    TrackMatrixClose(ev.residual, ParseVector<15>(e.At("residual")), atol, rtol, &max_abs, &max_rel,
                     "imu_res");
    TrackMatrixClose(ev.j_phi_i, ParseMatrix<15, 3>(e.At("j_phi_i")), atol, rtol, &max_abs,
                     &max_rel, "imu_j_phi_i");
    TrackMatrixClose(ev.j_p_i, ParseMatrix<15, 3>(e.At("j_p_i")), atol, rtol, &max_abs, &max_rel,
                     "imu_j_p_i");
    TrackMatrixClose(ev.j_v_i, ParseMatrix<15, 3>(e.At("j_v_i")), atol, rtol, &max_abs, &max_rel,
                     "imu_j_v_i");
    TrackMatrixClose(ev.j_bg_i, ParseMatrix<15, 3>(e.At("j_bg_i")), atol, rtol, &max_abs, &max_rel,
                     "imu_j_bg_i");
    TrackMatrixClose(ev.j_ba_i, ParseMatrix<15, 3>(e.At("j_ba_i")), atol, rtol, &max_abs, &max_rel,
                     "imu_j_ba_i");
    TrackMatrixClose(ev.j_phi_j, ParseMatrix<15, 3>(e.At("j_phi_j")), atol, rtol, &max_abs,
                     &max_rel, "imu_j_phi_j");
    TrackMatrixClose(ev.j_p_j, ParseMatrix<15, 3>(e.At("j_p_j")), atol, rtol, &max_abs, &max_rel,
                     "imu_j_p_j");
    TrackMatrixClose(ev.j_v_j, ParseMatrix<15, 3>(e.At("j_v_j")), atol, rtol, &max_abs, &max_rel,
                     "imu_j_v_j");
    TrackMatrixClose(ev.j_bg_j, ParseMatrix<15, 3>(e.At("j_bg_j")), atol, rtol, &max_abs, &max_rel,
                     "imu_j_bg_j");
    TrackMatrixClose(ev.j_ba_j, ParseMatrix<15, 3>(e.At("j_ba_j")), atol, rtol, &max_abs, &max_rel,
                     "imu_j_ba_j");
  }

  // IMU rechain.
  {
    const auto& rc = sec.At("imu_rechain");
    dista::vio::ImuPreintegrationResult out;
    ASSERT_TRUE(dista::swf::RechainImuPreintegration(ParsePreintResult(rc.At("preint_ab")),
                                                     ParsePreintResult(rc.At("preint_bc")),
                                                     dista::vio::ImuNoiseConfig{}, &out));
    const auto exp = ParsePreintResult(rc.At("expected_ac"));
    EXPECT_EQ(out.imu_valid, exp.imu_valid);
    EXPECT_EQ(out.num_steps, exp.num_steps);
    TrackScalarClose(out.dt_ij_s, exp.dt_ij_s, atol, rtol, &max_abs, &max_rel, "rechain_dt");
    TrackMatrixClose(out.delta_r, exp.delta_r, atol, rtol, &max_abs, &max_rel, "rechain_dr");
    TrackMatrixClose(out.delta_v_m_s, exp.delta_v_m_s, atol, rtol, &max_abs, &max_rel,
                     "rechain_dv");
    TrackMatrixClose(out.delta_p_m, exp.delta_p_m, atol, rtol, &max_abs, &max_rel, "rechain_dp");
    TrackMatrixClose(out.covariance_15x15, exp.covariance_15x15, atol, rtol, &max_abs, &max_rel,
                     "rechain_cov15");
    TrackMatrixClose(out.j_r_bg, exp.j_r_bg, atol, rtol, &max_abs, &max_rel, "rechain_jr_bg");
    TrackMatrixClose(out.j_v_bg, exp.j_v_bg, atol, rtol, &max_abs, &max_rel, "rechain_jv_bg");
    TrackMatrixClose(out.j_v_ba, exp.j_v_ba, atol, rtol, &max_abs, &max_rel, "rechain_jv_ba");
    TrackMatrixClose(out.j_p_bg, exp.j_p_bg, atol, rtol, &max_abs, &max_rel, "rechain_jp_bg");
    TrackMatrixClose(out.j_p_ba, exp.j_p_ba, atol, rtol, &max_abs, &max_rel, "rechain_jp_ba");
  }
  std::cout << "[GOLDEN modC_factors] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

TEST(ModuleCGolden, SwfLmAndSchurFej) {
  const std::string raw = LoadFile(DISTA_MODULE_C_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const double atol = root.At("atol").AsDouble();
  const double rtol = root.At("rtol").AsDouble();
  const JsonValue& sec = root.At("swf_lm_and_schur_fej");
  double max_abs = 0.0;
  double max_rel = 0.0;

  // 1. Gating + tie-break.
  {
    const auto& gc = sec.At("gating_case");
    dista::swf::SwfConfig cfg;
    cfg.has_ambient_temp_sensor = true;
    cfg.r_bc = Eigen::Matrix3d::Identity();
    const auto s = ParsePoseState(gc.At("state_k"));
    const auto pl = ParsePlaneState(gc.At("plane"));
    Eigen::Matrix<double, 19, 19> p_sub =
        ParseVector<19>(gc.At("p_sub_19_diag")).asDiagonal().toDenseMatrix();

    dista::swf::AcousticPacket pkt;
    pkt.is_unclipped = true;
    pkt.has_temperature = true;
    pkt.temperature_c = 25.0;
    const auto& cands = gc.At("candidates").AsArray();
    pkt.num_candidates = cands.size();
    for (std::size_t i = 0U; i < cands.size(); ++i) {
      pkt.candidates[i] = {cands[i].At("tau_echo_s").AsDouble(), cands[i].At("psr").AsDouble(),
                           cands[i].At("radial_vel_mps").AsDouble()};
    }
    dista::swf::GatingResult gr;
    ASSERT_TRUE(dista::swf::GateAcousticCandidates(
        s, pl, 0.0, p_sub, pkt, 0.0, Eigen::Vector3d::Zero(), true,
        gc.At("prev_accepted_tau_s").AsDouble(), gc.At("prev_accepted_dt_s").AsDouble(), cfg, &gr));
    const auto& exp = gc.At("expected");
    EXPECT_EQ(gr.accepted, exp.At("accepted").AsBool());
    EXPECT_EQ(gr.candidate_idx, exp.At("candidate_idx").AsInt());
    EXPECT_EQ(GatingRejectReasonToStr(gr.reject_reason), exp.At("reject_reason").AsString());
    TrackScalarClose(gr.mahalanobis_sq, exp.At("mahalanobis_sq").AsDouble(), atol, rtol, &max_abs,
                     &max_rel, "gate_maha");
    TrackScalarClose(gr.nll, exp.At("nll").AsDouble(), atol, rtol, &max_abs, &max_rel, "gate_nll");

    const auto& tb = gc.At("tie_break");
    const auto& tb_cands = tb.At("candidates").AsArray();
    pkt.num_candidates = tb_cands.size();
    for (std::size_t i = 0U; i < tb_cands.size(); ++i) {
      pkt.candidates[i] = {tb_cands[i].At("tau_echo_s").AsDouble(),
                           tb_cands[i].At("psr").AsDouble(),
                           tb_cands[i].At("radial_vel_mps").AsDouble()};
    }
    ASSERT_TRUE(dista::swf::GateAcousticCandidates(
        s, pl, 0.0, p_sub, pkt, 0.0, Eigen::Vector3d::Zero(), true,
        gc.At("prev_accepted_tau_s").AsDouble(), gc.At("prev_accepted_dt_s").AsDouble(), cfg, &gr));
    const auto& tb_exp = tb.At("expected");
    EXPECT_EQ(gr.accepted, tb_exp.At("accepted").AsBool());
    EXPECT_EQ(gr.candidate_idx, tb_exp.At("candidate_idx").AsInt());
    TrackScalarClose(gr.mahalanobis_sq, tb_exp.At("mahalanobis_sq").AsDouble(), atol, rtol,
                     &max_abs, &max_rel, "tie_maha");
    TrackScalarClose(gr.nll, tb_exp.At("nll").AsDouble(), atol, rtol, &max_abs, &max_rel,
                     "tie_nll");
  }

  // 2. Schur FEJ unanchored.
  {
    const auto& sf = sec.At("schur_fej_unanchored");
    dista::swf::SchurFejOutput out;
    ASSERT_TRUE(dista::swf::MarginalizeSchurFej(
        ParseDynamicMatrix(sf.At("lambda_full")), ParseDynamicVector(sf.At("g_full")),
        sf.At("m_dim").AsInt(), sf.At("svd_eps").AsDouble(), &out));
    EXPECT_EQ(out.num_zeroed, sf.At("expected_num_zeroed").AsInt());
    const double schur_atol = std::max(atol, 1e-6);
    const Eigen::MatrixXd exp_lp = ParseDynamicMatrix(sf.At("expected_lambda_p_trunc"));
    const Eigen::VectorXd exp_gp = ParseDynamicVector(sf.At("expected_g_p_trunc"));
    TrackMatrixClose(out.lambda_p_trunc, exp_lp, schur_atol, rtol, &max_abs, &max_rel,
                     "schur_lambda_p");
    TrackMatrixClose(out.g_p_trunc, exp_gp, schur_atol, rtol, &max_abs, &max_rel, "schur_g_p");
    TrackMatrixClose(out.eigenvalues, ParseDynamicVector(sf.At("expected_eigenvalues")), schur_atol,
                     rtol, &max_abs, &max_rel, "schur_eig");
    EXPECT_LT((out.lambda_p_trunc - exp_lp).norm() / exp_lp.norm(), 1e-12);
    EXPECT_LT((out.g_p_trunc - exp_gp).norm() / std::max(1.0, exp_gp.norm()), 1e-11);
    const Eigen::MatrixXd n_r = ParseDynamicMatrix(sf.At("gauge_nullspace_r"));
    const double rel_leak = (out.lambda_p_trunc * n_r).norm() / out.lambda_p_trunc.norm();
    EXPECT_LT(rel_leak, 1e-12);
  }

  // 3. SWF solve cycle.
  {
    const auto& sc = sec.At("swf_solve_cycle");
    dista::swf::SwfConfig cfg;
    cfg.has_ambient_temp_sensor = true;
    cfg.window_size = sc.At("window_size").AsInt();
    cfg.lm_max_iters = sc.At("lm_max_iters").AsInt();
    cfg.r_bc = ParseMatrix<3, 3>(sc.At("r_bc"));
    cfg.p_bc_m = ParseVector<3>(sc.At("p_bc_m"));

    dista::swf::SwfBackend swf;
    ASSERT_TRUE(swf.Init(cfg));
    dista::swf::SwfEstimate est;
    ASSERT_TRUE(swf.InitializeStatic(
        ParsePoseState(sc.At("init_state")), ParsePlaneState(sc.At("init_plane")),
        sc.At("init_t_ns").AsInt64(), 0, 0.0, false, cfg.init_normal_prior_sigma_rad, 0.05, &est));
    CheckSwfEstimate(est, sc.At("expected_init"), atol, rtol, &max_abs, &max_rel, "swf_init");
    for (const auto& kf_j : sc.At("keyframes").AsArray()) {
      ASSERT_TRUE(swf.ProcessKeyframe(ParseSwfKeyframe(kf_j), &est));
    }
    CheckSwfEstimate(est, sc.At("expected_final"), atol, rtol, &max_abs, &max_rel, "swf_final");
  }
  std::cout << "[GOLDEN modC_swf_schur] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

TEST(ModuleCGolden, SwfPartialReset) {
  const std::string raw = LoadFile(DISTA_MODULE_C_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const double atol = root.At("atol").AsDouble();
  const double rtol = root.At("rtol").AsDouble();
  const auto& sc = root.At("swf_lm_and_schur_fej").At("swf_solve_cycle");
  const auto& pr = root.At("swf_partial_reset");
  double max_abs = 0.0;
  double max_rel = 0.0;

  dista::swf::SwfConfig cfg;
  cfg.has_ambient_temp_sensor = true;
  cfg.window_size = sc.At("window_size").AsInt();
  cfg.lm_max_iters = sc.At("lm_max_iters").AsInt();
  cfg.r_bc = ParseMatrix<3, 3>(sc.At("r_bc"));
  cfg.p_bc_m = ParseVector<3>(sc.At("p_bc_m"));

  dista::swf::SwfBackend swf;
  ASSERT_TRUE(swf.Init(cfg));
  dista::swf::SwfEstimate est;
  ASSERT_TRUE(swf.InitializeStatic(
      ParsePoseState(sc.At("init_state")), ParsePlaneState(sc.At("init_plane")),
      sc.At("init_t_ns").AsInt64(), 0, 0.0, false, cfg.init_normal_prior_sigma_rad, 0.05, &est));
  for (const auto& kf_j : sc.At("keyframes").AsArray()) {
    ASSERT_TRUE(swf.ProcessKeyframe(ParseSwfKeyframe(kf_j), &est));
  }
  CheckSwfEstimate(est, pr.At("pre_reset"), atol, rtol, &max_abs, &max_rel, "pre_reset");

  dista::swf::AcousticPacket pkt;
  pkt.timestamp_boottime_ns = pr.At("expected_post_reset").At("timestamp_boottime_ns").AsInt64();
  pkt.is_unclipped = true;
  pkt.has_temperature = true;
  pkt.temperature_c = 25.0;
  pkt.num_candidates = 1U;
  pkt.candidates[0] = {pr.At("reset_sonar_tau_echo_s").AsDouble(),
                       pr.At("reset_sonar_psr").AsDouble(), 0.0};
  dista::swf::KeyframeInput kf_reset;
  kf_reset.frame_id = 3;
  kf_reset.timestamp_boottime_ns = pkt.timestamp_boottime_ns;
  kf_reset.is_keyframe = true;
  kf_reset.has_imu_preint = false;
  kf_reset.has_ref_frame_id = true;
  kf_reset.ref_frame_id = 2;
  kf_reset.num_visual_obs = 0U;
  kf_reset.gyro_at_kf_rad_s = Eigen::Vector3d::Zero();
  kf_reset.inlier_ratio_model = 0.1;
  kf_reset.plane_switch_detected_frontend = true;
  kf_reset.has_acoustic_packet = true;
  kf_reset.acoustic_packet = pkt;
  ASSERT_TRUE(swf.ProcessKeyframe(kf_reset, &est));
  CheckSwfEstimate(est, pr.At("expected_post_reset"), atol, rtol, &max_abs, &max_rel, "post_reset");
  std::cout << "[GOLDEN modC_partial_reset] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

TEST(ModuleCGolden, AdaptiveEskf) {
  const std::string raw = LoadFile(DISTA_MODULE_C_GOLDEN_PATH);
  const JsonValue root = JsonParser(raw).Parse();
  const double atol = root.At("atol").AsDouble();
  const double rtol = root.At("rtol").AsDouble();
  const auto& sec = root.At("adaptive_eskf");
  const auto& snaps = sec.At("snapshots");
  double max_abs = 0.0;
  double max_rel = 0.0;

  dista::swf::EskfConfig cfg;
  cfg.swf.has_ambient_temp_sensor = true;
  cfg.swf.r_bc = ParseMatrix<3, 3>(sec.At("r_bc"));
  cfg.swf.p_bc_m = ParseVector<3>(sec.At("p_bc_m"));

  dista::swf::AdaptiveEskf eskf;
  ASSERT_TRUE(eskf.Init(cfg));
  dista::swf::EskfEstimate est;
  ASSERT_TRUE(eskf.Initialize(ParsePoseState(sec.At("init_state")),
                              ParsePlaneState(sec.At("init_plane")), sec.At("init_t_ns").AsInt64(),
                              sec.At("init_dt_clock_s").AsDouble(), nullptr, &est));
  CheckEskfEstimate(est, snaps.At("after_init"), atol, rtol, &max_abs, &max_rel, "eskf_init");

  for (const auto& step : sec.At("imu_steps").AsArray()) {
    ASSERT_TRUE(eskf.PredictFromImuSample(ParseVector<3>(step.At("gyro_rad_s")),
                                          ParseVector<3>(step.At("acc_m_s2")),
                                          step.At("dt_s").AsDouble()));
  }
  ASSERT_TRUE(eskf.PredictFromPreintegration(ParsePreintResult(sec.At("preint_segment"))));
  ASSERT_TRUE(eskf.ClonePose());
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  CheckEskfEstimate(est, snaps.At("after_clone_pose"), atol, rtol, &max_abs, &max_rel,
                    "eskf_clone");

  const auto& cp = sec.At("clone_predict_step");
  ASSERT_TRUE(eskf.PredictFromImuSample(ParseVector<3>(cp.At("gyro_rad_s")),
                                        ParseVector<3>(cp.At("acc_m_s2")),
                                        cp.At("dt_s").AsDouble()));
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  CheckEskfEstimate(est, snaps.At("before_visual_update"), atol, rtol, &max_abs, &max_rel,
                    "eskf_before_vis");

  const auto& vis_arr = sec.At("visual_observations").AsArray();
  std::vector<dista::swf::VisualObservation> vis_obs(vis_arr.size());
  for (std::size_t i = 0U; i < vis_arr.size(); ++i) {
    vis_obs[i].track_id = vis_arr[i].At("track_id").AsInt64();
    vis_obs[i].u_bar_i = ParseVector<2>(vis_arr[i].At("u_bar_i"));
    vis_obs[i].u_bar_j = ParseVector<2>(vis_arr[i].At("u_bar_j"));
    vis_obs[i].lambda_min = vis_arr[i].At("lambda_min").AsDouble();
    vis_obs[i].fx_px = vis_arr[i].At("fx_px").AsDouble();
    vis_obs[i].fy_px = vis_arr[i].At("fy_px").AsDouble();
  }
  const int vis_inliers = eskf.UpdateVisual(vis_obs.data(), vis_obs.size());
  EXPECT_EQ(vis_inliers, sec.At("expected_visual_inliers").AsInt());
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  CheckEskfEstimate(est, snaps.At("after_visual_update"), atol, rtol, &max_abs, &max_rel,
                    "eskf_after_vis");

  eskf.MarginalizeClone();
  const auto& ap = sec.At("acoustic_packet");
  dista::swf::AcousticPacket pkt;
  pkt.timestamp_boottime_ns = ap.At("timestamp_boottime_ns").AsInt64();
  pkt.is_unclipped = ap.At("is_unclipped").AsBool();
  pkt.has_temperature = true;
  pkt.temperature_c = ap.At("temperature_c").AsDouble();
  const auto& cands = ap.At("candidates").AsArray();
  pkt.num_candidates = cands.size();
  for (std::size_t i = 0U; i < cands.size(); ++i) {
    pkt.candidates[i] = {cands[i].At("tau_echo_s").AsDouble(), cands[i].At("psr").AsDouble(),
                         cands[i].At("radial_vel_mps").AsDouble()};
  }
  const bool ac_ok = eskf.UpdateAcoustic(pkt, ap.At("dt_ak_s").AsDouble(),
                                         ParseVector<3>(ap.At("gyro_meas_rad_s")));
  EXPECT_EQ(ac_ok, sec.At("expected_acoustic_accepted").AsBool());
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  CheckEskfEstimate(est, snaps.At("after_acoustic_update"), atol, rtol, &max_abs, &max_rel,
                    "eskf_after_ac");
  std::cout << "[GOLDEN modC_eskf] max_abs=" << max_abs << " max_rel=" << max_rel << "\n";
}

}  // namespace
