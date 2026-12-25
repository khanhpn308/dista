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

}  // namespace
