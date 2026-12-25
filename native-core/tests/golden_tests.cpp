#include <gtest/gtest.h>

#include <cmath>
#include <complex>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "dista/dsp/chirp_generator.hpp"
#include "dista/dsp/sonar_dsp.hpp"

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

}  // namespace
