#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "dista/dsp/chirp_generator.hpp"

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
  chirp_cfg.window_type = dista::dsp::WindowType::kTukey;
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

}  // namespace
