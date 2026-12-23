#pragma once

#include <cstdint>
#include <vector>

namespace dista::dsp {

enum class WindowType : std::uint8_t {
  kHann = 0,
  kTukey = 1,
};

struct ChirpConfig {
  int sample_rate_hz = 48000;
  double f0_hz = 16000.0;
  double bandwidth_hz = 4000.0;
  double chirp_duration_s = 0.005;
  // 25 ms gap prevents Up-chirp wall echoes (up to ~4.3 m) from colliding with Down-chirp DP.
  double inter_chirp_gap_s = 0.025;
  double amplitude = 0.8;
  // Hann window suppresses matched-filter autocorrelation sidelobes below -31 dB (Proposal §1.2).
  WindowType window_type = WindowType::kHann;
  double tukey_alpha = 0.25;

  [[nodiscard]] int NumSamples() const;
  [[nodiscard]] int GapSamples() const;
  [[nodiscard]] bool IsValid() const;
};

struct ProfilingConfig {
  int sample_rate_hz = 48000;
  double f_start_hz = 15000.0;
  double f_end_hz = 22000.0;
  double sweep_duration_s = 0.100;
  double amplitude = 0.8;
  double tukey_alpha = 0.10;

  [[nodiscard]] int NumSamples() const;
  [[nodiscard]] bool IsValid() const;
};

// Pure C++17 deterministic waveform generator matching research/src/dista_research/chirp.py.
[[nodiscard]] std::vector<float> GenerateUpChirp(const ChirpConfig& cfg);
[[nodiscard]] std::vector<float> GenerateDownChirp(const ChirpConfig& cfg);
[[nodiscard]] std::vector<float> GenerateUpDownPair(const ChirpConfig& cfg);
[[nodiscard]] std::vector<float> GenerateProfilingSweep(const ProfilingConfig& cfg);

}  // namespace dista::dsp
