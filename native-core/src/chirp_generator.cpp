#include "dista/dsp/chirp_generator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace dista::dsp {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxDurationSeconds = 10.0;

std::vector<double> MakeHannWindow(int num_samples) {
  std::vector<double> w(static_cast<std::size_t>(num_samples), 1.0);
  if (num_samples <= 1) {
    return w;
  }
  const auto denom = static_cast<double>(num_samples - 1);
  for (int i = 0; i < num_samples; ++i) {
    w.at(static_cast<std::size_t>(i)) =
        0.5 * (1.0 - std::cos(2.0 * kPi * static_cast<double>(i) / denom));
  }
  return w;
}

std::vector<double> MakeWindow(int num_samples, WindowType type, double tukey_alpha) {
  std::vector<double> w(static_cast<std::size_t>(num_samples), 1.0);
  if (num_samples <= 1) {
    return w;
  }
  if (type == WindowType::kHann || tukey_alpha >= 1.0) {
    return MakeHannWindow(num_samples);
  }
  if (tukey_alpha <= 0.0) {
    return w;
  }
  const auto denom = static_cast<double>(num_samples - 1);
  const double edge = 0.5 * tukey_alpha * denom;
  for (int i = 0; i < num_samples; ++i) {
    const auto n = static_cast<double>(i);
    if (n < edge) {
      w.at(static_cast<std::size_t>(i)) =
          0.5 * (1.0 + std::cos(kPi * (2.0 * n / (tukey_alpha * denom) - 1.0)));
    } else if (n > denom - edge) {
      w.at(static_cast<std::size_t>(i)) =
          0.5 * (1.0 + std::cos(kPi * (2.0 * (denom - n) / (tukey_alpha * denom) - 1.0)));
    }
  }
  return w;
}

std::vector<float> GenerateLfmChirp(int sample_rate_hz, int num_samples, double f_start_hz,
                                    double f_end_hz, double amplitude, WindowType window_type,
                                    double tukey_alpha) {
  std::vector<float> out(static_cast<std::size_t>(num_samples), 0.0F);
  const auto fs = static_cast<double>(sample_rate_hz);
  const double duration_s = static_cast<double>(num_samples) / fs;
  const double mu = (f_end_hz - f_start_hz) / duration_s;
  const std::vector<double> window = MakeWindow(num_samples, window_type, tukey_alpha);

  for (int i = 0; i < num_samples; ++i) {
    const double t = static_cast<double>(i) / fs;
    const double phase = 2.0 * kPi * (f_start_hz * t + 0.5 * mu * t * t);
    const double value = amplitude * window.at(static_cast<std::size_t>(i)) * std::cos(phase);
    out.at(static_cast<std::size_t>(i)) = static_cast<float>(value);
  }
  return out;
}

}  // namespace

int ChirpConfig::NumSamples() const {
  return static_cast<int>(std::llround(chirp_duration_s * static_cast<double>(sample_rate_hz)));
}

int ChirpConfig::GapSamples() const {
  return static_cast<int>(std::llround(inter_chirp_gap_s * static_cast<double>(sample_rate_hz)));
}

bool ChirpConfig::IsValid() const {
  const double nyquist = 0.5 * static_cast<double>(sample_rate_hz);
  return sample_rate_hz > 0 && std::isfinite(f0_hz) && std::isfinite(bandwidth_hz) &&
         std::isfinite(chirp_duration_s) && std::isfinite(inter_chirp_gap_s) &&
         std::isfinite(amplitude) && std::isfinite(tukey_alpha) && f0_hz > 0.0 &&
         bandwidth_hz > 0.0 && (f0_hz + bandwidth_hz) < nyquist && chirp_duration_s > 0.0 &&
         chirp_duration_s <= kMaxDurationSeconds && inter_chirp_gap_s >= 0.0 &&
         inter_chirp_gap_s <= kMaxDurationSeconds && amplitude > 0.0 && amplitude <= 1.0 &&
         tukey_alpha >= 0.0 && tukey_alpha <= 1.0 && NumSamples() > 0;
}

int ProfilingConfig::NumSamples() const {
  return static_cast<int>(std::llround(sweep_duration_s * static_cast<double>(sample_rate_hz)));
}

bool ProfilingConfig::IsValid() const {
  const double nyquist = 0.5 * static_cast<double>(sample_rate_hz);
  return sample_rate_hz > 0 && std::isfinite(f_start_hz) && std::isfinite(f_end_hz) &&
         std::isfinite(sweep_duration_s) && std::isfinite(amplitude) &&
         std::isfinite(tukey_alpha) && f_start_hz > 0.0 && f_end_hz > f_start_hz &&
         f_end_hz < nyquist && sweep_duration_s > 0.0 && sweep_duration_s <= kMaxDurationSeconds &&
         amplitude > 0.0 && amplitude <= 1.0 && tukey_alpha >= 0.0 && tukey_alpha <= 1.0 &&
         NumSamples() > 0;
}

std::vector<float> GenerateUpChirp(const ChirpConfig& cfg) {
  if (!cfg.IsValid()) {
    return {};
  }
  return GenerateLfmChirp(cfg.sample_rate_hz, cfg.NumSamples(), cfg.f0_hz,
                          cfg.f0_hz + cfg.bandwidth_hz, cfg.amplitude, cfg.window_type,
                          cfg.tukey_alpha);
}

std::vector<float> GenerateDownChirp(const ChirpConfig& cfg) {
  if (!cfg.IsValid()) {
    return {};
  }
  return GenerateLfmChirp(cfg.sample_rate_hz, cfg.NumSamples(), cfg.f0_hz + cfg.bandwidth_hz,
                          cfg.f0_hz, cfg.amplitude, cfg.window_type, cfg.tukey_alpha);
}

std::vector<float> GenerateUpDownPair(const ChirpConfig& cfg) {
  if (!cfg.IsValid()) {
    return {};
  }
  const std::vector<float> up = GenerateUpChirp(cfg);
  const std::vector<float> down = GenerateDownChirp(cfg);
  const auto gap = static_cast<std::size_t>(std::max(0, cfg.GapSamples()));

  std::vector<float> pair;
  pair.reserve(up.size() + gap + down.size());
  pair.insert(pair.end(), up.begin(), up.end());
  pair.insert(pair.end(), gap, 0.0F);
  pair.insert(pair.end(), down.begin(), down.end());
  return pair;
}

std::vector<float> GenerateProfilingSweep(const ProfilingConfig& cfg) {
  if (!cfg.IsValid()) {
    return {};
  }
  return GenerateLfmChirp(cfg.sample_rate_hz, cfg.NumSamples(), cfg.f_start_hz, cfg.f_end_hz,
                          cfg.amplitude, WindowType::kTukey, cfg.tukey_alpha);
}

}  // namespace dista::dsp
