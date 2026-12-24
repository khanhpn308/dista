#pragma once

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "dista/dsp/chirp_generator.hpp"
#include "dista/rt/spsc_ring_buffer.hpp"

namespace dista::dsp {

// Typed configuration for Module A Active Sonar DSP (docs/module_a_implementation_spec.md).
// Mirrors research/src/dista_research/config.py::SonarDspConfig identically.
struct SonarDspConfig {
  ChirpConfig chirp;
  double period_s = 0.160;
  std::size_t fft_size = 16384U;
  double temperature_c = 25.0;
  double speaker_mic_baseline_m = 0.14;
  double clip_threshold_ratio = 0.95;
  double full_scale_amplitude = 1.0;
  double direct_path_exclusion_s = 0.0015;
  double min_wall_distance_m = 0.30;
  double max_wall_distance_m = 4.50;
  bool use_gcc_phat = false;
  double gcc_phat_eps = 1e-12;
  std::size_t static_stack_size = 5U;
  std::size_t motion_stack_size = 1U;
  double motion_vel_threshold_mps = 0.05;
  int max_phase_jitter_samples = 10;
  std::size_t cfar_guard_half = 32U;
  std::size_t cfar_ref_half = 128U;
  double cfar_rank_ratio = 0.75;
  double cfar_alpha = 1.30;
  std::size_t nms_radius_samples = 24U;
  std::size_t max_candidates = 8U;
  std::size_t psr_guard_samples = 40U;
  std::size_t psr_ref_samples = 200U;
  double min_wall_psr = 5.0;
  double max_pair_lag_diff_s = 0.0025;
  double max_pair_amp_ratio = 3.0;
  double omp_fwhm_trigger_ratio = 1.3;
  std::size_t omp_max_paths = 3U;
  double omp_residual_tol = 0.05;
  std::size_t omp_gate_half_samples = 48U;
  std::size_t omp_grid_half_samples = 24U;
  double omp_grid_step_samples = 0.5;

  [[nodiscard]] int PeriodSamples() const;
  [[nodiscard]] int InterPairSamples() const;
  [[nodiscard]] bool IsValid() const;
};

struct PeakCandidate {
  std::size_t sample_idx = 0U;
  double sub_sample_idx = 0.0;
  double tau_s = 0.0;
  double amplitude = 0.0;
  double psr = 0.0;
  double fwhm_samples = 0.0;
  bool omp_refined = false;
};

struct PairedCandidate {
  double tau_echo_s = 0.0;
  double distance_m = 0.0;
  // Closing/approaching speed positive: v_r = -d_perp_dot = +n^T v_k.
  double radial_vel_mps = 0.0;
  double psr_up = 0.0;
  double psr_down = 0.0;
  double psr = 0.0;
  double amp_up = 0.0;
  double amp_down = 0.0;
  double lag_up_samples = 0.0;
  double lag_down_samples = 0.0;
  double fwhm_up_samples = 0.0;
  double fwhm_down_samples = 0.0;
  bool omp_refined = false;
};

static constexpr std::size_t kMaxSonarCandidates = 16U;

struct SonarFrameOutput {
  std::int64_t timestamp_boottime_ns = 0;
  bool is_unclipped = false;
  float max_abs_amplitude = 0.0F;
  std::size_t stack_depth_used = 0U;
  bool has_dp_up = false;
  PeakCandidate dp_up;
  bool has_dp_down = false;
  PeakCandidate dp_down;
  std::size_t num_candidates = 0U;
  std::array<PairedCandidate, kMaxSonarCandidates> candidates{};
};

struct OmpPath {
  double sub_sample_idx = 0.0;
  double amplitude = 0.0;
};

struct RawClipResult {
  bool is_unclipped = false;
  float max_abs_amplitude = 0.0F;
};

[[nodiscard]] double SpeedOfSoundMps(double temperature_c) noexcept;
[[nodiscard]] RawClipResult CheckRawClipping(const float* samples, std::size_t count,
                                             double clip_threshold_ratio,
                                             double full_scale_amplitude) noexcept;
[[nodiscard]] double ParabolicPeakInterp(const double* envelope, std::size_t count,
                                         std::size_t peak_idx) noexcept;
[[nodiscard]] double MeasurePeakFwhm(const double* envelope, std::size_t count,
                                     std::size_t peak_idx,
                                     std::size_t max_search_radius = 128U) noexcept;
[[nodiscard]] double ComputePsr(const double* envelope, std::size_t count, std::size_t peak_idx,
                                std::size_t guard_samples, std::size_t ref_samples,
                                std::optional<std::size_t> exclude_idx = std::nullopt);
[[nodiscard]] std::vector<PeakCandidate> OsCfarDetect(const double* envelope, std::size_t count,
                                                      std::size_t dp_idx, std::size_t search_lo,
                                                      std::size_t search_hi,
                                                      const SonarDspConfig& cfg);
[[nodiscard]] std::vector<OmpPath> ComplexOmpResolve(const std::complex<float>* complex_mf,
                                                     std::size_t mf_count, std::size_t peak_idx,
                                                     const std::complex<float>* auto_corr_template,
                                                     std::size_t template_count,
                                                     std::size_t template_center_idx,
                                                     const SonarDspConfig& cfg);
[[nodiscard]] std::vector<PairedCandidate> PairUpDownCandidates(
    const std::vector<PeakCandidate>& up_candidates,
    const std::vector<PeakCandidate>& down_candidates, const PeakCandidate& dp_up,
    const PeakCandidate& dp_down, const SonarDspConfig& cfg,
    std::optional<double> v_r_hint_mps = std::nullopt);

// Pure C++17 FFT matched filter hiding PFFFT strictly inside sonar_dsp.cpp (zero header leak).
class FftMatchedFilter {
 public:
  explicit FftMatchedFilter(const SonarDspConfig& cfg);
  ~FftMatchedFilter();

  FftMatchedFilter(const FftMatchedFilter&) = delete;
  FftMatchedFilter& operator=(const FftMatchedFilter&) = delete;
  FftMatchedFilter(FftMatchedFilter&&) noexcept;
  FftMatchedFilter& operator=(FftMatchedFilter&&) noexcept;

  [[nodiscard]] bool IsInitialized() const noexcept;
  [[nodiscard]] std::size_t FftSize() const noexcept;
  [[nodiscard]] std::size_t ChirpLen() const noexcept;
  [[nodiscard]] std::size_t BandBinLo() const noexcept;
  [[nodiscard]] std::size_t BandBinHi() const noexcept;
  [[nodiscard]] double ReferenceFwhmSamples() const noexcept;

  [[nodiscard]] const std::vector<std::complex<float>>& AutoCorrUp() const noexcept;
  [[nodiscard]] std::size_t AutoCorrUpCenter() const noexcept;
  [[nodiscard]] const std::vector<std::complex<float>>& AutoCorrDown() const noexcept;
  [[nodiscard]] std::size_t AutoCorrDownCenter() const noexcept;

  // Writes valid_len = count - ChirpLen() + 1 complex samples & magnitudes into caller buffers.
  // Returns valid_len (0 if invalid). Zero heap allocations.
  std::size_t CorrelateAnalyticInto(const float* rx_samples, std::size_t count, bool is_up,
                                    std::complex<float>* out_complex, double* out_envelope,
                                    std::size_t out_capacity,
                                    std::optional<bool> use_gcc_phat = std::nullopt) noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Stateful per-period Module A DSP processor. Zero heap allocations inside ProcessFrame() after
// Init() succeeds. Designed for dedicated DSP worker thread (never inside Oboe audio callback).
class SonarDspPipeline {
 public:
  explicit SonarDspPipeline(const SonarDspConfig& cfg = SonarDspConfig{});
  ~SonarDspPipeline();

  SonarDspPipeline(const SonarDspPipeline&) = delete;
  SonarDspPipeline& operator=(const SonarDspPipeline&) = delete;
  SonarDspPipeline(SonarDspPipeline&&) noexcept;
  SonarDspPipeline& operator=(SonarDspPipeline&&) noexcept;

  [[nodiscard]] bool IsInitialized() const noexcept;
  [[nodiscard]] const SonarDspConfig& Config() const noexcept;
  [[nodiscard]] const FftMatchedFilter& MatchedFilter() const noexcept;
  void Reset() noexcept;

  // @dista-non-rt (worker thread only; zero heap alloc after construction)
  SonarFrameOutput ProcessFrame(
      const float* rx_samples, std::size_t count, std::int64_t timestamp_boottime_ns = 0,
      std::optional<double> v_r_hint_mps = std::nullopt,
      std::optional<int> dp_up_hint = std::nullopt, std::optional<int> dp_down_hint = std::nullopt,
      bool enable_omp = true, std::optional<std::size_t> force_stack_depth = std::nullopt) noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Pure C++17 rolling-window PCM framer wrapping SonarDspPipeline.
// Zero heap allocations after construction; intended for dedicated DSP worker thread.
class SonarStreamProcessor {
 public:
  explicit SonarStreamProcessor(const SonarDspConfig& cfg = SonarDspConfig{});
  ~SonarStreamProcessor();

  SonarStreamProcessor(const SonarStreamProcessor&) = delete;
  SonarStreamProcessor& operator=(const SonarStreamProcessor&) = delete;
  SonarStreamProcessor(SonarStreamProcessor&&) noexcept;
  SonarStreamProcessor& operator=(SonarStreamProcessor&&) noexcept;

  [[nodiscard]] bool IsInitialized() const noexcept;
  [[nodiscard]] std::size_t FrameLen() const noexcept;
  [[nodiscard]] std::size_t PeriodSamples() const noexcept;
  void Reset() noexcept;

  // Appends PCM chunk into rolling buffer; emits one SonarFrameOutput per period_samples
  // once the initial FrameLen() window is filled. Returns number of frames emitted.
  std::size_t PushPcmChunk(const float* samples, std::size_t count, std::int64_t latest_boottime_ns,
                           dista::rt::SpscRingBuffer<SonarFrameOutput>& out_ring,
                           std::optional<double> v_r_hint_mps = std::nullopt,
                           bool enable_omp = true) noexcept;

 private:
  [[nodiscard]] bool AcquirePhaseAndDrain() noexcept;
  std::size_t PushAlignedSamples(const float* samples, std::size_t count,
                                 std::int64_t latest_boottime_ns,
                                 dista::rt::SpscRingBuffer<SonarFrameOutput>& out_ring,
                                 std::optional<double> v_r_hint_mps, bool enable_omp) noexcept;

  SonarDspPipeline pipeline_;
  std::size_t frame_len_ = 0U;
  std::size_t period_samples_ = 0U;
  std::size_t acq_target_len_ = 0U;
  std::size_t acq_fill_ = 0U;
  std::size_t fill_ = 0U;
  bool phase_acquired_ = false;
  int dp_up_hint_ = 200;
  int dp_down_hint_ = 200;
  std::int64_t last_emitted_ts_ns_ = 0;
  std::vector<float> rolling_buf_;
  std::vector<float> acq_buf_;
  std::vector<std::complex<float>> acq_cmf_;
  std::vector<double> acq_env_;
  std::vector<double> probe_up_;
  std::vector<double> probe_down_;
  bool initialized_ = false;
};

}  // namespace dista::dsp
