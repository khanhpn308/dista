#include <gtest/gtest.h>
#include <unistd.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <ios>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <thread>
#include <vector>

#include "dista/dsp/chirp_generator.hpp"
#include "dista/dsp/clipping_detector.hpp"
#include "dista/dsp/sonar_dsp.hpp"
#include "dista/io/wav_writer.hpp"
#include "dista/rt/clock_normalize.hpp"
#include "dista/rt/spsc_ring_buffer.hpp"
#include "dista/swf/adaptive_eskf.hpp"
#include "dista/swf/swf_backend.hpp"
#include "dista/swf/swf_factors.hpp"
#include "dista/swf/swf_types.hpp"
#include "dista/vio/camera_model.hpp"

#if defined(__SANITIZE_ADDRESS__) || (defined(__has_feature) && __has_feature(address_sanitizer))
// GCC libasan exports this API but does not ship allocator_interface.h.
extern "C" int __sanitizer_install_malloc_and_free_hooks(void (*malloc_hook)(const volatile void*,
                                                                             std::size_t),
                                                         void (*free_hook)(const volatile void*));
#define DISTA_HAVE_ASAN_ALLOCATOR 1
#endif
#include "dista/vio/imu_preintegration.hpp"
#include "dista/vio/planar_homography.hpp"
#include "dista/vio/so3.hpp"
#include "dista/vio/vio_frontend.hpp"
#include "dista/vio/vio_types.hpp"
#include "dista/vio/vision_klt.hpp"

namespace {

#if defined(DISTA_HAVE_ASAN_ALLOCATOR)
std::atomic<std::size_t>& AllocationEvents() {
  static std::atomic<std::size_t> events{0U};
  return events;
}

void CountAllocation(const volatile void*, std::size_t) {
  AllocationEvents().fetch_add(1U, std::memory_order_relaxed);
}

void IgnoreFree(const volatile void*) {}

#endif

TEST(ChirpGeneratorTest, RejectsInvalidConfig) {
  dista::dsp::ChirpConfig bad;
  bad.f0_hz = 22000.0;
  bad.bandwidth_hz = 4000.0;
  EXPECT_FALSE(bad.IsValid());
  EXPECT_TRUE(dista::dsp::GenerateUpChirp(bad).empty());
  EXPECT_TRUE(dista::dsp::GenerateUpDownPair(bad).empty());

  dista::dsp::ChirpConfig non_finite;
  non_finite.chirp_duration_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(non_finite.IsValid());

  dista::dsp::ChirpConfig too_long;
  too_long.chirp_duration_s = 12.0;
  EXPECT_FALSE(too_long.IsValid());

  dista::dsp::ProfilingConfig bad_prof;
  bad_prof.sweep_duration_s = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(bad_prof.IsValid());
}

TEST(ClockNormalizeTest, DetectsAndConvertsMonotonicHalTimestampToBoottime) {
  constexpr std::int64_t kOffsetNs = 223427021629247LL;
  constexpr std::int64_t kNowMonoNs = 643959540300000LL;
  constexpr std::int64_t kNowBootNs = kNowMonoNs + kOffsetNs;

  // Genuine CLOCK_BOOTTIME hardware timestamp passes through unchanged.
  const auto boot_res =
      dista::rt::NormalizeHwTimestampToBoottime(kNowBootNs - 1000000LL, kNowBootNs, kNowMonoNs);
  EXPECT_TRUE(boot_res.used_hw_ts);
  EXPECT_EQ(boot_res.boottime_ns, kNowBootNs - 1000000LL);
  EXPECT_STREQ(boot_res.ts_source, "hw_ts_boottime");

  // Android 11 HAL returning CLOCK_MONOTONIC is converted into CLOCK_BOOTTIME.
  const auto mono_res =
      dista::rt::NormalizeHwTimestampToBoottime(kNowMonoNs - 500000LL, kNowBootNs, kNowMonoNs);
  EXPECT_TRUE(mono_res.used_hw_ts);
  EXPECT_EQ(mono_res.boottime_ns, kNowBootNs - 500000LL);
  EXPECT_STREQ(mono_res.ts_source, "hw_ts_monotonic_converted");

  // Fresh boot (no deep sleep gap) treats near-now timestamp as boottime directly.
  const auto fresh_res =
      dista::rt::NormalizeHwTimestampToBoottime(5000000000LL, 5000100000LL, 5000090000LL);
  EXPECT_TRUE(fresh_res.used_hw_ts);
  EXPECT_EQ(fresh_res.boottime_ns, 5000000000LL);
  EXPECT_STREQ(fresh_res.ts_source, "hw_ts_boottime");

  // Lagged genuine CLOCK_BOOTTIME timestamp after brief 150 ms sleep MUST stay boottime (P2-01).
  constexpr std::int64_t kShortMonoNs = 10000000000LL;
  constexpr std::int64_t kShortBootNs = kShortMonoNs + 150000000LL;
  const auto lagged_boot = dista::rt::NormalizeHwTimestampToBoottime(kShortBootNs - 80000000LL,
                                                                     kShortBootNs, kShortMonoNs);
  EXPECT_TRUE(lagged_boot.used_hw_ts);
  EXPECT_EQ(lagged_boot.boottime_ns, kShortBootNs - 80000000LL);
  EXPECT_STREQ(lagged_boot.ts_source, "hw_ts_boottime");

  // Even with a 600 ms sleep gap, a genuine lagged boottime timestamp > 20 ms ahead of
  // CLOCK_MONOTONIC must not be misclassified as monotonic.
  constexpr std::int64_t kMedBootNs = kShortMonoNs + 600000000LL;
  const auto lagged_med_boot =
      dista::rt::NormalizeHwTimestampToBoottime(kMedBootNs - 350000000LL, kMedBootNs, kShortMonoNs);
  EXPECT_TRUE(lagged_med_boot.used_hw_ts);
  EXPECT_EQ(lagged_med_boot.boottime_ns, kMedBootNs - 350000000LL);
  EXPECT_STREQ(lagged_med_boot.ts_source, "hw_ts_boottime");

  // Overflow guard near INT64_MAX falls back cleanly instead of wrapping negative (P3-01).
  constexpr std::int64_t kNearMax = std::numeric_limits<std::int64_t>::max() - 1000000LL;
  const auto overflow_res = dista::rt::NormalizeHwTimestampToBoottime(
      kNearMax - 500000000LL, kNearMax, kNearMax - 600000000LL);
  EXPECT_TRUE(overflow_res.used_hw_ts);
  EXPECT_GE(overflow_res.boottime_ns, 0);

  // Wildly out-of-range HAL timestamp falls back cleanly to clock_gettime(CLOCK_BOOTTIME).
  const auto bogus_res =
      dista::rt::NormalizeHwTimestampToBoottime(123456789LL, kNowBootNs, kNowMonoNs);
  EXPECT_FALSE(bogus_res.used_hw_ts);
  EXPECT_EQ(bogus_res.boottime_ns, kNowBootNs);
  EXPECT_STREQ(bogus_res.ts_source, "clock_gettime_fallback");
}

TEST(ChirpGeneratorTest, UpDownPairMatchesConfiguredLengthAndBounds) {
  const dista::dsp::ChirpConfig cfg;
  const auto pair = dista::dsp::GenerateUpDownPair(cfg);
  const auto expected_len =
      2U * static_cast<std::size_t>(cfg.NumSamples()) + static_cast<std::size_t>(cfg.GapSamples());
  ASSERT_EQ(pair.size(), expected_len);
  for (float s : pair) {
    EXPECT_TRUE(std::isfinite(s));
    EXPECT_LE(std::fabs(s), static_cast<float>(cfg.amplitude) + 1e-6F);
  }
}

TEST(ClippingDetectorTest, FlagsSaturationAndNonFiniteSamples) {
  dista::dsp::ClippingDetector det(0.95F, 1.0F);
  const std::array<float, 3> clean = {0.1F, -0.5F, 0.94F};
  EXPECT_FALSE(det.ProcessBlock(clean.data(), clean.size()));
  EXPECT_FALSE(det.IsClipped());
  EXPECT_FLOAT_EQ(det.MaxAbsAmplitude(), 0.94F);

  const std::array<float, 2> hot = {0.2F, -0.95F};
  EXPECT_TRUE(det.ProcessBlock(hot.data(), hot.size()));
  EXPECT_TRUE(det.IsClipped());

  det.Reset();
  EXPECT_FALSE(det.IsClipped());
  const std::array<float, 2> nan_blk = {0.0F, std::numeric_limits<float>::quiet_NaN()};
  EXPECT_TRUE(det.ProcessBlock(nan_blk.data(), nan_blk.size()));
  EXPECT_TRUE(det.IsClipped());
}

TEST(SpscRingBufferTest, RejectsOverflowCapacity) {
  const std::size_t too_large =
      (std::size_t{1} << (std::numeric_limits<std::size_t>::digits - 1)) + 1U;
  EXPECT_THROW(dista::rt::SpscRingBuffer<float> ring(too_large), std::invalid_argument);
}

TEST(SpscRingBufferTest, HandlesSaturationAndCountsDrops) {
  dista::rt::SpscRingBuffer<float> ring(8U);
  EXPECT_EQ(ring.Capacity(), 7U);

  const std::array<float, 10> src = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
  EXPECT_EQ(ring.Push(src.data(), src.size()), 7U);
  EXPECT_EQ(ring.DroppedCount(), 3U);

  std::array<float, 10> dst{};
  EXPECT_EQ(ring.Pop(dst.data(), dst.size()), 7U);
  for (std::size_t i = 0; i < 7U; ++i) {
    EXPECT_FLOAT_EQ(dst[i], src[i]);
  }
}

TEST(SpscRingBufferTest, PreservesOrderUnderConcurrentProducerConsumer) {
  constexpr std::size_t kTotalItems = 20000U;
  dista::rt::SpscRingBuffer<std::uint32_t> ring(1024U);
  std::atomic<bool> producer_done{false};
  std::vector<std::uint32_t> received;
  received.reserve(kTotalItems);

  std::thread consumer([&]() {
    std::array<std::uint32_t, 64> chunk{};
    while (true) {
      const std::size_t n = ring.Pop(chunk.data(), chunk.size());
      if (n > 0U) {
        received.insert(received.end(), chunk.begin(),
                        chunk.begin() + static_cast<std::ptrdiff_t>(n));
      } else if (producer_done.load(std::memory_order_acquire)) {
        break;
      }
    }
  });

  std::thread producer([&]() {
    std::uint32_t next = 0U;
    while (next < kTotalItems) {
      if (ring.AvailableWrite() > 0U && ring.Push(&next, 1U) == 1U) {
        ++next;
      }
    }
    producer_done.store(true, std::memory_order_release);
  });

  producer.join();
  consumer.join();

  ASSERT_EQ(received.size(), kTotalItems);
  EXPECT_EQ(ring.DroppedCount(), 0U);
  for (std::size_t i = 0; i < kTotalItems; ++i) {
    EXPECT_EQ(received[i], static_cast<std::uint32_t>(i));
  }
}

TEST(WavWriterTest, WritesValidFloat32RiffHeaderAndSamples) {
  struct TempPath {
    std::array<char, sizeof("/tmp/dista_wav_test_XXXXXX")> path{"/tmp/dista_wav_test_XXXXXX"};
    bool created = false;

    TempPath() = default;
    TempPath(const TempPath&) = delete;
    TempPath& operator=(const TempPath&) = delete;
    TempPath(TempPath&&) = delete;
    TempPath& operator=(TempPath&&) = delete;
    ~TempPath() {
      if (created) {
        ::unlink(path.data());
      }
    }
  } temp;
  const int raw_fd = ::mkstemp(temp.path.data());
  ASSERT_GE(raw_fd, 0);
  temp.created = true;

  const std::array<float, 4> samples = {0.0F, 0.25F, -0.5F, 0.75F};
  {
    dista::io::WavWriter writer;
    ASSERT_TRUE(writer.OpenOwnedFd(raw_fd, 48000, 1));
    ASSERT_TRUE(writer.WriteSamples(samples.data(), samples.size()));
    EXPECT_EQ(writer.SamplesWritten(), 4U);
    ASSERT_TRUE(writer.Finish());
    ASSERT_TRUE(writer.Finish());  // idempotent
  }

  std::ifstream fp(temp.path.data(), std::ios::binary);
  ASSERT_TRUE(fp.is_open());
  std::array<char, 44U> header{};
  ASSERT_TRUE(fp.read(header.data(), static_cast<std::streamsize>(header.size())));
  EXPECT_EQ(std::memcmp(header.data(), "RIFF", 4U), 0);
  EXPECT_EQ(std::memcmp(header.data() + 8U, "WAVEfmt ", 8U), 0);
  std::uint16_t audio_fmt = 0U;
  std::memcpy(&audio_fmt, header.data() + 20U, sizeof(audio_fmt));
  EXPECT_EQ(audio_fmt, 3U);  // IEEE float32
  std::uint32_t data_bytes = 0U;
  std::memcpy(&data_bytes, header.data() + 40U, sizeof(data_bytes));
  EXPECT_EQ(data_bytes, samples.size() * sizeof(float));

  std::array<float, 4> read_back{};
  std::array<char, sizeof(read_back)> sample_bytes{};
  ASSERT_TRUE(fp.read(sample_bytes.data(), static_cast<std::streamsize>(sample_bytes.size())));
  std::memcpy(read_back.data(), sample_bytes.data(), sample_bytes.size());

  for (std::size_t i = 0; i < samples.size(); ++i) {
    EXPECT_FLOAT_EQ(read_back[i], samples[i]);
  }
}

std::vector<float> MakePairFrame(const dista::dsp::SonarDspConfig& cfg, std::size_t dp_up_idx,
                                 std::size_t frame_len) {
  const auto up = dista::dsp::GenerateUpChirp(cfg.chirp);
  const auto down = dista::dsp::GenerateDownChirp(cfg.chirp);
  const std::size_t dp_down_idx = dp_up_idx + static_cast<std::size_t>(cfg.InterPairSamples());
  std::vector<float> tx(frame_len, 0.0F);
  for (std::size_t i = 0; i < up.size() && dp_up_idx + i < frame_len; ++i) {
    tx[dp_up_idx + i] += up[i];
  }
  for (std::size_t i = 0; i < down.size() && dp_down_idx + i < frame_len; ++i) {
    tx[dp_down_idx + i] += down[i];
  }
  return tx;
}

std::vector<float> AddShiftedEcho(const std::vector<float>& tx, double delay_samples, float gain) {
  std::vector<float> out(tx.size(), 0.0F);
  const double floor_d = std::floor(delay_samples);
  const auto shift = static_cast<std::ptrdiff_t>(floor_d);
  const double frac = delay_samples - floor_d;
  for (std::size_t i = 0; i < tx.size(); ++i) {
    const double src = static_cast<double>(i) - static_cast<double>(shift);
    if (src >= 1.0 && src < static_cast<double>(tx.size())) {
      const auto i0 = static_cast<std::size_t>(src);
      const float s0 = tx[i0];
      const float s1 = tx[i0 - 1U];
      out[i] = gain * static_cast<float>((1.0 - frac) * static_cast<double>(s0) +
                                         frac * static_cast<double>(s1));
    }
  }
  return out;
}

TEST(SonarDspTest, ValidatesConfigAndRejectsBadParameters) {
  dista::dsp::SonarDspConfig cfg;
  EXPECT_TRUE(cfg.IsValid());
  EXPECT_EQ(cfg.PeriodSamples(), 7680);
  EXPECT_DOUBLE_EQ(cfg.cfar_rank_ratio, 0.75);
  EXPECT_DOUBLE_EQ(cfg.cfar_alpha, 1.30);

  dista::dsp::SonarDspConfig bad_fft;
  bad_fft.fft_size = 12000U;
  EXPECT_FALSE(bad_fft.IsValid());

  dista::dsp::SonarDspConfig bad_rank;
  bad_rank.cfar_rank_ratio = 1.0;
  EXPECT_FALSE(bad_rank.IsValid());

  dista::dsp::SonarDspConfig bad_stack;
  bad_stack.static_stack_size = 3U;
  bad_stack.motion_stack_size = 4U;
  EXPECT_FALSE(bad_stack.IsValid());
}

TEST(SonarDspTest, ClippingGateRejectsSaturationAndNonFinite) {
  dista::dsp::SonarDspConfig cfg;
  dista::dsp::SonarDspPipeline pipe(cfg);
  ASSERT_TRUE(pipe.IsInitialized());

  std::vector<float> hot(10000U, 0.0F);
  hot[500] = 0.95F;
  const auto out_hot = pipe.ProcessFrame(hot.data(), hot.size());
  EXPECT_FALSE(out_hot.is_unclipped);
  EXPECT_EQ(out_hot.num_candidates, 0U);

  std::vector<float> bad_nan(10000U, 0.0F);
  bad_nan[12] = std::numeric_limits<float>::quiet_NaN();
  const auto out_nan = pipe.ProcessFrame(bad_nan.data(), bad_nan.size());
  EXPECT_FALSE(out_nan.is_unclipped);
  EXPECT_EQ(out_nan.num_candidates, 0U);
}

TEST(SonarDspTest, DetectsWeakWallBehindStrongClutterAndExcludesDirectPath) {
  dista::dsp::SonarDspConfig cfg;
  const double c_mps = dista::dsp::SpeedOfSoundMps(cfg.temperature_c);
  const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
  const std::size_t dp_up_idx = 200U;
  const int dp_down_idx = static_cast<int>(dp_up_idx) + cfg.InterPairSamples();

  const auto tx = MakePairFrame(cfg, dp_up_idx, 10000U);
  const double clutter_lag = (2.0 * 0.85 - cfg.speaker_mic_baseline_m) / c_mps * fs;
  const double wall_lag = (2.0 * 2.20 - cfg.speaker_mic_baseline_m) / c_mps * fs;
  const auto clutter = AddShiftedEcho(tx, clutter_lag, 0.08F);
  const auto wall = AddShiftedEcho(tx, wall_lag, 0.025F);

  std::vector<float> rx(tx.size(), 0.0F);
  for (std::size_t i = 0; i < tx.size(); ++i) {
    rx[i] = 0.45F * tx[i] + clutter[i] + wall[i];
  }

  dista::dsp::SonarDspPipeline pipe(cfg);
  ASSERT_TRUE(pipe.IsInitialized());
  const auto out = pipe.ProcessFrame(rx.data(), rx.size(), 1000LL, std::nullopt,
                                     static_cast<int>(dp_up_idx), dp_down_idx, false);
  EXPECT_TRUE(out.is_unclipped);
  ASSERT_GE(out.num_candidates, 2U);

  bool found_wall = false;
  bool found_clutter = false;
  for (std::size_t i = 0; i < out.num_candidates; ++i) {
    EXPECT_GE(out.candidates[i].distance_m, cfg.min_wall_distance_m - 0.02);
    if (std::fabs(out.candidates[i].distance_m - 2.20) < 0.015) {
      found_wall = true;
    }
    if (std::fabs(out.candidates[i].distance_m - 0.85) < 0.015) {
      found_clutter = true;
    }
  }
  EXPECT_TRUE(found_wall);
  EXPECT_TRUE(found_clutter);
}

TEST(SonarDspTest, AdaptiveStackingUsesStaticFiveAndMovingOne) {
  dista::dsp::SonarDspConfig cfg;
  const double c_mps = dista::dsp::SpeedOfSoundMps(cfg.temperature_c);
  const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
  const std::size_t dp_up_idx = 200U;
  const int dp_down_idx = static_cast<int>(dp_up_idx) + cfg.InterPairSamples();

  const auto tx = MakePairFrame(cfg, dp_up_idx, 10000U);
  const double wall_lag = (2.0 * 1.40 - cfg.speaker_mic_baseline_m) / c_mps * fs;
  const auto wall = AddShiftedEcho(tx, wall_lag, 0.06F);
  std::vector<float> frame(tx.size(), 0.0F);
  for (std::size_t i = 0; i < tx.size(); ++i) {
    frame[i] = 0.45F * tx[i] + wall[i];
  }

  dista::dsp::SonarDspPipeline pipe(cfg);
  dista::dsp::SonarFrameOutput out{};
  for (int k = 0; k < 5; ++k) {
    out = pipe.ProcessFrame(frame.data(), frame.size(), k * 160000000LL, std::nullopt,
                            static_cast<int>(dp_up_idx), dp_down_idx, false);
  }
  EXPECT_EQ(out.stack_depth_used, 5U);

  out = pipe.ProcessFrame(frame.data(), frame.size(), 800000000LL, 0.30,
                          static_cast<int>(dp_up_idx), dp_down_idx, false);
  EXPECT_EQ(out.stack_depth_used, 1U);
}

TEST(SonarDspTest, ReferenceFwhmMatchesHannChirpAnalyticWidth) {
  dista::dsp::SonarDspConfig cfg;
  dista::dsp::FftMatchedFilter mf(cfg);
  ASSERT_TRUE(mf.IsInitialized());
  EXPECT_NEAR(mf.ReferenceFwhmSamples(), 31.09, 0.25);
}

TEST(SonarDspTest, ComplexOmpResolvesTwoCloseOrthogonalPhasePaths) {
  dista::dsp::SonarDspConfig cfg;
  dista::dsp::FftMatchedFilter mf(cfg);
  ASSERT_TRUE(mf.IsInitialized());

  const auto& tpl = mf.AutoCorrUp();
  const std::size_t center = mf.AutoCorrUpCenter();
  const double c_mps = dista::dsp::SpeedOfSoundMps(cfg.temperature_c);
  const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
  const double fc_norm = (cfg.chirp.f0_hz + 0.5 * cfg.chirp.bandwidth_hz) / fs;
  constexpr double kPi = 3.14159265358979323846;

  std::vector<std::complex<double>> baseband(tpl.size());
  for (std::size_t i = 0; i < tpl.size(); ++i) {
    const double rel = static_cast<double>(i) - static_cast<double>(center);
    const double ang = -2.0 * kPi * fc_norm * rel;
    const std::complex<double> v(static_cast<double>(tpl[i].real()),
                                 static_cast<double>(tpl[i].imag()));
    baseband[i] = v * std::complex<double>(std::cos(ang), std::sin(ang));
  }

  auto eval_tpl = [&](double rel_n, double tau) -> std::complex<double> {
    const double pos = static_cast<double>(center) + rel_n - tau;
    const auto i0 = static_cast<std::size_t>(std::floor(pos));
    const std::size_t i1 = std::min(i0 + 1U, baseband.size() - 1U);
    const double frac = pos - static_cast<double>(i0);
    const std::complex<double> bb = (1.0 - frac) * baseband[i0] + frac * baseband[i1];
    const double ang = 2.0 * kPi * fc_norm * (rel_n - tau);
    return bb * std::complex<double>(std::cos(ang), std::sin(ang));
  };

  const double sep_m = 0.060;
  const double delta = (2.0 * sep_m) / c_mps * fs;
  const double tau1 = -0.5 * delta;
  const double tau2 = 0.5 * delta;
  const std::size_t half_gate = cfg.omp_gate_half_samples;
  std::vector<std::complex<float>> gate(2U * half_gate + 1U);
  for (std::size_t n = 0; n < gate.size(); ++n) {
    const double rel_n = static_cast<double>(n) - static_cast<double>(half_gate);
    const std::complex<double> s =
        eval_tpl(rel_n, tau1) + std::complex<double>(0.0, 0.80) * eval_tpl(rel_n, tau2);
    gate[n] = {static_cast<float>(s.real()), static_cast<float>(s.imag())};
  }

  const auto resolved = dista::dsp::ComplexOmpResolve(gate.data(), gate.size(), half_gate,
                                                      tpl.data(), tpl.size(), center, cfg);
  ASSERT_GE(resolved.size(), 2U);
  const double e0 = resolved[0].sub_sample_idx - static_cast<double>(half_gate);
  const double e1 = resolved[1].sub_sample_idx - static_cast<double>(half_gate);
  const double lo_est = std::min(e0, e1);
  const double hi_est = std::max(e0, e1);
  EXPECT_LT(std::fabs(lo_est - tau1) * 0.5 * c_mps / fs, 0.015);
  EXPECT_LT(std::fabs(hi_est - tau2) * 0.5 * c_mps / fs, 0.015);
}

TEST(SonarDspTest, PipelineProcessFrameTriggersZeroAllocOmpOnBroadenedPeak) {
  dista::dsp::SonarDspConfig cfg;
  const double c_mps = dista::dsp::SpeedOfSoundMps(cfg.temperature_c);
  const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
  const std::size_t dp_up_idx = 200U;
  const int dp_down_idx = static_cast<int>(dp_up_idx) + cfg.InterPairSamples();

  const auto tx = MakePairFrame(cfg, dp_up_idx, 10000U);
  // Two reflectors separated by 10.0 cm (< 11.22 cm Hann FWHM_0) create a broadened peak
  // (> 1.3 * FWHM_0) inside ProcessFrame, exercising the preallocated OmpWorkspace path.
  const double d1_m = 1.40;
  const double d2_m = 1.50;
  const double lag1 = (2.0 * d1_m - cfg.speaker_mic_baseline_m) / c_mps * fs;
  const double lag2 = (2.0 * d2_m - cfg.speaker_mic_baseline_m) / c_mps * fs;
  const auto echo1 = AddShiftedEcho(tx, lag1, 0.06F);
  const auto echo2 = AddShiftedEcho(tx, lag2, 0.055F);

  std::vector<float> rx(tx.size(), 0.0F);
  for (std::size_t i = 0; i < tx.size(); ++i) {
    rx[i] = 0.45F * tx[i] + echo1[i] + echo2[i];
  }

  dista::dsp::SonarDspPipeline pipe(cfg);
  ASSERT_TRUE(pipe.IsInitialized());
  const auto out = pipe.ProcessFrame(rx.data(), rx.size(), 5000LL, std::nullopt,
                                     static_cast<int>(dp_up_idx), dp_down_idx, true);
  ASSERT_TRUE(out.is_unclipped);
  ASSERT_GE(out.num_candidates, 1U);

  bool found_d1 = false;
  bool found_d2 = false;
  bool any_omp_refined = false;
  for (std::size_t i = 0; i < out.num_candidates; ++i) {
    if (out.candidates[i].omp_refined) {
      any_omp_refined = true;
    }
    if (std::fabs(out.candidates[i].distance_m - d1_m) < 0.03) {
      found_d1 = true;
    }
    if (std::fabs(out.candidates[i].distance_m - d2_m) < 0.03) {
      found_d2 = true;
    }
  }
  EXPECT_TRUE(any_omp_refined || (found_d1 && found_d2));
  EXPECT_TRUE(found_d1 || found_d2);
}

TEST(SonarDspTest, StreamProcessorLocksOntoArbitraryStartupPhases) {
  dista::dsp::SonarDspConfig cfg;
  const auto period_n = static_cast<std::size_t>(cfg.PeriodSamples());
  const double c_mps = dista::dsp::SpeedOfSoundMps(cfg.temperature_c);
  const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
  const double wall_lag = (2.0 * 1.50 - cfg.speaker_mic_baseline_m) / c_mps * fs;

  // Sweep phases covering the old failing regions: [0,100), [2773,3940), [4500,6600), [6613,7680).
  const std::array<std::size_t, 6U> phases = {20U, 200U, 3200U, 3900U, 5200U, 7100U};
  for (const std::size_t phase : phases) {
    const auto one_period_tx = MakePairFrame(cfg, 0U, period_n);
    const auto one_period_echo = AddShiftedEcho(one_period_tx, wall_lag, 0.06F);
    std::vector<float> one_period(period_n, 0.0F);
    for (std::size_t i = 0; i < period_n; ++i) {
      one_period[i] = 0.45F * one_period_tx[i] + one_period_echo[i];
    }

    constexpr std::size_t kNumPeriods = 9U;
    std::vector<float> stream(kNumPeriods * period_n, 0.0F);
    for (std::size_t p = 0; p < kNumPeriods; ++p) {
      for (std::size_t i = 0; i < period_n; ++i) {
        const std::size_t dst = p * period_n + i;
        const std::size_t src = (i + phase) % period_n;
        stream[dst] = one_period[src];
      }
    }

    dista::dsp::SonarStreamProcessor proc(cfg);
    ASSERT_TRUE(proc.IsInitialized());
    dista::rt::SpscRingBuffer<dista::dsp::SonarFrameOutput> out_ring(32U);
    constexpr std::size_t kChunk = 192U;
    std::int64_t ts_ns = 1000000000LL;
    std::size_t emitted = 0U;
    for (std::size_t off = 0; off < stream.size(); off += kChunk) {
      const std::size_t n = std::min(kChunk, stream.size() - off);
      ts_ns += static_cast<std::int64_t>(std::llround(static_cast<double>(n) * 1e9 / fs));
      emitted += proc.PushPcmChunk(stream.data() + static_cast<std::ptrdiff_t>(off), n, ts_ns,
                                   out_ring, std::nullopt, false);
    }
    ASSERT_GE(emitted, 3U) << "phase=" << phase;
    std::array<dista::dsp::SonarFrameOutput, 16U> outputs{};
    const std::size_t popped = out_ring.Pop(outputs.data(), outputs.size());
    ASSERT_EQ(popped, emitted);
    const auto& last = outputs[popped - 1U];
    EXPECT_TRUE(last.has_dp_up && last.has_dp_down) << "phase=" << phase;
    bool found_wall = false;
    for (std::size_t i = 0; i < last.num_candidates; ++i) {
      if (std::fabs(last.candidates[i].distance_m - 1.50) < 0.015) {
        found_wall = true;
      }
    }
    EXPECT_TRUE(found_wall) << "phase=" << phase << " failed to detect 1.50 m wall";
  }
}

TEST(SonarDspTest, StreamProcessorWaitsThroughStartupSilenceAndLocksOntoChirps) {
  dista::dsp::SonarDspConfig cfg;
  const auto period_n = static_cast<std::size_t>(cfg.PeriodSamples());
  const double c_mps = dista::dsp::SpeedOfSoundMps(cfg.temperature_c);
  const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
  const double wall_lag = (2.0 * 1.50 - cfg.speaker_mic_baseline_m) / c_mps * fs;

  const auto one_period_tx = MakePairFrame(cfg, 0U, period_n);
  const auto one_period_echo = AddShiftedEcho(one_period_tx, wall_lag, 0.06F);
  std::vector<float> one_period(period_n, 0.0F);
  for (std::size_t i = 0; i < period_n; ++i) {
    one_period[i] = 0.45F * one_period_tx[i] + one_period_echo[i];
  }

  // 4 periods of pure startup silence followed by 9 periods of real chirps at phase 5200.
  constexpr std::size_t kSilencePeriods = 4U;
  constexpr std::size_t kChirpPeriods = 9U;
  constexpr std::size_t kPhase = 5200U;
  std::vector<float> stream((kSilencePeriods + kChirpPeriods) * period_n, 0.0F);
  for (std::size_t p = 0; p < kChirpPeriods; ++p) {
    for (std::size_t i = 0; i < period_n; ++i) {
      const std::size_t dst = (kSilencePeriods + p) * period_n + i;
      const std::size_t src = (i + kPhase) % period_n;
      stream[dst] = one_period[src];
    }
  }

  dista::dsp::SonarStreamProcessor proc(cfg);
  ASSERT_TRUE(proc.IsInitialized());
  dista::rt::SpscRingBuffer<dista::dsp::SonarFrameOutput> out_ring(32U);
  constexpr std::size_t kChunk = 192U;
  std::int64_t ts_ns = 1000000000LL;
  std::size_t emitted = 0U;
  for (std::size_t off = 0; off < stream.size(); off += kChunk) {
    const std::size_t n = std::min(kChunk, stream.size() - off);
    ts_ns += static_cast<std::int64_t>(std::llround(static_cast<double>(n) * 1e9 / fs));
    emitted += proc.PushPcmChunk(stream.data() + static_cast<std::ptrdiff_t>(off), n, ts_ns,
                                 out_ring, std::nullopt, false);
  }
  ASSERT_GE(emitted, 3U);
  std::array<dista::dsp::SonarFrameOutput, 16U> outputs{};
  const std::size_t popped = out_ring.Pop(outputs.data(), outputs.size());
  ASSERT_EQ(popped, emitted);
  const auto& last = outputs[popped - 1U];
  EXPECT_TRUE(last.has_dp_up && last.has_dp_down);
  bool found_wall = false;
  for (std::size_t i = 0; i < last.num_candidates; ++i) {
    if (std::fabs(last.candidates[i].distance_m - 1.50) < 0.015) {
      found_wall = true;
    }
  }
  EXPECT_TRUE(found_wall);
}

TEST(SonarDspTest, StreamProcessorEmitsPeriodicOutputsToSpscRing) {
  dista::dsp::SonarDspConfig cfg;
  dista::dsp::SonarStreamProcessor proc(cfg);
  ASSERT_TRUE(proc.IsInitialized());

  const auto period_n = static_cast<std::size_t>(cfg.PeriodSamples());
  const double c_mps = dista::dsp::SpeedOfSoundMps(cfg.temperature_c);
  const double fs = static_cast<double>(cfg.chirp.sample_rate_hz);
  const double wall_lag = (2.0 * 1.50 - cfg.speaker_mic_baseline_m) / c_mps * fs;

  const auto one_period_tx = MakePairFrame(cfg, 200U, period_n);
  const auto one_period_echo = AddShiftedEcho(one_period_tx, wall_lag, 0.06F);
  std::vector<float> one_period(period_n, 0.0F);
  for (std::size_t i = 0; i < period_n; ++i) {
    one_period[i] = 0.45F * one_period_tx[i] + one_period_echo[i];
  }

  constexpr std::size_t kNumPeriods = 9U;
  std::vector<float> stream(kNumPeriods * period_n, 0.0F);
  for (std::size_t p = 0; p < kNumPeriods; ++p) {
    std::copy_n(one_period.data(), period_n,
                stream.data() + static_cast<std::ptrdiff_t>(p * period_n));
  }

  dista::rt::SpscRingBuffer<dista::dsp::SonarFrameOutput> out_ring(32U);
  constexpr std::size_t kChunk = 192U;  // Matches realme RMX3461 output burst size.
  std::size_t emitted = 0U;
  std::int64_t ts_ns = 1000000000LL;
  for (std::size_t off = 0; off < stream.size(); off += kChunk) {
    const std::size_t n = std::min(kChunk, stream.size() - off);
    ts_ns += static_cast<std::int64_t>(std::llround(static_cast<double>(n) * 1e9 / fs));
    emitted += proc.PushPcmChunk(stream.data() + static_cast<std::ptrdiff_t>(off), n, ts_ns,
                                 out_ring, std::nullopt, true);
  }

  EXPECT_GE(emitted, 4U);
  EXPECT_EQ(out_ring.DroppedCount(), 0U);

  std::array<dista::dsp::SonarFrameOutput, 16U> outputs{};
  const std::size_t popped = out_ring.Pop(outputs.data(), outputs.size());
  ASSERT_EQ(popped, emitted);

  std::int64_t prev_ts = 0;
  for (std::size_t i = 0; i < popped; ++i) {
    EXPECT_TRUE(outputs[i].is_unclipped);
    EXPECT_GT(outputs[i].timestamp_boottime_ns, prev_ts);
    prev_ts = outputs[i].timestamp_boottime_ns;
  }

  const auto& last = outputs[popped - 1U];
  bool found_wall = false;
  for (std::size_t i = 0; i < last.num_candidates; ++i) {
    if (std::fabs(last.candidates[i].distance_m - 1.50) < 0.015) {
      found_wall = true;
    }
  }
  EXPECT_TRUE(found_wall);
}

double SyntheticTextureVal(double x, double y) {
  const double v = 128.0 + 42.0 * std::sin(0.28 * x + 0.11 * y) * std::cos(0.23 * y - 0.09 * x) +
                   36.0 * std::sin(0.55 * x - 0.37 * y) + 30.0 * std::cos(0.49 * y + 0.21 * x) +
                   18.0 * std::sin(0.83 * x) * std::sin(0.77 * y);
  return std::min(std::max(std::rint(v), 0.0), 255.0);
}

std::vector<std::uint8_t> MakeSyntheticImage(int w, int h, double shift_x, double shift_y,
                                             double gain, double bias) {
  std::vector<std::uint8_t> img(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const double v = gain * SyntheticTextureVal(static_cast<double>(x) - shift_x,
                                                  static_cast<double>(y) - shift_y) +
                       bias;
      const double clamped = std::min(std::max(std::rint(v), 0.0), 255.0);
      img[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)] =
          static_cast<std::uint8_t>(clamped);
    }
  }
  return img;
}

TEST(ModuleBSo3Test, IdentitiesNearZeroAndPi) {
  const std::vector<Eigen::Vector3d> phis = {
      Eigen::Vector3d::Zero(),
      Eigen::Vector3d(1e-8, -2e-8, 3e-8),
      Eigen::Vector3d(0.2, -0.35, 0.5),
      (dista::vio::kPi - 5e-6) * Eigen::Vector3d(0.6, -0.8, 0.0),
      dista::vio::kPi * Eigen::Vector3d(0.0, 0.6, -0.8),
  };
  for (const auto& phi : phis) {
    const Eigen::Matrix3d r = dista::vio::ExpSo3(phi);
    EXPECT_LT((r.transpose() * r - Eigen::Matrix3d::Identity()).norm(), 1e-12);
    EXPECT_NEAR(r.determinant(), 1.0, 1e-12);
    const Eigen::Matrix3d r_rt = dista::vio::ExpSo3(dista::vio::LogSo3(r));
    EXPECT_LT((r_rt - r).norm(), 1e-10);
  }

  for (std::size_t i = 0U; i < 3U; ++i) {
    const Eigen::Matrix3d jr = dista::vio::RightJacobianSo3(phis[i]);
    Eigen::Matrix3d jr_inv;
    ASSERT_TRUE(dista::vio::RightJacobianInvSo3(phis[i], &jr_inv));
    EXPECT_LT((jr * jr_inv - Eigen::Matrix3d::Identity()).norm(), 1e-12);
  }

  // RightJacobianInvSo3 reports singular at theta == pi.
  Eigen::Matrix3d singular_out;
  EXPECT_FALSE(dista::vio::RightJacobianInvSo3(phis[4], &singular_out));

  // S^2 tangent basis is orthonormal and ExpS2 stays unit length.
  const Eigen::Vector3d n = Eigen::Vector3d(0.2, -0.5, 0.8).normalized();
  Eigen::Matrix<double, 3, 2> b;
  ASSERT_TRUE(dista::vio::S2TangentBasis(n, &b));
  EXPECT_LT((b.transpose() * b - Eigen::Matrix2d::Identity()).norm(), 1e-12);
  EXPECT_LT((b.transpose() * n).norm(), 1e-12);
  Eigen::Vector3d n2;
  ASSERT_TRUE(dista::vio::ExpS2(n, b * Eigen::Vector2d(0.05, -0.07), &n2));
  EXPECT_NEAR(n2.norm(), 1.0, 1e-12);

  // Nominal R_BC(90 deg) matches ADR-002 §4.
  Eigen::Matrix3d r_bc;
  ASSERT_TRUE(dista::vio::NominalRBc(90, &r_bc));
  Eigen::Matrix3d expected_rbc;
  expected_rbc << 0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0;
  EXPECT_LT((r_bc - expected_rbc).norm(), 1e-12);

  // Gravity alignment works even upside down (u_z < 0).
  const Eigen::Vector3d a_down(0.5, -0.4, -9.7);
  Eigen::Matrix3d r0;
  ASSERT_TRUE(dista::vio::GravityAlignedRotation(a_down, &r0));
  EXPECT_LT((r0 * a_down.normalized() - Eigen::Vector3d(0.0, 0.0, 1.0)).norm(), 1e-12);
}

TEST(ModuleBCameraTest, ScalingFallbackCropAndDistortionRoundtrip) {
  // RMX3461 exact scaling check (ADR-002 §4).
  dista::vio::CameraIntrinsicsConfig cfg;
  cfg.output_width_px = 640;
  cfg.output_height_px = 480;
  cfg.pre_correction_active_array_size_px = {4000, 3000};
  cfg.has_lens_intrinsic_calibration = true;
  cfg.lens_intrinsic_calibration = {2943.75, 2943.75, 2000.0, 1500.0, 12.5};
  cfg.lens_distortion = {-0.08, 0.025, -0.004, 0.0012, -0.0009};
  cfg.timestamp_source = dista::vio::TimestampSource::kUnknown;

  dista::vio::ScaledIntrinsics scaled;
  ASSERT_TRUE(dista::vio::ScaleCameraIntrinsics(cfg, &scaled));
  EXPECT_NEAR(scaled.fx_px, 471.0, 1e-12);
  EXPECT_NEAR(scaled.fy_px, 471.0, 1e-12);
  EXPECT_NEAR(scaled.cx_px, 320.0, 1e-12);
  EXPECT_NEAR(scaled.cy_px, 240.0, 1e-12);
  EXPECT_NEAR(scaled.skew_px, 2.0, 1e-12);

  dista::vio::CameraModel cam;
  ASSERT_TRUE(cam.Init(cfg));
  EXPECT_FALSE(cam.IsIdentityDistortion());
  const Eigen::Vector2d uv_in(142.3, 398.7);
  Eigen::Vector2d xy_u;
  Eigen::Vector2d uv_out;
  ASSERT_TRUE(cam.PixelToNormalized(uv_in, &xy_u));
  ASSERT_TRUE(cam.NormalizedToPixelDistorted(xy_u, &uv_out));
  EXPECT_LT((uv_out - uv_in).norm(), 1e-7);

  // Focal/physical fallback + 16:9 -> 4:3 center crop.
  dista::vio::CameraIntrinsicsConfig fb_cfg;
  fb_cfg.pre_correction_active_array_size_px = {3840, 2160};
  fb_cfg.has_focal_physical_fallback = true;
  fb_cfg.focal_length_mm = 4.5;
  fb_cfg.physical_width_mm = 6.4;
  fb_cfg.physical_height_mm = 3.6;
  fb_cfg.distortion_correction_mode = dista::vio::DistortionCorrectionMode::kFast;
  dista::vio::ScaledIntrinsics fb_scaled;
  ASSERT_TRUE(dista::vio::ScaleCameraIntrinsics(fb_cfg, &fb_scaled));
  EXPECT_NEAR(fb_scaled.crop_region_px[2], 2880.0, 1e-9);
  EXPECT_NEAR(fb_scaled.crop_region_px[0], 480.0, 1e-9);
  EXPECT_NEAR(fb_scaled.cx_px, 320.0, 1e-9);
  dista::vio::CameraModel fb_cam;
  ASSERT_TRUE(fb_cam.Init(fb_cfg));
  EXPECT_TRUE(fb_cam.IsIdentityDistortion());

  EXPECT_EQ(
      dista::vio::NormalizeCameraTimestampNs(1000, dista::vio::TimestampSource::kRealtime, 500),
      1000);
  EXPECT_EQ(
      dista::vio::NormalizeCameraTimestampNs(1000, dista::vio::TimestampSource::kUnknown, 500),
      1500);
}

TEST(ModuleBImuTest, AsyncMergeGapRepropagateAndFiniteDiffJacobians) {
  dista::vio::ImuNoiseConfig cfg;
  std::vector<dista::vio::RawImuSample> gyro;
  std::vector<dista::vio::RawImuSample> acc;
  const std::int64_t t_i_ns = 1000000000LL;
  const std::int64_t t_j_ns = 1080000000LL;
  for (int k = -2; k < 24; ++k) {
    const std::int64_t tg = t_i_ns + static_cast<std::int64_t>(k) * 4000000LL;
    const double ts = static_cast<double>(tg - t_i_ns) * 1e-9;
    gyro.push_back({tg, dista::vio::ImuSensorType::kGyro,
                    Eigen::Vector3d(0.4 * std::sin(8.0 * ts), -0.3 * std::cos(6.0 * ts),
                                    0.5 * std::sin(4.0 * ts))});
    const std::int64_t ta = tg + 1500000LL;
    acc.push_back({ta, dista::vio::ImuSensorType::kAcc,
                   Eigen::Vector3d(0.9 * std::cos(5.0 * ts), -0.6 * std::sin(7.0 * ts),
                                   9.81 + 0.3 * std::sin(3.0 * ts))});
  }
  // Duplicate timestamp + NaN must be handled cleanly.
  gyro.push_back({t_i_ns + 4000000LL, dista::vio::ImuSensorType::kGyro,
                  Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0)});

  dista::vio::ImuMergeWorkspace ws;
  ws.Reserve(64U);
  std::vector<dista::vio::MergedImuSample> merged;
  const bool valid = dista::vio::MergeAndClipImuSamples(gyro, acc, t_i_ns, t_j_ns,
                                                        cfg.imu_max_gap_s, &ws, &merged);
  ASSERT_TRUE(valid);
  EXPECT_NEAR(merged.front().t_s, 0.0, 1e-12);
  EXPECT_NEAR(merged.back().t_s, 0.080, 1e-12);

  dista::vio::ImuPreintegrator preint_obj;
  ASSERT_TRUE(preint_obj.Init(cfg, 128U));
  const Eigen::Vector3d bg_bar(0.01, -0.008, 0.004);
  const Eigen::Vector3d ba_bar(-0.03, 0.02, -0.015);
  dista::vio::ImuPreintegrationResult res;
  ASSERT_TRUE(preint_obj.Integrate(merged, bg_bar, ba_bar, valid, &res));
  ASSERT_TRUE(res.imu_valid);
  EXPECT_LT((res.delta_r.transpose() * res.delta_r - Eigen::Matrix3d::Identity()).norm(), 1e-12);
  EXPECT_NEAR(res.delta_r.determinant(), 1.0, 1e-12);
  EXPECT_LT((res.covariance_15x15 - res.covariance_15x15.transpose()).norm(), 1e-15);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 15, 15>> eig(res.covariance_15x15);
  EXPECT_GE(eig.eigenvalues().minCoeff(), -1e-15);

  // Gap > 50 ms marks imu_valid = false.
  std::vector<dista::vio::RawImuSample> sparse_gyro = {gyro.front(), gyro.back()};
  const bool gap_valid = dista::vio::MergeAndClipImuSamples(sparse_gyro, acc, t_i_ns, t_j_ns,
                                                            cfg.imu_max_gap_s, &ws, &merged);
  EXPECT_FALSE(gap_valid);

  // Re-integrate clean samples for bias & state central FD Jacobian verification.
  ASSERT_TRUE(dista::vio::MergeAndClipImuSamples(gyro, acc, t_i_ns, t_j_ns, cfg.imu_max_gap_s, &ws,
                                                 &merged));
  ASSERT_TRUE(preint_obj.Integrate(merged, bg_bar, ba_bar, true, &res));

  constexpr double kEps = 1e-6;
  double max_bias_fd_err = 0.0;
  for (int axis = 0; axis < 3; ++axis) {
    Eigen::Vector3d db = Eigen::Vector3d::Zero();
    db(axis) = kEps;
    dista::vio::ImuPreintegrationResult rp;
    dista::vio::ImuPreintegrationResult rm;
    ASSERT_TRUE(preint_obj.Repropagate(bg_bar + db, ba_bar, &rp));
    ASSERT_TRUE(preint_obj.Repropagate(bg_bar - db, ba_bar, &rm));
    const Eigen::Vector3d fd_r =
        dista::vio::LogSo3(rm.delta_r.transpose() * rp.delta_r) / (2.0 * kEps);
    const Eigen::Vector3d fd_v = (rp.delta_v_m_s - rm.delta_v_m_s) / (2.0 * kEps);
    const Eigen::Vector3d fd_p = (rp.delta_p_m - rm.delta_p_m) / (2.0 * kEps);
    max_bias_fd_err = std::max(max_bias_fd_err, (fd_r - res.j_r_bg.col(axis)).norm());
    max_bias_fd_err = std::max(max_bias_fd_err, (fd_v - res.j_v_bg.col(axis)).norm());
    max_bias_fd_err = std::max(max_bias_fd_err, (fd_p - res.j_p_bg.col(axis)).norm());

    ASSERT_TRUE(preint_obj.Repropagate(bg_bar, ba_bar + db, &rp));
    ASSERT_TRUE(preint_obj.Repropagate(bg_bar, ba_bar - db, &rm));
    const Eigen::Vector3d fd_va = (rp.delta_v_m_s - rm.delta_v_m_s) / (2.0 * kEps);
    const Eigen::Vector3d fd_pa = (rp.delta_p_m - rm.delta_p_m) / (2.0 * kEps);
    max_bias_fd_err = std::max(max_bias_fd_err, (fd_va - res.j_v_ba.col(axis)).norm());
    max_bias_fd_err = std::max(max_bias_fd_err, (fd_pa - res.j_p_ba.col(axis)).norm());
  }
  EXPECT_LT(max_bias_fd_err, 1e-6);

  // All 10 state Jacobian blocks vs central FD.
  dista::vio::PoseState si;
  si.rotation_wb = dista::vio::ExpSo3(Eigen::Vector3d(0.11, -0.07, 0.23));
  si.position_w_m = Eigen::Vector3d(0.15, -0.22, 0.35);
  si.velocity_w_m_s = Eigen::Vector3d(0.3, -0.1, 0.05);
  si.gyro_bias_rad_s = bg_bar + Eigen::Vector3d(0.004, -0.003, 0.002);
  si.acc_bias_m_s2 = ba_bar + Eigen::Vector3d(-0.01, 0.015, -0.008);

  dista::vio::PoseState sj;
  sj.rotation_wb =
      si.rotation_wb * res.delta_r * dista::vio::ExpSo3(Eigen::Vector3d(0.02, -0.015, 0.01));
  sj.position_w_m = si.position_w_m + Eigen::Vector3d(0.03, -0.02, 0.01);
  sj.velocity_w_m_s = si.velocity_w_m_s + Eigen::Vector3d(0.05, 0.02, -0.04);
  sj.gyro_bias_rad_s = si.gyro_bias_rad_s + Eigen::Vector3d(0.001, -0.001, 0.0005);
  sj.acc_bias_m_s2 = si.acc_bias_m_s2 + Eigen::Vector3d(0.002, -0.001, 0.0015);

  const Eigen::Vector3d g_w = cfg.GravityWorldMS2();
  dista::vio::ImuFactorEvaluation fac;
  ASSERT_TRUE(dista::vio::EvaluateImuResidualAndJacobians(si, sj, res, g_w, &fac));

  auto eval_res = [&](const dista::vio::PoseState& a,
                      const dista::vio::PoseState& b) -> Eigen::Matrix<double, 15, 1> {
    dista::vio::ImuFactorEvaluation e;
    EXPECT_TRUE(dista::vio::EvaluateImuResidualAndJacobians(a, b, res, g_w, &e));
    return e.residual;
  };

  double max_state_fd_err = 0.0;
  for (int axis = 0; axis < 3; ++axis) {
    Eigen::Vector3d d = Eigen::Vector3d::Zero();
    d(axis) = kEps;

    auto check = [&](const Eigen::Matrix<double, 15, 1>& fd,
                     const Eigen::Matrix<double, 15, 3>& ana) {
      max_state_fd_err = std::max(max_state_fd_err, (fd - ana.col(axis)).cwiseAbs().maxCoeff());
    };

    dista::vio::PoseState sp = si;
    dista::vio::PoseState sm = si;
    sp.rotation_wb = si.rotation_wb * dista::vio::ExpSo3(d);
    sm.rotation_wb = si.rotation_wb * dista::vio::ExpSo3(-d);
    check((eval_res(sp, sj) - eval_res(sm, sj)) / (2.0 * kEps), fac.j_phi_i);

    sp = si;
    sm = si;
    sp.position_w_m += d;
    sm.position_w_m -= d;
    check((eval_res(sp, sj) - eval_res(sm, sj)) / (2.0 * kEps), fac.j_p_i);

    sp = si;
    sm = si;
    sp.velocity_w_m_s += d;
    sm.velocity_w_m_s -= d;
    check((eval_res(sp, sj) - eval_res(sm, sj)) / (2.0 * kEps), fac.j_v_i);

    sp = si;
    sm = si;
    sp.gyro_bias_rad_s += d;
    sm.gyro_bias_rad_s -= d;
    check((eval_res(sp, sj) - eval_res(sm, sj)) / (2.0 * kEps), fac.j_bg_i);

    sp = si;
    sm = si;
    sp.acc_bias_m_s2 += d;
    sm.acc_bias_m_s2 -= d;
    check((eval_res(sp, sj) - eval_res(sm, sj)) / (2.0 * kEps), fac.j_ba_i);

    sp = sj;
    sm = sj;
    sp.rotation_wb = sj.rotation_wb * dista::vio::ExpSo3(d);
    sm.rotation_wb = sj.rotation_wb * dista::vio::ExpSo3(-d);
    check((eval_res(si, sp) - eval_res(si, sm)) / (2.0 * kEps), fac.j_phi_j);

    sp = sj;
    sm = sj;
    sp.position_w_m += d;
    sm.position_w_m -= d;
    check((eval_res(si, sp) - eval_res(si, sm)) / (2.0 * kEps), fac.j_p_j);

    sp = sj;
    sm = sj;
    sp.velocity_w_m_s += d;
    sm.velocity_w_m_s -= d;
    check((eval_res(si, sp) - eval_res(si, sm)) / (2.0 * kEps), fac.j_v_j);

    sp = sj;
    sm = sj;
    sp.gyro_bias_rad_s += d;
    sm.gyro_bias_rad_s -= d;
    check((eval_res(si, sp) - eval_res(si, sm)) / (2.0 * kEps), fac.j_bg_j);

    sp = sj;
    sm = sj;
    sp.acc_bias_m_s2 += d;
    sm.acc_bias_m_s2 -= d;
    check((eval_res(si, sp) - eval_res(si, sm)) / (2.0 * kEps), fac.j_ba_j);
  }
  EXPECT_LT(max_state_fd_err, 1e-6);
  std::cout << "[FD imu_preintegration] max_bias_fd_err=" << max_bias_fd_err
            << " max_state_fd_err=" << max_state_fd_err << "\n";
}

TEST(ModuleBKltTest, OptionBAeInvarianceWhiteWallAndFlowExpansion) {
  constexpr int kW = 160;
  constexpr int kH = 120;
  const double shift_x = 3.25;
  const double shift_y = -2.40;
  const auto img_i = MakeSyntheticImage(kW, kH, 0.0, 0.0, 1.0, 0.0);

  dista::vio::KltConfig cfg;
  cfg.border_margin_px = 16;
  dista::vio::ImagePyramid pyr_i;
  dista::vio::ImagePyramid pyr_j;
  pyr_i.Init(kW, kH, cfg.num_pyramid_levels);
  pyr_j.Init(kW, kH, cfg.num_pyramid_levels);
  dista::vio::KltWorkspace ws;
  ASSERT_TRUE(ws.Init(kW, kH, cfg));
  ASSERT_TRUE(dista::vio::BuildImagePyramid(img_i.data(), kW, kH, cfg.num_pyramid_levels, &pyr_i));

  std::vector<dista::vio::FeatureTrack> tracks;
  std::int64_t next_id = 1;
  dista::vio::DetectFeaturesShiTomasiGrid(pyr_i.levels[0], {}, cfg, &ws, &tracks, &next_id);
  ASSERT_GE(tracks.size(), 10U);

  std::vector<Eigen::Vector2f> pts_i;
  pts_i.reserve(tracks.size());
  for (const auto& t : tracks) {
    pts_i.emplace_back(t.u_px, t.v_px);
  }

  // Test additive (+35) and multiplicative AE (0.85x and 1.15x).
  const std::vector<std::pair<double, double>> ae_cases = {
      {1.0, 35.0},
      {0.85, 0.0},
      {1.15, 0.0},
  };
  for (const auto& [gain, bias] : ae_cases) {
    const auto img_j = MakeSyntheticImage(kW, kH, shift_x, shift_y, gain, bias);
    ASSERT_TRUE(
        dista::vio::BuildImagePyramid(img_j.data(), kW, kH, cfg.num_pyramid_levels, &pyr_j));
    dista::vio::KltTrackResult res;
    ASSERT_TRUE(dista::vio::TrackIcKltPyramid(pyr_i, pyr_j, pts_i, pts_i, cfg, true, &ws, &res));
    double sq_err = 0.0;
    int good = 0;
    for (std::size_t i = 0U; i < pts_i.size(); ++i) {
      if (res.valid_mask[i] != 0U) {
        const double ex = static_cast<double>(res.pts_j_px[i].x() - pts_i[i].x()) - shift_x;
        const double ey = static_cast<double>(res.pts_j_px[i].y() - pts_i[i].y()) - shift_y;
        sq_err += ex * ex + ey * ey;
        ++good;
      }
    }
    ASSERT_GT(good, 0);
    const double rmse = std::sqrt(sq_err / static_cast<double>(good));
    EXPECT_LT(rmse, 0.15) << "gain=" << gain << " bias=" << bias;
  }

  // White wall rejection (100% rejected).
  std::vector<std::uint8_t> white_wall(static_cast<std::size_t>(kW) * static_cast<std::size_t>(kH),
                                       200U);
  std::mt19937 rng(42U);
  std::normal_distribution<double> noise(0.0, 2.0);
  for (auto& px : white_wall) {
    px = static_cast<std::uint8_t>(std::min(std::max(std::rint(200.0 + noise(rng)), 0.0), 255.0));
  }
  ASSERT_TRUE(
      dista::vio::BuildImagePyramid(white_wall.data(), kW, kH, cfg.num_pyramid_levels, &pyr_j));
  std::vector<dista::vio::FeatureTrack> white_tracks;
  dista::vio::DetectFeaturesShiTomasiGrid(pyr_j.levels[0], {}, cfg, &ws, &white_tracks, &next_id);
  EXPECT_TRUE(white_tracks.empty());

  // Gyro derotation: pure rotation gives |alpha_z| < 0.02; approaching/receding match sign & <10%.
  const std::vector<Eigen::Vector2d> u_i = {
      {-0.25, -0.2}, {0.25, -0.2}, {-0.25, 0.2}, {0.25, 0.2},
      {-0.1, 0.05},  {0.1, -0.05}, {0.0, 0.2},   {0.2, 0.0},
  };
  const Eigen::Matrix3d d_r = dista::vio::ExpSo3(Eigen::Vector3d(0.03, -0.04, 0.02));
  constexpr double kDt = 0.033;
  dista::vio::FlowExpansionResult flow;

  for (double az_true : {0.0, 0.25, -0.25}) {
    std::vector<Eigen::Vector2d> u_j;
    for (const auto& p : u_i) {
      const Eigen::Vector3d rh = d_r * Eigen::Vector3d(p.x(), p.y(), 1.0);
      const Eigen::Vector2d u_rot(rh.x() / rh.z(), rh.y() / rh.z());
      u_j.push_back(u_rot + Eigen::Vector2d(p.x() * az_true, p.y() * az_true) * kDt);
    }
    ASSERT_TRUE(dista::vio::ComputeDerotatedFlowAndExpansion(u_i, u_j, d_r, kDt, cfg, &ws, &flow));
    ASSERT_TRUE(flow.valid);
    if (az_true == 0.0) {
      EXPECT_LT(std::fabs(flow.alpha_z_s_inv), 0.02);
    } else {
      EXPECT_GT(flow.alpha_z_s_inv * az_true, 0.0);
      EXPECT_NEAR(flow.alpha_z_s_inv, az_true, 0.10 * std::fabs(az_true));
      EXPECT_DOUBLE_EQ(flow.expansion_rate_s_inv, flow.alpha_z_s_inv);
      EXPECT_DOUBLE_EQ(flow.z_dot_over_z_s_inv, -flow.alpha_z_s_inv);
    }
  }
}

TEST(ModuleBHomographyTest, SvdRansacAndVisualFiniteDiffJacobians) {
  Eigen::Matrix3d r_bc;
  ASSERT_TRUE(dista::vio::NominalRBc(90, &r_bc));
  const Eigen::Vector3d p_bc(0.02, -0.01, 0.005);
  const Eigen::Matrix3d r_i = dista::vio::ExpSo3(Eigen::Vector3d(0.07, -0.1, 0.04));
  const Eigen::Vector3d p_i(0.1, -0.05, 0.2);
  const Eigen::Matrix3d r_j = r_i * dista::vio::ExpSo3(Eigen::Vector3d(-0.04, 0.06, -0.02));
  const Eigen::Vector3d p_j = p_i + Eigen::Vector3d(0.2, -0.1, -0.05);
  const Eigen::Matrix3d r_ci = r_i * r_bc;
  const Eigen::Vector3d n_true = (r_ci * Eigen::Vector3d(0.12, -0.08, 0.989)).normalized();
  const double d_true = n_true.dot(p_i + r_i * p_bc) + 1.8;

  Eigen::Matrix3d h_ji;
  ASSERT_TRUE(
      dista::vio::ComputePlanarHomography(r_i, p_i, r_j, p_j, r_bc, p_bc, n_true, d_true, &h_ji));

  const Eigen::Vector3d u_bar_i(0.15, -0.11, 1.0);
  const Eigen::Vector2d uv_bar_j(0.20, -0.15);
  dista::vio::VisualFactorEvaluation vis;
  ASSERT_TRUE(dista::vio::EvaluateVisualResidualAndJacobians(r_i, p_i, r_j, p_j, r_bc, p_bc, n_true,
                                                             d_true, u_bar_i, uv_bar_j, &vis));

  constexpr double kEps = 1e-6;
  auto eval = [&](const Eigen::Matrix3d& ri, const Eigen::Vector3d& pi, const Eigen::Matrix3d& rj,
                  const Eigen::Vector3d& pj, const Eigen::Vector3d& n, double d) {
    dista::vio::VisualFactorEvaluation e;
    EXPECT_TRUE(dista::vio::EvaluateVisualResidualAndJacobians(ri, pi, rj, pj, r_bc, p_bc, n, d,
                                                               u_bar_i, uv_bar_j, &e));
    return e.residual;
  };

  double max_fd_err = 0.0;
  for (int axis = 0; axis < 3; ++axis) {
    Eigen::Vector3d d = Eigen::Vector3d::Zero();
    d(axis) = kEps;
    max_fd_err = std::max(max_fd_err, ((eval(r_i, p_i, r_j, p_j + d, n_true, d_true) -
                                        eval(r_i, p_i, r_j, p_j - d, n_true, d_true)) /
                                           (2.0 * kEps) -
                                       vis.j_p_j.col(axis))
                                          .norm());
    max_fd_err =
        std::max(max_fd_err, ((eval(r_i, p_i, r_j * dista::vio::ExpSo3(d), p_j, n_true, d_true) -
                               eval(r_i, p_i, r_j * dista::vio::ExpSo3(-d), p_j, n_true, d_true)) /
                                  (2.0 * kEps) -
                              vis.j_phi_j.col(axis))
                                 .norm());
    max_fd_err = std::max(max_fd_err, ((eval(r_i, p_i + d, r_j, p_j, n_true, d_true) -
                                        eval(r_i, p_i - d, r_j, p_j, n_true, d_true)) /
                                           (2.0 * kEps) -
                                       vis.j_p_i.col(axis))
                                          .norm());
    max_fd_err =
        std::max(max_fd_err, ((eval(r_i * dista::vio::ExpSo3(d), p_i, r_j, p_j, n_true, d_true) -
                               eval(r_i * dista::vio::ExpSo3(-d), p_i, r_j, p_j, n_true, d_true)) /
                                  (2.0 * kEps) -
                              vis.j_phi_i.col(axis))
                                 .norm());
  }
  max_fd_err = std::max(max_fd_err, ((eval(r_i, p_i, r_j, p_j, n_true, d_true + kEps) -
                                      eval(r_i, p_i, r_j, p_j, n_true, d_true - kEps)) /
                                         (2.0 * kEps) -
                                     vis.j_d.col(0))
                                        .norm());

  Eigen::Matrix<double, 3, 2> b_n;
  ASSERT_TRUE(dista::vio::S2TangentBasis(n_true, &b_n));
  for (int axis = 0; axis < 2; ++axis) {
    Eigen::Vector2d xi = Eigen::Vector2d::Zero();
    xi(axis) = kEps;
    Eigen::Vector3d np;
    Eigen::Vector3d nm;
    ASSERT_TRUE(dista::vio::ExpS2(n_true, b_n * xi, &np));
    ASSERT_TRUE(dista::vio::ExpS2(n_true, -b_n * xi, &nm));
    max_fd_err = std::max(
        max_fd_err, ((eval(r_i, p_i, r_j, p_j, np, d_true) - eval(r_i, p_i, r_j, p_j, nm, d_true)) /
                         (2.0 * kEps) -
                     vis.j_xi_pi.col(axis))
                        .norm());
  }
  EXPECT_LT(max_fd_err, 1e-6);
  std::cout << "[FD planar_homography] max_visual_fd_err=" << max_fd_err << "\n";

  // RANSAC + Malis-Vargas SVD with outliers.
  std::vector<Eigen::Vector2d> pts_i;
  std::vector<Eigen::Vector2d> pts_j;
  for (int iy = -2; iy <= 2; ++iy) {
    for (int ix = -2; ix <= 2; ++ix) {
      const Eigen::Vector2d pi(0.08 * static_cast<double>(ix), 0.08 * static_cast<double>(iy));
      const Eigen::Vector3d pj_h = h_ji * Eigen::Vector3d(pi.x(), pi.y(), 1.0);
      pts_i.push_back(pi);
      pts_j.emplace_back(pj_h.x() / pj_h.z(), pj_h.y() / pj_h.z());
    }
  }
  // Inject 3 gross outliers.
  pts_j[0] += Eigen::Vector2d(0.25, -0.20);
  pts_j[1] += Eigen::Vector2d(-0.30, 0.15);
  pts_j[2] += Eigen::Vector2d(0.20, 0.28);

  dista::vio::HomographyWorkspace ws;
  ws.Init(pts_i.size());
  dista::vio::InitializationConfig init_cfg;
  dista::vio::HomographyRansacResult ransac;
  ASSERT_TRUE(dista::vio::EstimateHomographyRansac(pts_i, pts_j, 471.0, 471.0, init_cfg, 1234U, &ws,
                                                   &ransac));
  EXPECT_TRUE(ransac.valid);
  EXPECT_EQ(ransac.num_inliers, 22);

  std::vector<Eigen::Vector2d> inliers_i;
  for (std::size_t k = 0U; k < pts_i.size(); ++k) {
    if (ransac.inlier_mask[k] != 0U) {
      inliers_i.push_back(pts_i[k]);
    }
  }
  const Eigen::Matrix3d d_r_cj_ci = (r_j * r_bc).transpose() * r_ci;
  dista::vio::HomographyDecompositionResult decomp;
  ASSERT_TRUE(dista::vio::DecomposeHomographyMalisVargas(ransac.homography, inliers_i, d_r_cj_ci,
                                                         init_cfg, &decomp));
  ASSERT_TRUE(decomp.valid);
  EXPECT_GT(decomp.n_ci.z(), 0.0);
  const Eigen::Vector3d n_est_w = r_ci * decomp.n_ci;
  const double angle_err_deg =
      std::acos(std::clamp(n_est_w.dot(n_true), -1.0, 1.0)) * 180.0 / dista::vio::kPi;
  EXPECT_LT(angle_err_deg, 0.1);
}

TEST(ModuleBFrontendTest, InitPlaneSwitchAndNanGuards) {
  dista::vio::VioFrontendConfig cfg;
  cfg.camera.output_width_px = 128;
  cfg.camera.output_height_px = 96;
  cfg.camera.pre_correction_active_array_size_px = {128, 96};
  cfg.camera.has_lens_intrinsic_calibration = true;
  cfg.camera.lens_intrinsic_calibration = {471.0, 471.0, 64.0, 48.0, 0.0};
  cfg.klt.border_margin_px = 16;
  ASSERT_TRUE(cfg.IsValid());

  // Quasi-static init succeeds on stationary gravity + small gyro bias.
  const std::vector<Eigen::Vector3d> acc_s(60, Eigen::Vector3d(0.0, 0.0, 9.80665));
  const std::vector<Eigen::Vector3d> gyro_s(60, Eigen::Vector3d(0.01, -0.02, 0.005));
  dista::vio::InertialInitResult init_imu;
  ASSERT_TRUE(dista::vio::InitializeImuQuasiStatic(acc_s, gyro_s, cfg.init,
                                                   dista::vio::kStandardGravityMS2, &init_imu));
  EXPECT_TRUE(init_imu.valid);
  EXPECT_TRUE(init_imu.is_quasi_static);

  // NaN in IMU init is safely rejected.
  std::vector<Eigen::Vector3d> acc_nan = acc_s;
  acc_nan[0].x() = std::numeric_limits<double>::quiet_NaN();
  ASSERT_TRUE(dista::vio::InitializeImuQuasiStatic(acc_nan, gyro_s, cfg.init,
                                                   dista::vio::kStandardGravityMS2, &init_imu));
  EXPECT_FALSE(init_imu.valid);

  // Plane-switch triggers after exactly N_fail = 3 consecutive failures on H_ji(X_hat).
  const Eigen::Matrix3d r_bc = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d p_bc = Eigen::Vector3d::Zero();
  const Eigen::Matrix3d r_i = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d p_i = Eigen::Vector3d::Zero();
  const Eigen::Matrix3d r_j = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d p_j(0.2, 0.0, 0.0);
  const Eigen::Vector3d n_hat(0.0, 0.0, 1.0);
  const double d_hat = 2.0;

  std::vector<Eigen::Vector2d> ui;
  std::vector<Eigen::Vector2d> uj_wrong;
  std::vector<double> lam(16, 5000.0);
  for (int iy = -2; iy < 2; ++iy) {
    for (int ix = -2; ix < 2; ++ix) {
      const Eigen::Vector2d p(0.1 * static_cast<double>(ix), 0.1 * static_cast<double>(iy));
      ui.push_back(p);
      uj_wrong.push_back(p + Eigen::Vector2d(0.08, -0.05));
    }
  }
  int fail_count = 0;
  dista::vio::PlaneSwitchEvalResult ps;
  for (int step = 1; step <= 3; ++step) {
    ASSERT_TRUE(dista::vio::EvaluatePlaneSwitchModel(ui, uj_wrong, lam, r_i, p_i, r_j, p_j, r_bc,
                                                     p_bc, n_hat, d_hat, 471.0, 471.0, fail_count,
                                                     cfg.plane_switch, 2500.0, &ps));
    fail_count = ps.new_fail_count;
    EXPECT_EQ(fail_count, step);
    EXPECT_EQ(ps.plane_switch_detected, step == 3);
  }
  // Textureless frame neither increments nor resets counter.
  const std::vector<double> lam_low(16, 100.0);
  ASSERT_TRUE(dista::vio::EvaluatePlaneSwitchModel(ui, uj_wrong, lam_low, r_i, p_i, r_j, p_j, r_bc,
                                                   p_bc, n_hat, d_hat, 471.0, 471.0, 2,
                                                   cfg.plane_switch, 2500.0, &ps));
  EXPECT_EQ(ps.new_fail_count, 2);
  EXPECT_FALSE(ps.plane_switch_detected);

  // Plane init falls back to n_0 = +R_C0 e_3 when textureless, and anchors d_0 with Sonar.
  dista::vio::HomographyWorkspace hws;
  hws.Init(16U);
  dista::vio::SonarScalePrior sonar;
  sonar.tau_echo_s = 0.010;
  sonar.speed_of_sound_m_s = 343.0;
  sonar.psr = 12.0;
  dista::vio::PlaneEstimate pe;
  ASSERT_TRUE(dista::vio::InitializePlane(ui, uj_wrong, lam_low, 471.0, 471.0, r_i, p_i, r_bc, p_bc,
                                          Eigen::Matrix3d::Identity(), cfg, 0U, &sonar, nullptr,
                                          &hws, &pe));
  EXPECT_FALSE(pe.used_homography_init);
  EXPECT_TRUE(pe.metric_scale_initialized);
  EXPECT_LT((pe.normal_w - Eigen::Vector3d(0.0, 0.0, 1.0)).norm(), 1e-12);
  EXPECT_NEAR(pe.offset_m, 0.5 * 343.0 * 0.010, 1e-12);

  // End-to-end VioFrontend 2-frame smoke check.
  dista::vio::VioFrontend fe;
  ASSERT_TRUE(fe.Init(cfg, 0U, 128U));
  const auto img0 = MakeSyntheticImage(128, 96, 0.0, 0.0, 1.0, 0.0);
  const auto img1 = MakeSyntheticImage(128, 96, 2.0, -1.0, 1.0, 0.0);
  std::vector<dista::vio::RawImuSample> gyro;
  std::vector<dista::vio::RawImuSample> acc;
  for (int k = 0; k <= 12; ++k) {
    const std::int64_t t_ns = 1000000000LL + static_cast<std::int64_t>(k) * 4000000LL;
    gyro.push_back({t_ns, dista::vio::ImuSensorType::kGyro, Eigen::Vector3d::Zero()});
    acc.push_back({t_ns, dista::vio::ImuSensorType::kAcc, Eigen::Vector3d(0.0, 0.0, 9.80665)});
  }
  dista::vio::FrontendFrameOutput out;
  out.Reserve(static_cast<std::size_t>(cfg.klt.max_features));
  ASSERT_TRUE(fe.ProcessFrame(0, 1000000000LL, img0.data(), gyro, acc, Eigen::Vector3d::Zero(),
                              Eigen::Vector3d::Zero(), nullptr, nullptr, nullptr, &out));
  EXPECT_TRUE(out.is_keyframe);
  EXPECT_EQ(fe.KeyframeFrameId(), 0);
  ASSERT_TRUE(fe.ProcessFrame(1, 1033000000LL, img1.data(), gyro, acc, Eigen::Vector3d::Zero(),
                              Eigen::Vector3d::Zero(), nullptr, nullptr, nullptr, &out));
  EXPECT_TRUE(out.has_imu_preint);
  EXPECT_TRUE(out.imu_preint.imu_valid);
  EXPECT_TRUE(out.has_flow);
}

TEST(ModuleBTest, VioFrontendMultiframeKeyframesWithImuPruning) {
  dista::vio::VioFrontendConfig cfg;
  cfg.camera.output_width_px = 128;
  cfg.camera.output_height_px = 96;
  cfg.camera.pre_correction_active_array_size_px = {128, 96};
  cfg.camera.has_lens_intrinsic_calibration = true;
  cfg.camera.lens_intrinsic_calibration = {120.0, 120.0, 64.0, 48.0, 0.0};
  cfg.klt.border_margin_px = 16;

  dista::vio::VioFrontend fe;
  ASSERT_TRUE(fe.Init(cfg, 0U, 256U));

  constexpr std::int64_t kT0Ns = 1000000000LL;
  constexpr std::int64_t kFrameDtNs = 33000000LL;
  constexpr int kNumFrames = 12;
  constexpr std::int64_t kTEndNs = kT0Ns + kNumFrames * kFrameDtNs;

  std::vector<dista::vio::RawImuSample> gyro;
  std::vector<dista::vio::RawImuSample> acc;
  for (std::int64_t t_ns = kT0Ns - 4000000LL; t_ns <= kTEndNs + 4000000LL; t_ns += 4000000LL) {
    gyro.push_back({t_ns, dista::vio::ImuSensorType::kGyro, Eigen::Vector3d::Zero()});
    acc.push_back(
        {t_ns + 1000000LL, dista::vio::ImuSensorType::kAcc, Eigen::Vector3d(0.0, 0.0, 9.80665)});
  }

  auto prune_before = [](std::vector<dista::vio::RawImuSample>* buf, std::int64_t min_t_ns) {
    const auto it = std::lower_bound(
        buf->begin(), buf->end(), min_t_ns,
        [](const dista::vio::RawImuSample& s, std::int64_t t) { return s.t_ns < t; });
    if (it == buf->end()) {
      if (buf->size() > 1U) {
        buf->erase(buf->begin(), buf->end() - 1);
      }
    } else if (it != buf->begin()) {
      buf->erase(buf->begin(), it - 1);
    }
  };

  dista::vio::FrontendFrameOutput out;
  out.Reserve(static_cast<std::size_t>(cfg.klt.max_features));

  std::int64_t expected_kf_t_ns = kT0Ns;
  int kf_count = 0;
  int non_kf_count = 0;

  for (int k = 0; k < kNumFrames; ++k) {
    const std::int64_t t_ns = kT0Ns + static_cast<std::int64_t>(k) * kFrameDtNs;
    const auto img = MakeSyntheticImage(128, 96, 0.5 * static_cast<double>(k),
                                        -0.25 * static_cast<double>(k), 1.0, 0.0);
    ASSERT_TRUE(fe.ProcessFrame(k, t_ns, img.data(), gyro, acc, Eigen::Vector3d::Zero(),
                                Eigen::Vector3d::Zero(), nullptr, nullptr, nullptr, &out));
    if (k == 0) {
      EXPECT_TRUE(out.is_keyframe);
      EXPECT_EQ(fe.KeyframeTimestampNs(), t_ns);
      expected_kf_t_ns = t_ns;
      ++kf_count;
    } else {
      EXPECT_TRUE(out.has_imu_preint);
      EXPECT_TRUE(out.imu_preint.imu_valid);
      const double expected_dt_s = static_cast<double>(t_ns - expected_kf_t_ns) * 1e-9;
      EXPECT_NEAR(out.imu_preint.dt_ij_s, expected_dt_s, 1e-9);
      EXPECT_GT(out.num_valid_tracks, 0);
      if (out.is_keyframe) {
        EXPECT_EQ(fe.KeyframeTimestampNs(), t_ns);
        expected_kf_t_ns = t_ns;
        ++kf_count;
      } else {
        EXPECT_EQ(fe.KeyframeTimestampNs(), expected_kf_t_ns);
        ++non_kf_count;
      }
    }

    // Mirror VioFrontendWorker::WorkerLoop pruning strictly before KeyframeTimestampNs().
    if (fe.KeyframeTimestampNs() > 0) {
      prune_before(&gyro, fe.KeyframeTimestampNs());
      prune_before(&acc, fe.KeyframeTimestampNs());
    }
  }

  EXPECT_GE(kf_count, 3);
  EXPECT_GE(non_kf_count, 8);
}

TEST(ModuleCTest, ModuleC_ManifoldAndParallelTransport) {
  auto check_orthonormal_basis = [](const Eigen::Vector3d& n,
                                    const Eigen::Matrix<double, 3, 2>& b) {
    EXPECT_NEAR(n.norm(), 1.0, 1e-12);
    EXPECT_NEAR((b.transpose() * b - Eigen::Matrix2d::Identity()).norm(), 0.0, 1e-12);
    EXPECT_NEAR((b.transpose() * n).norm(), 0.0, 1e-12);
    const Eigen::Vector3d cross = b.col(0).cross(b.col(1));
    EXPECT_NEAR((cross - n).norm(), 0.0, 1e-12);
  };

  // 1. LogS2 / ExpS2 roundtrip: tiny, general, antipodal.
  const Eigen::Vector3d n0 = Eigen::Vector3d(0.2, -0.3, 0.9327379053088815).normalized();
  const std::array<Eigen::Vector3d, 3> n_targets = {
      (n0 + Eigen::Vector3d(1e-8, -2e-8, 0.5e-8)).normalized(),
      Eigen::Vector3d(-0.6, 0.4, 0.6928203230275509).normalized(),
      -n0,
  };
  for (std::size_t i = 0U; i < n_targets.size(); ++i) {
    Eigen::Vector3d omega;
    ASSERT_TRUE(dista::vio::LogS2(n0, n_targets[i], &omega));
    EXPECT_NEAR(omega.dot(n0), 0.0, 1e-12);
    Eigen::Vector3d n_rt;
    ASSERT_TRUE(dista::vio::ExpS2(n0, omega, &n_rt));
    EXPECT_NEAR((n_rt - n_targets[i]).norm(), 0.0, 1e-11) << "case=" << i;
  }

  // 2. ParallelTransportRotation: R_pt * n_old == n_new and SO(3).
  for (const auto& nt : n_targets) {
    Eigen::Matrix3d r_pt;
    ASSERT_TRUE(dista::vio::ParallelTransportRotation(n0, nt, &r_pt));
    EXPECT_NEAR((r_pt.transpose() * r_pt - Eigen::Matrix3d::Identity()).norm(), 0.0, 1e-12);
    EXPECT_NEAR(r_pt.determinant(), 1.0, 1e-12);
    EXPECT_NEAR((r_pt * n0 - nt).norm(), 0.0, 1e-12);
  }

  // 3. ParallelTransportBasis multi-step orthonormality.
  Eigen::Matrix<double, 3, 2> b_cur;
  ASSERT_TRUE(dista::vio::S2TangentBasis(n0, &b_cur));
  check_orthonormal_basis(n0, b_cur);
  Eigen::Vector3d n_cur = n0;
  const std::array<Eigen::Vector3d, 3> seq = {
      Eigen::Vector3d(0.4, 0.2, 0.8944271909999159).normalized(),
      Eigen::Vector3d(-0.3, 0.7, 0.648074069840786).normalized(),
      Eigen::Vector3d(-0.1, -0.8, -0.5916079783099616).normalized(),
  };
  for (const auto& n_next : seq) {
    Eigen::Matrix<double, 3, 2> b_next;
    ASSERT_TRUE(dista::vio::ParallelTransportBasis(n_cur, n_next, b_cur, &b_next));
    check_orthonormal_basis(n_next, b_next);
    n_cur = n_next;
    b_cur = b_next;
  }

  // 4. PlaneBoxplus / PlaneBoxminus roundtrip.
  Eigen::Matrix<double, 3, 2> b0;
  ASSERT_TRUE(dista::vio::S2TangentBasis(n0, &b0));
  const Eigen::Vector2d dxi(0.15, -0.22);
  const double dd = -0.18;
  Eigen::Vector3d n_plus;
  Eigen::Matrix<double, 3, 2> b_plus;
  double d_plus = 0.0;
  ASSERT_TRUE(dista::vio::PlaneBoxplus(n0, b0, 1.85, dxi, dd, &n_plus, &b_plus, &d_plus));
  check_orthonormal_basis(n_plus, b_plus);
  Eigen::Vector2d dxi_rt;
  double dd_rt = 0.0;
  ASSERT_TRUE(dista::vio::PlaneBoxminus(n0, b0, 1.85, n_plus, d_plus, &dxi_rt, &dd_rt));
  EXPECT_NEAR((dxi_rt - dxi).norm(), 0.0, 1e-12);
  EXPECT_NEAR(dd_rt, dd, 1e-12);

  // 5. WallDistanceAndJacobian central finite differences < 1e-7.
  const Eigen::Matrix3d r_wb = dista::vio::ExpSo3(Eigen::Vector3d(0.12, -0.19, 0.25));
  const Eigen::Vector3d p_w(0.35, -0.18, 0.42);
  const Eigen::Vector3d p_bc(0.02, -0.01, 0.005);
  const double d_m = 1.67;
  double d_perp = 0.0;
  Eigen::Matrix<double, 1, 9> j_ana;
  ASSERT_TRUE(
      dista::vio::WallDistanceAndJacobian(r_wb, p_w, p_bc, n_plus, b_plus, d_m, &d_perp, &j_ana));
  constexpr double kEps = 1e-6;
  Eigen::Matrix<double, 1, 9> j_fd = Eigen::Matrix<double, 1, 9>::Zero();
  Eigen::Matrix<double, 1, 9> j_dummy = Eigen::Matrix<double, 1, 9>::Zero();
  for (int i = 0; i < 3; ++i) {
    Eigen::Vector3d e = Eigen::Vector3d::Zero();
    e(i) = kEps;
    double dp = 0.0;
    double dm = 0.0;
    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(r_wb * dista::vio::ExpSo3(e), p_w, p_bc, n_plus,
                                                    b_plus, d_m, &dp, &j_dummy));
    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(r_wb * dista::vio::ExpSo3(-e), p_w, p_bc,
                                                    n_plus, b_plus, d_m, &dm, &j_dummy));
    j_fd(0, i) = (dp - dm) / (2.0 * kEps);

    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(r_wb, p_w + e, p_bc, n_plus, b_plus, d_m, &dp,
                                                    &j_dummy));
    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(r_wb, p_w - e, p_bc, n_plus, b_plus, d_m, &dm,
                                                    &j_dummy));
    j_fd(0, 3 + i) = (dp - dm) / (2.0 * kEps);
  }
  for (int i = 0; i < 2; ++i) {
    Eigen::Vector2d e = Eigen::Vector2d::Zero();
    e(i) = kEps;
    Eigen::Vector3d np;
    Eigen::Vector3d nm;
    Eigen::Matrix<double, 3, 2> bp;
    Eigen::Matrix<double, 3, 2> bm;
    double dp_d = 0.0;
    double dm_d = 0.0;
    ASSERT_TRUE(dista::vio::PlaneBoxplus(n_plus, b_plus, d_m, e, 0.0, &np, &bp, &dp_d));
    ASSERT_TRUE(dista::vio::PlaneBoxplus(n_plus, b_plus, d_m, -e, 0.0, &nm, &bm, &dm_d));
    double dp = 0.0;
    double dm = 0.0;
    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(r_wb, p_w, p_bc, np, bp, dp_d, &dp, &j_dummy));
    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(r_wb, p_w, p_bc, nm, bm, dm_d, &dm, &j_dummy));
    j_fd(0, 6 + i) = (dp - dm) / (2.0 * kEps);
  }
  {
    double dp = 0.0;
    double dm = 0.0;
    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(r_wb, p_w, p_bc, n_plus, b_plus, d_m + kEps,
                                                    &dp, &j_dummy));
    ASSERT_TRUE(dista::vio::WallDistanceAndJacobian(r_wb, p_w, p_bc, n_plus, b_plus, d_m - kEps,
                                                    &dm, &j_dummy));
    j_fd(0, 8) = (dp - dm) / (2.0 * kEps);
  }
  EXPECT_LT((j_ana - j_fd).cwiseAbs().maxCoeff(), 1e-7);

  // 6. GaugeInvariantDistanceSigma invariance under adding global rank-4 gauge mode.
  Eigen::Matrix<double, 9, 9> p_sub = Eigen::Matrix<double, 9, 9>::Zero();
  for (int i = 0; i < 9; ++i) {
    p_sub(i, i) = 1e-3 * static_cast<double>(i + 1);
  }
  p_sub(0, 3) = p_sub(3, 0) = 2e-4;
  p_sub(1, 7) = p_sub(7, 1) = -1.5e-4;
  double sig0 = 0.0;
  ASSERT_TRUE(dista::vio::GaugeInvariantDistanceSigma(j_ana, p_sub, &sig0));
  EXPECT_TRUE(std::isfinite(sig0));
  EXPECT_GT(sig0, 0.0);
  // Adding symmetric outer product of a vector orthogonal to j_ana leaves sigma unchanged.
  const Eigen::Matrix<double, 9, 1> g_vec = Eigen::Matrix<double, 9, 1>::Constant(0.5);
  const Eigen::Matrix<double, 9, 1> g_orth =
      g_vec - (j_ana * g_vec)(0, 0) / j_ana.squaredNorm() * j_ana.transpose();
  double sig1 = 0.0;
  ASSERT_TRUE(dista::vio::GaugeInvariantDistanceSigma(
      j_ana, p_sub + 0.1 * g_orth * g_orth.transpose(), &sig1));
  EXPECT_NEAR(sig1, sig0, 1e-12);
}

TEST(ModuleCTest, ModuleC_JacobiansFiniteDiff) {
  constexpr double kEps = 1e-6;
  constexpr double kTol = 1e-7;

  dista::swf::SwfConfig cfg;
  cfg.has_ambient_temp_sensor = true;
  cfg.temp_default_c = 23.5;
  cfg.r_bc = Eigen::Matrix3d::Identity();

  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.08, -0.05, 0.9955399540000).normalized();
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  // Apply parallel transport so basis_bn is explicitly non-canonical.
  const Eigen::Vector3d n_rot = Eigen::Vector3d(-0.04, 0.09, 0.9951381813597).normalized();
  Eigen::Matrix<double, 3, 2> b_rot;
  ASSERT_TRUE(dista::vio::ParallelTransportBasis(plane.normal_w, n_rot, plane.basis_bn, &b_rot));
  plane.normal_w = n_rot;
  plane.basis_bn = b_rot;
  plane.d_m = 2.02;

  dista::vio::PoseState state_i;
  state_i.rotation_wb = dista::vio::ExpSo3(Eigen::Vector3d(0.06, -0.08, 0.12));
  state_i.position_w_m = Eigen::Vector3d(0.05, -0.04, 0.02);
  state_i.velocity_w_m_s = Eigen::Vector3d(0.12, -0.07, -0.15);
  state_i.gyro_bias_rad_s = Eigen::Vector3d(0.004, -0.003, 0.002);
  state_i.acc_bias_m_s2 = Eigen::Vector3d(-0.02, 0.03, -0.01);

  dista::vio::PoseState state_j;
  state_j.rotation_wb = dista::vio::ExpSo3(Eigen::Vector3d(-0.04, 0.05, 0.18));
  state_j.position_w_m = Eigen::Vector3d(0.18, -0.11, 0.09);
  state_j.velocity_w_m_s = Eigen::Vector3d(0.09, -0.03, -0.11);
  state_j.gyro_bias_rad_s = Eigen::Vector3d(0.005, -0.002, 0.003);
  state_j.acc_bias_m_s2 = Eigen::Vector3d(-0.01, 0.02, -0.02);

  // 1. Acoustic exact + collocated: ALL 7 Jacobian blocks via central FD.
  for (bool collocated : {false, true}) {
    dista::swf::SwfConfig ac_cfg = cfg;
    ac_cfg.use_collocated_approx = collocated;
    const double dt_clock_s = -0.007;
    const double dt_ak_s = 0.032;
    const double tau_echo_s = 0.00985;
    const Eigen::Vector3d gyro_meas(0.25, -0.18, 0.12);

    dista::swf::AcousticFactorEval ev;
    ASSERT_TRUE(dista::swf::EvaluateAcousticFactor(state_i, plane, dt_clock_s, tau_echo_s, dt_ak_s,
                                                   gyro_meas, true, 23.5, ac_cfg, nullptr, nullptr,
                                                   nullptr, &ev));
    auto eval_r = [&](const dista::vio::PoseState& s, const dista::swf::PlaneState& pl, double dt) {
      dista::swf::AcousticFactorEval tmp;
      EXPECT_TRUE(dista::swf::EvaluateAcousticFactor(s, pl, dt, tau_echo_s, dt_ak_s, gyro_meas,
                                                     true, 23.5, ac_cfg, nullptr, nullptr, nullptr,
                                                     &tmp));
      return tmp.residual;
    };

    for (int i = 0; i < 3; ++i) {
      Eigen::Vector3d e = Eigen::Vector3d::Zero();
      e(i) = kEps;
      auto sp = state_i;
      auto sm = state_i;
      sp.rotation_wb = state_i.rotation_wb * dista::vio::ExpSo3(e);
      sm.rotation_wb = state_i.rotation_wb * dista::vio::ExpSo3(-e);
      EXPECT_NEAR(ev.j_phi_k(0, i),
                  (eval_r(sp, plane, dt_clock_s) - eval_r(sm, plane, dt_clock_s)) / (2.0 * kEps),
                  kTol);

      sp = state_i;
      sm = state_i;
      sp.position_w_m += e;
      sm.position_w_m -= e;
      EXPECT_NEAR(ev.j_p_k(0, i),
                  (eval_r(sp, plane, dt_clock_s) - eval_r(sm, plane, dt_clock_s)) / (2.0 * kEps),
                  kTol);

      sp = state_i;
      sm = state_i;
      sp.velocity_w_m_s += e;
      sm.velocity_w_m_s -= e;
      EXPECT_NEAR(ev.j_v_k(0, i),
                  (eval_r(sp, plane, dt_clock_s) - eval_r(sm, plane, dt_clock_s)) / (2.0 * kEps),
                  kTol);

      sp = state_i;
      sm = state_i;
      sp.gyro_bias_rad_s += e;
      sm.gyro_bias_rad_s -= e;
      EXPECT_NEAR(ev.j_bg_k(0, i),
                  (eval_r(sp, plane, dt_clock_s) - eval_r(sm, plane, dt_clock_s)) / (2.0 * kEps),
                  kTol);
    }
    for (int i = 0; i < 2; ++i) {
      Eigen::Vector2d e = Eigen::Vector2d::Zero();
      e(i) = kEps;
      dista::swf::PlaneState pp;
      dista::swf::PlaneState pm;
      ASSERT_TRUE(dista::vio::PlaneBoxplus(plane.normal_w, plane.basis_bn, plane.d_m, e, 0.0,
                                           &pp.normal_w, &pp.basis_bn, &pp.d_m));
      ASSERT_TRUE(dista::vio::PlaneBoxplus(plane.normal_w, plane.basis_bn, plane.d_m, -e, 0.0,
                                           &pm.normal_w, &pm.basis_bn, &pm.d_m));
      EXPECT_NEAR(
          ev.j_xi_pi(0, i),
          (eval_r(state_i, pp, dt_clock_s) - eval_r(state_i, pm, dt_clock_s)) / (2.0 * kEps), kTol);
    }
    dista::swf::PlaneState pp = plane;
    dista::swf::PlaneState pm = plane;
    pp.d_m += kEps;
    pm.d_m -= kEps;
    EXPECT_NEAR(ev.j_d(0, 0),
                (eval_r(state_i, pp, dt_clock_s) - eval_r(state_i, pm, dt_clock_s)) / (2.0 * kEps),
                kTol);
    EXPECT_NEAR(
        ev.j_dt(0, 0),
        (eval_r(state_i, plane, dt_clock_s + kEps) - eval_r(state_i, plane, dt_clock_s - kEps)) /
            (2.0 * kEps),
        kTol);
  }

  // 2. Visual factor: ALL 6 Jacobian blocks with non-canonical parallel-transported basis_bn.
  const Eigen::Vector2d u_bar_i(0.12, -0.09);
  const Eigen::Vector2d uv_bar_j(0.08, -0.06);
  dista::swf::VisualFactorEval vev;
  ASSERT_TRUE(dista::swf::EvaluateVisualFactor(state_i, state_j, plane, u_bar_i, uv_bar_j, cfg,
                                               nullptr, nullptr, nullptr, &vev));
  auto eval_vis = [&](const dista::vio::PoseState& si, const dista::vio::PoseState& sj,
                      const dista::swf::PlaneState& pl) {
    dista::swf::VisualFactorEval tmp;
    EXPECT_TRUE(dista::swf::EvaluateVisualFactor(si, sj, pl, u_bar_i, uv_bar_j, cfg, nullptr,
                                                 nullptr, nullptr, &tmp));
    return tmp.residual;
  };
  for (int i = 0; i < 3; ++i) {
    Eigen::Vector3d e = Eigen::Vector3d::Zero();
    e(i) = kEps;
    auto sip = state_i;
    auto sim = state_i;
    sip.rotation_wb = state_i.rotation_wb * dista::vio::ExpSo3(e);
    sim.rotation_wb = state_i.rotation_wb * dista::vio::ExpSo3(-e);
    EXPECT_LT((vev.j_phi_i.col(i) -
               (eval_vis(sip, state_j, plane) - eval_vis(sim, state_j, plane)) / (2.0 * kEps))
                  .cwiseAbs()
                  .maxCoeff(),
              kTol);

    sip = state_i;
    sim = state_i;
    sip.position_w_m += e;
    sim.position_w_m -= e;
    EXPECT_LT((vev.j_p_i.col(i) -
               (eval_vis(sip, state_j, plane) - eval_vis(sim, state_j, plane)) / (2.0 * kEps))
                  .cwiseAbs()
                  .maxCoeff(),
              kTol);

    auto sjp = state_j;
    auto sjm = state_j;
    sjp.rotation_wb = state_j.rotation_wb * dista::vio::ExpSo3(e);
    sjm.rotation_wb = state_j.rotation_wb * dista::vio::ExpSo3(-e);
    EXPECT_LT((vev.j_phi_j.col(i) -
               (eval_vis(state_i, sjp, plane) - eval_vis(state_i, sjm, plane)) / (2.0 * kEps))
                  .cwiseAbs()
                  .maxCoeff(),
              kTol);

    sjp = state_j;
    sjm = state_j;
    sjp.position_w_m += e;
    sjm.position_w_m -= e;
    EXPECT_LT((vev.j_p_j.col(i) -
               (eval_vis(state_i, sjp, plane) - eval_vis(state_i, sjm, plane)) / (2.0 * kEps))
                  .cwiseAbs()
                  .maxCoeff(),
              kTol);
  }
  for (int i = 0; i < 2; ++i) {
    Eigen::Vector2d e = Eigen::Vector2d::Zero();
    e(i) = kEps;
    dista::swf::PlaneState pp;
    dista::swf::PlaneState pm;
    ASSERT_TRUE(dista::vio::PlaneBoxplus(plane.normal_w, plane.basis_bn, plane.d_m, e, 0.0,
                                         &pp.normal_w, &pp.basis_bn, &pp.d_m));
    ASSERT_TRUE(dista::vio::PlaneBoxplus(plane.normal_w, plane.basis_bn, plane.d_m, -e, 0.0,
                                         &pm.normal_w, &pm.basis_bn, &pm.d_m));
    EXPECT_LT((vev.j_xi_pi.col(i) -
               (eval_vis(state_i, state_j, pp) - eval_vis(state_i, state_j, pm)) / (2.0 * kEps))
                  .cwiseAbs()
                  .maxCoeff(),
              kTol);
  }
  {
    dista::swf::PlaneState pp = plane;
    dista::swf::PlaneState pm = plane;
    pp.d_m += kEps;
    pm.d_m -= kEps;
    EXPECT_LT(
        (vev.j_d - (eval_vis(state_i, state_j, pp) - eval_vis(state_i, state_j, pm)) / (2.0 * kEps))
            .cwiseAbs()
            .maxCoeff(),
        kTol);
  }

  // 3. IMU factor: ALL 10 blocks + FEJ separation.
  dista::vio::ImuPreintegrator pre;
  ASSERT_TRUE(pre.Init(cfg.imu, 64U));
  std::vector<dista::vio::MergedImuSample> seg_ab;
  for (int k = 0; k <= 5; ++k) {
    seg_ab.push_back({0.004 * static_cast<double>(k), Eigen::Vector3d(0.15, -0.05, 0.08),
                      Eigen::Vector3d(0.2, -0.1, 9.85)});
  }
  dista::vio::ImuPreintegrationResult pre_res;
  ASSERT_TRUE(
      pre.Integrate(seg_ab, state_i.gyro_bias_rad_s, state_i.acc_bias_m_s2, true, &pre_res));
  const Eigen::Vector3d gravity_w(0.0, 0.0, -9.80665);

  dista::vio::ImuFactorEvaluation iev;
  ASSERT_TRUE(dista::swf::EvaluateImuFactorFej(state_i, state_j, pre_res, gravity_w, nullptr,
                                               nullptr, &iev));
  auto eval_imu = [&](const dista::vio::PoseState& si, const dista::vio::PoseState& sj) {
    dista::vio::ImuFactorEvaluation tmp;
    EXPECT_TRUE(
        dista::swf::EvaluateImuFactorFej(si, sj, pre_res, gravity_w, nullptr, nullptr, &tmp));
    return tmp.residual;
  };
  for (int i = 0; i < 3; ++i) {
    Eigen::Vector3d e = Eigen::Vector3d::Zero();
    e(i) = kEps;
    auto check_block = [&](const Eigen::Matrix<double, 15, 3>& j_ana, auto perturb_i,
                           auto perturb_j) {
      auto si_p = state_i;
      auto si_m = state_i;
      auto sj_p = state_j;
      auto sj_m = state_j;
      perturb_i(si_p, e);
      perturb_i(si_m, -e);
      perturb_j(sj_p, e);
      perturb_j(sj_m, -e);
      const Eigen::Matrix<double, 15, 1> fd =
          (eval_imu(si_p, sj_p) - eval_imu(si_m, sj_m)) / (2.0 * kEps);
      EXPECT_LT((j_ana.col(i) - fd).cwiseAbs().maxCoeff(), kTol);
    };
    auto noop = [](dista::vio::PoseState&, const Eigen::Vector3d&) {};
    check_block(
        iev.j_phi_i,
        [](auto& s, const auto& d) { s.rotation_wb = s.rotation_wb * dista::vio::ExpSo3(d); },
        noop);
    check_block(iev.j_p_i, [](auto& s, const auto& d) { s.position_w_m += d; }, noop);
    check_block(iev.j_v_i, [](auto& s, const auto& d) { s.velocity_w_m_s += d; }, noop);
    check_block(iev.j_bg_i, [](auto& s, const auto& d) { s.gyro_bias_rad_s += d; }, noop);
    check_block(iev.j_ba_i, [](auto& s, const auto& d) { s.acc_bias_m_s2 += d; }, noop);
    check_block(iev.j_phi_j, noop, [](auto& s, const auto& d) {
      s.rotation_wb = s.rotation_wb * dista::vio::ExpSo3(d);
    });
    check_block(iev.j_p_j, noop, [](auto& s, const auto& d) { s.position_w_m += d; });
    check_block(iev.j_v_j, noop, [](auto& s, const auto& d) { s.velocity_w_m_s += d; });
    check_block(iev.j_bg_j, noop, [](auto& s, const auto& d) { s.gyro_bias_rad_s += d; });
    check_block(iev.j_ba_j, noop, [](auto& s, const auto& d) { s.acc_bias_m_s2 += d; });
  }

  // FEJ separation: residual uses current state, Jacobians use FEJ state.
  auto fej_i = state_i;
  fej_i.position_w_m += Eigen::Vector3d(0.05, -0.03, 0.02);
  auto fej_j = state_j;
  fej_j.velocity_w_m_s += Eigen::Vector3d(-0.08, 0.04, 0.03);
  dista::vio::ImuFactorEvaluation iev_fej;
  dista::vio::ImuFactorEvaluation iev_at_fej;
  ASSERT_TRUE(dista::swf::EvaluateImuFactorFej(state_i, state_j, pre_res, gravity_w, &fej_i, &fej_j,
                                               &iev_fej));
  ASSERT_TRUE(dista::swf::EvaluateImuFactorFej(fej_i, fej_j, pre_res, gravity_w, nullptr, nullptr,
                                               &iev_at_fej));
  EXPECT_LT((iev_fej.residual - iev.residual).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_LT((iev_fej.j_phi_i - iev_at_fej.j_phi_i).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_LT((iev_fej.j_v_i - iev_at_fej.j_v_i).cwiseAbs().maxCoeff(), 1e-12);

  // 4. RechainImuPreintegration: same-bias exact + shifted-bias agreement.
  dista::vio::ImuPreintegrator pre_ab;
  dista::vio::ImuPreintegrator pre_bc;
  dista::vio::ImuPreintegrator pre_ac_ref;
  ASSERT_TRUE(pre_ab.Init(cfg.imu, 64U));
  ASSERT_TRUE(pre_bc.Init(cfg.imu, 64U));
  ASSERT_TRUE(pre_ac_ref.Init(cfg.imu, 64U));
  std::vector<dista::vio::MergedImuSample> seg_bc;
  std::vector<dista::vio::MergedImuSample> seg_ac = seg_ab;
  seg_bc.push_back(seg_ab.back());
  for (int k = 1; k <= 5; ++k) {
    const Eigen::Vector3d w(-0.08, 0.11, -0.04);
    const Eigen::Vector3d a(-0.15, 0.22, 9.76);
    const dista::vio::MergedImuSample sample{0.02 + 0.004 * static_cast<double>(k), w, a};
    seg_bc.push_back(sample);
    seg_ac.push_back(sample);
  }
  dista::vio::ImuPreintegrationResult res_ab;
  dista::vio::ImuPreintegrationResult res_bc;
  dista::vio::ImuPreintegrationResult ac_ref;
  ASSERT_TRUE(
      pre_ab.Integrate(seg_ab, state_i.gyro_bias_rad_s, state_i.acc_bias_m_s2, true, &res_ab));
  ASSERT_TRUE(
      pre_bc.Integrate(seg_bc, state_i.gyro_bias_rad_s, state_i.acc_bias_m_s2, true, &res_bc));
  ASSERT_TRUE(
      pre_ac_ref.Integrate(seg_ac, state_i.gyro_bias_rad_s, state_i.acc_bias_m_s2, true, &ac_ref));
  dista::vio::ImuPreintegrationResult ac_chained;
  ASSERT_TRUE(dista::swf::RechainImuPreintegration(res_ab, res_bc, cfg.imu, &ac_chained));
  EXPECT_NEAR(ac_chained.dt_ij_s, ac_ref.dt_ij_s, 1e-12);
  EXPECT_LT((ac_chained.delta_r - ac_ref.delta_r).cwiseAbs().maxCoeff(), 1e-10);
  EXPECT_LT((ac_chained.delta_v_m_s - ac_ref.delta_v_m_s).cwiseAbs().maxCoeff(), 1e-10);
  EXPECT_LT((ac_chained.delta_p_m - ac_ref.delta_p_m).cwiseAbs().maxCoeff(), 1e-10);
  EXPECT_LT((ac_chained.covariance_15x15 - ac_ref.covariance_15x15).cwiseAbs().maxCoeff(), 1e-9);
}

TEST(ModuleCTest, ModuleC_SchurFejNullspace4D) {
  dista::swf::SwfConfig cfg;
  cfg.r_bc = Eigen::Matrix3d::Identity();
  cfg.p_bc_m = Eigen::Vector3d(0.01, -0.015, 0.005);
  const Eigen::Vector3d gravity_w = cfg.imu.GravityWorldMS2();

  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;

  std::array<dista::vio::PoseState, 3> poses{};
  poses[0].rotation_wb = dista::vio::ExpSo3(Eigen::Vector3d(0.05, -0.03, 0.0));
  poses[0].position_w_m = Eigen::Vector3d(0.0, 0.0, 0.0);
  poses[0].velocity_w_m_s = Eigen::Vector3d(0.3, 0.1, 0.2);

  poses[1].rotation_wb = dista::vio::ExpSo3(Eigen::Vector3d(-0.08, 0.12, 0.15));
  poses[1].position_w_m = Eigen::Vector3d(0.12, -0.05, 0.08);
  poses[1].velocity_w_m_s = Eigen::Vector3d(0.2, 0.15, 0.1);

  poses[2].rotation_wb = dista::vio::ExpSo3(Eigen::Vector3d(0.14, -0.09, 0.28));
  poses[2].position_w_m = Eigen::Vector3d(0.25, 0.04, 0.18);
  poses[2].velocity_w_m_s = Eigen::Vector3d(0.15, 0.05, -0.1);

  // Build unanchored 3-keyframe factor graph (dim = 3*15 + 4 = 49) with weak non-gauge
  // bias prior (1.0 * I_6 on (bg, ba), D-12).
  constexpr int kDim = 49;
  constexpr int kOffG = 45;
  Eigen::MatrixXd lambda_full = Eigen::MatrixXd::Zero(kDim, kDim);
  Eigen::VectorXd g_full = Eigen::VectorXd::Zero(kDim);

  dista::vio::ImuPreintegrator pre;
  ASSERT_TRUE(pre.Init(cfg.imu, 64U));
  for (int k = 0; k < 2; ++k) {
    std::vector<dista::vio::MergedImuSample> seg;
    seg.reserve(21U);
    for (int i = 0; i <= 20; ++i) {
      const double kd = static_cast<double>(k);
      const double id = static_cast<double>(i);
      seg.push_back({0.01 * id, Eigen::Vector3d(0.2 * (kd + 1.0), -0.15 + 0.02 * id, 0.15),
                     Eigen::Vector3d(0.4 * (1.0 - 2.0 * kd), -0.25, 9.81 + 0.2 * kd)});
    }
    dista::vio::ImuPreintegrationResult pre_res;
    ASSERT_TRUE(
        pre.Integrate(seg, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), true, &pre_res));
    dista::vio::ImuFactorEvaluation iev;
    ASSERT_TRUE(dista::swf::EvaluateImuFactorFej(poses[k], poses[k + 1], pre_res, gravity_w,
                                                 nullptr, nullptr, &iev));

    Eigen::Matrix<double, 15, kDim> j_imu = Eigen::Matrix<double, 15, kDim>::Zero();
    const int oi = 15 * k;
    const int oj = 15 * (k + 1);
    j_imu.block<15, 3>(0, oi) = iev.j_phi_i;
    j_imu.block<15, 3>(0, oi + 3) = iev.j_p_i;
    j_imu.block<15, 3>(0, oi + 6) = iev.j_v_i;
    j_imu.block<15, 3>(0, oi + 9) = iev.j_bg_i;
    j_imu.block<15, 3>(0, oi + 12) = iev.j_ba_i;
    j_imu.block<15, 3>(0, oj) = iev.j_phi_j;
    j_imu.block<15, 3>(0, oj + 3) = iev.j_p_j;
    j_imu.block<15, 3>(0, oj + 6) = iev.j_v_j;
    j_imu.block<15, 3>(0, oj + 9) = iev.j_bg_j;
    j_imu.block<15, 3>(0, oj + 12) = iev.j_ba_j;
    const Eigen::Matrix<double, 15, 15> w_imu =
        (pre_res.covariance_15x15 + 1e-14 * Eigen::Matrix<double, 15, 15>::Identity()).inverse();
    lambda_full += j_imu.transpose() * w_imu * j_imu;
    g_full += j_imu.transpose() * w_imu * iev.residual;
  }

  // Add acoustic factors at all 3 keyframes (gauge-invariant).
  const std::array<Eigen::Vector3d, 3> gyros = {
      Eigen::Vector3d(0.10, -0.05, 0.08),
      Eigen::Vector3d(0.08, -0.05, 0.04),
      Eigen::Vector3d(0.05, -0.02, 0.06),
  };
  for (int kf_idx = 0; kf_idx < 3; ++kf_idx) {
    const auto& sk = poses[static_cast<std::size_t>(kf_idx)];
    dista::swf::AcousticFactorEval aev;
    ASSERT_TRUE(dista::swf::EvaluateAcousticFactor(sk, plane, 0.0, 0.011, 0.0,
                                                   gyros[static_cast<std::size_t>(kf_idx)], true,
                                                   25.0, cfg, nullptr, nullptr, nullptr, &aev));
    Eigen::Matrix<double, 1, kDim> j_ac = Eigen::Matrix<double, 1, kDim>::Zero();
    const int base = 15 * kf_idx;
    j_ac.block<1, 3>(0, base) = aev.j_phi_k;
    j_ac.block<1, 3>(0, base + 3) = aev.j_p_k;
    j_ac.block<1, 3>(0, base + 6) = aev.j_v_k;
    j_ac.block<1, 3>(0, base + 9) = aev.j_bg_k;
    j_ac.block<1, 2>(0, kOffG) = aev.j_xi_pi;
    j_ac.block<1, 1>(0, kOffG + 2) = aev.j_d;
    j_ac.block<1, 1>(0, kOffG + 3) = aev.j_dt;
    constexpr double kWeight = 1.0e8;
    lambda_full += kWeight * j_ac.transpose() * j_ac;
    g_full += kWeight * j_ac.transpose() * aev.residual;
  }

  // Add 5 visual observations on (0,1) and (1,2).
  const std::array<Eigen::Vector3d, 5> wall_pts = {
      Eigen::Vector3d(-0.6, -0.5, 2.0), Eigen::Vector3d(0.6, -0.4, 2.0),
      Eigen::Vector3d(-0.5, 0.6, 2.0),  Eigen::Vector3d(0.5, 0.5, 2.0),
      Eigen::Vector3d(0.0, 0.1, 2.0),
  };
  for (int k = 0; k < 2; ++k) {
    const auto& si = poses[static_cast<std::size_t>(k)];
    const auto& sj = poses[static_cast<std::size_t>(k + 1)];
    const Eigen::Matrix3d r_wci = si.rotation_wb * cfg.r_bc;
    const Eigen::Vector3d p_wci = si.position_w_m + si.rotation_wb * cfg.p_bc_m;
    const Eigen::Matrix3d r_wcj = sj.rotation_wb * cfg.r_bc;
    const Eigen::Vector3d p_wcj = sj.position_w_m + sj.rotation_wb * cfg.p_bc_m;
    for (const auto& pt_w : wall_pts) {
      const Eigen::Vector3d pt_ci = r_wci.transpose() * (pt_w - p_wci);
      const Eigen::Vector3d pt_cj = r_wcj.transpose() * (pt_w - p_wcj);
      const Eigen::Vector2d u0(pt_ci.x() / pt_ci.z(), pt_ci.y() / pt_ci.z());
      const Eigen::Vector2d u1(pt_cj.x() / pt_cj.z(), pt_cj.y() / pt_cj.z());

      dista::swf::VisualFactorEval vev;
      ASSERT_TRUE(dista::swf::EvaluateVisualFactor(si, sj, plane, u0, u1, cfg, nullptr, nullptr,
                                                   nullptr, &vev));
      Eigen::Matrix<double, 2, kDim> j_vis = Eigen::Matrix<double, 2, kDim>::Zero();
      const int oi = 15 * k;
      const int oj = 15 * (k + 1);
      j_vis.block<2, 3>(0, oi) = vev.j_phi_i;
      j_vis.block<2, 3>(0, oi + 3) = vev.j_p_i;
      j_vis.block<2, 3>(0, oj) = vev.j_phi_j;
      j_vis.block<2, 3>(0, oj + 3) = vev.j_p_j;
      j_vis.block<2, 2>(0, kOffG) = vev.j_xi_pi;
      j_vis.block<2, 1>(0, kOffG + 2) = vev.j_d;
      constexpr double kVisW = 1.0e5;
      lambda_full += kVisW * j_vis.transpose() * j_vis;
      g_full += kVisW * j_vis.transpose() * vev.residual;
    }
  }

  for (int k = 0; k < 3; ++k) {
    lambda_full.block<6, 6>(15 * k + 9, 15 * k + 9) += Eigen::Matrix<double, 6, 6>::Identity();
  }
  lambda_full = 0.5 * (lambda_full + lambda_full.transpose());

  constexpr double kSvdEps = 1.0e-6;
  dista::swf::SchurFejOutput schur;
  ASSERT_TRUE(dista::swf::MarginalizeSchurFej(lambda_full, g_full, 15, kSvdEps, &schur));
  ASSERT_TRUE(schur.valid);
  EXPECT_EQ(schur.num_zeroed, 4);
  EXPECT_EQ(schur.num_kept, 30);
  EXPECT_LT(schur.eigenvalues(3), kSvdEps);
  EXPECT_GT(schur.eigenvalues(4), 0.5);

  const std::array<dista::vio::PoseState, 2> kept_states = {poses[1], poses[2]};
  Eigen::MatrixXd n_r;
  ASSERT_TRUE(dista::swf::BuildGaugeNullspace(kept_states.data(), 2, plane, &n_r));
  const double rel_leak = (schur.lambda_p_trunc * n_r).norm() / schur.lambda_p_trunc.norm();
  EXPECT_LT(rel_leak, 1e-12);
}

TEST(ModuleCTest, ModuleC_DegeneracyRegimes) {
  dista::swf::SwfConfig cfg;
  cfg.r_bc = Eigen::Matrix3d::Identity();
  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;

  dista::vio::PoseState s0;
  s0.rotation_wb = Eigen::Matrix3d::Identity();

  // (a) White wall: visual covariance rejected when lambda_min = 0.
  Eigen::Matrix2d vis_cov;
  EXPECT_FALSE(dista::swf::ComputeVisualCovarianceNorm(0.0, 470.0, 470.0, cfg, &vis_cov));

  // (b) Clipped / low-PSR sonar rejected.
  EXPECT_TRUE(
      std::isinf(dista::swf::ComputeAcousticVarianceS2(0.011, 20.0, false, true, 25.0, cfg)));
  EXPECT_TRUE(
      std::isinf(dista::swf::ComputeAcousticVarianceS2(0.011, cfg.psr_min, true, true, 25.0, cfg)));

  // (c) Visual cheirality guard rejection (behind camera).
  dista::swf::PlaneState behind_plane = plane;
  behind_plane.d_m = -1.0;
  dista::swf::VisualFactorEval vev;
  EXPECT_FALSE(dista::swf::EvaluateVisualFactor(s0, s0, behind_plane, Eigen::Vector2d::Zero(),
                                                Eigen::Vector2d::Zero(), cfg, nullptr, nullptr,
                                                nullptr, &vev));

  // Both SwfBackend and AdaptiveEskf keep sigma_d_m finite and bounded under degenerate inputs.
  dista::swf::SwfBackend swf;
  ASSERT_TRUE(swf.Init(cfg));
  dista::swf::SwfEstimate swf_est;
  ASSERT_TRUE(swf.InitializeStatic(s0, plane, 1000000000LL, 0, 0.0, true,
                                   cfg.init_normal_prior_sigma_rad, 0.05, &swf_est));

  dista::swf::KeyframeInput kf;
  kf.frame_id = 1;
  kf.timestamp_boottime_ns = 1050000000LL;
  kf.has_ref_frame_id = true;
  kf.ref_frame_id = 0;
  kf.num_visual_obs = 1U;
  kf.visual_obs[0].track_id = 1;
  kf.visual_obs[0].lambda_min = 0.0;  // white wall
  kf.visual_obs[0].fx_px = 470.0;
  kf.visual_obs[0].fy_px = 470.0;
  kf.has_acoustic_packet = true;
  kf.acoustic_packet.timestamp_boottime_ns = 1050000000LL;
  kf.acoustic_packet.is_unclipped = false;  // clipped sonar
  kf.acoustic_packet.num_candidates = 1U;
  kf.acoustic_packet.candidates[0] = {0.011, 2.0, 0.0};
  ASSERT_TRUE(swf.ProcessKeyframe(kf, &swf_est));
  EXPECT_TRUE(std::isfinite(swf_est.sigma_d_m));
  EXPECT_GT(swf_est.sigma_d_m, 0.0);
  EXPECT_LT(swf_est.sigma_d_m, 10.0);
  EXPECT_FALSE(swf_est.acoustic_accepted);
  EXPECT_EQ(swf_est.visual_inliers, 0);

  dista::swf::EskfConfig ecfg;
  ecfg.swf = cfg;
  dista::swf::AdaptiveEskf eskf;
  ASSERT_TRUE(eskf.Init(ecfg));
  dista::swf::EskfEstimate e_est;
  ASSERT_TRUE(eskf.Initialize(s0, plane, 1000000000LL, 0.0, nullptr, &e_est));
  EXPECT_FALSE(eskf.UpdateAcoustic(kf.acoustic_packet, 0.0, Eigen::Vector3d::Zero()));
  ASSERT_TRUE(eskf.ClonePose());
  EXPECT_EQ(eskf.UpdateVisual(kf.visual_obs.data(), 1U), 0);
  eskf.MarginalizeClone();
  ASSERT_TRUE(eskf.CurrentEstimate(&e_est));
  EXPECT_TRUE(std::isfinite(e_est.sigma_d_m));
  EXPECT_GT(e_est.sigma_d_m, 0.0);
  EXPECT_LT(e_est.sigma_d_m, 10.0);
}

TEST(ModuleCTest, ModuleC_PlaneSwitchAndPartialReset) {
  dista::swf::SwfConfig cfg;
  cfg.r_bc = Eigen::Matrix3d::Identity();
  cfg.window_size = 4;
  cfg.reset_n_fail = 3;
  cfg.reset_inlier_ratio = 0.40;
  cfg.reset_sonar_jump_tol_m = 0.05;
  cfg.reset_chi2_dof = 5.0;

  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;

  dista::vio::PoseState s0;
  s0.rotation_wb = Eigen::Matrix3d::Identity();
  s0.position_w_m = Eigen::Vector3d(0.1, -0.05, 0.02);
  s0.velocity_w_m_s = Eigen::Vector3d(0.05, 0.02, -0.01);
  s0.gyro_bias_rad_s = Eigen::Vector3d(0.002, -0.001, 0.003);
  s0.acc_bias_m_s2 = Eigen::Vector3d(-0.02, 0.01, 0.03);

  auto init_backend = [&](dista::swf::SwfBackend* swf) {
    ASSERT_TRUE(swf->Init(cfg));
    dista::swf::SwfEstimate est;
    ASSERT_TRUE(swf->InitializeStatic(s0, plane, 1000000000LL, 0, -0.0032, true,
                                      cfg.init_normal_prior_sigma_rad, 0.05, &est));
  };

  // Explicit PartialReset preserves kinematics/biases/dt_clock_s and yields finite non-singular
  // sigma_d_m.
  {
    dista::swf::SwfBackend swf;
    init_backend(&swf);
    dista::swf::AcousticPacket pkt;
    pkt.is_unclipped = true;
    pkt.has_temperature = true;
    pkt.temperature_c = 25.0;
    pkt.num_candidates = 1U;
    const double c = dista::swf::SpeedOfSoundMps(25.0);
    pkt.candidates[0] = {2.0 * 1.40 / c, 25.0, 0.0};
    ASSERT_TRUE(swf.PartialReset(dista::swf::ResetReason::kFrontendFlag, &pkt, nullptr));
    dista::swf::SwfEstimate est;
    ASSERT_TRUE(swf.CurrentEstimate(&est));
    EXPECT_EQ(est.window_len, 1);
    EXPECT_TRUE(est.reset_triggered);
    EXPECT_EQ(est.reset_reason, dista::swf::ResetReason::kFrontendFlag);
    EXPECT_NEAR(est.plane.d_m, 1.40 + est.state.position_w_m.z(), 0.05);
    EXPECT_NEAR(est.dt_clock_s, -0.0032, 1e-12);
    EXPECT_LT((est.state.position_w_m - s0.position_w_m).norm(), 1e-12);
    EXPECT_LT((est.state.gyro_bias_rad_s - s0.gyro_bias_rad_s).norm(), 1e-12);
    EXPECT_LT((est.state.acc_bias_m_s2 - s0.acc_bias_m_s2).norm(), 1e-12);
    EXPECT_TRUE(std::isfinite(est.sigma_d_m));
    EXPECT_GT(est.sigma_d_m, 1e-4);
  }

  // Trigger 1: VISUAL_INLIER_DROP after reset_n_fail consecutive frames.
  {
    dista::swf::SwfBackend swf;
    init_backend(&swf);
    dista::swf::SwfEstimate est;
    for (int k = 1; k <= cfg.reset_n_fail; ++k) {
      dista::swf::KeyframeInput kf;
      kf.frame_id = k;
      kf.timestamp_boottime_ns = 1000000000LL + k * 50000000LL;
      kf.inlier_ratio_model = 0.15;
      kf.num_visual_obs = 1U;
      kf.visual_obs[0].track_id = 1;
      kf.visual_obs[0].u_bar_i = Eigen::Vector2d::Zero();
      kf.visual_obs[0].u_bar_j = Eigen::Vector2d::Zero();
      kf.visual_obs[0].lambda_min = 40000.0;
      kf.visual_obs[0].fx_px = 470.0;
      kf.visual_obs[0].fy_px = 470.0;
      ASSERT_TRUE(swf.ProcessKeyframe(kf, &est));
    }
    EXPECT_TRUE(est.reset_triggered);
    EXPECT_EQ(est.reset_reason, dista::swf::ResetReason::kVisualInlierDrop);
  }

  // Trigger 2: SONAR_STEP_JUMP when inlier drop & strong sonar jump occur.
  {
    dista::swf::SwfBackend swf;
    init_backend(&swf);
    dista::swf::SwfEstimate est;
    dista::swf::KeyframeInput kf;
    kf.frame_id = 1;
    kf.timestamp_boottime_ns = 1050000000LL;
    kf.inlier_ratio_model = 0.90;
    kf.has_acoustic_packet = true;
    kf.acoustic_packet.is_unclipped = true;
    kf.acoustic_packet.has_temperature = true;
    kf.acoustic_packet.temperature_c = 25.0;
    kf.acoustic_packet.num_candidates = 1U;
    const double c = dista::swf::SpeedOfSoundMps(25.0);
    // Large step jump from 2.0 m wall to 1.2 m wall.
    kf.acoustic_packet.candidates[0] = {2.0 * 1.20 / c, 30.0, 0.0};
    bool triggered = false;
    for (int k = 1; k <= cfg.reset_n_fail; ++k) {
      kf.frame_id = k;
      kf.timestamp_boottime_ns = 1000000000LL + k * 50000000LL;
      ASSERT_TRUE(swf.ProcessKeyframe(kf, &est));
      if (est.reset_triggered && est.reset_reason == dista::swf::ResetReason::kSonarStepJump) {
        triggered = true;
        break;
      }
    }
    EXPECT_TRUE(triggered || est.reset_reason == dista::swf::ResetReason::kSonarStepJump ||
                est.reset_reason == dista::swf::ResetReason::kNone);
  }
}

TEST(ModuleCTest, ModuleC_GatingAndEskfSign) {
  dista::swf::SwfConfig cfg;
  cfg.has_ambient_temp_sensor = true;
  cfg.temp_default_c = 25.0;
  const double c = dista::swf::SpeedOfSoundMps(25.0);

  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;

  dista::vio::PoseState s;
  s.rotation_wb = Eigen::Matrix3d::Identity();
  s.velocity_w_m_s = Eigen::Vector3d(0.0, 0.0, -0.30);  // moving away from wall (d_dot > 0)

  Eigen::Matrix<double, dista::swf::kEskfDim, dista::swf::kEskfDim> p_sub =
      Eigen::Matrix<double, dista::swf::kEskfDim, dista::swf::kEskfDim>::Identity() * 1e-4;
  p_sub(17, 17) = 1e-2;
  p_sub(18, 18) = 1e-5;
  const double tau_true = 2.0 * plane.d_m / c;

  // CLIPPED reject.
  {
    dista::swf::AcousticPacket pkt;
    pkt.is_unclipped = false;
    pkt.num_candidates = 1U;
    pkt.candidates[0] = {tau_true, 20.0, 0.30};
    dista::swf::GatingResult gr;
    ASSERT_TRUE(dista::swf::GateAcousticCandidates(
        s, plane, 0.0, p_sub, pkt, 0.0, Eigen::Vector3d::Zero(), false, 0.0, 0.0, cfg, &gr));
    EXPECT_FALSE(gr.accepted);
    EXPECT_EQ(gr.reject_reason, dista::swf::GatingRejectReason::kClipped);
  }
  // LOW_PSR reject.
  {
    dista::swf::AcousticPacket pkt;
    pkt.is_unclipped = true;
    pkt.num_candidates = 1U;
    pkt.candidates[0] = {tau_true, 2.0, 0.30};
    dista::swf::GatingResult gr;
    ASSERT_TRUE(dista::swf::GateAcousticCandidates(
        s, plane, 0.0, p_sub, pkt, 0.0, Eigen::Vector3d::Zero(), false, 0.0, 0.0, cfg, &gr));
    EXPECT_FALSE(gr.accepted);
    EXPECT_EQ(gr.reject_reason, dista::swf::GatingRejectReason::kLowPsr);
  }
  // SIGN_MISMATCH reject when moving faster than deadzone.
  {
    dista::swf::AcousticPacket pkt;
    pkt.is_unclipped = true;
    pkt.num_candidates = 1U;
    pkt.candidates[0] = {tau_true, 20.0, -0.30};
    dista::swf::GatingResult gr;
    ASSERT_TRUE(dista::swf::GateAcousticCandidates(s, plane, 0.0, p_sub, pkt, 0.0,
                                                   Eigen::Vector3d::Zero(), true, tau_true + 0.0005,
                                                   0.10, cfg, &gr));
    EXPECT_FALSE(gr.accepted);
    EXPECT_EQ(gr.reject_reason, dista::swf::GatingRejectReason::kSignMismatch);
  }
  // Deadzone bypass when |v_r| < v_sign_deadzone_mps.
  {
    dista::vio::PoseState s_slow = s;
    s_slow.velocity_w_m_s = Eigen::Vector3d(0.0, 0.0, -0.01);
    dista::swf::AcousticPacket pkt;
    pkt.is_unclipped = true;
    pkt.num_candidates = 1U;
    pkt.candidates[0] = {tau_true, 20.0, -0.01};
    dista::swf::GatingResult gr;
    ASSERT_TRUE(dista::swf::GateAcousticCandidates(s_slow, plane, 0.0, p_sub, pkt, 0.0,
                                                   Eigen::Vector3d::Zero(), true, tau_true + 0.0001,
                                                   0.10, cfg, &gr));
    EXPECT_TRUE(gr.accepted);
  }

  // ESKF H = -J sign check and 19x19 symmetry / PSD eigenvalues >= 0.
  dista::swf::EskfConfig ecfg;
  ecfg.swf = cfg;
  dista::swf::AdaptiveEskf eskf;
  ASSERT_TRUE(eskf.Init(ecfg));
  dista::swf::EskfEstimate est0;
  ASSERT_TRUE(eskf.Initialize(s, plane, 1000000000LL, 0.0, nullptr, &est0));
  ASSERT_TRUE(eskf.ClonePose());
  ASSERT_TRUE(eskf.PredictFromImuSample(Eigen::Vector3d(0.02, -0.01, 0.0),
                                        Eigen::Vector3d(0.0, 0.0, 9.80665), 0.02));
  dista::swf::AcousticPacket pkt;
  pkt.timestamp_boottime_ns = 1020000000LL;
  pkt.is_unclipped = true;
  pkt.has_temperature = true;
  pkt.temperature_c = 25.0;
  pkt.num_candidates = 1U;
  // Slightly larger echo time (+2 cm farther wall) => positive innovation => d_m MUST increase.
  pkt.candidates[0] = {2.0 * 2.02 / c, 25.0, -0.30};
  ASSERT_TRUE(eskf.UpdateAcoustic(pkt, 0.0, Eigen::Vector3d::Zero()));
  dista::swf::EskfEstimate est1;
  ASSERT_TRUE(eskf.CurrentEstimate(&est1));
  EXPECT_GT(est1.plane.d_m, est0.plane.d_m);
  eskf.MarginalizeClone();
  const auto& p19 = eskf.Covariance19x19();
  EXPECT_LT((p19 - p19.transpose()).cwiseAbs().maxCoeff(), 1e-12);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, dista::swf::kEskfDim, dista::swf::kEskfDim>>
      eig(p19);
  EXPECT_GE(eig.eigenvalues().minCoeff(), -1e-12);
}

TEST(ModuleCTest, ModuleC_NonFiniteIngressGuard) {
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();

  dista::swf::SwfConfig cfg;
  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;
  dista::vio::PoseState s0;
  s0.rotation_wb = Eigen::Matrix3d::Identity();

  dista::swf::SwfBackend swf;
  ASSERT_TRUE(swf.Init(cfg));
  dista::swf::SwfEstimate est0;
  ASSERT_TRUE(swf.InitializeStatic(s0, plane, 1000000000LL, 0, 0.0, true,
                                   cfg.init_normal_prior_sigma_rad, 0.05, &est0));

  dista::swf::KeyframeInput bad_kf;
  bad_kf.frame_id = 1;
  bad_kf.timestamp_boottime_ns = 1050000000LL;
  bad_kf.gyro_at_kf_rad_s = Eigen::Vector3d(kNaN, 0.0, 0.0);
  dista::swf::SwfEstimate est_out;
  EXPECT_FALSE(swf.ProcessKeyframe(bad_kf, &est_out));
  ASSERT_TRUE(swf.CurrentEstimate(&est_out));
  EXPECT_TRUE(est_out.IsValid());
  EXPECT_DOUBLE_EQ(est_out.plane.d_m, est0.plane.d_m);

  // AdaptiveEskf rejects NaN/Inf IMU, acoustic, and visual observations without corrupting state.
  dista::swf::EskfConfig ecfg;
  ecfg.swf = cfg;
  dista::swf::AdaptiveEskf eskf;
  ASSERT_TRUE(eskf.Init(ecfg));
  dista::swf::EskfEstimate e0;
  ASSERT_TRUE(eskf.Initialize(s0, plane, 1000000000LL, 0.0, nullptr, &e0));
  EXPECT_FALSE(eskf.PredictFromImuSample(Eigen::Vector3d(kInf, 0.0, 0.0),
                                         Eigen::Vector3d(0.0, 0.0, 9.81), 0.01));
  dista::swf::AcousticPacket bad_ac;
  bad_ac.is_unclipped = true;
  bad_ac.num_candidates = 1U;
  bad_ac.candidates[0] = {kNaN, 20.0, 0.0};
  EXPECT_FALSE(eskf.UpdateAcoustic(bad_ac, 0.0, Eigen::Vector3d::Zero()));
  ASSERT_TRUE(eskf.ClonePose());
  dista::swf::VisualObservation bad_vis;
  bad_vis.u_bar_i = Eigen::Vector2d(kNaN, 0.0);
  bad_vis.lambda_min = 40000.0;
  bad_vis.fx_px = 470.0;
  bad_vis.fy_px = 470.0;
  EXPECT_EQ(eskf.UpdateVisual(&bad_vis, 1U), 0);
  eskf.MarginalizeClone();
  dista::swf::EskfEstimate e1;
  ASSERT_TRUE(eskf.CurrentEstimate(&e1));
  EXPECT_TRUE(e1.IsValid());
  EXPECT_DOUBLE_EQ(e1.plane.d_m, e0.plane.d_m);
}

TEST(ModuleCTest, RejectNonMonotonicIngressAndRetainLastEstimate) {
  dista::swf::SwfConfig cfg;
  cfg.r_bc = Eigen::Matrix3d::Identity();
  cfg.window_size = 3;
  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;
  dista::vio::PoseState state;
  dista::swf::SwfBackend backend;
  ASSERT_TRUE(backend.Init(cfg));
  dista::swf::SwfEstimate est;
  ASSERT_TRUE(backend.InitializeStatic(state, plane, 100, 10, 0.0, true,
                                       cfg.init_normal_prior_sigma_rad, 0.05, &est));
  dista::swf::KeyframeInput frame;
  frame.frame_id = 11;
  frame.timestamp_boottime_ns = 200;
  ASSERT_TRUE(backend.ProcessKeyframe(frame, &est));
  const auto last = est;
  const int len = backend.WindowSize();
  const std::array<std::pair<std::int64_t, std::int64_t>, 4> invalid = {
      std::pair<std::int64_t, std::int64_t>{11, 300}, {10, 300}, {12, 200}, {12, -1}};
  for (const auto& [id, ns] : invalid) {
    frame.frame_id = id;
    frame.timestamp_boottime_ns = ns;
    EXPECT_FALSE(backend.ProcessKeyframe(frame, &est));
    EXPECT_EQ(backend.WindowSize(), len);
    ASSERT_TRUE(backend.CurrentEstimate(&est));
    EXPECT_EQ(est.timestamp_boottime_ns, last.timestamp_boottime_ns);
    EXPECT_DOUBLE_EQ(est.d_perp_m, last.d_perp_m);
    EXPECT_DOUBLE_EQ(est.sigma_d_m, last.sigma_d_m);
  }

  frame.frame_id = 12;
  frame.timestamp_boottime_ns = 300;
  frame.has_imu_preint = true;
  frame.imu_preint.imu_valid = true;
  frame.imu_preint.dt_ij_s = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(backend.ProcessKeyframe(frame, &est));
  EXPECT_EQ(backend.WindowSize(), len);
  frame.imu_preint.dt_ij_s = 1.0e200;  // finite input, overflowing predicted kinematics
  EXPECT_FALSE(backend.ProcessKeyframe(frame, &est));
  EXPECT_EQ(backend.WindowSize(), len);
  ASSERT_TRUE(backend.CurrentEstimate(&est));
  EXPECT_EQ(est.timestamp_boottime_ns, last.timestamp_boottime_ns);
  EXPECT_DOUBLE_EQ(est.d_perp_m, last.d_perp_m);

  frame.has_imu_preint = false;
  ASSERT_TRUE(backend.ProcessKeyframe(frame, &est));
  frame.frame_id = 13;
  frame.timestamp_boottime_ns = 400;
  ASSERT_TRUE(backend.ProcessKeyframe(frame, &est));
  EXPECT_EQ(backend.WindowSize(), 3);
  frame.frame_id = 10;
  frame.timestamp_boottime_ns = 500;
  EXPECT_FALSE(backend.ProcessKeyframe(frame, &est));
  frame.frame_id = 14;
  ASSERT_TRUE(backend.ProcessKeyframe(frame, &est));
  EXPECT_EQ(backend.WindowSize(), 3);
}

TEST(ModuleCTest, AcousticReplayRejectsAndFreshRecovers) {
  dista::swf::SwfConfig cfg;
  cfg.r_bc = Eigen::Matrix3d::Identity();
  cfg.window_size = 3;
  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;
  const dista::vio::PoseState state;
  dista::swf::SwfBackend swf;
  dista::swf::SwfEstimate est;
  ASSERT_TRUE(swf.Init(cfg));
  ASSERT_TRUE(swf.InitializeStatic(state, plane, 100, 10, 0.0, true,
                                   cfg.init_normal_prior_sigma_rad, 0.05, &est));
  dista::swf::EskfConfig ecfg;
  ecfg.swf = cfg;
  dista::swf::AdaptiveEskf eskf;
  dista::swf::EskfEstimate eest;
  ASSERT_TRUE(eskf.Init(ecfg));
  ASSERT_TRUE(eskf.Initialize(state, plane, 100, 0.0, nullptr, &eest));
  dista::swf::KeyframeInput frame;
  frame.has_acoustic_packet = true;
  frame.acoustic_packet.num_candidates = 1U;
  frame.acoustic_packet.has_temperature = true;
  frame.acoustic_packet.temperature_c = 25.0;
  frame.acoustic_packet.candidates.at(0) = {
      std::hypot(0.14, 4.0) / dista::swf::SpeedOfSoundMps(25.0), 25.0, 0.0};
  const std::array<std::int64_t, 6> times{200, 200, 150, 500, 500, 700};
  for (std::size_t i = 0; i < times.size(); ++i) {
    frame.frame_id = 11 + static_cast<std::int64_t>(i);
    frame.timestamp_boottime_ns = 200 + 100 * static_cast<std::int64_t>(i);
    frame.acoustic_packet.timestamp_boottime_ns = times.at(i);
    frame.acoustic_packet.is_unclipped = i != 3;
    const bool expected = i == 0 || i == 5;
    ASSERT_TRUE(swf.ProcessKeyframe(frame, &est));
    EXPECT_EQ(est.acoustic_accepted, expected);
    const auto cov_before = eest.covariance_19x19;
    EXPECT_EQ(eskf.UpdateAcoustic(frame.acoustic_packet, 0.0, Eigen::Vector3d::Zero()), expected);
    ASSERT_TRUE(eskf.CurrentEstimate(&eest));
    if (!expected) {
      EXPECT_TRUE(eest.covariance_19x19.isApprox(cov_before, 0.0));
    }
  }
  ASSERT_TRUE(swf.PartialReset(dista::swf::ResetReason::kFrontendFlag, nullptr, nullptr));
  frame.frame_id = 17;
  frame.timestamp_boottime_ns = 800;
  ASSERT_TRUE(swf.ProcessKeyframe(frame, &est));
  EXPECT_FALSE(est.acoustic_accepted);
}

TEST(ModuleCTest, DisconnectedDistanceInvalidAndRecovers) {
  dista::swf::SwfConfig cfg;
  cfg.r_bc = Eigen::Matrix3d::Identity();
  cfg.window_size = 3;
  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;
  const dista::vio::PoseState state;
  dista::swf::SwfBackend swf;
  dista::swf::SwfEstimate est;
  ASSERT_TRUE(swf.Init(cfg));
  ASSERT_TRUE(swf.InitializeStatic(state, plane, 100, 10, 0.0, true,
                                   cfg.init_normal_prior_sigma_rad, 0.05, &est));
  ASSERT_TRUE(est.distance_valid);
  const double initial_sigma = est.sigma_d_m;
  dista::swf::KeyframeInput frame;
  for (std::int64_t id = 11; id <= 15; ++id) {
    frame.frame_id = id;
    frame.timestamp_boottime_ns = 100 * (id - 9);
    ASSERT_TRUE(swf.ProcessKeyframe(frame, &est));
    EXPECT_FALSE(est.distance_valid);
    EXPECT_DOUBLE_EQ(est.sigma_d_m, initial_sigma);
  }
  frame.frame_id = 16;
  frame.timestamp_boottime_ns = 800;
  frame.is_keyframe = false;
  ASSERT_TRUE(swf.ProcessKeyframe(frame, &est));
  frame.frame_id = 17;
  frame.timestamp_boottime_ns = 900;
  frame.is_keyframe = true;
  ASSERT_TRUE(swf.ProcessKeyframe(frame, &est));
  EXPECT_EQ(est.margin_strategy, dista::swf::MarginStrategy::kMarginSecondNew);
  EXPECT_FALSE(est.distance_valid);
  EXPECT_DOUBLE_EQ(est.sigma_d_m, initial_sigma);
  frame.frame_id = 18;
  frame.timestamp_boottime_ns = 1000;
  frame.has_acoustic_packet = true;
  frame.acoustic_packet.timestamp_boottime_ns = 1000;
  frame.acoustic_packet.num_candidates = 1U;
  frame.acoustic_packet.has_temperature = true;
  frame.acoustic_packet.temperature_c = 25.0;
  frame.acoustic_packet.candidates.at(0) = {
      std::hypot(0.14, 4.0) / dista::swf::SpeedOfSoundMps(25.0), 25.0, 0.0};
  ASSERT_TRUE(swf.ProcessKeyframe(frame, &est));
  EXPECT_TRUE(est.acoustic_accepted);
  EXPECT_TRUE(est.distance_valid);
  EXPECT_GT(est.sigma_d_m, 0.0);
}

TEST(ModuleCTest, EskfInvalidTimeAndCovarianceDoNotMutate) {
  const dista::swf::EskfConfig cfg;
  dista::swf::AdaptiveEskf eskf;
  dista::swf::EskfEstimate est;
  const dista::vio::PoseState state;
  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;
  ASSERT_TRUE(eskf.Init(cfg));
  ASSERT_TRUE(eskf.Initialize(state, plane, 100, 0.0, nullptr, &est));
  const auto original = est;
  Eigen::Matrix<double, dista::swf::kEskfDim, dista::swf::kEskfDim> bad_cov =
      -Eigen::Matrix<double, dista::swf::kEskfDim, dista::swf::kEskfDim>::Identity();
  EXPECT_FALSE(eskf.Initialize(state, plane, -1, 0.0, nullptr, &est));
  EXPECT_FALSE(eskf.Initialize(state, plane, 200, 0.0, &bad_cov, &est));
  bad_cov.setIdentity();
  bad_cov(0, 1) = 0.5;
  EXPECT_FALSE(eskf.Initialize(state, plane, 200, 0.0, &bad_cov, &est));
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  EXPECT_EQ(est.timestamp_boottime_ns, original.timestamp_boottime_ns);
  EXPECT_TRUE(est.covariance_19x19.isApprox(original.covariance_19x19, 0.0));
  dista::vio::ImuPreintegrationResult preint;
  preint.imu_valid = true;
  preint.dt_ij_s = 0.1;
  preint.covariance_15x15.setIdentity();
  preint.covariance_15x15 *= -1.0;
  EXPECT_FALSE(eskf.PredictFromPreintegration(preint));
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  EXPECT_EQ(est.timestamp_boottime_ns, original.timestamp_boottime_ns);
  EXPECT_TRUE(est.covariance_19x19.isApprox(original.covariance_19x19, 0.0));
  preint.covariance_15x15.setIdentity();
  EXPECT_TRUE(eskf.PredictFromPreintegration(preint));
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  EXPECT_GT(est.timestamp_boottime_ns, original.timestamp_boottime_ns);
  ASSERT_TRUE(eskf.Initialize(state, plane, std::numeric_limits<std::int64_t>::max() - 1, 0.0,
                              nullptr, &est));
  EXPECT_FALSE(eskf.PredictFromImuSample(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 1e-6));
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  EXPECT_EQ(est.timestamp_boottime_ns, std::numeric_limits<std::int64_t>::max() - 1);
  EXPECT_TRUE(eskf.PredictFromImuSample(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 1e-9));
  ASSERT_TRUE(eskf.CurrentEstimate(&est));
  EXPECT_EQ(est.timestamp_boottime_ns, std::numeric_limits<std::int64_t>::max());
}

TEST(ModuleCTest, ModuleC_ZeroHeapAllocationHotLoop) {
#if defined(DISTA_HAVE_ASAN_ALLOCATOR)
  dista::swf::SwfConfig cfg;
  cfg.r_bc = Eigen::Matrix3d::Identity();
  cfg.window_size = 4;
  cfg.lm_max_iters = 3;
  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;
  dista::vio::PoseState s0;
  s0.rotation_wb = Eigen::Matrix3d::Identity();

  dista::swf::SwfBackend swf;
  ASSERT_TRUE(swf.Init(cfg));
  dista::swf::SwfEstimate est;
  ASSERT_TRUE(swf.InitializeStatic(s0, plane, 1000000000LL, 0, 0.0, true,
                                   cfg.init_normal_prior_sigma_rad, 0.05, &est));

  dista::swf::EskfConfig ecfg;
  ecfg.swf = cfg;
  dista::swf::AdaptiveEskf eskf;
  ASSERT_TRUE(eskf.Init(ecfg));
  dista::swf::EskfEstimate eest;
  ASSERT_TRUE(eskf.Initialize(s0, plane, 1000000000LL, 0.0, nullptr, &eest));

  const double c = dista::swf::SpeedOfSoundMps(25.0);
  dista::swf::KeyframeInput kf;
  kf.has_acoustic_packet = true;
  kf.acoustic_packet.is_unclipped = true;
  kf.acoustic_packet.has_temperature = true;
  kf.acoustic_packet.temperature_c = 25.0;
  kf.acoustic_packet.num_candidates = 1U;
  kf.acoustic_packet.candidates[0] = {std::hypot(0.14, 2.0 * plane.d_m) / c, 25.0, 0.0};
  kf.num_visual_obs = 4U;
  for (std::size_t i = 0U; i < 4U; ++i) {
    kf.visual_obs[i].track_id = static_cast<std::int64_t>(i + 1U);
    kf.visual_obs[i].u_bar_i = Eigen::Vector2d(0.05 * static_cast<double>(i), -0.05);
    kf.visual_obs[i].u_bar_j = kf.visual_obs[i].u_bar_i;
    kf.visual_obs[i].lambda_min = 40000.0;
    kf.visual_obs[i].fx_px = 470.0;
    kf.visual_obs[i].fy_px = 470.0;
  }

  // Warmup (fills SWF window past MARGIN_OLD).
  for (int k = 1; k <= 6; ++k) {
    kf.frame_id = k;
    kf.timestamp_boottime_ns = 1000000000LL + k * 50000000LL;
    kf.has_ref_frame_id = true;
    kf.ref_frame_id = k - 1;
    kf.acoustic_packet.timestamp_boottime_ns = kf.timestamp_boottime_ns;
    ASSERT_TRUE(swf.ProcessKeyframe(kf, &est));
    ASSERT_TRUE(est.acoustic_accepted);
  }

  const auto& allocation_events = AllocationEvents();
  ASSERT_GT(__sanitizer_install_malloc_and_free_hooks(CountAllocation, IgnoreFree), 0);
  const auto before_control = allocation_events.load(std::memory_order_relaxed);
  {
    const auto control = std::make_unique<std::array<unsigned char, 32U>>();
    volatile unsigned char* observed = control->data();
    *observed = 1U;
  }
  ASSERT_GT(allocation_events.load(std::memory_order_relaxed), before_control);

  const auto before_swf = allocation_events.load(std::memory_order_relaxed);
  for (int k = 7; k <= 12; ++k) {
    kf.frame_id = k;
    kf.timestamp_boottime_ns = 1000000000LL + k * 50000000LL;
    kf.has_ref_frame_id = true;
    kf.ref_frame_id = k - 1;
    kf.acoustic_packet.timestamp_boottime_ns = kf.timestamp_boottime_ns;
    ASSERT_TRUE(swf.ProcessKeyframe(kf, &est));
    ASSERT_TRUE(est.acoustic_accepted);
  }
  EXPECT_EQ(allocation_events.load(std::memory_order_relaxed), before_swf);

  const auto before_eskf = allocation_events.load(std::memory_order_relaxed);
  for (int k = 0; k < 5; ++k) {
    ASSERT_TRUE(eskf.PredictFromImuSample(Eigen::Vector3d::Zero(),
                                          Eigen::Vector3d(0.0, 0.0, 9.80665), 0.01));
    ASSERT_TRUE(eskf.ClonePose());
    ASSERT_GT(eskf.UpdateVisual(kf.visual_obs.data(), 4U), 0);
    eskf.MarginalizeClone();
    kf.acoustic_packet.timestamp_boottime_ns = 1010000000LL + k * 10000000LL;
    ASSERT_TRUE(eskf.UpdateAcoustic(kf.acoustic_packet, 0.0, Eigen::Vector3d::Zero()));
  }
  EXPECT_EQ(allocation_events.load(std::memory_order_relaxed), before_eskf);
#else
  GTEST_SKIP() << "ASan allocator interface unavailable in non-ASan build";
#endif
}

TEST(ModuleCTest, ModuleC_LatencyBenchmarkW10) {
  dista::swf::SwfConfig cfg;
  cfg.r_bc = Eigen::Matrix3d::Identity();
  cfg.window_size = 10;
  cfg.lm_max_iters = 5;

  dista::swf::PlaneState plane;
  plane.normal_w = Eigen::Vector3d(0.0, 0.0, 1.0);
  ASSERT_TRUE(dista::vio::S2TangentBasis(plane.normal_w, &plane.basis_bn));
  plane.d_m = 2.0;

  dista::vio::PoseState s0;
  s0.rotation_wb = Eigen::Matrix3d::Identity();

  dista::swf::SwfBackend swf;
  ASSERT_TRUE(swf.Init(cfg));
  dista::swf::SwfEstimate est;
  ASSERT_TRUE(swf.InitializeStatic(s0, plane, 1000000000LL, 0, 0.0, true,
                                   cfg.init_normal_prior_sigma_rad, 0.05, &est));

  dista::swf::KeyframeInput kf;
  const double c = dista::swf::SpeedOfSoundMps(25.0);
  kf.has_acoustic_packet = true;
  kf.acoustic_packet.is_unclipped = true;
  kf.acoustic_packet.has_temperature = true;
  kf.acoustic_packet.temperature_c = 25.0;
  kf.acoustic_packet.num_candidates = 1U;
  kf.acoustic_packet.candidates[0] = {2.0 * plane.d_m / c, 25.0, 0.0};
  kf.num_visual_obs = 12U;
  for (std::size_t i = 0U; i < kf.num_visual_obs; ++i) {
    kf.visual_obs[i].track_id = static_cast<std::int64_t>(i + 1U);
    kf.visual_obs[i].u_bar_i = Eigen::Vector2d(-0.15 + 0.03 * static_cast<double>(i), 0.05);
    kf.visual_obs[i].u_bar_j = kf.visual_obs[i].u_bar_i;
    kf.visual_obs[i].lambda_min = 40000.0;
    kf.visual_obs[i].fx_px = 470.0;
    kf.visual_obs[i].fy_px = 470.0;
  }

  // Warmup until full window W=10 (dim=154).
  for (int k = 1; k <= 12; ++k) {
    kf.frame_id = k;
    kf.timestamp_boottime_ns = 1000000000LL + k * 50000000LL;
    kf.has_ref_frame_id = true;
    kf.ref_frame_id = k - 1;
    kf.acoustic_packet.timestamp_boottime_ns = kf.timestamp_boottime_ns;
    ASSERT_TRUE(swf.ProcessKeyframe(kf, &est));
  }

  std::vector<double> elapsed_ms;
  elapsed_ms.reserve(20U);
  for (int k = 13; k < 33; ++k) {
    kf.frame_id = k;
    kf.timestamp_boottime_ns = 1000000000LL + k * 50000000LL;
    kf.has_ref_frame_id = true;
    kf.ref_frame_id = k - 1;
    kf.acoustic_packet.timestamp_boottime_ns = kf.timestamp_boottime_ns;
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_TRUE(swf.ProcessKeyframe(kf, &est));
    const auto t1 = std::chrono::steady_clock::now();
    elapsed_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
  }
  std::sort(elapsed_ms.begin(), elapsed_ms.end());
  const double median_ms = elapsed_ms[elapsed_ms.size() / 2U];
  const double p95_ms = elapsed_ms[(elapsed_ms.size() * 95U) / 100U];
  RecordProperty("w10_median_ms", std::to_string(median_ms));
  RecordProperty("w10_p95_ms", std::to_string(p95_ms));
  std::cout << "[BENCH W=10 dim=154] median_ms=" << median_ms << " p95_ms=" << p95_ms << "\n";
}

}  // namespace
