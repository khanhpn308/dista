#include <gtest/gtest.h>
#include <unistd.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <limits>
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
#include "dista/vio/camera_model.hpp"
#include "dista/vio/imu_preintegration.hpp"
#include "dista/vio/planar_homography.hpp"
#include "dista/vio/so3.hpp"
#include "dista/vio/vio_frontend.hpp"
#include "dista/vio/vio_types.hpp"
#include "dista/vio/vision_klt.hpp"

namespace {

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
  char path_tmpl[] = "/tmp/dista_wav_test_XXXXXX";
  const int raw_fd = ::mkstemp(path_tmpl);
  ASSERT_GE(raw_fd, 0);

  const std::array<float, 4> samples = {0.0F, 0.25F, -0.5F, 0.75F};
  {
    dista::io::WavWriter writer;
    ASSERT_TRUE(writer.OpenOwnedFd(raw_fd, 48000, 1));
    ASSERT_TRUE(writer.WriteSamples(samples.data(), samples.size()));
    EXPECT_EQ(writer.SamplesWritten(), 4U);
    ASSERT_TRUE(writer.Finish());
    ASSERT_TRUE(writer.Finish());  // idempotent
  }

  FILE* fp = std::fopen(path_tmpl, "rb");
  ASSERT_NE(fp, nullptr);
  std::array<std::uint8_t, 44U> header{};
  ASSERT_EQ(std::fread(header.data(), 1U, header.size(), fp), header.size());
  EXPECT_EQ(std::memcmp(header.data(), "RIFF", 4U), 0);
  EXPECT_EQ(std::memcmp(header.data() + 8U, "WAVEfmt ", 8U), 0);
  std::uint16_t audio_fmt = 0U;
  std::memcpy(&audio_fmt, header.data() + 20U, sizeof(audio_fmt));
  EXPECT_EQ(audio_fmt, 3U);  // IEEE float32
  std::uint32_t data_bytes = 0U;
  std::memcpy(&data_bytes, header.data() + 40U, sizeof(data_bytes));
  EXPECT_EQ(data_bytes, samples.size() * sizeof(float));

  std::array<float, 4> read_back{};
  ASSERT_EQ(std::fread(read_back.data(), sizeof(float), read_back.size(), fp), read_back.size());
  std::fclose(fp);
  ::unlink(path_tmpl);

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

}  // namespace
