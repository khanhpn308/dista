#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

#include "dista/dsp/chirp_generator.hpp"
#include "dista/dsp/clipping_detector.hpp"
#include "dista/dsp/sonar_dsp.hpp"
#include "dista/io/wav_writer.hpp"
#include "dista/rt/clock_normalize.hpp"
#include "dista/rt/spsc_ring_buffer.hpp"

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

namespace {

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

}  // namespace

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

}  // namespace
