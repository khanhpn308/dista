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

}  // namespace
