#include "dista/measurement/session_measurement.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "dista/dsp/chirp_generator.hpp"
#include "dista/dsp/sonar_dsp.hpp"
#include "dista/io/wav_writer.hpp"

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

TEST(SessionMeasurementTest, CapturedSensorReplayRequiresFreshFusedDistance) {
  struct FileCloser {
    void operator()(std::FILE* file) const {
      static_cast<void>(std::fclose(file));
    }
  };
  using File = std::unique_ptr<std::FILE, FileCloser>;
  File wav(std::tmpfile());
  File anchors(std::tmpfile());
  File luma(std::tmpfile());
  File frames(std::tmpfile());
  File imu(std::tmpfile());
  File diagnostics(std::tmpfile());
  ASSERT_TRUE(wav && anchors && luma && frames && imu && diagnostics);
  dista::measurement::SessionConfig cfg{};
  cfg.camera.output_width_px = 320;
  cfg.camera.output_height_px = 240;
  cfg.camera.pre_correction_active_array_size_px = {320, 240};
  cfg.camera.has_lens_intrinsic_calibration = true;
  cfg.camera.lens_intrinsic_calibration = {300.0, 300.0, 160.0, 120.0, 0.0};

  const auto period = static_cast<std::size_t>(cfg.sonar.PeriodSamples());
  const double lag = (3.0 - cfg.sonar.speaker_mic_baseline_m) /
                     dista::dsp::SpeedOfSoundMps(cfg.sonar.temperature_c) *
                     static_cast<double>(cfg.sonar.chirp.sample_rate_hz);
  const auto tx = MakePairFrame(cfg.sonar, 0U, period);
  const auto echo = AddShiftedEcho(tx, lag, 0.06F);
  std::vector<float> pcm(period);
  for (std::size_t i = 0; i < period; ++i) {
    pcm[i] = 0.45F * tx[i] + echo[i];
  }
  constexpr int kPeriods = 20;
  dista::io::WavWriter writer;
  ASSERT_TRUE(writer.OpenOwnedFd(::dup(::fileno(wav.get())), 48000, 1));
  for (int i = 0; i < kPeriods; ++i) {
    ASSERT_TRUE(writer.WriteSamples(pcm.data(), pcm.size()));
  }
  ASSERT_TRUE(writer.Finish());

  constexpr long long kStart = 1000000000LL;
  ASSERT_GT(std::fprintf(anchors.get(),
                         "frame_idx,t_boottime_ns,xruns_in,xruns_out,clipped,dropped_samples,"
                         "ts_source,software_frame_idx\n0,%lld,0,0,0,0,boottime,0\n",
                         kStart),
            0);
  ASSERT_GT(std::fprintf(frames.get(), "frame_id,t_boottime_ns,width,height\n"), 0);
  std::vector<std::uint8_t> image(320U * 240U);
  std::mt19937 rng(42U);
  for (auto& p : image) {
    p = static_cast<std::uint8_t>(rng() % 256U);
  }
  for (int i = 0; i < 76; ++i) {
    ASSERT_GT(std::fprintf(frames.get(), "%d,%lld,320,240\n", i + 1,
                           kStart + static_cast<long long>(i) * 40000000LL),
              0);
    ASSERT_EQ(std::fwrite(image.data(), 1U, image.size(), luma.get()), image.size());
  }
  ASSERT_GT(std::fprintf(imu.get(), "t_boottime_ns,sensor_type,x,y,z\n"), 0);
  for (int i = 0; i < 810; ++i) {
    const long long t = kStart + static_cast<long long>(i) * 4000000LL;
    ASSERT_GT(std::fprintf(imu.get(), "%lld,acc,0,9.80665,0\n%lld,gyro,0,0,0\n", t, t), 0);
  }
  for (auto* fp : {wav.get(), anchors.get(), luma.get(), frames.get(), imu.get()}) {
    std::rewind(fp);
  }
  const dista::measurement::SessionInput input{wav.get(),    anchors.get(), luma.get(),
                                               frames.get(), imu.get(),     diagnostics.get()};
  const auto result = dista::measurement::MeasureSession(input, cfg);
  ASSERT_EQ(result.status, dista::measurement::Status::kOk)
      << "A frames=" << result.sonar_frames << " C keyframes=" << result.keyframes
      << " acoustic accepted=" << result.acoustic_updates << " IMU=" << result.imu_updates;
  EXPECT_GT(result.acoustic_updates, 0);
  EXPECT_GT(result.imu_updates, 0);
  EXPECT_NEAR(result.distance_m, 1.5, 0.10);
  EXPECT_TRUE(std::isfinite(result.sigma_m));
  std::rewind(diagnostics.get());
  std::string trace;
  std::array<char, 512> line{};
  while (std::fgets(line.data(), static_cast<int>(line.size()), diagnostics.get())) {
    const std::string record(line.data());
    EXPECT_EQ(std::count(record.begin(), record.end(), ','), 17);
    trace += record;
  }
  EXPECT_NE(trace.find("sonar_candidate,"), std::string::npos);
  EXPECT_NE(trace.find("bootstrap,"), std::string::npos);
  EXPECT_NE(trace.find("keyframe,"), std::string::npos);
  EXPECT_NE(trace.find("swf,"), std::string::npos);
  EXPECT_NE(trace.find("summary,"), std::string::npos);

  // Same real processing path cannot manufacture a valid distance without an audio capture.
  auto invalid = input;
  invalid.wav = nullptr;
  invalid.diagnostics = nullptr;
  const auto rejected = dista::measurement::MeasureSession(invalid, cfg);
  EXPECT_EQ(rejected.status, dista::measurement::Status::kInvalidCapture);
  EXPECT_DOUBLE_EQ(rejected.distance_m, 0.0);

  File silent(std::tmpfile());
  ASSERT_TRUE(silent);
  dista::io::WavWriter silent_writer;
  ASSERT_TRUE(silent_writer.OpenOwnedFd(::dup(::fileno(silent.get())), 48000, 1));
  std::fill(pcm.begin(), pcm.end(), 0.0F);
  for (int i = 0; i < kPeriods; ++i) {
    ASSERT_TRUE(silent_writer.WriteSamples(pcm.data(), pcm.size()));
  }
  ASSERT_TRUE(silent_writer.Finish());
  for (auto* fp : {silent.get(), anchors.get(), luma.get(), frames.get(), imu.get()}) {
    std::rewind(fp);
  }
  auto no_echo = input;
  no_echo.wav = silent.get();
  no_echo.diagnostics = nullptr;
  const auto quiet = dista::measurement::MeasureSession(no_echo, cfg);
  EXPECT_EQ(quiet.status, dista::measurement::Status::kNoEcho);
  EXPECT_DOUBLE_EQ(quiet.distance_m, 0.0);
}

}  // namespace
