#pragma once

#include <oboe/Oboe.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>  // @dista-non-rt: used solely to serialize Start/Stop off the RT thread.
#include <string>
#include <thread>
#include <vector>

#include "audio/sonar_dsp_worker.hpp"
#include "dista/dsp/chirp_generator.hpp"
#include "dista/dsp/clipping_detector.hpp"
#include "dista/io/wav_writer.hpp"
#include "dista/rt/clock_normalize.hpp"
#include "dista/rt/spsc_ring_buffer.hpp"

namespace dista::android_audio {

inline constexpr double kMaxPeriodSeconds = 10.0;

enum class LoggerMode : std::int32_t {
  kSonarUpDown = 0,
  kProfilingSweep = 1,
};

struct LoggerConfig {
  LoggerMode mode = LoggerMode::kSonarUpDown;
  int sample_rate_hz = 48000;
  double f0_hz = 16000.0;
  double bandwidth_hz = 4000.0;
  double chirp_duration_s = 0.040;
  double inter_chirp_gap_s = 0.040;
  double sweep_start_hz = 15000.0;
  double sweep_end_hz = 22000.0;
  double sweep_duration_s = 0.100;
  double period_s = 0.160;
  double amplitude = 0.8;
  int input_device_id = 0;
  int output_device_id = 0;
  bool enable_realtime_dsp = false;  // Opt-in for Stage 4 consumer of SonarDspWorker outputs.
  int wav_fd = -1;                   // Owned (dup'd) fd; closed by WavWriter or error cleanup.
  int anchors_fd = -1;               // Owned (dup'd) fd; closed by I/O thread or error cleanup.
  int tx_meta_fd = -1;               // Owned (dup'd) fd; closed by I/O thread or error cleanup.
};

struct AudioAnchor {
  std::int64_t frame_idx = 0;
  std::int64_t software_frame_idx = 0;  // Post-drain rx_ring_ counter matching RunIoLoop origin.
  std::int64_t boottime_ns = 0;
  std::int32_t xruns_in = 0;
  std::int32_t xruns_out = 0;
  std::uint8_t clipped = 0;
  std::uint64_t dropped_samples = 0;
  const char* ts_source = "clock_gettime_fallback";
};

struct TxEvent {
  std::uint64_t chirp_id = 0;
  std::int64_t start_frame_idx = 0;
  std::int64_t boottime_ns = 0;
  std::int32_t mode = 0;
};

struct NegotiatedAudioInfo {
  bool running = false;
  bool stream_error = false;
  int sample_rate_hz = 0;
  int input_sample_rate_hz = 0;
  int input_channels = 0;
  int output_channels = 0;
  int input_burst_frames = 0;
  int output_burst_frames = 0;
  bool exclusive_input = false;
  bool exclusive_output = false;
  int input_device_id = 0;
  int output_device_id = 0;
  std::string input_preset_name;
  std::int64_t frames_captured = 0;
  std::uint64_t dropped_samples = 0;
  std::uint64_t dsp_dropped_in = 0;
  std::uint64_t dsp_dropped_out = 0;
  bool clipped = false;
  std::string backend_name;
  std::string last_error;
};

// Full-duplex 48 kHz UNPROCESSED Oboe logger for Module D.
// Control methods (Start/Stop/GetInfo) MUST be called off the RT audio callback thread.
class OboeSonarLogger final : public oboe::AudioStreamDataCallback,
                              public oboe::AudioStreamErrorCallback {
 public:
  OboeSonarLogger() noexcept = default;
  ~OboeSonarLogger() override;

  OboeSonarLogger(const OboeSonarLogger&) = delete;             // @dista-non-rt
  OboeSonarLogger& operator=(const OboeSonarLogger&) = delete;  // @dista-non-rt

  bool Start(const LoggerConfig& config);  // @dista-non-rt
  void Stop() noexcept;                    // @dista-non-rt
  [[nodiscard]] NegotiatedAudioInfo GetInfo() const;

  // @dista-rt-critical: ZERO alloc, ZERO lock, ZERO logging, ZERO I/O, ZERO JNI.
  oboe::DataCallbackResult onAudioReady(oboe::AudioStream* audio_stream, void* audio_data,
                                        int32_t num_frames) override;

  void onErrorAfterClose(oboe::AudioStream* audio_stream, oboe::Result error) override;

 private:
  void RunIoLoop(int anchors_fd, int tx_meta_fd, int sample_rate_hz,
                 std::int64_t drained_startup_frames) noexcept;
  std::int64_t DrainInputStartupFrames() noexcept;
  void SampleHardwareAnchor(std::int32_t& last_xruns_in, std::int32_t& last_xruns_out,
                            std::int64_t& last_hw_anchor_frame, std::int64_t anchor_interval_frames,
                            std::int64_t drained_startup_frames) noexcept;
  void CloseStreamsLocked() noexcept;
  static std::int64_t NowBoottimeNs() noexcept;
  static std::int64_t NowMonotonicNs() noexcept;
  static bool WriteAllFd(int fd, const char* data, std::size_t len) noexcept;

  mutable std::mutex control_mutex_;  // @dista-non-rt
  std::shared_ptr<oboe::AudioStream> input_stream_;
  std::shared_ptr<oboe::AudioStream> output_stream_;

  // Preallocated before Start() activates the Oboe stream.
  std::vector<float> tx_waveform_;
  std::vector<float> rx_scratch_;
  std::unique_ptr<dista::rt::SpscRingBuffer<float>> rx_ring_;
  std::unique_ptr<dista::rt::SpscRingBuffer<AudioAnchor>> anchor_ring_;
  std::unique_ptr<dista::rt::SpscRingBuffer<TxEvent>> tx_ring_;
  dista::dsp::ClippingDetector clipping_detector_{0.95F, 1.0F};
  dista::io::WavWriter wav_writer_;

  std::size_t period_samples_ = 7680U;
  std::size_t cycle_cursor_ = 0U;
  std::uint64_t chirp_counter_ = 0U;
  std::int32_t active_mode_ = 0;
  std::int64_t frames_captured_ = 0;
  std::int64_t tx_frame_idx_ = 0;
  std::int64_t anchor_interval_frames_ = 4800;

  std::atomic<bool> running_{false};
  std::atomic<bool> stream_error_{false};
  std::atomic<std::int32_t> read_error_code_{0};
  std::atomic<std::int64_t> total_frames_atomic_{0};
  std::atomic<bool> clipped_atomic_{false};
  std::atomic<std::uint64_t> dropped_atomic_{0};
  std::thread io_thread_;                       // @dista-non-rt
  std::unique_ptr<SonarDspWorker> dsp_worker_;  // @dista-non-rt: off-RT Module A DSP worker

  NegotiatedAudioInfo negotiated_;
};

}  // namespace dista::android_audio
