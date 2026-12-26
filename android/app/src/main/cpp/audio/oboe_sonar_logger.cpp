#include "audio/oboe_sonar_logger.hpp"

#include <android/log.h>  // @dista-non-rt: used only on Start/Stop control path.
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dista::android_audio {
namespace {

constexpr const char* kLogTag = "DistaAudioLogger";
constexpr std::size_t kRxRingSamples = 262144U;  // ~5.4 s @ 48 kHz mono float32
constexpr std::size_t kAnchorRingItems = 1024U;
constexpr std::size_t kTxRingItems = 1024U;
constexpr std::size_t kMaxCallbackFrames = 4096U;  // Preallocated scratch upper bound
constexpr std::size_t kIoChunkSamples = 4096U;
constexpr int kMaxStartupDrainIterations = 32;
constexpr std::int64_t kNsPerSec = 1000000000LL;

// RAII owner for duplicated POSIX file descriptors on control/error paths.
class ScopedFd {
 public:
  explicit ScopedFd(int fd = -1) noexcept : fd_(fd) {}
  ~ScopedFd() noexcept {
    Reset();
  }
  ScopedFd(const ScopedFd&) = delete;             // @dista-non-rt
  ScopedFd& operator=(const ScopedFd&) = delete;  // @dista-non-rt
  ScopedFd(ScopedFd&& other) noexcept : fd_(other.Release()) {}
  ScopedFd& operator=(ScopedFd&& other) noexcept {
    if (this != &other) {
      Reset(other.Release());
    }
    return *this;
  }
  [[nodiscard]] int Get() const noexcept {
    return fd_;
  }
  int Release() noexcept {
    const int out = fd_;
    fd_ = -1;
    return out;
  }
  void Reset(int next = -1) noexcept {
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = next;
  }

 private:
  int fd_ = -1;
};

const char* BackendToString(oboe::AudioApi api) noexcept {
  switch (api) {
    case oboe::AudioApi::AAudio:
      return "AAudio";
    case oboe::AudioApi::OpenSLES:
      return "OpenSLES";
    case oboe::AudioApi::Unspecified:
      return "Unspecified";
  }
  return "Unknown";
}

const char* InputPresetToString(oboe::InputPreset preset) noexcept {
  switch (preset) {
    case oboe::InputPreset::Unprocessed:
      return "Unprocessed";
    case oboe::InputPreset::Generic:
      return "Generic";
    case oboe::InputPreset::Camcorder:
      return "Camcorder";
    case oboe::InputPreset::VoiceRecognition:
      return "VoiceRecognition";
    case oboe::InputPreset::VoiceCommunication:
      return "VoiceCommunication";
    case oboe::InputPreset::VoicePerformance:
      return "VoicePerformance";
  }
  return "Unknown";
}

}  // namespace

OboeSonarLogger::~OboeSonarLogger() {
  Stop();
}

std::int64_t OboeSonarLogger::NowBoottimeNs() noexcept {
  struct timespec ts{};
  if (::clock_gettime(CLOCK_BOOTTIME, &ts) != 0) {
    return 0;
  }
  return static_cast<std::int64_t>(ts.tv_sec) * kNsPerSec + static_cast<std::int64_t>(ts.tv_nsec);
}

std::int64_t OboeSonarLogger::NowMonotonicNs() noexcept {
  struct timespec ts{};
  if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
    return 0;
  }
  return static_cast<std::int64_t>(ts.tv_sec) * kNsPerSec + static_cast<std::int64_t>(ts.tv_nsec);
}

bool OboeSonarLogger::WriteAllFd(int fd, const char* data, std::size_t len) noexcept {
  if (fd < 0 || data == nullptr) {
    return false;
  }
  std::size_t remaining = len;
  const char* ptr = data;
  while (remaining > 0U) {
    const ssize_t written = ::write(fd, ptr, remaining);
    if (written < 0) {
      if (errno == EINTR) {
        continue;
      }
      return false;
    }
    if (written == 0) {
      return false;
    }
    ptr += static_cast<std::size_t>(written);
    remaining -= static_cast<std::size_t>(written);
  }
  return true;
}

std::int64_t OboeSonarLogger::DrainInputStartupFrames() noexcept {
  if (!input_stream_) {
    return 0;
  }
  std::int64_t drained = 0;
  for (int i = 0; i < kMaxStartupDrainIterations; ++i) {
    const auto res =
        input_stream_->read(rx_scratch_.data(), static_cast<int32_t>(rx_scratch_.size()), 0);
    if (!res || res.value() <= 0) {
      break;
    }
    drained += static_cast<std::int64_t>(res.value());
  }
  return drained;
}

bool OboeSonarLogger::Start(const LoggerConfig& config) {
  std::lock_guard<std::mutex> lock(control_mutex_);  // @dista-non-rt
  ScopedFd wav_fd(config.wav_fd);
  ScopedFd anchors_fd(config.anchors_fd);
  ScopedFd tx_meta_fd(config.tx_meta_fd);

  if (running_.load(std::memory_order_acquire) || io_thread_.joinable()) {
    return false;
  }

  negotiated_ = {};
  if (config.sample_rate_hz <= 0 || wav_fd.Get() < 0 || anchors_fd.Get() < 0 ||
      tx_meta_fd.Get() < 0 || !std::isfinite(config.amplitude) || config.amplitude <= 0.0 ||
      config.amplitude > 1.0 || !std::isfinite(config.period_s) || config.period_s <= 0.0 ||
      config.period_s > kMaxPeriodSeconds) {
    negotiated_.last_error = "Invalid audio config or file descriptors";
    return false;
  }

  if (config.mode == LoggerMode::kProfilingSweep) {
    dista::dsp::ProfilingConfig prof_cfg;
    prof_cfg.sample_rate_hz = config.sample_rate_hz;
    prof_cfg.f_start_hz = config.sweep_start_hz;
    prof_cfg.f_end_hz = config.sweep_end_hz;
    prof_cfg.sweep_duration_s = config.sweep_duration_s;
    prof_cfg.amplitude = config.amplitude;
    tx_waveform_ = dista::dsp::GenerateProfilingSweep(prof_cfg);
  } else {
    dista::dsp::ChirpConfig chirp_cfg;
    chirp_cfg.sample_rate_hz = config.sample_rate_hz;
    chirp_cfg.f0_hz = config.f0_hz;
    chirp_cfg.bandwidth_hz = config.bandwidth_hz;
    chirp_cfg.chirp_duration_s = config.chirp_duration_s;
    chirp_cfg.inter_chirp_gap_s = config.inter_chirp_gap_s;
    chirp_cfg.amplitude = config.amplitude;
    tx_waveform_ = dista::dsp::GenerateUpDownPair(chirp_cfg);
  }

  if (tx_waveform_.empty()) {
    negotiated_.last_error = "Invalid chirp/sweep parameters";
    return false;
  }

  const auto min_period = static_cast<std::size_t>(
      std::max(1.0, config.period_s * static_cast<double>(config.sample_rate_hz)));
  period_samples_ = std::max(min_period, tx_waveform_.size() + 480U);
  rx_scratch_.assign(kMaxCallbackFrames, 0.0F);
  rx_ring_ = std::make_unique<dista::rt::SpscRingBuffer<float>>(kRxRingSamples);
  anchor_ring_ = std::make_unique<dista::rt::SpscRingBuffer<AudioAnchor>>(kAnchorRingItems);
  tx_ring_ = std::make_unique<dista::rt::SpscRingBuffer<TxEvent>>(kTxRingItems);
  clipping_detector_.Reset();

  // RAII guard tears down dsp_worker_ on any early error return before Start() completes.
  struct WorkerGuard {
    std::unique_ptr<SonarDspWorker>* ptr = nullptr;
    bool armed = false;
    ~WorkerGuard() noexcept {
      if (armed && ptr != nullptr && *ptr) {
        (*ptr)->Stop();
        ptr->reset();
      }
    }
  };
  WorkerGuard worker_guard{&dsp_worker_, false};

  if (config.enable_realtime_dsp && config.mode == LoggerMode::kSonarUpDown) {
    dista::dsp::SonarDspConfig dsp_cfg;
    dsp_cfg.chirp.sample_rate_hz = config.sample_rate_hz;
    dsp_cfg.chirp.f0_hz = config.f0_hz;
    dsp_cfg.chirp.bandwidth_hz = config.bandwidth_hz;
    dsp_cfg.chirp.chirp_duration_s = config.chirp_duration_s;
    dsp_cfg.chirp.inter_chirp_gap_s = config.inter_chirp_gap_s;
    dsp_cfg.chirp.amplitude = config.amplitude;
    dsp_cfg.period_s = config.period_s;
    auto worker = std::make_unique<SonarDspWorker>();
    if (worker->Start(dsp_cfg)) {
      dsp_worker_ = std::move(worker);
      worker_guard.armed = true;
    } else {
      __android_log_print(ANDROID_LOG_WARN, kLogTag,  // @dista-non-rt
                          "Module A DSP worker disabled (invalid DSP config or init failure)");
    }
  } else {
    dsp_worker_.reset();
  }

  if (!wav_writer_.OpenOwnedFd(wav_fd.Release(), config.sample_rate_hz, 1)) {
    negotiated_.last_error = "Failed to initialize WAV header";
    return false;
  }

  // Open input stream FIRST (standard Oboe full-duplex pattern).
  oboe::AudioStreamBuilder in_builder;
  in_builder.setDirection(oboe::Direction::Input)
      ->setAudioApi(oboe::AudioApi::AAudio)
      ->setPerformanceMode(oboe::PerformanceMode::LowLatency)
      ->setSharingMode(oboe::SharingMode::Exclusive)
      ->setInputPreset(oboe::InputPreset::Unprocessed)
      ->setFormat(oboe::AudioFormat::Float)
      ->setChannelCount(oboe::ChannelCount::Mono)
      ->setSampleRate(config.sample_rate_hz)
      ->setBufferCapacityInFrames(static_cast<int32_t>(kMaxCallbackFrames * 2U));
  if (config.input_device_id > 0) {
    in_builder.setDeviceId(config.input_device_id);
  }
  oboe::Result res = in_builder.openStream(input_stream_);
  if (res != oboe::Result::OK) {
    in_builder.setSharingMode(oboe::SharingMode::Shared);
    res = in_builder.openStream(input_stream_);
  }
  if (res != oboe::Result::OK || !input_stream_) {
    static_cast<void>(wav_writer_.Finish());
    negotiated_.last_error = std::string("Input open failed: ") + oboe::convertToText(res);
    return false;
  }

  // Open output stream with data callback driving full-duplex read + playback.
  oboe::AudioStreamBuilder out_builder;
  out_builder.setDirection(oboe::Direction::Output)
      ->setAudioApi(oboe::AudioApi::AAudio)
      ->setPerformanceMode(oboe::PerformanceMode::LowLatency)
      ->setSharingMode(oboe::SharingMode::Exclusive)
      ->setUsage(oboe::Usage::Media)
      ->setFormat(oboe::AudioFormat::Float)
      ->setChannelCount(oboe::ChannelCount::Mono)
      ->setSampleRate(config.sample_rate_hz)
      ->setDataCallback(this)
      ->setErrorCallback(this);
  if (config.output_device_id > 0) {
    out_builder.setDeviceId(config.output_device_id);
  }
  res = out_builder.openStream(output_stream_);
  if (res != oboe::Result::OK) {
    out_builder.setSharingMode(oboe::SharingMode::Shared);
    res = out_builder.openStream(output_stream_);
  }
  if (res != oboe::Result::OK || !output_stream_) {
    CloseStreamsLocked();
    static_cast<void>(wav_writer_.Finish());
    negotiated_.last_error = std::string("Output open failed: ") + oboe::convertToText(res);
    return false;
  }

  // Validate negotiated format, channel count, and matching sample rates before raw float* I/O.
  const bool in_ok = input_stream_->getFormat() == oboe::AudioFormat::Float &&
                     input_stream_->getChannelCount() == oboe::ChannelCount::Mono;
  const bool out_ok = output_stream_->getFormat() == oboe::AudioFormat::Float &&
                      output_stream_->getChannelCount() == oboe::ChannelCount::Mono;
  const int in_rate = input_stream_->getSampleRate();
  const int out_rate = output_stream_->getSampleRate();
  if (!in_ok || !out_ok || in_rate != out_rate || in_rate != config.sample_rate_hz) {
    CloseStreamsLocked();
    static_cast<void>(wav_writer_.Finish());
    negotiated_.last_error = "Negotiated stream mismatch (require mono Float32 at requested rate)";
    return false;
  }

  cycle_cursor_ = 0U;
  chirp_counter_ = 0U;
  active_mode_ = static_cast<std::int32_t>(config.mode);
  frames_captured_ = 0;
  tx_frame_idx_ = 0;
  anchor_interval_frames_ = std::max(480, config.sample_rate_hz / 10);
  stream_error_.store(false, std::memory_order_release);
  read_error_code_.store(0, std::memory_order_release);
  total_frames_atomic_.store(0, std::memory_order_release);
  clipped_atomic_.store(false, std::memory_order_release);
  dropped_atomic_.store(0U, std::memory_order_release);
  running_.store(true, std::memory_order_release);

  // Start input before output and drain stale startup frames non-blockingly.
  std::int64_t drained_startup_frames = 0;
  res = input_stream_->requestStart();
  if (res == oboe::Result::OK) {
    drained_startup_frames = DrainInputStartupFrames();
    res = output_stream_->requestStart();
  }
  if (res != oboe::Result::OK) {
    running_.store(false, std::memory_order_release);
    CloseStreamsLocked();
    static_cast<void>(wav_writer_.Finish());
    negotiated_.last_error = std::string("Stream start failed: ") + oboe::convertToText(res);
    return false;
  }

  try {
    io_thread_ = std::thread(&OboeSonarLogger::RunIoLoop, this, anchors_fd.Get(), tx_meta_fd.Get(),
                             out_rate, drained_startup_frames);
    static_cast<void>(anchors_fd.Release());
    static_cast<void>(tx_meta_fd.Release());
    worker_guard.armed = false;
  } catch (...) {
    running_.store(false, std::memory_order_release);
    CloseStreamsLocked();
    static_cast<void>(wav_writer_.Finish());
    negotiated_.last_error = "Failed to spawn audio I/O writer thread";
    return false;
  }

  negotiated_.running = true;
  negotiated_.stream_error = false;
  negotiated_.sample_rate_hz = out_rate;
  negotiated_.input_sample_rate_hz = in_rate;
  negotiated_.input_channels = input_stream_->getChannelCount();
  negotiated_.output_channels = output_stream_->getChannelCount();
  negotiated_.input_burst_frames = input_stream_->getFramesPerBurst();
  negotiated_.output_burst_frames = output_stream_->getFramesPerBurst();
  negotiated_.exclusive_input = input_stream_->getSharingMode() == oboe::SharingMode::Exclusive;
  negotiated_.exclusive_output = output_stream_->getSharingMode() == oboe::SharingMode::Exclusive;
  negotiated_.input_device_id = input_stream_->getDeviceId();
  negotiated_.output_device_id = output_stream_->getDeviceId();
  negotiated_.input_preset_name = InputPresetToString(input_stream_->getInputPreset());
  negotiated_.backend_name = BackendToString(output_stream_->getAudioApi());

  __android_log_print(ANDROID_LOG_INFO, kLogTag,  // @dista-non-rt
                      "Started full-duplex %d Hz %s preset=%s inBurst=%d outBurst=%d",
                      negotiated_.sample_rate_hz, negotiated_.backend_name.c_str(),
                      negotiated_.input_preset_name.c_str(), negotiated_.input_burst_frames,
                      negotiated_.output_burst_frames);
  return true;
}

void OboeSonarLogger::CloseStreamsLocked() noexcept {
  if (output_stream_) {
    static_cast<void>(output_stream_->stop());
    static_cast<void>(output_stream_->close());
    output_stream_.reset();
  }
  if (input_stream_) {
    static_cast<void>(input_stream_->stop());
    static_cast<void>(input_stream_->close());
    input_stream_.reset();
  }
}

void OboeSonarLogger::Stop() noexcept {
  std::lock_guard<std::mutex> lock(control_mutex_);  // @dista-non-rt
  const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
  // Join io_thread_ BEFORE closing/resetting input_stream_/output_stream_ so
  // SampleHardwareAnchor() can never race with CloseStreamsLocked() (R2-01).
  if (io_thread_.joinable()) {
    io_thread_.join();
  }
  // Stop hardware streams immediately after io_thread_ exits so speaker chirps halt before
  // draining any queued DSP samples.
  CloseStreamsLocked();
  if (dsp_worker_) {
    dsp_worker_->Stop();
    negotiated_.dsp_dropped_in = dsp_worker_->DroppedInputSamples();
    negotiated_.dsp_dropped_out = dsp_worker_->DroppedOutputs();
    dsp_worker_.reset();
  }
  if (wav_writer_.IsOpen()) {
    static_cast<void>(wav_writer_.Finish());
  }
  negotiated_.running = false;
  negotiated_.stream_error = stream_error_.load(std::memory_order_acquire);
  negotiated_.frames_captured = total_frames_atomic_.load(std::memory_order_acquire);
  negotiated_.dropped_samples = dropped_atomic_.load(std::memory_order_acquire);
  negotiated_.clipped = clipped_atomic_.load(std::memory_order_acquire);
  if (was_running) {
    __android_log_print(ANDROID_LOG_INFO, kLogTag,  // @dista-non-rt
                        "Stopped logger frames=%lld dropped=%llu clipped=%d err=%d",
                        static_cast<long long>(negotiated_.frames_captured),
                        static_cast<unsigned long long>(negotiated_.dropped_samples),
                        negotiated_.clipped ? 1 : 0, negotiated_.stream_error ? 1 : 0);
  }
}

NegotiatedAudioInfo OboeSonarLogger::GetInfo() const {
  std::lock_guard<std::mutex> lock(control_mutex_);  // @dista-non-rt
  NegotiatedAudioInfo copy = negotiated_;
  const bool has_err = stream_error_.load(std::memory_order_acquire);
  const int read_err = read_error_code_.load(std::memory_order_acquire);
  copy.stream_error = has_err;
  if (has_err && copy.last_error.empty()) {
    copy.last_error = (read_err != 0) ? std::string("Audio stream error: ") +
                                            oboe::convertToText(static_cast<oboe::Result>(read_err))
                                      : "Audio stream disconnected";
  }
  copy.frames_captured = total_frames_atomic_.load(std::memory_order_acquire);
  copy.dropped_samples = dropped_atomic_.load(std::memory_order_acquire);
  copy.clipped = clipped_atomic_.load(std::memory_order_acquire);
  copy.running = running_.load(std::memory_order_acquire) && !has_err;
  return copy;
}

// @dista-rt-critical
oboe::DataCallbackResult OboeSonarLogger::onAudioReady(oboe::AudioStream* /*audio_stream*/,
                                                       void* audio_data, int32_t num_frames) {
  if (!running_.load(std::memory_order_acquire) || audio_data == nullptr || num_frames <= 0) {
    return oboe::DataCallbackResult::Stop;
  }

  auto* out = static_cast<float*>(audio_data);
  const std::size_t frames = std::min(static_cast<std::size_t>(num_frames), rx_scratch_.size());

  // 1. Non-blocking read from full-duplex input stream into preallocated scratch buffer.
  int32_t frames_read = 0;
  if (input_stream_) {
    const auto read_res = input_stream_->read(rx_scratch_.data(), static_cast<int32_t>(frames), 0);
    if (!read_res) {
      read_error_code_.store(static_cast<std::int32_t>(read_res.error()),
                             std::memory_order_release);
      stream_error_.store(true, std::memory_order_release);
      running_.store(false, std::memory_order_release);
      return oboe::DataCallbackResult::Stop;
    }
    frames_read = read_res.value();
  }
  if (frames_read > 0) {
    const auto n_read = static_cast<std::size_t>(frames_read);
    if (clipping_detector_.ProcessBlock(rx_scratch_.data(), n_read)) {
      clipped_atomic_.store(true, std::memory_order_release);
    }
    if (rx_ring_) {
      static_cast<void>(rx_ring_->Push(rx_scratch_.data(), n_read));
      dropped_atomic_.store(rx_ring_->DroppedCount(), std::memory_order_release);
    }
    frames_captured_ += frames_read;
    total_frames_atomic_.store(frames_captured_, std::memory_order_release);
  }

  // 2. Emit precomputed chirp/sweep waveform using independent tx_frame_idx_ counter.
  const std::size_t wave_len = tx_waveform_.size();
  for (std::size_t i = 0U; i < frames; ++i) {
    if (cycle_cursor_ == 0U && tx_ring_) {
      TxEvent ev{};
      ev.chirp_id = chirp_counter_++;
      ev.start_frame_idx = tx_frame_idx_ + static_cast<std::int64_t>(i);
      ev.boottime_ns = NowBoottimeNs();
      ev.mode = active_mode_;
      static_cast<void>(tx_ring_->Push(&ev, 1U));
    }
    out[i] = (cycle_cursor_ < wave_len) ? tx_waveform_[cycle_cursor_] : 0.0F;
    ++cycle_cursor_;
    if (cycle_cursor_ >= period_samples_) {
      cycle_cursor_ = 0U;
    }
  }
  tx_frame_idx_ += static_cast<std::int64_t>(frames);

  for (std::size_t i = frames; i < static_cast<std::size_t>(num_frames); ++i) {
    out[i] = 0.0F;
  }
  return oboe::DataCallbackResult::Continue;
}

void OboeSonarLogger::onErrorAfterClose(oboe::AudioStream* /*audio_stream*/, oboe::Result error) {
  read_error_code_.store(static_cast<std::int32_t>(error), std::memory_order_release);
  stream_error_.store(true, std::memory_order_release);
  running_.store(false, std::memory_order_release);
  __android_log_print(ANDROID_LOG_WARN, kLogTag,  // @dista-non-rt
                      "Oboe stream error after close: %s", oboe::convertToText(error));
}

// Queries hardware CLOCK_BOOTTIME timestamp safely off the RT callback thread (safe on API 28+).
void OboeSonarLogger::SampleHardwareAnchor(std::int32_t& last_xruns_in,
                                           std::int32_t& last_xruns_out,
                                           std::int64_t& last_hw_anchor_frame,
                                           std::int64_t anchor_interval_frames,
                                           std::int64_t drained_startup_frames) noexcept {
  const std::int64_t captured = total_frames_atomic_.load(std::memory_order_acquire);
  if (last_hw_anchor_frame >= 0 && (captured - last_hw_anchor_frame) < anchor_interval_frames) {
    return;
  }
  AudioAnchor anchor{};
  anchor.frame_idx = captured;
  anchor.software_frame_idx = captured;
  anchor.ts_source = "clock_gettime_fallback";
  if (input_stream_) {
    // Query hardware timestamp BEFORE reading wall clocks so a genuine capture timestamp
    // cannot legitimately exceed now_monotonic_ns due to thread preemption.
    const auto ts = input_stream_->getTimestamp(CLOCK_BOOTTIME);
    const std::int64_t now_boot = NowBoottimeNs();
    const std::int64_t now_mono = NowMonotonicNs();
    anchor.boottime_ns = now_boot;
    if (ts) {
      const auto norm =
          dista::rt::NormalizeHwTimestampToBoottime(ts.value().timestamp, now_boot, now_mono);
      if (norm.used_hw_ts) {
        // Pair hardware timestamp strictly with its matching hardware frame position.
        anchor.frame_idx = ts.value().position;
        // Shift into post-drain rx_ring_ coordinates matching io_samples_pushed origin.
        anchor.software_frame_idx = ts.value().position - drained_startup_frames;
      }
      anchor.boottime_ns = norm.boottime_ns;
      anchor.ts_source = norm.ts_source;
    }
    const auto xr = input_stream_->getXRunCount();
    if (xr) {
      last_xruns_in = xr.value();
    }
  } else {
    anchor.boottime_ns = NowBoottimeNs();
  }
  if (output_stream_) {
    const auto xr = output_stream_->getXRunCount();
    if (xr) {
      last_xruns_out = xr.value();
    }
  }
  anchor.xruns_in = last_xruns_in;
  anchor.xruns_out = last_xruns_out;
  anchor.clipped = clipped_atomic_.load(std::memory_order_acquire) ? 1U : 0U;
  anchor.dropped_samples = dropped_atomic_.load(std::memory_order_acquire);
  if (anchor_ring_) {
    static_cast<void>(anchor_ring_->Push(&anchor, 1U));
  }
  last_hw_anchor_frame = captured;
}

void OboeSonarLogger::RunIoLoop(int anchors_fd, int tx_meta_fd, int sample_rate_hz_int,
                                std::int64_t drained_startup_frames) noexcept {
  ScopedFd anchors_guard(anchors_fd);
  ScopedFd tx_guard(tx_meta_fd);

  constexpr const char* kAnchorHeader =
      "frame_idx,t_boottime_ns,xruns_in,xruns_out,clipped,dropped_samples,ts_source,software_frame_"
      "idx\n";
  constexpr const char* kTxHeader = "chirp_id,start_frame_idx,t_boottime_ns,mode\n";
  static_cast<void>(WriteAllFd(anchors_guard.Get(), kAnchorHeader, std::strlen(kAnchorHeader)));
  static_cast<void>(WriteAllFd(tx_guard.Get(), kTxHeader, std::strlen(kTxHeader)));

  std::vector<float> pcm_chunk(kIoChunkSamples, 0.0F);
  std::array<AudioAnchor, 16> anchor_chunk{};
  std::array<TxEvent, 16> tx_chunk{};
  std::array<char, 200> line_buf{};
  std::int32_t last_xruns_in = 0;
  std::int32_t last_xruns_out = 0;
  std::int64_t last_hw_anchor_frame = -1;
  bool has_hw_anchor = false;
  std::int64_t anchor_sw_frame_idx = 0;
  std::int64_t hw_anchor_boottime_ns = 0;
  std::int64_t io_samples_pushed = 0;
  const double sample_rate_hz =
      sample_rate_hz_int > 0 ? static_cast<double>(sample_rate_hz_int) : 48000.0;

  auto drain_once = [&]() {
    bool did_work = false;
    if (rx_ring_) {
      const std::size_t n = rx_ring_->Pop(pcm_chunk.data(), pcm_chunk.size());
      if (n > 0U) {
        static_cast<void>(wav_writer_.WriteSamples(pcm_chunk.data(), n));
        io_samples_pushed += static_cast<std::int64_t>(n);
        if (dsp_worker_) {
          std::int64_t chunk_end_ts_ns = NowBoottimeNs();
          if (has_hw_anchor && hw_anchor_boottime_ns > 0) {
            const double delta_s =
                static_cast<double>(io_samples_pushed - anchor_sw_frame_idx) / sample_rate_hz;
            const std::int64_t extrapolated =
                hw_anchor_boottime_ns + static_cast<std::int64_t>(std::llround(delta_s * 1e9));
            if (extrapolated > 0) {
              chunk_end_ts_ns = extrapolated;
            }
          }
          static_cast<void>(dsp_worker_->PushPcm(pcm_chunk.data(), n, chunk_end_ts_ns));
        }
        did_work = true;
      }
    }
    if (anchor_ring_) {
      const std::size_t n = anchor_ring_->Pop(anchor_chunk.data(), anchor_chunk.size());
      for (std::size_t i = 0U; i < n; ++i) {
        const auto& a = anchor_chunk[i];
        if (a.boottime_ns > 0) {
          has_hw_anchor = true;
          anchor_sw_frame_idx = a.software_frame_idx;
          hw_anchor_boottime_ns = a.boottime_ns;
        }
        const int len = std::snprintf(
            line_buf.data(), line_buf.size(), "%lld,%lld,%d,%d,%u,%llu,%s,%lld\n",
            static_cast<long long>(a.frame_idx), static_cast<long long>(a.boottime_ns),
            static_cast<int>(a.xruns_in), static_cast<int>(a.xruns_out),
            static_cast<unsigned>(a.clipped), static_cast<unsigned long long>(a.dropped_samples),
            a.ts_source, static_cast<long long>(a.software_frame_idx));
        if (len > 0 && static_cast<std::size_t>(len) < line_buf.size()) {
          static_cast<void>(
              WriteAllFd(anchors_guard.Get(), line_buf.data(), static_cast<std::size_t>(len)));
        }
        did_work = true;
      }
    }
    if (tx_ring_) {
      const std::size_t n = tx_ring_->Pop(tx_chunk.data(), tx_chunk.size());
      for (std::size_t i = 0U; i < n; ++i) {
        const auto& e = tx_chunk[i];
        const int len = std::snprintf(
            line_buf.data(), line_buf.size(), "%llu,%lld,%lld,%d\n",
            static_cast<unsigned long long>(e.chirp_id), static_cast<long long>(e.start_frame_idx),
            static_cast<long long>(e.boottime_ns), static_cast<int>(e.mode));
        if (len > 0 && static_cast<std::size_t>(len) < line_buf.size()) {
          static_cast<void>(
              WriteAllFd(tx_guard.Get(), line_buf.data(), static_cast<std::size_t>(len)));
        }
        did_work = true;
      }
    }
    return did_work;
  };

  while (running_.load(std::memory_order_acquire)) {
    SampleHardwareAnchor(last_xruns_in, last_xruns_out, last_hw_anchor_frame,
                         anchor_interval_frames_, drained_startup_frames);
    if (!drain_once()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));  // @dista-non-rt
    }
  }
  while (drain_once()) {
  }
  // Note: Stop() finishes wav_writer_ AFTER CloseStreamsLocked() joins the RT callback.
}

}  // namespace dista::android_audio
