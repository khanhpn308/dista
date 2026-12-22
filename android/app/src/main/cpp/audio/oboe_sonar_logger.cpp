#include "audio/oboe_sonar_logger.hpp"

#include <android/log.h>  // @dista-non-rt: used only on Start/Stop control path.
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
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
constexpr std::int64_t kNsPerSec = 1000000000LL;

void CloseIfValid(int fd) noexcept {
  if (fd >= 0) {
    ::close(fd);
  }
}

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

bool OboeSonarLogger::Start(const LoggerConfig& config) {
  std::lock_guard<std::mutex> lock(control_mutex_);  // @dista-non-rt
  if (running_.load(std::memory_order_acquire)) {
    CloseIfValid(config.wav_fd);
    CloseIfValid(config.anchors_fd);
    CloseIfValid(config.tx_meta_fd);
    return false;
  }

  negotiated_ = {};
  if (config.sample_rate_hz <= 0 || config.wav_fd < 0 || config.anchors_fd < 0 ||
      config.tx_meta_fd < 0) {
    CloseIfValid(config.wav_fd);
    CloseIfValid(config.anchors_fd);
    CloseIfValid(config.tx_meta_fd);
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
    CloseIfValid(config.wav_fd);
    CloseIfValid(config.anchors_fd);
    CloseIfValid(config.tx_meta_fd);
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

  if (!wav_writer_.OpenOwnedFd(config.wav_fd, config.sample_rate_hz, 1)) {
    CloseIfValid(config.anchors_fd);
    CloseIfValid(config.tx_meta_fd);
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
    CloseIfValid(config.anchors_fd);
    CloseIfValid(config.tx_meta_fd);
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
    CloseIfValid(config.anchors_fd);
    CloseIfValid(config.tx_meta_fd);
    negotiated_.last_error = std::string("Output open failed: ") + oboe::convertToText(res);
    return false;
  }

  cycle_cursor_ = 0U;
  chirp_counter_ = 0U;
  active_mode_ = static_cast<std::int32_t>(config.mode);
  frames_captured_ = 0;
  last_anchor_frame_ = -1;
  anchor_interval_frames_ = std::max(480, config.sample_rate_hz / 10);
  stream_error_.store(false, std::memory_order_release);
  total_frames_atomic_.store(0, std::memory_order_release);
  clipped_atomic_.store(false, std::memory_order_release);
  dropped_atomic_.store(0U, std::memory_order_release);
  running_.store(true, std::memory_order_release);

  io_thread_ = std::thread(&OboeSonarLogger::RunIoLoop, this, config.anchors_fd, config.tx_meta_fd);

  // Start input before output and drain stale startup frames non-blockingly.
  res = input_stream_->requestStart();
  if (res == oboe::Result::OK) {
    res = output_stream_->requestStart();
  }
  if (res != oboe::Result::OK) {
    running_.store(false, std::memory_order_release);
    CloseStreamsLocked();
    if (io_thread_.joinable()) {
      io_thread_.join();
    }
    static_cast<void>(wav_writer_.Finish());
    negotiated_.last_error = std::string("Stream start failed: ") + oboe::convertToText(res);
    return false;
  }

  negotiated_.running = true;
  negotiated_.sample_rate_hz = output_stream_->getSampleRate();
  negotiated_.input_burst_frames = input_stream_->getFramesPerBurst();
  negotiated_.output_burst_frames = output_stream_->getFramesPerBurst();
  negotiated_.exclusive_input = input_stream_->getSharingMode() == oboe::SharingMode::Exclusive;
  negotiated_.exclusive_output = output_stream_->getSharingMode() == oboe::SharingMode::Exclusive;
  negotiated_.input_device_id = input_stream_->getDeviceId();
  negotiated_.output_device_id = output_stream_->getDeviceId();
  negotiated_.backend_name = BackendToString(output_stream_->getAudioApi());

  __android_log_print(ANDROID_LOG_INFO, kLogTag,  // @dista-non-rt
                      "Started full-duplex %d Hz %s inBurst=%d outBurst=%d",
                      negotiated_.sample_rate_hz, negotiated_.backend_name.c_str(),
                      negotiated_.input_burst_frames, negotiated_.output_burst_frames);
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
  CloseStreamsLocked();
  if (io_thread_.joinable()) {
    io_thread_.join();
  }
  if (wav_writer_.IsOpen()) {
    static_cast<void>(wav_writer_.Finish());
  }
  negotiated_.running = false;
  negotiated_.frames_captured = total_frames_atomic_.load(std::memory_order_acquire);
  negotiated_.dropped_samples = dropped_atomic_.load(std::memory_order_acquire);
  negotiated_.clipped = clipped_atomic_.load(std::memory_order_acquire);
  if (was_running) {
    __android_log_print(ANDROID_LOG_INFO, kLogTag,  // @dista-non-rt
                        "Stopped logger frames=%lld dropped=%llu clipped=%d",
                        static_cast<long long>(negotiated_.frames_captured),
                        static_cast<unsigned long long>(negotiated_.dropped_samples),
                        negotiated_.clipped ? 1 : 0);
  }
}

NegotiatedAudioInfo OboeSonarLogger::GetInfo() const {
  std::lock_guard<std::mutex> lock(control_mutex_);  // @dista-non-rt
  NegotiatedAudioInfo copy = negotiated_;
  copy.frames_captured = total_frames_atomic_.load(std::memory_order_acquire);
  copy.dropped_samples = dropped_atomic_.load(std::memory_order_acquire);
  copy.clipped = clipped_atomic_.load(std::memory_order_acquire);
  copy.running =
      running_.load(std::memory_order_acquire) && !stream_error_.load(std::memory_order_acquire);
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
    if (read_res && read_res.value() > 0) {
      frames_read = read_res.value();
    }
  }
  if (frames_read > 0) {
    const auto n_read = static_cast<std::size_t>(frames_read);
    const bool blk_clipped = clipping_detector_.ProcessBlock(rx_scratch_.data(), n_read);
    if (blk_clipped) {
      clipped_atomic_.store(true, std::memory_order_release);
    }
    if (rx_ring_) {
      static_cast<void>(rx_ring_->Push(rx_scratch_.data(), n_read));
      dropped_atomic_.store(rx_ring_->DroppedCount(), std::memory_order_release);
    }
    frames_captured_ += frames_read;
    total_frames_atomic_.store(frames_captured_, std::memory_order_release);
  }

  // 2. Record periodic CLOCK_BOOTTIME hardware anchor for offline cross-sensor sync.
  if (anchor_ring_ && (last_anchor_frame_ < 0 ||
                       (frames_captured_ - last_anchor_frame_) >= anchor_interval_frames_)) {
    AudioAnchor anchor{};
    anchor.frame_idx = frames_captured_;
    anchor.boottime_ns = NowBoottimeNs();
    if (input_stream_) {
      const auto ts = input_stream_->getTimestamp(CLOCK_BOOTTIME);
      if (ts) {
        anchor.boottime_ns = ts.value().timestamp;
      }
      const auto xr = input_stream_->getXRunCount();
      if (xr) {
        anchor.xruns_in = xr.value();
      }
    }
    if (output_stream_) {
      const auto xr = output_stream_->getXRunCount();
      if (xr) {
        anchor.xruns_out = xr.value();
      }
    }
    anchor.clipped = clipping_detector_.IsClipped() ? 1U : 0U;
    anchor.dropped_samples = dropped_atomic_.load(std::memory_order_relaxed);
    static_cast<void>(anchor_ring_->Push(&anchor, 1U));
    last_anchor_frame_ = frames_captured_;
  }

  // 3. Emit precomputed chirp/sweep waveform periodically without allocation.
  const std::size_t wave_len = tx_waveform_.size();
  for (std::size_t i = 0U; i < frames; ++i) {
    if (cycle_cursor_ == 0U && tx_ring_) {
      TxEvent ev{};
      ev.chirp_id = chirp_counter_++;
      ev.start_frame_idx = frames_captured_ + static_cast<std::int64_t>(i);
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
  // Zero any remaining frames if num_frames exceeded scratch bound (defensive).
  for (std::size_t i = frames; i < static_cast<std::size_t>(num_frames); ++i) {
    out[i] = 0.0F;
  }

  return oboe::DataCallbackResult::Continue;
}

void OboeSonarLogger::onErrorAfterClose(oboe::AudioStream* /*audio_stream*/, oboe::Result error) {
  stream_error_.store(true, std::memory_order_release);
  running_.store(false, std::memory_order_release);
  __android_log_print(ANDROID_LOG_WARN, kLogTag,  // @dista-non-rt
                      "Oboe stream error after close: %s", oboe::convertToText(error));
}

void OboeSonarLogger::RunIoLoop(int anchors_fd, int tx_meta_fd) noexcept {
  constexpr const char* kAnchorHeader =
      "frame_idx,t_boottime_ns,xruns_in,xruns_out,clipped,dropped_samples\n";
  constexpr const char* kTxHeader = "chirp_id,start_frame_idx,t_boottime_ns,mode\n";
  static_cast<void>(WriteAllFd(anchors_fd, kAnchorHeader, std::strlen(kAnchorHeader)));
  static_cast<void>(WriteAllFd(tx_meta_fd, kTxHeader, std::strlen(kTxHeader)));

  std::vector<float> pcm_chunk(kIoChunkSamples, 0.0F);
  std::array<AudioAnchor, 16> anchor_chunk{};
  std::array<TxEvent, 16> tx_chunk{};
  std::array<char, 160> line_buf{};

  auto drain_once = [&]() {
    bool did_work = false;
    if (rx_ring_) {
      const std::size_t n = rx_ring_->Pop(pcm_chunk.data(), pcm_chunk.size());
      if (n > 0U) {
        static_cast<void>(wav_writer_.WriteSamples(pcm_chunk.data(), n));
        did_work = true;
      }
    }
    if (anchor_ring_) {
      const std::size_t n = anchor_ring_->Pop(anchor_chunk.data(), anchor_chunk.size());
      for (std::size_t i = 0U; i < n; ++i) {
        const auto& a = anchor_chunk[i];
        const int len = std::snprintf(
            line_buf.data(), line_buf.size(), "%lld,%lld,%d,%d,%u,%llu\n",
            static_cast<long long>(a.frame_idx), static_cast<long long>(a.boottime_ns),
            static_cast<int>(a.xruns_in), static_cast<int>(a.xruns_out),
            static_cast<unsigned>(a.clipped), static_cast<unsigned long long>(a.dropped_samples));
        if (len > 0) {
          static_cast<void>(WriteAllFd(anchors_fd, line_buf.data(), static_cast<std::size_t>(len)));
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
        if (len > 0) {
          static_cast<void>(WriteAllFd(tx_meta_fd, line_buf.data(), static_cast<std::size_t>(len)));
        }
        did_work = true;
      }
    }
    return did_work;
  };

  while (running_.load(std::memory_order_acquire)) {
    if (!drain_once()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));  // @dista-non-rt
    }
  }
  // Final flush after RT stream has stopped.
  while (drain_once()) {
  }

  static_cast<void>(wav_writer_.Finish());
  CloseIfValid(anchors_fd);
  CloseIfValid(tx_meta_fd);
}

}  // namespace dista::android_audio
