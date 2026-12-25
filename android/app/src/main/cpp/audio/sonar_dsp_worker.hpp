#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <thread>

#include "dista/dsp/sonar_dsp.hpp"
#include "dista/rt/spsc_ring_buffer.hpp"

namespace dista::android_audio {

struct PcmTimestampAnchor {
  std::uint64_t sample_end_idx = 0U;
  std::int64_t boottime_ns = 0;
};

// Dedicated off-RT DSP worker thread running Module A SonarStreamProcessor (PFFFT NEON on arm64).
// Thread-safety contract:
// - Start()/Stop() MUST be serialized by the owner and MUST NOT run concurrently with PushPcm(),
//   PopOutputs(), or Dropped*().
// - While running: a single producer thread calls PushPcm(), and a single consumer thread calls
//   PopOutputs().
class SonarDspWorker {
 public:
  SonarDspWorker() noexcept = default;
  ~SonarDspWorker();

  SonarDspWorker(const SonarDspWorker&) = delete;             // @dista-non-rt
  SonarDspWorker& operator=(const SonarDspWorker&) = delete;  // @dista-non-rt

  bool Start(const dista::dsp::SonarDspConfig& cfg);  // @dista-non-rt
  void Stop() noexcept;                               // @dista-non-rt

  // Lock-free PCM ingress paired with its sample-aligned CLOCK_BOOTTIME timestamp.
  // Never called from Oboe onAudioReady callback.
  std::size_t PushPcm(const float* samples, std::size_t count,
                      std::int64_t chunk_end_boottime_ns) noexcept;

  // Lock-free candidate output egress for Module C consumption.
  std::size_t PopOutputs(dista::dsp::SonarFrameOutput* out, std::size_t max_count) noexcept;

  [[nodiscard]] bool IsRunning() const noexcept;
  [[nodiscard]] std::uint64_t DroppedInputSamples() const noexcept;
  [[nodiscard]] std::uint64_t DroppedOutputs() const noexcept;

 private:
  void RunLoop() noexcept;
  std::int64_t ResolveChunkEndTimestamp(std::uint64_t chunk_end_idx) noexcept;

  static constexpr std::size_t kInputRingSamples = 65536U;  // ~1.36 s @ 48 kHz mono float32
  static constexpr std::size_t kAnchorRingItems = 1024U;
  static constexpr std::size_t kOutputRingItems = 64U;  // ~10.2 s @ 6.25 Hz
  static constexpr std::size_t kChunkSamples = 1024U;

  std::unique_ptr<dista::dsp::SonarStreamProcessor> processor_;
  std::unique_ptr<dista::rt::SpscRingBuffer<float>> input_ring_;
  std::unique_ptr<dista::rt::SpscRingBuffer<PcmTimestampAnchor>> anchor_ring_;
  std::unique_ptr<dista::rt::SpscRingBuffer<dista::dsp::SonarFrameOutput>> output_ring_;
  double sample_rate_hz_ = 48000.0;
  std::uint64_t pushed_samples_ = 0U;
  std::uint64_t popped_samples_ = 0U;
  PcmTimestampAnchor last_anchor_{};
  bool has_last_anchor_ = false;
  std::atomic<bool> running_{false};
  std::thread worker_thread_;  // @dista-non-rt
};

}  // namespace dista::android_audio
