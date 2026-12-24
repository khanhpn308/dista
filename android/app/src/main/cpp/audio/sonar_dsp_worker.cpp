#include "audio/sonar_dsp_worker.hpp"

#include <chrono>
#include <cmath>
#include <vector>

namespace dista::android_audio {

SonarDspWorker::~SonarDspWorker() {
  Stop();
}

bool SonarDspWorker::Start(const dista::dsp::SonarDspConfig& cfg) {
  Stop();
  if (!cfg.IsValid()) {
    return false;
  }

  processor_ = std::make_unique<dista::dsp::SonarStreamProcessor>(cfg);
  if (!processor_->IsInitialized()) {
    processor_.reset();
    return false;
  }
  input_ring_ = std::make_unique<dista::rt::SpscRingBuffer<float>>(kInputRingSamples);
  anchor_ring_ = std::make_unique<dista::rt::SpscRingBuffer<PcmTimestampAnchor>>(kAnchorRingItems);
  output_ring_ =
      std::make_unique<dista::rt::SpscRingBuffer<dista::dsp::SonarFrameOutput>>(kOutputRingItems);
  sample_rate_hz_ = static_cast<double>(cfg.chirp.sample_rate_hz);
  pushed_samples_ = 0U;
  popped_samples_ = 0U;
  last_anchor_ = PcmTimestampAnchor{};
  has_last_anchor_ = false;
  running_.store(true, std::memory_order_release);

  try {
    worker_thread_ = std::thread(&SonarDspWorker::RunLoop, this);
  } catch (...) {
    running_.store(false, std::memory_order_release);
    processor_.reset();
    input_ring_.reset();
    anchor_ring_.reset();
    output_ring_.reset();
    return false;
  }
  return true;
}

void SonarDspWorker::Stop() noexcept {
  running_.store(false, std::memory_order_release);
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

std::size_t SonarDspWorker::PushPcm(const float* samples, std::size_t count,
                                    std::int64_t chunk_end_boottime_ns) noexcept {
  if (!input_ring_ || !anchor_ring_ || samples == nullptr || count == 0U) {
    return 0U;
  }
  const std::size_t written = input_ring_->Push(samples, count);
  if (written > 0U) {
    pushed_samples_ += static_cast<std::uint64_t>(written);
    std::int64_t adjusted_ts = chunk_end_boottime_ns;
    if (written < count && sample_rate_hz_ > 0.0) {
      const auto trim_ns = static_cast<std::int64_t>(
          std::llround(static_cast<double>(count - written) * 1e9 / sample_rate_hz_));
      adjusted_ts = chunk_end_boottime_ns > trim_ns ? chunk_end_boottime_ns - trim_ns : 0;
    }
    const PcmTimestampAnchor anchor{pushed_samples_, adjusted_ts};
    static_cast<void>(anchor_ring_->Push(&anchor, 1U));
  }
  return written;
}

std::size_t SonarDspWorker::PopOutputs(dista::dsp::SonarFrameOutput* out,
                                       std::size_t max_count) noexcept {
  if (!output_ring_ || out == nullptr || max_count == 0U) {
    return 0U;
  }
  return output_ring_->Pop(out, max_count);
}

bool SonarDspWorker::IsRunning() const noexcept {
  return running_.load(std::memory_order_acquire);
}

std::uint64_t SonarDspWorker::DroppedInputSamples() const noexcept {
  return input_ring_ ? input_ring_->DroppedCount() : 0U;
}

std::uint64_t SonarDspWorker::DroppedOutputs() const noexcept {
  return output_ring_ ? output_ring_->DroppedCount() : 0U;
}

std::int64_t SonarDspWorker::ResolveChunkEndTimestamp(std::uint64_t chunk_end_idx) noexcept {
  PcmTimestampAnchor next{};
  while (anchor_ring_->Pop(&next, 1U) == 1U) {
    last_anchor_ = next;
    has_last_anchor_ = true;
    if (last_anchor_.sample_end_idx >= chunk_end_idx) {
      break;
    }
  }
  if (!has_last_anchor_) {
    return 0;
  }
  const double delta_samples =
      static_cast<double>(chunk_end_idx) - static_cast<double>(last_anchor_.sample_end_idx);
  const auto delta_ns =
      static_cast<std::int64_t>(std::llround(delta_samples * 1e9 / sample_rate_hz_));
  const std::int64_t resolved = last_anchor_.boottime_ns + delta_ns;
  return resolved > 0 ? resolved : 0;
}

void SonarDspWorker::RunLoop() noexcept {
  std::vector<float> chunk(kChunkSamples, 0.0F);
  auto process_once = [&]() noexcept -> bool {
    const std::size_t n = input_ring_->Pop(chunk.data(), chunk.size());
    if (n == 0U) {
      return false;
    }
    popped_samples_ += static_cast<std::uint64_t>(n);
    const std::int64_t ts_ns = ResolveChunkEndTimestamp(popped_samples_);
    static_cast<void>(processor_->PushPcmChunk(chunk.data(), n, ts_ns, *output_ring_));
    return true;
  };

  while (running_.load(std::memory_order_acquire)) {
    if (!process_once()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));  // @dista-non-rt
    }
  }
  // Drain any remaining buffered samples once before exiting.
  while (process_once()) {
  }
}

}  // namespace dista::android_audio
