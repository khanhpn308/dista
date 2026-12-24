#include "audio/sonar_dsp_worker.hpp"

#include <chrono>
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
  output_ring_ =
      std::make_unique<dista::rt::SpscRingBuffer<dista::dsp::SonarFrameOutput>>(kOutputRingItems);
  latest_boottime_ns_.store(0, std::memory_order_release);
  running_.store(true, std::memory_order_release);

  try {
    worker_thread_ = std::thread(&SonarDspWorker::RunLoop, this);
  } catch (...) {
    running_.store(false, std::memory_order_release);
    processor_.reset();
    input_ring_.reset();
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
                                    std::int64_t boottime_ns) noexcept {
  if (!input_ring_ || samples == nullptr || count == 0U) {
    return 0U;
  }
  latest_boottime_ns_.store(boottime_ns, std::memory_order_release);
  return input_ring_->Push(samples, count);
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

void SonarDspWorker::RunLoop() noexcept {
  std::vector<float> chunk(kChunkSamples, 0.0F);
  while (running_.load(std::memory_order_acquire)) {
    const std::size_t n = input_ring_->Pop(chunk.data(), chunk.size());
    if (n > 0U) {
      const std::int64_t ts_ns = latest_boottime_ns_.load(std::memory_order_acquire);
      static_cast<void>(processor_->PushPcmChunk(chunk.data(), n, ts_ns, *output_ring_));
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));  // @dista-non-rt
    }
  }
  // Drain any remaining buffered samples once before exiting.
  while (true) {
    const std::size_t n = input_ring_->Pop(chunk.data(), chunk.size());
    if (n == 0U) {
      break;
    }
    const std::int64_t ts_ns = latest_boottime_ns_.load(std::memory_order_acquire);
    static_cast<void>(processor_->PushPcmChunk(chunk.data(), n, ts_ns, *output_ring_));
  }
}

}  // namespace dista::android_audio
