#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace dista::rt {

// @dista-rt-critical
// Bounded lock-free single-producer single-consumer (SPSC) ring buffer for RT audio transport.
// Producer (Oboe onAudioReady) calls Push() without blocking or allocating.
// Consumer (C++ background I/O or DSP worker) calls Pop() on a separate thread.
template <typename T>
class SpscRingBuffer {
 public:
  // Allocates capacity_pow2 slots (must be a power of 2 and >= 2).
  // @dista-non-rt: allocate exclusively during initialization before starting the RT stream.
  explicit SpscRingBuffer(std::size_t capacity_pow2)
      : buffer_(ValidateCapacity(capacity_pow2)), mask_(buffer_.size() - 1U) {}

  void Reset() noexcept {
    read_idx_.store(0U, std::memory_order_relaxed);
    write_idx_.store(0U, std::memory_order_relaxed);
    dropped_count_.store(0U, std::memory_order_relaxed);
  }

  // Copies up to `count` items from `data`. Returns number of items actually written.
  // Any items that do not fit are dropped and counted in DroppedCount().
  std::size_t Push(const T* data, std::size_t count) noexcept {
    if (data == nullptr || count == 0U) {
      return 0U;
    }
    const std::size_t w = write_idx_.load(std::memory_order_relaxed);
    const std::size_t r = read_idx_.load(std::memory_order_acquire);
    const std::size_t available = buffer_.size() - 1U - (w - r);
    const std::size_t to_write = count < available ? count : available;

    for (std::size_t i = 0U; i < to_write; ++i) {
      buffer_[(w + i) & mask_] = data[i];
    }
    if (to_write < count) {
      dropped_count_.fetch_add(static_cast<std::uint64_t>(count - to_write),
                               std::memory_order_relaxed);
    }
    write_idx_.store(w + to_write, std::memory_order_release);
    return to_write;
  }

  // Pops up to `max_count` items into `out`. Returns number of items actually read.
  std::size_t Pop(T* out, std::size_t max_count) noexcept {
    if (out == nullptr || max_count == 0U) {
      return 0U;
    }
    const std::size_t r = read_idx_.load(std::memory_order_relaxed);
    const std::size_t w = write_idx_.load(std::memory_order_acquire);
    const std::size_t available = w - r;
    const std::size_t to_read = max_count < available ? max_count : available;

    for (std::size_t i = 0U; i < to_read; ++i) {
      out[i] = buffer_[(r + i) & mask_];
    }
    read_idx_.store(r + to_read, std::memory_order_release);
    return to_read;
  }

  // Producer-safe free slot estimate (accurate when called from the single producer thread).
  [[nodiscard]] std::size_t AvailableWrite() const noexcept {
    const std::size_t w = write_idx_.load(std::memory_order_relaxed);
    const std::size_t r = read_idx_.load(std::memory_order_acquire);
    return buffer_.size() - 1U - (w - r);
  }

  [[nodiscard]] std::size_t Capacity() const noexcept {
    return buffer_.size() - 1U;
  }
  [[nodiscard]] std::uint64_t DroppedCount() const noexcept {
    return dropped_count_.load(std::memory_order_relaxed);
  }

 private:
  static std::size_t ValidateCapacity(std::size_t cap) {
    constexpr std::size_t kMaxPow2 =
        (std::size_t{1} << (std::numeric_limits<std::size_t>::digits - 1));
    if (cap > kMaxPow2) {
      throw std::invalid_argument("SpscRingBuffer capacity exceeds max power of two");
    }
    std::size_t value = cap < 2U ? 2U : 1U;
    while (value < cap) {
      value <<= 1U;
    }
    return value;
  }

  std::vector<T> buffer_;
  std::size_t mask_;
  alignas(64) std::atomic<std::size_t> write_idx_{0U};
  alignas(64) std::atomic<std::size_t> read_idx_{0U};
  alignas(64) std::atomic<std::uint64_t> dropped_count_{0U};
};

}  // namespace dista::rt
