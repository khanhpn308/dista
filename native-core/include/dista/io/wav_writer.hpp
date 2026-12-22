#pragma once

#include <cstddef>
#include <cstdint>

namespace dista::io {

// Non-Android, POSIX file-descriptor streaming writer for 48 kHz mono IEEE-754 float32 WAV files.
// On Android, JNI calls dup(pfd.fd) and hands ownership of the duplicated fd to OpenOwnedFd().
class WavWriter {
 public:
  WavWriter() noexcept = default;
  ~WavWriter() noexcept;

  WavWriter(const WavWriter&) = delete;
  WavWriter& operator=(const WavWriter&) = delete;
  WavWriter(WavWriter&& other) noexcept;
  WavWriter& operator=(WavWriter&& other) noexcept;

  // Takes ownership of an already-open seekable writable POSIX file descriptor.
  bool OpenOwnedFd(int owned_fd, int sample_rate_hz, int channels) noexcept;

  // Appends interleaved float32 samples. Returns false on write error or closed writer.
  bool WriteSamples(const float* samples, std::size_t sample_count) noexcept;

  // Patches RIFF/data chunk sizes at offset 0 and closes the fd. Safe to call repeatedly.
  bool Finish() noexcept;

  [[nodiscard]] bool IsOpen() const noexcept {
    return fd_ >= 0;
  }
  [[nodiscard]] std::uint64_t SamplesWritten() const noexcept {
    return samples_written_;
  }

 private:
  bool WriteAll(const void* data, std::size_t bytes) noexcept;
  bool WriteHeader() noexcept;
  void CloseFd() noexcept;

  int fd_ = -1;
  int sample_rate_hz_ = 48000;
  int channels_ = 1;
  std::uint64_t samples_written_ = 0U;
  std::uint64_t data_bytes_written_ = 0U;
};

}  // namespace dista::io
