#include "dista/io/wav_writer.hpp"

#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

namespace dista::io {
namespace {

constexpr std::size_t kWavHeaderBytes = 44U;
constexpr std::uint16_t kAudioFormatIeeeFloat = 3U;
constexpr std::uint16_t kBitsPerSampleFloat32 = 32U;

void PutLe16(std::array<std::uint8_t, kWavHeaderBytes>& buf, std::size_t offset, std::uint16_t v) {
  const auto uv = static_cast<std::uint32_t>(v);
  buf.at(offset) = static_cast<std::uint8_t>(uv & 0xFFU);
  buf.at(offset + 1U) = static_cast<std::uint8_t>((uv >> 8U) & 0xFFU);
}

void PutLe32(std::array<std::uint8_t, kWavHeaderBytes>& buf, std::size_t offset, std::uint32_t v) {
  buf.at(offset) = static_cast<std::uint8_t>(v & 0xFFU);
  buf.at(offset + 1U) = static_cast<std::uint8_t>((v >> 8U) & 0xFFU);
  buf.at(offset + 2U) = static_cast<std::uint8_t>((v >> 16U) & 0xFFU);
  buf.at(offset + 3U) = static_cast<std::uint8_t>((v >> 24U) & 0xFFU);
}

}  // namespace

WavWriter::~WavWriter() noexcept {
  if (IsOpen()) {
    static_cast<void>(Finish());
  }
}

WavWriter::WavWriter(WavWriter&& other) noexcept
    : fd_(other.fd_),
      sample_rate_hz_(other.sample_rate_hz_),
      channels_(other.channels_),
      samples_written_(other.samples_written_),
      data_bytes_written_(other.data_bytes_written_) {
  other.fd_ = -1;
  other.samples_written_ = 0U;
  other.data_bytes_written_ = 0U;
}

WavWriter& WavWriter::operator=(WavWriter&& other) noexcept {
  if (this != &other) {
    if (IsOpen()) {
      static_cast<void>(Finish());
    }
    fd_ = other.fd_;
    sample_rate_hz_ = other.sample_rate_hz_;
    channels_ = other.channels_;
    samples_written_ = other.samples_written_;
    data_bytes_written_ = other.data_bytes_written_;
    other.fd_ = -1;
    other.samples_written_ = 0U;
    other.data_bytes_written_ = 0U;
  }
  return *this;
}

bool WavWriter::OpenOwnedFd(int owned_fd, int sample_rate_hz, int channels) noexcept {
  if (IsOpen()) {
    static_cast<void>(Finish());
  }
  if (owned_fd < 0 || sample_rate_hz <= 0 || channels <= 0 || channels > 8) {
    if (owned_fd >= 0) {
      ::close(owned_fd);
    }
    return false;
  }
  fd_ = owned_fd;
  sample_rate_hz_ = sample_rate_hz;
  channels_ = channels;
  samples_written_ = 0U;
  data_bytes_written_ = 0U;

  if (::lseek(fd_, 0, SEEK_SET) < 0 || !WriteHeader()) {
    CloseFd();
    return false;
  }
  return true;
}

bool WavWriter::WriteAll(const void* data, std::size_t bytes) noexcept {
  const auto* ptr = static_cast<const std::uint8_t*>(data);
  std::size_t remaining = bytes;
  while (remaining > 0U) {
    const ssize_t written = ::write(fd_, ptr, remaining);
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

bool WavWriter::WriteHeader() noexcept {
  const auto max_u32 = static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max());
  const std::uint64_t clamped_data =
      data_bytes_written_ > (max_u32 - 36U) ? (max_u32 - 36U) : data_bytes_written_;
  const auto data_size = static_cast<std::uint32_t>(clamped_data);
  const auto riff_size = static_cast<std::uint32_t>(clamped_data + 36U);
  const auto block_align = static_cast<std::uint16_t>(static_cast<std::uint32_t>(channels_) *
                                                      (kBitsPerSampleFloat32 / 8U));
  const auto byte_rate =
      static_cast<std::uint32_t>(sample_rate_hz_) * static_cast<std::uint32_t>(block_align);

  std::array<std::uint8_t, kWavHeaderBytes> header{};
  std::memcpy(header.data(), "RIFF", 4U);
  PutLe32(header, 4U, riff_size);
  std::memcpy(header.data() + 8U, "WAVEfmt ", 8U);
  PutLe32(header, 16U, 16U);  // PCM/IEEE-float fmt chunk size
  PutLe16(header, 20U, kAudioFormatIeeeFloat);
  PutLe16(header, 22U, static_cast<std::uint16_t>(channels_));
  PutLe32(header, 24U, static_cast<std::uint32_t>(sample_rate_hz_));
  PutLe32(header, 28U, byte_rate);
  PutLe16(header, 32U, block_align);
  PutLe16(header, 34U, kBitsPerSampleFloat32);
  std::memcpy(header.data() + 36U, "data", 4U);
  PutLe32(header, 40U, data_size);
  return WriteAll(header.data(), header.size());
}

bool WavWriter::WriteSamples(const float* samples, std::size_t sample_count) noexcept {
  if (!IsOpen() || (samples == nullptr && sample_count > 0U)) {
    return false;
  }
  if (sample_count == 0U) {
    return true;
  }
  const std::size_t bytes = sample_count * sizeof(float);
  if (!WriteAll(samples, bytes)) {
    return false;
  }
  samples_written_ += static_cast<std::uint64_t>(sample_count);
  data_bytes_written_ += static_cast<std::uint64_t>(bytes);
  return true;
}

bool WavWriter::Finish() noexcept {
  if (!IsOpen()) {
    return true;
  }
  const bool ok = (::lseek(fd_, 0, SEEK_SET) == 0) && WriteHeader();
  CloseFd();
  return ok;
}

void WavWriter::CloseFd() noexcept {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

}  // namespace dista::io
