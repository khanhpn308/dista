#include "dista/dsp/clipping_detector.hpp"

#include <cmath>
#include <cstddef>

namespace dista::dsp {

// @dista-rt-critical
bool ClippingDetector::ProcessBlock(const float* samples, std::size_t count) noexcept {
  if (samples == nullptr || count == 0U) {
    return false;
  }
  bool block_clipped = false;
  float local_max = max_abs_;
  for (std::size_t i = 0U; i < count; ++i) {
    const float v = samples[i];
    if (!std::isfinite(v)) {
      block_clipped = true;
      continue;
    }
    const float mag = std::fabs(v);
    if (mag > local_max) {
      local_max = mag;
    }
    if (mag >= threshold_) {
      block_clipped = true;
    }
  }
  max_abs_ = local_max;
  if (block_clipped) {
    clipped_ = true;
  }
  return block_clipped;
}

}  // namespace dista::dsp
