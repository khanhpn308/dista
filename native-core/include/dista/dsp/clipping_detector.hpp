#pragma once

#include <cmath>
#include <cstddef>

namespace dista::dsp {

// @dista-rt-critical
// Detects ADC saturation against Proposal §1.2 threshold I_clip = I(max|y| < 0.95 * A_max).
class ClippingDetector {
 public:
  explicit ClippingDetector(float clip_threshold_ratio = 0.95F,
                            float full_scale_amplitude = 1.0F) noexcept
      : threshold_(clip_threshold_ratio * full_scale_amplitude) {}

  void Reset() noexcept {
    max_abs_ = 0.0F;
    clipped_ = false;
  }

  // Returns true if any sample in the block meets or exceeds the clipping threshold or is
  // non-finite.
  bool ProcessBlock(const float* samples, std::size_t count) noexcept;

  [[nodiscard]] bool IsClipped() const noexcept {
    return clipped_;
  }
  [[nodiscard]] float MaxAbsAmplitude() const noexcept {
    return max_abs_;
  }
  [[nodiscard]] float Threshold() const noexcept {
    return threshold_;
  }

 private:
  float threshold_;
  float max_abs_ = 0.0F;
  bool clipped_ = false;
};

}  // namespace dista::dsp
