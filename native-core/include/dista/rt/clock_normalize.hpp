#pragma once

#include <cstdint>
#include <limits>

namespace dista::rt {

struct NormalizedTimestamp {
  std::int64_t boottime_ns = 0;
  const char* ts_source = "clock_gettime_fallback";
  bool used_hw_ts = false;
};

namespace detail {

[[nodiscard]] inline std::uint64_t AbsDiffInt64(std::int64_t a, std::int64_t b) noexcept {
  return (a >= b) ? (static_cast<std::uint64_t>(a) - static_cast<std::uint64_t>(b))
                  : (static_cast<std::uint64_t>(b) - static_cast<std::uint64_t>(a));
}

}  // namespace detail

// Normalizes a hardware audio timestamp requested with CLOCK_BOOTTIME into the canonical
// CLOCK_BOOTTIME domain (ADR-001). Some Android 11/12 HALs ignore CLOCK_BOOTTIME and return
// CLOCK_MONOTONIC (missing deep-sleep offset); this detects and converts that mismatch cleanly.
// Callers MUST sample raw_hw_ts_ns BEFORE now_boottime_ns / now_monotonic_ns so genuine
// capture timestamps do not legitimately exceed now_monotonic_ns by thread preemption delay.
[[nodiscard]] inline NormalizedTimestamp NormalizeHwTimestampToBoottime(
    std::int64_t raw_hw_ts_ns, std::int64_t now_boottime_ns, std::int64_t now_monotonic_ns,
    std::int64_t tolerance_ns = 5000000000LL) noexcept {
  constexpr std::int64_t kMinDeepSleepGapNs = 500000000LL;  // 500 ms (above audio buffer latency)
  constexpr std::int64_t kMaxFutureJitterNs = 20000000LL;   // 20 ms clock-read slack
  if (raw_hw_ts_ns <= 0 || now_boottime_ns <= 0 || now_monotonic_ns <= 0 || tolerance_ns <= 0) {
    return NormalizedTimestamp{now_boottime_ns, "clock_gettime_fallback", false};
  }

  const std::uint64_t tol = static_cast<std::uint64_t>(tolerance_ns);
  const std::uint64_t err_boot = detail::AbsDiffInt64(raw_hw_ts_ns, now_boottime_ns);
  const std::uint64_t err_mono = detail::AbsDiffInt64(raw_hw_ts_ns, now_monotonic_ns);

  if (now_boottime_ns > now_monotonic_ns) {
    const std::uint64_t offset_u =
        static_cast<std::uint64_t>(now_boottime_ns) - static_cast<std::uint64_t>(now_monotonic_ns);
    const bool not_far_future_mono =
        raw_hw_ts_ns <= now_monotonic_ns || detail::AbsDiffInt64(raw_hw_ts_ns, now_monotonic_ns) <=
                                                static_cast<std::uint64_t>(kMaxFutureJitterNs);
    if (offset_u > static_cast<std::uint64_t>(kMinDeepSleepGapNs) && not_far_future_mono &&
        err_mono < err_boot && err_mono <= tol) {
      const std::uint64_t raw_u = static_cast<std::uint64_t>(raw_hw_ts_ns);
      const std::uint64_t max_i64 =
          static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
      if (offset_u <= max_i64 - raw_u) {
        return NormalizedTimestamp{static_cast<std::int64_t>(raw_u + offset_u),
                                   "hw_ts_monotonic_converted", true};
      }
      return NormalizedTimestamp{now_boottime_ns, "clock_gettime_fallback", false};
    }
  }

  if (err_boot <= tol) {
    return NormalizedTimestamp{raw_hw_ts_ns, "hw_ts_boottime", true};
  }
  return NormalizedTimestamp{now_boottime_ns, "clock_gettime_fallback", false};
}

}  // namespace dista::rt
