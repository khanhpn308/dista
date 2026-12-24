#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "dista/rt/spsc_ring_buffer.hpp"
#include "dista/vio/vio_frontend.hpp"
#include "dista/vio/vio_types.hpp"

namespace dista::android_vio {

inline constexpr std::size_t kLumaRingSlots = 4U;
inline constexpr std::size_t kImuRingCapacity = 4096U;
inline constexpr std::size_t kOutputRingCapacity = 32U;
inline constexpr std::size_t kMaxImuSamplesPerStream = 1024U;
inline constexpr int kDefaultWidthPx = 640;
inline constexpr int kDefaultHeightPx = 480;

struct VioWorkerStatus {
  bool running = false;
  std::uint64_t frames_pushed = 0U;
  std::uint64_t frames_processed = 0U;
  std::uint64_t dropped_frames = 0U;
  std::uint64_t imu_pushed = 0U;
  std::uint64_t dropped_imu = 0U;
  std::uint64_t keyframes_emitted = 0U;
  std::uint64_t dropped_outputs = 0U;
  bool initialized = false;
  bool plane_switch_detected = false;
  std::string last_error;
};

// Overflow-safe copy from a strided Y-plane buffer (handles row_stride != width,
// pixel_stride != 1) into a tightly packed width*height uint8 destination.
[[nodiscard]] bool CopyStridedLumaSafe(const std::uint8_t* src, std::size_t capacity_bytes,
                                       int width, int height, int row_stride, int pixel_stride,
                                       std::uint8_t* dst, std::size_t dst_bytes) noexcept;

// Dedicated off-UI, off-RT worker thread driving dista::vio::VioFrontend.
// - Preallocated 4-slot drop-oldest luma ring buffer (zero per-frame heap allocation after Start).
// - Lock-free SpscRingBuffer for async IMU ingress (4096 slots) and keyframe output (32 slots).
// - Never called from Oboe onAudioReady.
class VioFrontendWorker {
 public:
  VioFrontendWorker();
  ~VioFrontendWorker();

  VioFrontendWorker(const VioFrontendWorker&) = delete;
  VioFrontendWorker& operator=(const VioFrontendWorker&) = delete;

  // Initializes buffers, validates config, and starts the worker thread. Idempotent if running.
  [[nodiscard]] bool Start(const dista::vio::VioFrontendConfig& cfg);

  // Stops the worker thread and joins it deterministically. Idempotent.
  void Stop();

  // Pushes a strided Y-plane luma frame into the 4-slot drop-oldest ring buffer.
  [[nodiscard]] bool PushLumaFrame(const std::uint8_t* data, std::size_t capacity_bytes, int width,
                                   int height, int row_stride, int pixel_stride,
                                   std::int64_t timestamp_ns);

  // Pushes a single IMU sample (0 = acc, 1 = gyro) into the 4096-slot SPSC ring.
  [[nodiscard]] bool PushImuSample(int sensor_type, std::int64_t timestamp_ns, double x, double y,
                                   double z);

  // Pops up to max_count keyframe outputs from the 32-slot SPSC output ring.
  std::size_t PopKeyframeOutputs(dista::vio::FrontendFrameOutput* out, std::size_t max_count);

  [[nodiscard]] VioWorkerStatus GetStatus() const;

 private:
  struct LumaSlot {
    std::vector<std::uint8_t> data;
    std::int64_t frame_id = 0;
    std::int64_t t_boottime_ns = 0;
  };

  void WorkerLoop();
  void DrainImuRing();
  void PruneImuBefore(std::int64_t min_t_ns);
  void SetLastError(const std::string& msg);

  std::mutex lifecycle_mutex_;
  std::thread worker_thread_;
  std::atomic<bool> running_{false};
  std::atomic<bool> stop_requested_{false};

  // Preallocated 4-slot drop-oldest luma ring (protected by luma_mutex_).
  std::mutex luma_mutex_;
  std::condition_variable luma_cv_;
  std::vector<LumaSlot> luma_slots_;
  std::size_t luma_head_ = 0U;
  std::size_t luma_count_ = 0U;
  int configured_width_ = 0;
  int configured_height_ = 0;
  std::int64_t next_frame_id_ = 1;
  bool has_last_frame_ts_ = false;
  std::int64_t last_frame_ts_ns_ = 0;

  // Worker-owned scratch buffers (allocated exclusively in Start()).
  std::vector<std::uint8_t> work_luma_;
  std::vector<dista::vio::RawImuSample> imu_drain_scratch_;
  std::vector<dista::vio::RawImuSample> gyro_buffer_;
  std::vector<dista::vio::RawImuSample> acc_buffer_;
  dista::vio::FrontendFrameOutput frame_out_{};
  dista::vio::VioFrontend frontend_{};

  // Per-sensor monotonic timestamps for IMU ingress.
  std::mutex imu_ts_mutex_;
  bool has_last_acc_ts_ = false;
  std::int64_t last_acc_ts_ns_ = 0;
  bool has_last_gyro_ts_ = false;
  std::int64_t last_gyro_ts_ns_ = 0;

  // Lock-free SPSC rings for IMU ingress and keyframe outputs.
  dista::rt::SpscRingBuffer<dista::vio::RawImuSample> imu_ring_;
  dista::rt::SpscRingBuffer<dista::vio::FrontendFrameOutput> output_ring_;

  // Thread-safe atomic telemetry counters.
  std::atomic<std::uint64_t> frames_pushed_{0U};
  std::atomic<std::uint64_t> frames_processed_{0U};
  std::atomic<std::uint64_t> dropped_frames_{0U};
  std::atomic<std::uint64_t> imu_pushed_{0U};
  std::atomic<std::uint64_t> keyframes_emitted_{0U};
  std::atomic<bool> initialized_{false};
  std::atomic<bool> plane_switch_detected_{false};

  mutable std::mutex error_mutex_;
  std::string last_error_;
};

}  // namespace dista::android_vio
