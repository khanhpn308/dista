#include "vio/vio_frontend_worker.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace dista::android_vio {

namespace {

bool ValidateLumaInput(const std::uint8_t* src, std::size_t capacity_bytes, int width, int height,
                       int row_stride, int pixel_stride, std::size_t dst_bytes) noexcept {
  if (src == nullptr || width <= 0 || height <= 0 || row_stride <= 0 || pixel_stride <= 0) {
    return false;
  }
  const auto w = static_cast<std::size_t>(width);
  const auto h = static_cast<std::size_t>(height);
  const auto rs = static_cast<std::size_t>(row_stride);
  const auto ps = static_cast<std::size_t>(pixel_stride);
  constexpr std::size_t kMaxSize = std::numeric_limits<std::size_t>::max();

  if ((w - 1U) > kMaxSize / ps) {
    return false;
  }
  const std::size_t last_col_offset = (w - 1U) * ps;
  if (last_col_offset >= rs) {
    return false;
  }
  if (w > dst_bytes / h) {
    return false;
  }
  if ((h - 1U) > kMaxSize / rs) {
    return false;
  }
  const std::size_t last_row_offset = (h - 1U) * rs;
  if (last_row_offset > kMaxSize - last_col_offset) {
    return false;
  }
  return (last_row_offset + last_col_offset) < capacity_bytes;
}

void PackKeyframeOutput(const dista::vio::FrontendFrameOutput& src,
                        FixedKeyframeOutput* dst) noexcept {
  dst->frame_id = src.frame_id;
  dst->t_boottime_ns = src.t_boottime_ns;
  dst->is_keyframe = src.is_keyframe;
  dst->has_imu_preint = src.has_imu_preint;
  dst->imu_valid = src.imu_preint.imu_valid;
  dst->imu_num_steps = src.imu_preint.num_steps;
  dst->dt_ij_s = src.imu_preint.dt_ij_s;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      dst->delta_r[static_cast<std::size_t>(r * 3 + c)] = src.imu_preint.delta_r(r, c);
    }
    dst->delta_v_m_s[static_cast<std::size_t>(r)] = src.imu_preint.delta_v_m_s(r);
    dst->delta_p_m[static_cast<std::size_t>(r)] = src.imu_preint.delta_p_m(r);
    dst->bg_bar_rad_s[static_cast<std::size_t>(r)] = src.imu_preint.bg_bar_rad_s(r);
    dst->ba_bar_m_s2[static_cast<std::size_t>(r)] = src.imu_preint.ba_bar_m_s2(r);
  }
  for (int r = 0; r < 15; ++r) {
    for (int c = 0; c < 15; ++c) {
      dst->covariance_15x15[static_cast<std::size_t>(r * 15 + c)] =
          src.imu_preint.covariance_15x15(r, c);
    }
  }
  dst->has_flow = src.has_flow;
  dst->expansion_rate_s_inv = src.flow.expansion_rate_s_inv;
  dst->z_dot_over_z_s_inv = src.flow.z_dot_over_z_s_inv;
  dst->median_derotated_parallax_px = src.median_derotated_parallax_px;
  dst->inlier_ratio_ransac = src.inlier_ratio_ransac;
  dst->inlier_ratio_model = src.inlier_ratio_model;
  dst->plane_switch_fail_count = src.plane_switch_fail_count;
  dst->plane_switch_detected = src.plane_switch_detected;
  dst->num_valid_tracks = src.num_valid_tracks;

  const std::size_t count = std::min(src.visual_factors.size(), kMaxOutputFeatures);
  dst->visual_factor_count = count;
  for (std::size_t i = 0U; i < count; ++i) {
    const auto& vf = src.visual_factors[i];
    auto& out_vf = dst->visual_factors[i];
    out_vf.track_id = vf.track_id;
    out_vf.u_bar_i = {vf.u_bar_i.x(), vf.u_bar_i.y()};
    out_vf.u_bar_j = {vf.u_bar_j.x(), vf.u_bar_j.y()};
    out_vf.lambda_min = vf.lambda_min;
    out_vf.covariance_2x2 = {vf.covariance_2x2(0, 0), vf.covariance_2x2(0, 1),
                             vf.covariance_2x2(1, 0), vf.covariance_2x2(1, 1)};
  }
}

}  // namespace

bool CopyStridedLumaSafe(const std::uint8_t* src, std::size_t capacity_bytes, int width, int height,
                         int row_stride, int pixel_stride, std::uint8_t* dst,
                         std::size_t dst_bytes) noexcept {
  if (dst == nullptr ||
      !ValidateLumaInput(src, capacity_bytes, width, height, row_stride, pixel_stride, dst_bytes)) {
    return false;
  }
  const auto w = static_cast<std::size_t>(width);
  const auto h = static_cast<std::size_t>(height);
  const auto rs = static_cast<std::size_t>(row_stride);
  const auto ps = static_cast<std::size_t>(pixel_stride);

  for (std::size_t r = 0U; r < h; ++r) {
    const std::uint8_t* src_row = src + r * rs;
    std::uint8_t* dst_row = dst + r * w;
    if (ps == 1U) {
      std::memcpy(dst_row, src_row, w);
    } else {
      for (std::size_t c = 0U; c < w; ++c) {
        dst_row[c] = src_row[c * ps];
      }
    }
  }
  return true;
}

VioFrontendWorker::VioFrontendWorker()
    : imu_ring_(kImuRingCapacity), output_ring_(kOutputRingCapacity) {}

VioFrontendWorker::~VioFrontendWorker() {
  Stop();
}

bool VioFrontendWorker::Start(const dista::vio::VioFrontendConfig& cfg) {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (running_.load(std::memory_order_acquire)) {
    return true;
  }
  if (!cfg.IsValid()) {
    SetLastError("invalid_vio_config");
    return false;
  }

  const int width = cfg.camera.output_width_px;
  const int height = cfg.camera.output_height_px;
  const std::size_t frame_bytes =
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height);

  if (!frontend_.Init(cfg, 0U, kMaxImuSamplesPerStream)) {
    SetLastError("frontend_init_failed");
    return false;
  }

  {
    std::lock_guard<std::mutex> luma_lock(luma_mutex_);
    luma_slots_.resize(kLumaRingSlots);
    for (auto& slot : luma_slots_) {
      slot.data.assign(frame_bytes, 0U);
      slot.frame_id = 0;
      slot.t_boottime_ns = 0;
    }
    luma_head_ = 0U;
    luma_count_ = 0U;
    configured_width_ = width;
    configured_height_ = height;
    next_frame_id_ = 1;
    has_last_frame_ts_ = false;
    last_frame_ts_ns_ = 0;
  }

  {
    std::lock_guard<std::mutex> ts_lock(imu_ts_mutex_);
    has_last_acc_ts_ = false;
    last_acc_ts_ns_ = 0;
    has_last_gyro_ts_ = false;
    last_gyro_ts_ns_ = 0;
  }

  work_luma_.assign(frame_bytes, 0U);
  imu_drain_scratch_.resize(kImuRingCapacity);
  gyro_buffer_.clear();
  gyro_buffer_.reserve(kMaxImuSamplesPerStream);
  acc_buffer_.clear();
  acc_buffer_.reserve(kMaxImuSamplesPerStream);
  frame_out_ = dista::vio::FrontendFrameOutput{};
  frame_out_.Reserve(static_cast<std::size_t>(cfg.klt.max_features));

  imu_ring_.Reset();
  output_ring_.Reset();

  frames_pushed_.store(0U, std::memory_order_relaxed);
  frames_processed_.store(0U, std::memory_order_relaxed);
  dropped_frames_.store(0U, std::memory_order_relaxed);
  imu_pushed_.store(0U, std::memory_order_relaxed);
  keyframes_emitted_.store(0U, std::memory_order_relaxed);
  initialized_.store(frontend_.IsInitialized(), std::memory_order_relaxed);
  plane_switch_detected_.store(false, std::memory_order_relaxed);
  SetLastError("");

  stop_requested_.store(false, std::memory_order_release);
  running_.store(true, std::memory_order_release);
  worker_thread_ = std::thread(&VioFrontendWorker::WorkerLoop, this);
  return true;
}

void VioFrontendWorker::Stop() {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (!running_.load(std::memory_order_acquire) && !worker_thread_.joinable()) {
    return;
  }
  stop_requested_.store(true, std::memory_order_release);
  luma_cv_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  running_.store(false, std::memory_order_release);
}

bool VioFrontendWorker::PushLumaFrame(const std::uint8_t* data, std::size_t capacity_bytes,
                                      int width, int height, int row_stride, int pixel_stride,
                                      std::int64_t timestamp_ns) {
  if (!running_.load(std::memory_order_acquire) || data == nullptr || timestamp_ns < 0) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(luma_mutex_);
    if (width != configured_width_ || height != configured_height_) {
      SetLastError("luma_dimension_mismatch");
      return false;
    }
    if (has_last_frame_ts_ && timestamp_ns <= last_frame_ts_ns_) {
      SetLastError("non_monotonic_frame_timestamp");
      return false;
    }
    if (luma_slots_.empty() || !ValidateLumaInput(data, capacity_bytes, width, height, row_stride,
                                                  pixel_stride, luma_slots_[0].data.size())) {
      SetLastError("invalid_luma_buffer_bounds");
      return false;
    }

    std::size_t write_idx = 0U;
    if (luma_count_ == kLumaRingSlots) {
      // Drop oldest slot under load.
      write_idx = luma_head_;
      luma_head_ = (luma_head_ + 1U) % kLumaRingSlots;
      dropped_frames_.fetch_add(1U, std::memory_order_relaxed);
    } else {
      write_idx = (luma_head_ + luma_count_) % kLumaRingSlots;
      ++luma_count_;
    }

    LumaSlot& slot = luma_slots_[write_idx];
    (void)CopyStridedLumaSafe(data, capacity_bytes, width, height, row_stride, pixel_stride,
                              slot.data.data(), slot.data.size());

    slot.frame_id = next_frame_id_++;
    slot.t_boottime_ns = timestamp_ns;
    has_last_frame_ts_ = true;
    last_frame_ts_ns_ = timestamp_ns;
  }

  frames_pushed_.fetch_add(1U, std::memory_order_relaxed);
  luma_cv_.notify_one();
  return true;
}

bool VioFrontendWorker::PushImuSample(int sensor_type, std::int64_t timestamp_ns, double x,
                                      double y, double z) {
  if (!running_.load(std::memory_order_acquire) || timestamp_ns < 0) {
    return false;
  }
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    SetLastError("non_finite_imu_sample");
    return false;
  }
  if (sensor_type != 0 && sensor_type != 1) {
    SetLastError("invalid_imu_sensor_type");
    return false;
  }

  dista::vio::RawImuSample sample{};
  sample.t_ns = timestamp_ns;
  sample.sensor_type =
      sensor_type == 0 ? dista::vio::ImuSensorType::kAcc : dista::vio::ImuSensorType::kGyro;
  sample.xyz = Eigen::Vector3d(x, y, z);

  std::size_t pushed = 0U;
  {
    // Hold imu_ts_mutex_ across Push so concurrent producers uphold SPSC single-producer order.
    std::lock_guard<std::mutex> lock(imu_ts_mutex_);
    if (sensor_type == 0) {
      if (has_last_acc_ts_ && timestamp_ns <= last_acc_ts_ns_) {
        SetLastError("non_monotonic_acc_timestamp");
        return false;
      }
      has_last_acc_ts_ = true;
      last_acc_ts_ns_ = timestamp_ns;
    } else {
      if (has_last_gyro_ts_ && timestamp_ns <= last_gyro_ts_ns_) {
        SetLastError("non_monotonic_gyro_timestamp");
        return false;
      }
      has_last_gyro_ts_ = true;
      last_gyro_ts_ns_ = timestamp_ns;
    }
    pushed = imu_ring_.Push(&sample, 1U);
  }
  if (pushed == 1U) {
    imu_pushed_.fetch_add(1U, std::memory_order_relaxed);
    return true;
  }
  return false;
}

std::size_t VioFrontendWorker::PopKeyframeOutputs(FixedKeyframeOutput* out, std::size_t max_count) {
  return output_ring_.Pop(out, max_count);
}

VioWorkerStatus VioFrontendWorker::GetStatus() const {
  VioWorkerStatus status;
  status.running = running_.load(std::memory_order_acquire);
  status.frames_pushed = frames_pushed_.load(std::memory_order_relaxed);
  status.frames_processed = frames_processed_.load(std::memory_order_relaxed);
  status.dropped_frames = dropped_frames_.load(std::memory_order_relaxed);
  status.imu_pushed = imu_pushed_.load(std::memory_order_relaxed);
  status.dropped_imu = imu_ring_.DroppedCount();
  status.keyframes_emitted = keyframes_emitted_.load(std::memory_order_relaxed);
  status.dropped_outputs = output_ring_.DroppedCount();
  status.initialized = initialized_.load(std::memory_order_relaxed);
  status.plane_switch_detected = plane_switch_detected_.load(std::memory_order_relaxed);
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    status.last_error = last_error_;
  }
  return status;
}

void VioFrontendWorker::DrainImuRing() {
  const std::size_t popped = imu_ring_.Pop(imu_drain_scratch_.data(), imu_drain_scratch_.size());
  for (std::size_t i = 0U; i < popped; ++i) {
    const auto& s = imu_drain_scratch_[i];
    auto& target = (s.sensor_type == dista::vio::ImuSensorType::kAcc) ? acc_buffer_ : gyro_buffer_;
    if (target.size() == kMaxImuSamplesPerStream) {
      target.erase(target.begin());
    }
    target.push_back(s);
  }
}

void VioFrontendWorker::PruneImuBefore(std::int64_t min_t_ns) {
  auto prune_stream = [min_t_ns](std::vector<dista::vio::RawImuSample>& buf) {
    const auto it = std::lower_bound(
        buf.begin(), buf.end(), min_t_ns,
        [](const dista::vio::RawImuSample& s, std::int64_t t) { return s.t_ns < t; });
    if (it == buf.end()) {
      // Keep the latest sample when all buffered samples predate min_t_ns.
      if (buf.size() > 1U) {
        buf.erase(buf.begin(), buf.end() - 1);
      }
    } else if (it != buf.begin()) {
      // Keep one sample just before min_t_ns for boundary interpolation.
      buf.erase(buf.begin(), it - 1);
    }
  };
  prune_stream(gyro_buffer_);
  prune_stream(acc_buffer_);
}

void VioFrontendWorker::WorkerLoop() {
  const Eigen::Vector3d zero_bias = Eigen::Vector3d::Zero();

  while (true) {
    std::int64_t frame_id = 0;
    std::int64_t t_boottime_ns = 0;

    {
      std::unique_lock<std::mutex> lock(luma_mutex_);
      luma_cv_.wait(lock, [this]() {
        return luma_count_ > 0U || stop_requested_.load(std::memory_order_acquire);
      });
      if (luma_count_ == 0U && stop_requested_.load(std::memory_order_acquire)) {
        break;
      }
      LumaSlot& slot = luma_slots_[luma_head_];
      std::memcpy(work_luma_.data(), slot.data.data(), work_luma_.size());
      frame_id = slot.frame_id;
      t_boottime_ns = slot.t_boottime_ns;
      luma_head_ = (luma_head_ + 1U) % kLumaRingSlots;
      --luma_count_;
    }

    DrainImuRing();

    const bool ok = frontend_.ProcessFrame(frame_id, t_boottime_ns, work_luma_.data(), gyro_buffer_,
                                           acc_buffer_, zero_bias, zero_bias, nullptr, nullptr,
                                           nullptr, &frame_out_);
    if (!ok) {
      SetLastError("process_frame_failed");
      continue;
    }

    frames_processed_.fetch_add(1U, std::memory_order_relaxed);
    if (frame_out_.plane_switch_detected) {
      plane_switch_detected_.store(true, std::memory_order_relaxed);
    }
    if (frame_out_.is_keyframe) {
      keyframes_emitted_.fetch_add(1U, std::memory_order_relaxed);
      PackKeyframeOutput(frame_out_, &fixed_keyframe_out_);
      (void)output_ring_.Push(&fixed_keyframe_out_, 1U);
    }
    const std::int64_t kf_t_ns = frontend_.KeyframeTimestampNs();
    if (kf_t_ns > 0) {
      PruneImuBefore(kf_t_ns);
    }
  }
}

void VioFrontendWorker::SetLastError(const std::string& msg) {
  std::lock_guard<std::mutex> lock(error_mutex_);
  last_error_ = msg;
}

}  // namespace dista::android_vio
