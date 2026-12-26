#include "dista/measurement/session_measurement.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "dista/swf/swf_backend.hpp"
#include "dista/swf/swf_factors.hpp"
#include "dista/vio/camera_model.hpp"
#include "dista/vio/so3.hpp"
#include "dista/vio/vio_frontend.hpp"

namespace dista::measurement {
namespace {

constexpr std::int64_t kNsPerSec = 1000000000LL;
constexpr std::int64_t kStaticWindowNs = 600000000LL;
constexpr int kMaxSeconds = 15;
constexpr std::size_t kMaxFrames = 600U;
constexpr std::size_t kMaxImu = 30000U;
constexpr double kMinBootstrapSigmaM = 0.02;  // Module C reference bootstrap floor.

struct Frame {
  std::int64_t id = 0;
  std::int64_t time_ns = 0;
};

struct Anchor {
  std::int64_t sample = 0;
  std::int64_t time_ns = 0;
};

using Line = std::array<char, 256>;
using Clock = std::chrono::steady_clock;

constexpr double kUnavailable = std::numeric_limits<double>::quiet_NaN();

struct TraceRow {
  const char* event;
  std::int64_t frame = 0;
  std::int64_t time_ns = 0;
  std::int64_t packet_ns = 0;
  int candidate = -1;
  double tau_s = kUnavailable;
  double psr = kUnavailable;
  double candidate_m = kUnavailable;
  double dp_up = kUnavailable;
  double dp_down = kUnavailable;
  double lag_up = kUnavailable;
  double lag_down = kUnavailable;
  double distance_m = kUnavailable;
  double sigma_m = kUnavailable;
  int accepted = -1;
  int valid = -1;
  double elapsed_ms = kUnavailable;
  int status = -1;
};

double ElapsedMs(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

class Trace {
 public:
  Trace(std::FILE* file, const Result& result) : file_(file), result_(result) {
    if (file_) {
      static_cast<void>(
          std::fputs("event,frame_id,time_ns,packet_ns,candidate_index,tau_s,psr,candidate_m,"
                     "dp_up_sample,dp_down_sample,lag_up_samples,lag_down_samples,distance_m,"
                     "sigma_m,accepted,valid,elapsed_ms,status\n",
                     file_));
    }
  }

  ~Trace() {
    TraceRow row{"summary"};
    row.distance_m = result_.distance_m;
    row.sigma_m = result_.sigma_m;
    row.valid = result_.status == Status::kOk ? 1 : 0;
    row.status = static_cast<int>(result_.status);
    row.elapsed_ms = ElapsedMs(start_);
    Write(row);
  }

  void Write(const TraceRow& row) const {
    if (file_) {
      static_cast<void>(std::fprintf(
          file_,
          "%s,%lld,%lld,%lld,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,"
          "%.12g,%d,%d,%.6f,%d\n",
          row.event, static_cast<long long>(row.frame), static_cast<long long>(row.time_ns),
          static_cast<long long>(row.packet_ns), row.candidate, row.tau_s, row.psr, row.candidate_m,
          row.dp_up, row.dp_down, row.lag_up, row.lag_down, row.distance_m, row.sigma_m,
          row.accepted, row.valid, row.elapsed_ms, row.status));
    }
  }

  void Timing(const char* event, Clock::time_point start, std::int64_t frame = 0) const {
    TraceRow row{event};
    row.frame = frame;
    row.elapsed_ms = ElapsedMs(start);
    Write(row);
  }

 private:
  std::FILE* file_;
  const Result& result_;
  Clock::time_point start_ = Clock::now();
};

void TraceSonar(const Trace& trace, const std::vector<dsp::SonarFrameOutput>& sonar) {
  for (const auto& frame : sonar) {
    TraceRow row{"sonar_frame"};
    row.packet_ns = frame.timestamp_boottime_ns;
    row.dp_up = frame.has_dp_up ? frame.dp_up.sub_sample_idx : kUnavailable;
    row.dp_down = frame.has_dp_down ? frame.dp_down.sub_sample_idx : kUnavailable;
    row.valid = frame.is_unclipped ? 1 : 0;
    trace.Write(row);
    row.event = "sonar_candidate";
    const auto count = std::min(frame.num_candidates, frame.candidates.size());
    for (std::size_t i = 0; i < count; ++i) {
      const auto& candidate = frame.candidates[i];
      row.candidate = static_cast<int>(i);
      row.tau_s = candidate.tau_echo_s;
      row.psr = candidate.psr;
      row.candidate_m = candidate.distance_m;
      row.lag_up = candidate.lag_up_samples;
      row.lag_down = candidate.lag_down_samples;
      trace.Write(row);
    }
  }
}

bool Header(std::FILE* stream, const char* expected) {
  Line line{};
  return std::fgets(line.data(), static_cast<int>(line.size()), stream) != nullptr &&
         std::strcmp(line.data(), expected) == 0;
}

bool ReadFrames(std::FILE* stream, const SessionConfig& cfg, std::vector<Frame>* frames) {
  if (!Header(stream, "frame_id,t_boottime_ns,width,height\n")) {
    return false;
  }
  Line line{};
  while (std::fgets(line.data(), static_cast<int>(line.size()), stream) != nullptr) {
    long long id = 0;
    long long raw_time = 0;
    int width = 0;
    int height = 0;
    if (std::sscanf(line.data(), "%lld,%lld,%d,%d", &id, &raw_time, &width, &height) != 4 ||
        width != cfg.camera.output_width_px || height != cfg.camera.output_height_px ||
        raw_time <= 0 || id <= 0 || frames->size() >= kMaxFrames) {
      return false;
    }
    const auto time = vio::NormalizeCameraTimestampNs(raw_time, cfg.camera.timestamp_source,
                                                      cfg.camera_clock_offset_ns);
    if (time <= 0 ||
        (!frames->empty() && (time <= frames->back().time_ns || id <= frames->back().id))) {
      return false;
    }
    frames->push_back({id, time});
  }
  return !std::ferror(stream) && !frames->empty() &&
         frames->back().time_ns - frames->front().time_ns <= kMaxSeconds * kNsPerSec;
}

bool ReadImu(std::FILE* stream, std::vector<vio::RawImuSample>* acc,
             std::vector<vio::RawImuSample>* gyro) {
  if (!Header(stream, "t_boottime_ns,sensor_type,x,y,z\n")) {
    return false;
  }
  Line line{};
  while (std::fgets(line.data(), static_cast<int>(line.size()), stream) != nullptr) {
    long long time = 0;
    std::array<char, 8> type{};
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    if (std::sscanf(line.data(), "%lld,%7[^,],%lf,%lf,%lf", &time, type.data(), &x, &y, &z) != 5) {
      return false;
    }
    const bool is_acc = std::strcmp(type.data(), "acc") == 0;
    if (!is_acc && std::strcmp(type.data(), "gyro") != 0) {
      continue;
    }
    auto& out = is_acc ? *acc : *gyro;
    if (time <= 0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        out.size() >= kMaxImu || (!out.empty() && time < out.back().t_ns)) {
      return false;
    }
    if (!out.empty() && time == out.back().t_ns) {
      continue;
    }
    vio::RawImuSample sample{};
    sample.t_ns = time;
    sample.sensor_type = is_acc ? vio::ImuSensorType::kAcc : vio::ImuSensorType::kGyro;
    sample.xyz = Eigen::Vector3d(x, y, z);
    out.push_back(sample);
  }
  return !std::ferror(stream) && !acc->empty() && !gyro->empty();
}

bool ReadAnchors(std::FILE* stream, std::vector<Anchor>* anchors) {
  if (!Header(stream,
              "frame_idx,t_boottime_ns,xruns_in,xruns_out,clipped,dropped_samples,"
              "ts_source,software_frame_idx\n")) {
    return false;
  }
  Line line{};
  while (std::fgets(line.data(), static_cast<int>(line.size()), stream) != nullptr) {
    long long hardware = 0;
    long long time = 0;
    long long software = 0;
    int xruns_in = 0;
    int xruns_out = 0;
    unsigned clipped = 0;
    unsigned long long dropped = 0;
    std::array<char, 64> source{};
    if (std::sscanf(line.data(), "%lld,%lld,%d,%d,%u,%llu,%63[^,],%lld", &hardware, &time,
                    &xruns_in, &xruns_out, &clipped, &dropped, source.data(), &software) != 8 ||
        dropped != 0U || anchors->size() >= kMaxFrames) {
      return false;
    }
    if (software < 0 || time <= 0 ||
        (!anchors->empty() &&
         (software <= anchors->back().sample || time <= anchors->back().time_ns))) {
      continue;
    }
    anchors->push_back({software, time});
  }
  return !std::ferror(stream) && !anchors->empty();
}

std::uint32_t Le32(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8U) |
         (static_cast<std::uint32_t>(p[2]) << 16U) | (static_cast<std::uint32_t>(p[3]) << 24U);
}

bool ReadSonar(const SessionInput& input, const SessionConfig& cfg,
               std::vector<dsp::SonarFrameOutput>* outputs) {
  std::vector<Anchor> anchors;
  if (!ReadAnchors(input.anchors, &anchors)) {
    return false;
  }
  // Module D emits a fixed 44-byte RIFF IEEE float mono header.
  std::array<std::uint8_t, 44> header{};
  if (std::fread(header.data(), 1U, header.size(), input.wav) != header.size() ||
      std::memcmp(header.data(), "RIFF", 4U) != 0 ||
      std::memcmp(header.data() + 8U, "WAVEfmt ", 8U) != 0 ||
      std::memcmp(header.data() + 36U, "data", 4U) != 0 || Le32(header.data() + 16U) != 16U ||
      Le32(header.data() + 20U) != 0x00010003U ||
      Le32(header.data() + 24U) != static_cast<std::uint32_t>(cfg.sonar.chirp.sample_rate_hz) ||
      Le32(header.data() + 32U) != 0x00200004U) {
    return false;
  }
  const std::uint32_t data_size = Le32(header.data() + 40U);
  const auto sample_rate = static_cast<double>(cfg.sonar.chirp.sample_rate_hz);
  if (data_size % sizeof(float) != 0U ||
      static_cast<double>(data_size / sizeof(float)) > kMaxSeconds * sample_rate) {
    return false;
  }
  dsp::SonarStreamProcessor processor(cfg.sonar);
  if (!processor.IsInitialized()) {
    return false;
  }
  rt::SpscRingBuffer<dsp::SonarFrameOutput> ring(32U);
  std::array<float, 1024> pcm{};
  std::size_t total = 0U;
  std::size_t anchor = 0U;
  const std::size_t num_samples = data_size / sizeof(float);
  while (total < num_samples) {
    const std::size_t count = std::min(pcm.size(), num_samples - total);
    if (std::fread(pcm.data(), sizeof(float), count, input.wav) != count) {
      return false;
    }
    total += count;
    while (anchor + 1U < anchors.size() &&
           anchors[anchor + 1U].sample <= static_cast<std::int64_t>(total)) {
      ++anchor;
    }
    const auto& a = anchors[anchor];
    const auto timestamp =
        a.time_ns + static_cast<std::int64_t>(std::llround(
                        static_cast<double>(static_cast<std::int64_t>(total) - a.sample) *
                        static_cast<double>(kNsPerSec) / sample_rate));
    if (timestamp <= 0) {
      return false;
    }
    static_cast<void>(processor.PushPcmChunk(pcm.data(), count, timestamp, ring));
    dsp::SonarFrameOutput output{};
    while (ring.Pop(&output, 1U) == 1U) {
      outputs->push_back(output);
    }
  }
  return ring.DroppedCount() == 0U && total > 0U;
}

bool ToPacket(const dsp::SonarFrameOutput& frame, swf::AcousticPacket* packet) {
  packet->timestamp_boottime_ns = frame.timestamp_boottime_ns;
  packet->is_unclipped = frame.is_unclipped;
  packet->num_candidates = std::min(frame.num_candidates, packet->candidates.size());
  for (std::size_t i = 0; i < packet->num_candidates; ++i) {
    const auto& c = frame.candidates[i];
    packet->candidates[i] = {c.tau_echo_s, c.psr, c.radial_vel_mps};
  }
  return packet->IsValid() && packet->is_unclipped && packet->num_candidates > 0U;
}

bool Bootstrap(const swf::AcousticPacket& packet, const swf::SwfConfig& cfg,
               const vio::InertialInitResult& imu, swf::PlaneState* plane, double* sigma_m,
               int* candidate_index) {
  const swf::AcousticCandidate* best = nullptr;
  double best_var = 0.0;
  for (std::size_t i = 0; i < packet.num_candidates; ++i) {
    const auto& c = packet.candidates[i];
    const double var =
        swf::ComputeAcousticVarianceS2(c.tau_echo_s, c.psr, packet.is_unclipped,
                                       packet.has_temperature, packet.temperature_c, cfg);
    if (std::isfinite(var) && (!best || c.psr > best->psr)) {
      best = &c;
      best_var = var;
      *candidate_index = static_cast<int>(i);
    }
  }
  if (best == nullptr) {
    return false;
  }
  const double speed = dsp::SpeedOfSoundMps(cfg.temp_default_c);
  plane->normal_w = (imu.rotation_wb0 * cfg.r_bc).col(2);
  plane->d_m = 0.5 * speed * best->tau_echo_s +
               plane->normal_w.dot(imu.rotation_wb0 * cfg.PAcousticMidpoint());
  *sigma_m = std::max(kMinBootstrapSigmaM, 0.5 * speed * std::sqrt(best_var));
  return vio::S2TangentBasis(plane->normal_w, &plane->basis_bn) && plane->IsValid();
}

std::vector<Eigen::Vector3d> StaticSamples(const std::vector<vio::RawImuSample>& stream,
                                           std::int64_t time) {
  std::vector<Eigen::Vector3d> result;
  for (const auto& s : stream) {
    if (s.t_ns >= time - kStaticWindowNs && s.t_ns <= time) {
      result.push_back(s.xyz);
    }
  }
  return result;
}

Eigen::Vector3d GyroAt(const std::vector<vio::RawImuSample>& gyro, std::int64_t time) {
  auto it = std::upper_bound(gyro.begin(), gyro.end(), time,
                             [](std::int64_t t, const vio::RawImuSample& s) { return t < s.t_ns; });
  return it == gyro.begin() ? gyro.front().xyz : (it - 1)->xyz;
}

// Only consume acoustic packets at or before this camera timestamp. The bootstrap packet is
// removed exactly once, then later keyframes take a new packet (never replay initialization).
bool TakeLatest(const std::vector<dsp::SonarFrameOutput>& sonar, std::size_t* next,
                std::int64_t time, std::int64_t max_age, swf::AcousticPacket* packet) {
  bool found = false;
  while (*next < sonar.size() && sonar[*next].timestamp_boottime_ns <= time) {
    const auto& frame = sonar[(*next)++];
    swf::AcousticPacket candidate{};
    if (time - frame.timestamp_boottime_ns <= max_age && ToPacket(frame, &candidate)) {
      *packet = candidate;
      found = true;
    }
  }
  return found;
}

}  // namespace

Result MeasureSession(const SessionInput& input, const SessionConfig& config) {
  Result result{};
  const Trace trace(input.diagnostics, result);
  if (!input.wav || !input.anchors || !input.luma || !input.frames || !input.imu ||
      !config.camera.IsValid() || !config.sonar.IsValid() || config.camera.output_width_px > 1920 ||
      config.camera.output_height_px > 1080) {
    return result;
  }
  std::vector<Frame> frames;
  std::vector<vio::RawImuSample> acc;
  std::vector<vio::RawImuSample> gyro;
  const auto metadata_start = Clock::now();
  const bool metadata_ok =
      ReadFrames(input.frames, config, &frames) && ReadImu(input.imu, &acc, &gyro);
  trace.Timing("metadata_io", metadata_start);
  if (!metadata_ok) {
    return result;
  }
  std::vector<dsp::SonarFrameOutput> sonar;
  const auto sonar_start = Clock::now();
  const bool sonar_ok = ReadSonar(input, config, &sonar);
  trace.Timing("sonar_dsp", sonar_start);
  TraceSonar(trace, sonar);
  if (!sonar_ok) {
    result.status = Status::kAudioUnavailable;
    return result;
  }
  result.sonar_frames = static_cast<int>(sonar.size());
  if (std::none_of(sonar.begin(), sonar.end(),
                   [](const auto& s) { return s.is_unclipped && s.num_candidates > 0U; })) {
    result.status = Status::kNoEcho;
    return result;
  }

  vio::VioFrontendConfig vio_cfg{};
  vio_cfg.camera = config.camera;
  vio::VioFrontend frontend;
  if (!frontend.Init(vio_cfg, 0U, 1024U)) {
    return result;
  }
  vio::FrontendFrameOutput frame_output{};
  frame_output.Reserve(static_cast<std::size_t>(vio_cfg.klt.max_features));
  swf::SwfConfig swf_cfg{};
  swf_cfg.r_bc = frontend.RBc();
  swf_cfg.p_bc_m = frontend.PBc();
  swf_cfg.temp_default_c = config.sonar.temperature_c;
  swf::SwfBackend backend;
  if (!backend.Init(swf_cfg)) {
    result.status = Status::kBackendFailed;
    return result;
  }

  const auto luma_bytes = static_cast<std::size_t>(config.camera.output_width_px) *
                          static_cast<std::size_t>(config.camera.output_height_px);
  std::vector<std::uint8_t> luma(luma_bytes);
  std::size_t sonar_next = 0;
  const auto max_age = static_cast<std::int64_t>(std::llround(config.sonar.period_s * kNsPerSec));
  swf::SwfEstimate estimate{};
  bool initialized = false;
  for (const auto& frame : frames) {
    if (std::fread(luma.data(), 1U, luma.size(), input.luma) != luma.size()) {
      result.status = Status::kInvalidCapture;
      return result;
    }
    if (!initialized) {
      const auto static_acc = StaticSamples(acc, frame.time_ns);
      const auto static_gyro = StaticSamples(gyro, frame.time_ns);
      vio::InertialInitResult init{};
      if (!vio::InitializeImuQuasiStatic(static_acc, static_gyro, vio_cfg.init,
                                         vio_cfg.imu.gravity_m_s2, &init) ||
          !init.valid) {
        continue;
      }
      swf::AcousticPacket packet{};
      swf::PlaneState plane{};
      double sigma_m = 0.0;
      int bootstrap_candidate = -1;
      if (!TakeLatest(sonar, &sonar_next, frame.time_ns, max_age, &packet) ||
          !Bootstrap(packet, swf_cfg, init, &plane, &sigma_m, &bootstrap_candidate)) {
        continue;
      }
      TraceRow bootstrap{"bootstrap"};
      bootstrap.frame = frame.id;
      bootstrap.time_ns = frame.time_ns;
      bootstrap.packet_ns = packet.timestamp_boottime_ns;
      bootstrap.candidate = bootstrap_candidate;
      bootstrap.distance_m = plane.d_m;
      bootstrap.sigma_m = sigma_m;
      trace.Write(bootstrap);
      vio::PoseState pose{};
      pose.rotation_wb = init.rotation_wb0;
      pose.gyro_bias_rad_s = init.gyro_bias_rad_s;
      const auto vio_start = Clock::now();
      const bool vio_ok = frontend.ProcessFrame(frame.id, frame.time_ns, luma.data(), gyro, acc,
                                                pose.gyro_bias_rad_s, pose.acc_bias_m_s2, nullptr,
                                                nullptr, nullptr, &frame_output);
      trace.Timing("vio_imu", vio_start, frame.id);
      const auto swf_start = Clock::now();
      const bool swf_ok = vio_ok && backend.InitializeStatic(
                                        pose, plane, frame.time_ns, frame.id, 0.0, true,
                                        swf_cfg.init_normal_prior_sigma_rad, sigma_m, &estimate);
      trace.Timing("swf_init", swf_start, frame.id);
      if (!swf_ok) {
        result.status = Status::kBackendFailed;
        return result;
      }
      initialized = true;
      continue;
    }

    const auto ref_id = frontend.KeyframeFrameId();
    const auto vio_start = Clock::now();
    const bool vio_ok = frontend.ProcessFrame(
        frame.id, frame.time_ns, luma.data(), gyro, acc, estimate.state.gyro_bias_rad_s,
        estimate.state.acc_bias_m_s2, nullptr, nullptr, nullptr, &frame_output);
    trace.Timing("vio_imu", vio_start, frame.id);
    if (!vio_ok) {
      result.status = Status::kBackendFailed;
      return result;
    }
    if (!frame_output.is_keyframe) {
      continue;
    }

    swf::KeyframeInput key{};
    key.frame_id = frame.id;
    key.timestamp_boottime_ns = frame.time_ns;
    key.is_keyframe = true;
    key.has_imu_preint = frame_output.has_imu_preint;
    key.imu_preint = frame_output.imu_preint;
    key.has_ref_frame_id = true;
    key.ref_frame_id = ref_id;
    key.gyro_at_kf_rad_s = GyroAt(gyro, frame.time_ns);
    key.inlier_ratio_model = frame_output.inlier_ratio_model;
    key.plane_switch_detected_frontend = frame_output.plane_switch_detected;
    key.num_visual_obs = std::min(frame_output.visual_factors.size(), key.visual_obs.size());
    for (std::size_t i = 0; i < key.num_visual_obs; ++i) {
      const auto& visual = frame_output.visual_factors[i];
      auto& out = key.visual_obs[i];
      out.track_id = visual.track_id;
      out.u_bar_i = visual.u_bar_i;
      out.u_bar_j = visual.u_bar_j;
      out.lambda_min = visual.lambda_min;
      out.fx_px = frontend.Camera().FxPx();
      out.fy_px = frontend.Camera().FyPx();
      out.has_covariance = true;
      out.covariance_2x2 = visual.covariance_2x2;
    }
    key.has_acoustic_packet =
        TakeLatest(sonar, &sonar_next, frame.time_ns, max_age, &key.acoustic_packet);
    const auto swf_start = Clock::now();
    const bool swf_ok = backend.ProcessKeyframe(key, &estimate);
    trace.Timing("swf", swf_start, frame.id);
    if (!swf_ok) {
      result.status = Status::kBackendFailed;
      return result;
    }
    TraceRow fused{"keyframe"};
    fused.frame = frame.id;
    fused.time_ns = frame.time_ns;
    fused.packet_ns = key.has_acoustic_packet ? key.acoustic_packet.timestamp_boottime_ns : 0;
    fused.candidate = estimate.acoustic_candidate_index;
    fused.distance_m = estimate.d_perp_m;
    fused.sigma_m = estimate.sigma_d_m;
    fused.accepted = estimate.acoustic_accepted ? 1 : 0;
    fused.valid = estimate.distance_valid ? 1 : 0;
    trace.Write(fused);
    ++result.keyframes;
    if (key.has_imu_preint && key.imu_preint.imu_valid) {
      ++result.imu_updates;
    }
    result.visual_observations += static_cast<int>(key.num_visual_obs);
    if (estimate.acoustic_accepted) {
      ++result.acoustic_updates;
    }
    // Do not report bootstrap as a fused distance, or display last-held distance as fresh.
    if (key.has_imu_preint && key.imu_preint.imu_valid && key.has_acoustic_packet &&
        estimate.acoustic_accepted && estimate.distance_valid && estimate.IsValid() &&
        estimate.d_perp_m > 0.0) {
      result.status = Status::kOk;
      result.distance_m = estimate.d_perp_m;
      result.sigma_m = estimate.sigma_d_m;
    }
  }
  if (std::fgetc(input.luma) != EOF || std::ferror(input.luma)) {
    result.status = Status::kInvalidCapture;
  } else if (!initialized) {
    result.status = Status::kStaticInitializationUnavailable;
  } else if (result.status != Status::kOk) {
    result.status = Status::kNoFusedDistance;
  }
  return result;
}

}  // namespace dista::measurement
