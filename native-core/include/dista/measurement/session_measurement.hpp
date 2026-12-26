#pragma once

#include <cstdint>
#include <cstdio>

#include "dista/dsp/sonar_dsp.hpp"
#include "dista/vio/vio_types.hpp"

namespace dista::measurement {

// Only the explicit short recording is consumed. Streams are borrowed, synchronous, and
// must be positioned at the beginning. No Android/RT dependencies.
struct SessionInput {
  std::FILE* wav = nullptr;
  std::FILE* anchors = nullptr;
  std::FILE* luma = nullptr;
  std::FILE* frames = nullptr;
  std::FILE* imu = nullptr;
  std::FILE* diagnostics = nullptr;  // Optional derived-data CSV, borrowed for this call.
};

struct SessionConfig {
  vio::CameraIntrinsicsConfig camera{};
  dsp::SonarDspConfig sonar{};
  std::int64_t camera_clock_offset_ns = 0;
};

enum class Status : int {
  kOk = 0,
  kInvalidCapture = 1,
  kAudioUnavailable = 2,
  kNoEcho = 3,
  kStaticInitializationUnavailable = 4,
  kBackendFailed = 5,
  kNoFusedDistance = 6,
};

struct Result {
  Status status = Status::kInvalidCapture;
  double distance_m = 0.0;
  double sigma_m = 0.0;
  int sonar_frames = 0;
  int keyframes = 0;
  int acoustic_updates = 0;
  int imu_updates = 0;
  int visual_observations = 0;
};

// Post-capture Module A+B+C replay over Module D's real sensor files.
[[nodiscard]] Result MeasureSession(const SessionInput& input, const SessionConfig& config);

}  // namespace dista::measurement
