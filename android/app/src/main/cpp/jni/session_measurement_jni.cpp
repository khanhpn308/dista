#include <jni.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>

#include "dista/measurement/session_measurement.hpp"

namespace {

struct FileCloser {
  void operator()(std::FILE* file) const {
    static_cast<void>(std::fclose(file));
  }
};
using File = std::unique_ptr<std::FILE, FileCloser>;

File DuplicateFile(jint fd, const char* mode = "rb") {
  const int copy = fd >= 0 ? ::dup(fd) : -1;
  if (copy < 0) {
    return File(nullptr);
  }
  auto* file = ::fdopen(copy, mode);
  if (file == nullptr) {
    ::close(copy);
  }
  return File(file);
}

jdoubleArray ReturnResult(JNIEnv* env, const dista::measurement::Result& result,
                          bool diagnostics_written = false) {
  const std::array<jdouble, 9> values{static_cast<double>(result.status),
                                      result.distance_m,
                                      result.sigma_m,
                                      static_cast<double>(result.sonar_frames),
                                      static_cast<double>(result.keyframes),
                                      static_cast<double>(result.acoustic_updates),
                                      static_cast<double>(result.imu_updates),
                                      static_cast<double>(result.visual_observations),
                                      diagnostics_written ? 1.0 : 0.0};
  const auto count = static_cast<jsize>(values.size());
  jdoubleArray array = env->NewDoubleArray(count);
  if (array == nullptr || env->ExceptionCheck()) {
    return nullptr;
  }
  env->SetDoubleArrayRegion(array, 0, count, values.data());
  return env->ExceptionCheck() ? nullptr : array;
}

}  // namespace

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_dista_logger_platform_session_NativeSessionMeasurement_nativeMeasure(
    JNIEnv* env, jobject /* thiz */, jintArray fd_array, jintArray geometry_array,
    jdoubleArray camera_array, jdoubleArray audio_array, jlong clock_offset) {
  dista::measurement::Result result{};
  if (!fd_array || !geometry_array || !camera_array || !audio_array) {
    return ReturnResult(env, result);
  }
  constexpr jsize kFds = 6;
  constexpr jsize kGeometry = 13;
  constexpr jsize kCamera = 13;
  constexpr jsize kAudio = 7;
  if (env->GetArrayLength(fd_array) != kFds || env->ExceptionCheck()) {
    return nullptr;
  }
  if (env->GetArrayLength(geometry_array) != kGeometry || env->ExceptionCheck()) {
    return nullptr;
  }
  if (env->GetArrayLength(camera_array) != kCamera || env->ExceptionCheck()) {
    return nullptr;
  }
  if (env->GetArrayLength(audio_array) != kAudio || env->ExceptionCheck()) {
    return nullptr;
  }
  std::array<jint, kFds> fds{};
  std::array<jint, kGeometry> geom{};
  std::array<jdouble, kCamera> cam{};
  std::array<jdouble, kAudio> audio{};
  env->GetIntArrayRegion(fd_array, 0, kFds, fds.data());
  if (env->ExceptionCheck()) {
    return nullptr;
  }
  env->GetIntArrayRegion(geometry_array, 0, kGeometry, geom.data());
  if (env->ExceptionCheck()) {
    return nullptr;
  }
  env->GetDoubleArrayRegion(camera_array, 0, kCamera, cam.data());
  if (env->ExceptionCheck()) {
    return nullptr;
  }
  env->GetDoubleArrayRegion(audio_array, 0, kAudio, audio.data());
  if (env->ExceptionCheck()) {
    return nullptr;
  }
  if (geom[11] < 0 || geom[11] > 2 || geom[12] < 0 || geom[12] > 1 ||
      !std::all_of(cam.begin(), cam.end(), [](double v) { return std::isfinite(v); }) ||
      !std::all_of(audio.begin(), audio.end(), [](double v) { return std::isfinite(v); }) ||
      audio[0] != 48000.0) {
    return ReturnResult(env, result);
  }

  dista::measurement::SessionConfig config{};
  auto& camera = config.camera;
  camera.output_width_px = geom[0];
  camera.output_height_px = geom[1];
  camera.pre_correction_active_array_size_px = {geom[2], geom[3]};
  camera.has_active_array_size = geom[4] > 0 && geom[5] > 0;
  camera.active_array_size_px = {geom[4], geom[5]};
  camera.has_scaler_crop_region = geom[8] > 0 && geom[9] > 0;
  camera.scaler_crop_region_px = {geom[6], geom[7], geom[8], geom[9]};
  camera.sensor_orientation_deg = geom[10];
  camera.distortion_correction_mode = static_cast<dista::vio::DistortionCorrectionMode>(geom[11]);
  camera.timestamp_source = static_cast<dista::vio::TimestampSource>(geom[12]);
  camera.has_lens_intrinsic_calibration = cam[0] > 0.0 && cam[1] > 0.0;
  std::copy_n(cam.begin(), 5U, camera.lens_intrinsic_calibration.begin());
  std::copy_n(cam.begin() + 5, 5U, camera.lens_distortion.begin());
  camera.has_focal_physical_fallback = cam[10] > 0.0 && cam[11] > 0.0 && cam[12] > 0.0;
  camera.focal_length_mm = cam[10];
  camera.physical_width_mm = cam[11];
  camera.physical_height_mm = cam[12];
  config.camera_clock_offset_ns = clock_offset;
  config.sonar.chirp.sample_rate_hz = static_cast<int>(audio[0]);
  config.sonar.chirp.f0_hz = audio[1];
  config.sonar.chirp.bandwidth_hz = audio[2];
  config.sonar.chirp.chirp_duration_s = audio[3];
  config.sonar.chirp.inter_chirp_gap_s = audio[4];
  config.sonar.period_s = audio[5];
  config.sonar.chirp.amplitude = audio[6];

  bool diagnostics_written = false;
  try {
    const auto wav = DuplicateFile(fds[0]);
    const auto anchors = DuplicateFile(fds[1]);
    const auto luma = DuplicateFile(fds[2]);
    const auto frames = DuplicateFile(fds[3]);
    const auto imu = DuplicateFile(fds[4]);
    const auto diagnostic = DuplicateFile(fds[5], "wb");
    const dista::measurement::SessionInput input{wav.get(),    anchors.get(), luma.get(),
                                                 frames.get(), imu.get(),     diagnostic.get()};
    result = dista::measurement::MeasureSession(input, config);
    diagnostics_written =
        diagnostic && std::fflush(diagnostic.get()) == 0 && !std::ferror(diagnostic.get());
  } catch (const std::exception&) {
    result.status = dista::measurement::Status::kBackendFailed;
  }
  return ReturnResult(env, result, diagnostics_written);
}
