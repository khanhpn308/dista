#include <jni.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>

#include "vio/vio_frontend_worker.hpp"

namespace {

using dista::android_vio::VioFrontendWorker;
using dista::vio::DistortionCorrectionMode;
using dista::vio::TimestampSource;
using dista::vio::VioFrontendConfig;

VioFrontendWorker* FromHandle(jlong handle) noexcept {
  if (handle == 0) {
    return nullptr;
  }
  return reinterpret_cast<VioFrontendWorker*>(static_cast<std::uintptr_t>(handle));
}

void ThrowIllegalArg(JNIEnv* env, const char* msg) {
  if (env->ExceptionCheck()) {
    return;
  }
  jclass cls = env->FindClass("java/lang/IllegalArgumentException");
  if (cls != nullptr) {
    env->ThrowNew(cls, msg);
    env->DeleteLocalRef(cls);
  }
}

// RAII wrapper for JNI GetStringUTFChars so early returns never leak pins/copies.
class ScopedJniUtfChars {
 public:
  ScopedJniUtfChars(JNIEnv* env, jstring str) : env_(env), str_(str) {
    if (env_ != nullptr && str_ != nullptr) {
      chars_ = env_->GetStringUTFChars(str_, nullptr);
    }
  }
  ~ScopedJniUtfChars() {
    if (env_ != nullptr && str_ != nullptr && chars_ != nullptr) {
      env_->ReleaseStringUTFChars(str_, chars_);
    }
  }
  ScopedJniUtfChars(const ScopedJniUtfChars&) = delete;
  ScopedJniUtfChars& operator=(const ScopedJniUtfChars&) = delete;

  [[nodiscard]] const char* c_str() const noexcept {
    return chars_;
  }

 private:
  JNIEnv* env_ = nullptr;
  jstring str_ = nullptr;
  const char* chars_ = nullptr;
};

bool ParseDistortionMode(const char* raw, DistortionCorrectionMode* out) noexcept {
  if (raw == nullptr || out == nullptr) {
    return false;
  }
  const std::string mode(raw);
  if (mode == "OFF") {
    *out = DistortionCorrectionMode::kOff;
    return true;
  }
  if (mode == "FAST") {
    *out = DistortionCorrectionMode::kFast;
    return true;
  }
  if (mode == "HIGH_QUALITY") {
    *out = DistortionCorrectionMode::kHighQuality;
    return true;
  }
  return false;
}

bool ParseTimestampSource(const char* raw, TimestampSource* out) noexcept {
  if (raw == nullptr || out == nullptr) {
    return false;
  }
  const std::string src(raw);
  if (src == "REALTIME") {
    *out = TimestampSource::kRealtime;
    return true;
  }
  if (src == "UNKNOWN") {
    *out = TimestampSource::kUnknown;
    return true;
  }
  return false;
}

std::string EscapeJsonString(const std::string& input) {
  std::string safe;
  safe.reserve(input.size());
  for (const unsigned char ch : input) {
    if (ch == '"' || ch == '\\') {
      safe.push_back('\\');
      safe.push_back(static_cast<char>(ch));
    } else if (ch >= 0x20U && ch <= 0x7EU) {
      safe.push_back(static_cast<char>(ch));
    } else {
      safe.push_back(' ');
    }
  }
  return safe;
}

}  // namespace

extern "C" JNIEXPORT jlong JNICALL
Java_com_dista_logger_platform_vio_NativeVioFrontend_nativeCreate(JNIEnv* /*env*/,
                                                                  jobject /*thiz*/) {
  auto worker = std::make_unique<VioFrontendWorker>();
  return static_cast<jlong>(reinterpret_cast<std::uintptr_t>(worker.release()));
}

extern "C" JNIEXPORT void JNICALL
Java_com_dista_logger_platform_vio_NativeVioFrontend_nativeDestroy(JNIEnv* /*env*/,
                                                                   jobject /*thiz*/, jlong handle) {
  VioFrontendWorker* worker = FromHandle(handle);
  if (worker != nullptr) {
    worker->Stop();
    delete worker;
  }
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_dista_logger_platform_vio_NativeVioFrontend_nativeStart(
    JNIEnv* env, jobject /*thiz*/, jlong handle, jint width, jint height, jdouble fx, jdouble fy,
    jdouble cx, jdouble cy, jdouble skew, jdoubleArray distortion, jint sensor_orientation_deg,
    jstring distortion_correction_mode, jstring timestamp_source) {
  VioFrontendWorker* worker = FromHandle(handle);
  if (worker == nullptr) {
    ThrowIllegalArg(env, "NativeVioFrontend handle is null");
    return JNI_FALSE;
  }
  if (width <= 0 || height <= 0 || !std::isfinite(fx) || fx <= 0.0 || !std::isfinite(fy) ||
      fy <= 0.0 || !std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(skew)) {
    ThrowIllegalArg(env, "Invalid image dimensions or camera intrinsics");
    return JNI_FALSE;
  }
  if (distortion == nullptr) {
    ThrowIllegalArg(env, "Distortion array is null");
    return JNI_FALSE;
  }
  const jsize dist_len = env->GetArrayLength(distortion);
  if (env->ExceptionCheck() || dist_len != 5) {
    ThrowIllegalArg(env, "Distortion array must have length 5");
    return JNI_FALSE;
  }

  jdouble dist_vals[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
  env->GetDoubleArrayRegion(distortion, 0, 5, dist_vals);
  if (env->ExceptionCheck()) {
    return JNI_FALSE;
  }
  for (double v : dist_vals) {
    if (!std::isfinite(v)) {
      ThrowIllegalArg(env, "Distortion coefficients must be finite");
      return JNI_FALSE;
    }
  }

  ScopedJniUtfChars dist_mode_chars(env, distortion_correction_mode);
  if (env->ExceptionCheck() || dist_mode_chars.c_str() == nullptr) {
    ThrowIllegalArg(env, "Invalid distortionCorrectionMode string");
    return JNI_FALSE;
  }
  ScopedJniUtfChars ts_source_chars(env, timestamp_source);
  if (env->ExceptionCheck() || ts_source_chars.c_str() == nullptr) {
    ThrowIllegalArg(env, "Invalid timestampSource string");
    return JNI_FALSE;
  }

  DistortionCorrectionMode dist_mode = DistortionCorrectionMode::kOff;
  if (!ParseDistortionMode(dist_mode_chars.c_str(), &dist_mode)) {
    ThrowIllegalArg(env, "Unsupported distortionCorrectionMode");
    return JNI_FALSE;
  }
  TimestampSource ts_source = TimestampSource::kRealtime;
  if (!ParseTimestampSource(ts_source_chars.c_str(), &ts_source)) {
    ThrowIllegalArg(env, "Unsupported timestampSource");
    return JNI_FALSE;
  }

  VioFrontendConfig cfg;
  cfg.camera.output_width_px = static_cast<int>(width);
  cfg.camera.output_height_px = static_cast<int>(height);
  // Stream intrinsics passed over JNI are already scaled to (width, height).
  cfg.camera.pre_correction_active_array_size_px = {static_cast<int>(width),
                                                    static_cast<int>(height)};
  cfg.camera.has_lens_intrinsic_calibration = true;
  cfg.camera.lens_intrinsic_calibration = {static_cast<double>(fx), static_cast<double>(fy),
                                           static_cast<double>(cx), static_cast<double>(cy),
                                           static_cast<double>(skew)};
  cfg.camera.lens_distortion = {dist_vals[0], dist_vals[1], dist_vals[2], dist_vals[3],
                                dist_vals[4]};
  cfg.camera.distortion_correction_mode = dist_mode;
  cfg.camera.sensor_orientation_deg = static_cast<int>(sensor_orientation_deg);
  cfg.camera.timestamp_source = ts_source;
  cfg.extrinsics.sensor_orientation_deg = static_cast<int>(sensor_orientation_deg);

  if (!cfg.IsValid()) {
    ThrowIllegalArg(env, "Invalid VioFrontendConfig parameters");
    return JNI_FALSE;
  }

  return worker->Start(cfg) ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT void JNICALL Java_com_dista_logger_platform_vio_NativeVioFrontend_nativeStop(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle) {
  VioFrontendWorker* worker = FromHandle(handle);
  if (worker != nullptr) {
    worker->Stop();
  }
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_dista_logger_platform_vio_NativeVioFrontend_nativePushLumaDirectBuffer(
    JNIEnv* env, jobject /*thiz*/, jlong handle, jobject buffer, jint width, jint height,
    jint row_stride, jint pixel_stride, jlong timestamp_ns) {
  VioFrontendWorker* worker = FromHandle(handle);
  if (worker == nullptr || buffer == nullptr) {
    return JNI_FALSE;
  }
  void* raw_ptr = env->GetDirectBufferAddress(buffer);
  const jlong capacity = env->GetDirectBufferCapacity(buffer);
  if (env->ExceptionCheck() || raw_ptr == nullptr || capacity <= 0) {
    return JNI_FALSE;
  }
  return worker->PushLumaFrame(
             static_cast<const std::uint8_t*>(raw_ptr), static_cast<std::size_t>(capacity),
             static_cast<int>(width), static_cast<int>(height), static_cast<int>(row_stride),
             static_cast<int>(pixel_stride), static_cast<std::int64_t>(timestamp_ns))
             ? JNI_TRUE
             : JNI_FALSE;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_dista_logger_platform_vio_NativeVioFrontend_nativePushImuSample(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle, jint sensor_type, jlong timestamp_ns,
    jdouble x, jdouble y, jdouble z) {
  VioFrontendWorker* worker = FromHandle(handle);
  if (worker == nullptr) {
    return JNI_FALSE;
  }
  return worker->PushImuSample(static_cast<int>(sensor_type),
                               static_cast<std::int64_t>(timestamp_ns), static_cast<double>(x),
                               static_cast<double>(y), static_cast<double>(z))
             ? JNI_TRUE
             : JNI_FALSE;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_dista_logger_platform_vio_NativeVioFrontend_nativeGetStatusJson(JNIEnv* env,
                                                                         jobject /*thiz*/,
                                                                         jlong handle) {
  VioFrontendWorker* worker = FromHandle(handle);
  if (worker == nullptr) {
    return env->NewStringUTF("{}");
  }
  const auto status = worker->GetStatus();
  const std::string safe_err = EscapeJsonString(status.last_error);
  char buf[512];
  const int written = std::snprintf(
      buf, sizeof(buf),
      "{\"running\":%s,\"frames_pushed\":%llu,\"frames_processed\":%llu,"
      "\"dropped_frames\":%llu,\"imu_pushed\":%llu,\"dropped_imu\":%llu,"
      "\"keyframes_emitted\":%llu,\"dropped_outputs\":%llu,"
      "\"initialized\":%s,\"plane_switch_detected\":%s,\"last_error\":\"%s\"}",
      status.running ? "true" : "false", static_cast<unsigned long long>(status.frames_pushed),
      static_cast<unsigned long long>(status.frames_processed),
      static_cast<unsigned long long>(status.dropped_frames),
      static_cast<unsigned long long>(status.imu_pushed),
      static_cast<unsigned long long>(status.dropped_imu),
      static_cast<unsigned long long>(status.keyframes_emitted),
      static_cast<unsigned long long>(status.dropped_outputs),
      status.initialized ? "true" : "false", status.plane_switch_detected ? "true" : "false",
      safe_err.c_str());
  if (written < 0 || static_cast<std::size_t>(written) >= sizeof(buf)) {
    return env->NewStringUTF("{\"running\":false,\"last_error\":\"status_truncated\"}");
  }
  return env->NewStringUTF(buf);
}
