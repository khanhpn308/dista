#include <jni.h>
#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>

#include "audio/oboe_sonar_logger.hpp"

namespace {

using dista::android_audio::LoggerConfig;
using dista::android_audio::LoggerMode;
using dista::android_audio::OboeSonarLogger;

OboeSonarLogger* FromHandle(jlong handle) noexcept {
  if (handle == 0) {
    return nullptr;
  }
  return reinterpret_cast<OboeSonarLogger*>(static_cast<std::uintptr_t>(handle));
}

// Duplicates caller-owned ParcelFileDescriptor fd so native code never closes Kotlin's fd.
int DupOwnedFd(jint raw_fd) noexcept {
  if (raw_fd < 0) {
    return -1;
  }
  return ::dup(static_cast<int>(raw_fd));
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

}  // namespace

extern "C" JNIEXPORT jlong JNICALL
Java_com_dista_logger_platform_audio_NativeAudioLogger_nativeCreate(JNIEnv* /*env*/,
                                                                    jobject /*thiz*/) {
  auto logger = std::make_unique<OboeSonarLogger>();
  return static_cast<jlong>(reinterpret_cast<std::uintptr_t>(logger.release()));
}

extern "C" JNIEXPORT void JNICALL
Java_com_dista_logger_platform_audio_NativeAudioLogger_nativeDestroy(JNIEnv* /*env*/,
                                                                     jobject /*thiz*/,
                                                                     jlong handle) {
  OboeSonarLogger* logger = FromHandle(handle);
  if (logger != nullptr) {
    logger->Stop();
    delete logger;
  }
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_dista_logger_platform_audio_NativeAudioLogger_nativeStart(
    JNIEnv* env, jobject /*thiz*/, jlong handle, jint mode, jint sample_rate_hz, jdouble f0_hz,
    jdouble bandwidth_hz, jdouble chirp_duration_s, jdouble inter_chirp_gap_s,
    jdouble sweep_start_hz, jdouble sweep_end_hz, jdouble sweep_duration_s, jdouble period_s,
    jdouble amplitude, jint input_device_id, jint output_device_id, jint wav_fd, jint anchors_fd,
    jint tx_meta_fd) {
  OboeSonarLogger* logger = FromHandle(handle);
  if (logger == nullptr) {
    ThrowIllegalArg(env, "NativeAudioLogger handle is null");
    return JNI_FALSE;
  }
  if (sample_rate_hz <= 0 || !std::isfinite(amplitude) || amplitude <= 0.0 || amplitude > 1.0 ||
      !std::isfinite(period_s) || period_s <= 0.0 ||
      period_s > dista::android_audio::kMaxPeriodSeconds) {
    ThrowIllegalArg(env, "Invalid sample rate, amplitude, or period");
    return JNI_FALSE;
  }
  if (mode != 0 && mode != 1) {
    ThrowIllegalArg(env, "Invalid logger mode");
    return JNI_FALSE;
  }

  const int dup_wav = DupOwnedFd(wav_fd);
  const int dup_anchors = DupOwnedFd(anchors_fd);
  const int dup_tx = DupOwnedFd(tx_meta_fd);
  if (dup_wav < 0 || dup_anchors < 0 || dup_tx < 0) {
    if (dup_wav >= 0) {
      ::close(dup_wav);
    }
    if (dup_anchors >= 0) {
      ::close(dup_anchors);
    }
    if (dup_tx >= 0) {
      ::close(dup_tx);
    }
    ThrowIllegalArg(env, "Failed to duplicate output file descriptors");
    return JNI_FALSE;
  }

  LoggerConfig cfg;
  cfg.mode = mode == 1 ? LoggerMode::kProfilingSweep : LoggerMode::kSonarUpDown;
  cfg.sample_rate_hz = static_cast<int>(sample_rate_hz);
  cfg.f0_hz = static_cast<double>(f0_hz);
  cfg.bandwidth_hz = static_cast<double>(bandwidth_hz);
  cfg.chirp_duration_s = static_cast<double>(chirp_duration_s);
  cfg.inter_chirp_gap_s = static_cast<double>(inter_chirp_gap_s);
  cfg.sweep_start_hz = static_cast<double>(sweep_start_hz);
  cfg.sweep_end_hz = static_cast<double>(sweep_end_hz);
  cfg.sweep_duration_s = static_cast<double>(sweep_duration_s);
  cfg.period_s = static_cast<double>(period_s);
  cfg.amplitude = static_cast<double>(amplitude);
  cfg.input_device_id = static_cast<int>(input_device_id);
  cfg.output_device_id = static_cast<int>(output_device_id);
  cfg.wav_fd = dup_wav;
  cfg.anchors_fd = dup_anchors;
  cfg.tx_meta_fd = dup_tx;

  return logger->Start(cfg) ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT void JNICALL Java_com_dista_logger_platform_audio_NativeAudioLogger_nativeStop(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle) {
  OboeSonarLogger* logger = FromHandle(handle);
  if (logger != nullptr) {
    logger->Stop();
  }
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_dista_logger_platform_audio_NativeAudioLogger_nativeGetStatusJson(JNIEnv* env,
                                                                           jobject /*thiz*/,
                                                                           jlong handle) {
  OboeSonarLogger* logger = FromHandle(handle);
  if (logger == nullptr) {
    return env->NewStringUTF("{}");
  }
  const auto info = logger->GetInfo();
  std::string safe_err;
  safe_err.reserve(info.last_error.size());
  for (const unsigned char ch : info.last_error) {
    if (ch == '"' || ch == '\\') {
      safe_err.push_back('\\');
      safe_err.push_back(static_cast<char>(ch));
    } else if (ch >= 0x20U && ch <= 0x7EU) {
      safe_err.push_back(static_cast<char>(ch));
    } else {
      safe_err.push_back(' ');
    }
  }
  char buf[768];
  const int written = std::snprintf(
      buf, sizeof(buf),
      "{\"running\":%s,\"stream_error\":%s,\"sample_rate_hz\":%d,"
      "\"input_sample_rate_hz\":%d,\"input_channels\":%d,\"output_channels\":%d,"
      "\"input_burst_frames\":%d,\"output_burst_frames\":%d,"
      "\"exclusive_input\":%s,\"exclusive_output\":%s,"
      "\"input_device_id\":%d,\"output_device_id\":%d,"
      "\"input_preset\":\"%s\",\"frames_captured\":%lld,"
      "\"dropped_samples\":%llu,\"clipped\":%s,\"backend\":\"%s\",\"last_error\":\"%s\"}",
      info.running ? "true" : "false", info.stream_error ? "true" : "false", info.sample_rate_hz,
      info.input_sample_rate_hz, info.input_channels, info.output_channels, info.input_burst_frames,
      info.output_burst_frames, info.exclusive_input ? "true" : "false",
      info.exclusive_output ? "true" : "false", info.input_device_id, info.output_device_id,
      info.input_preset_name.c_str(), static_cast<long long>(info.frames_captured),
      static_cast<unsigned long long>(info.dropped_samples), info.clipped ? "true" : "false",
      info.backend_name.c_str(), safe_err.c_str());
  if (written < 0 || static_cast<std::size_t>(written) >= sizeof(buf)) {
    return env->NewStringUTF("{\"stream_error\":true,\"last_error\":\"status_truncated\"}");
  }
  return env->NewStringUTF(buf);
}
