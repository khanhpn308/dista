package com.dista.logger.platform.session

import java.util.Locale

enum class LoggerMode(
    val wireName: String,
    val displayLabel: String,
) {
    SONAR_UP_DOWN("sonar_up_down", "Sonar Up-Down (16-20 kHz)"),
    PROFILING_SWEEP("profiling_sweep", "Profiling Sweep (15-22 kHz)"),
}

data class AudioCaptureConfig(
    val mode: LoggerMode = LoggerMode.SONAR_UP_DOWN,
    val sampleRateHz: Int = DEFAULT_SAMPLE_RATE_HZ,
    val f0Hz: Double = DEFAULT_F0_HZ,
    val bandwidthHz: Double = DEFAULT_BANDWIDTH_HZ,
    val chirpDurationS: Double = DEFAULT_CHIRP_DURATION_S,
    val interChirpGapS: Double = DEFAULT_INTER_CHIRP_GAP_S,
    val sweepStartHz: Double = DEFAULT_SWEEP_START_HZ,
    val sweepEndHz: Double = DEFAULT_SWEEP_END_HZ,
    val sweepDurationS: Double = DEFAULT_SWEEP_DURATION_S,
    val periodS: Double = DEFAULT_PERIOD_S,
    val amplitude: Double = DEFAULT_AMPLITUDE,
    val inputDeviceId: Int = 0,
    val outputDeviceId: Int = 0,
) {
    fun validate(): List<String> {
        val errors = mutableListOf<String>()
        val nyquistHz = sampleRateHz * NYQUIST_FACTOR
        if (sampleRateHz <= 0) errors += "sampleRateHz must be positive"
        if (!isBandValid(f0Hz, f0Hz + bandwidthHz, nyquistHz)) {
            errors += "Chirp band must stay within (0, Nyquist)"
        }
        if (!isBandValid(sweepStartHz, sweepEndHz, nyquistHz)) {
            errors += "Sweep band must stay within (0, Nyquist)"
        }
        if (!amplitude.isFinite() || amplitude <= 0.0 || amplitude > 1.0) {
            errors += "amplitude must be finite and in (0, 1]"
        }
        if (!areDurationsValid()) {
            errors += "Durations must be finite and positive (gap >= 0)"
        }
        return errors
    }

    private fun isBandValid(
        startHz: Double,
        endHz: Double,
        nyquistHz: Double,
    ): Boolean = startHz.isFinite() && endHz.isFinite() && startHz > 0.0 && endHz > startHz && endHz < nyquistHz

    private fun areDurationsValid(): Boolean =
        chirpDurationS.isFinite() &&
            interChirpGapS.isFinite() &&
            sweepDurationS.isFinite() &&
            periodS.isFinite() &&
            chirpDurationS > 0.0 &&
            chirpDurationS <= MAX_DURATION_S &&
            interChirpGapS >= 0.0 &&
            interChirpGapS <= MAX_DURATION_S &&
            sweepDurationS > 0.0 &&
            sweepDurationS <= MAX_DURATION_S &&
            periodS > 0.0 &&
            periodS <= MAX_PERIOD_S

    companion object {
        const val DEFAULT_SAMPLE_RATE_HZ = 48_000
        const val DEFAULT_F0_HZ = 16_000.0
        const val DEFAULT_BANDWIDTH_HZ = 4_000.0
        const val DEFAULT_CHIRP_DURATION_S = 0.040
        const val DEFAULT_INTER_CHIRP_GAP_S = 0.040
        const val DEFAULT_SWEEP_START_HZ = 15_000.0
        const val DEFAULT_SWEEP_END_HZ = 22_000.0
        const val DEFAULT_SWEEP_DURATION_S = 0.100
        const val DEFAULT_PERIOD_S = 0.160
        const val DEFAULT_AMPLITUDE = 0.8
        const val MAX_DURATION_S = 10.0
        const val MAX_PERIOD_S = 10.0
        private const val NYQUIST_FACTOR = 0.5
    }
}

/**
 * Camera2 sensor-array geometry added in schema_version 2 (ADR-002 §4).
 * Array sizes use [width, height] and scalerCropRegion uses [x, y, width, height]
 * to match research/src/dista_research/vio_frontend.py load_module_d_session().
 */
data class CameraSensorGeometry(
    val preCorrectionActiveArraySize: List<Int> = emptyList(),
    val activeArraySize: List<Int> = emptyList(),
    val physicalSizeMm: List<Float> = emptyList(),
    val focalLengthsMm: List<Float> = emptyList(),
    val scalerCropRegion: List<Int> = emptyList(),
    val sensorOrientationDeg: Int = 0,
    val distortionCorrectionMode: String = "OFF",
)

data class CameraMetadataSnapshot(
    val cameraId: String,
    val widthPx: Int,
    val heightPx: Int,
    val timestampSource: String,
    val intrinsics: List<Float>,
    val distortion: List<Float>,
    val geometry: CameraSensorGeometry? = null,
)

data class SessionMetadata(
    val sessionId: String,
    val mode: LoggerMode,
    val deviceModel: String,
    val sdkInt: Int,
    val supportsUnprocessed: Boolean,
    val boottimeAnchorNs: Long,
    val monotonicAnchorNs: Long,
    val clockOffsetBoottimeMinusMonotonicNs: Long,
    val audioConfig: AudioCaptureConfig,
    val cameraMetadata: CameraMetadataSnapshot?,
    val audioNegotiatedJson: String? = null,
) {
    fun toJson(): String {
        val camJson = cameraMetadata?.let(::formatCameraJson) ?: "null"
        val negotiatedJson =
            audioNegotiatedJson?.trim()?.takeIf { JsonObjectValidator.isValidSingleJsonObject(it) } ?: "null"
        return """{
  "schema_version": 2,
  "session_id": "${escapeJson(sessionId)}",
  "mode": "${mode.wireName}",
  "device_model": "${escapeJson(deviceModel)}",
  "android_sdk_int": $sdkInt,
  "supports_audio_source_unprocessed": $supportsUnprocessed,
  "clock_boottime_anchor_ns": $boottimeAnchorNs,
  "clock_monotonic_anchor_ns": $monotonicAnchorNs,
  "clock_offset_boottime_minus_monotonic_ns": $clockOffsetBoottimeMinusMonotonicNs,
  "audio_config": {
    "sample_rate_hz": ${audioConfig.sampleRateHz},
    "f0_hz": ${formatDouble(audioConfig.f0Hz)},
    "bandwidth_hz": ${formatDouble(audioConfig.bandwidthHz)},
    "chirp_duration_s": ${formatDouble(audioConfig.chirpDurationS)},
    "inter_chirp_gap_s": ${formatDouble(audioConfig.interChirpGapS)},
    "sweep_start_hz": ${formatDouble(audioConfig.sweepStartHz)},
    "sweep_end_hz": ${formatDouble(audioConfig.sweepEndHz)},
    "sweep_duration_s": ${formatDouble(audioConfig.sweepDurationS)},
    "period_s": ${formatDouble(audioConfig.periodS)},
    "amplitude": ${formatDouble(audioConfig.amplitude)},
    "input_device_id": ${audioConfig.inputDeviceId},
    "output_device_id": ${audioConfig.outputDeviceId}
  },
  "audio_negotiated": $negotiatedJson,
  "camera": $camJson
}
"""
    }

    private fun formatCameraJson(cam: CameraMetadataSnapshot): String {
        val intr = cam.intrinsics.joinToString(",") { formatFloat(it) }
        val dist = cam.distortion.joinToString(",") { formatFloat(it) }
        val base =
            """{"camera_id":"${escapeJson(cam.cameraId)}","width_px":${cam.widthPx},""" +
                """"height_px":${cam.heightPx},"timestamp_source":"${escapeJson(cam.timestampSource)}",""" +
                """"lens_intrinsic_calibration":[$intr],"lens_distortion":[$dist]"""
        val geom = cam.geometry ?: return "$base}"
        val preArr = geom.preCorrectionActiveArraySize.joinToString(",")
        val actArr = geom.activeArraySize.joinToString(",")
        val physMm = geom.physicalSizeMm.joinToString(",") { formatFloat(it) }
        val focals = geom.focalLengthsMm.joinToString(",") { formatFloat(it) }
        val crop = geom.scalerCropRegion.joinToString(",")
        return "$base," +
            """"pre_correction_active_array_size":[$preArr],""" +
            """"active_array_size":[$actArr],""" +
            """"physical_size_mm":[$physMm],""" +
            """"focal_lengths_mm":[$focals],""" +
            """"scaler_crop_region":[$crop],""" +
            """"sensor_orientation_deg":${geom.sensorOrientationDeg},""" +
            """"distortion_correction_mode":"${escapeJson(geom.distortionCorrectionMode)}"}"""
    }

    private fun escapeJson(value: String): String =
        buildString(value.length) {
            for (ch in value) {
                when {
                    ch == '\\' -> append("\\\\")
                    ch == '"' -> append("\\\"")
                    ch == '\n' -> append("\\n")
                    ch == '\r' -> append("\\r")
                    ch == '\t' -> append("\\t")
                    ch.code < CONTROL_CHAR_LIMIT -> append(String.format(Locale.US, "\\u%04x", ch.code))
                    else -> append(ch)
                }
            }
        }

    private fun formatFloat(value: Float): String =
        if (value.isFinite()) String.format(Locale.US, "%.6f", value) else "0.000000"

    private fun formatDouble(value: Double): String =
        if (value.isFinite()) String.format(Locale.US, "%.6f", value) else "0.000000"

    companion object {
        private const val CONTROL_CHAR_LIMIT = 0x20
    }
}
