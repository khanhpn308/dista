package com.dista.logger

import com.dista.logger.platform.imu.PerSensorMonotonicGate
import com.dista.logger.platform.session.AudioCaptureConfig
import com.dista.logger.platform.session.CameraMetadataSnapshot
import com.dista.logger.platform.session.CameraSensorGeometry
import com.dista.logger.platform.session.LoggerMode
import com.dista.logger.platform.session.SessionMetadata
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class SessionModelsTest {
    @Test
    fun defaultAudioCaptureConfigIsValid() {
        val cfg = AudioCaptureConfig()
        assertTrue(cfg.validate().isEmpty())
        assertEquals(48_000, cfg.sampleRateHz)
        assertEquals(0.040, cfg.chirpDurationS, 1e-9)
        assertEquals(0.040, cfg.interChirpGapS, 1e-9)
        assertEquals(0.160, cfg.periodS, 1e-9)
    }

    @Test
    fun rejectsBandAboveNyquistAndInvalidAmplitude() {
        val cfg =
            AudioCaptureConfig(
                sampleRateHz = 48_000,
                f0Hz = 21_000.0,
                bandwidthHz = 5_000.0,
                amplitude = 1.5,
            )
        val errors = cfg.validate()
        assertFalse(errors.isEmpty())
        assertEquals(2, errors.size)
    }

    @Test
    fun rejectsNonFiniteAndExcessiveDurationValuesInAudioConfig() {
        val cfg =
            AudioCaptureConfig(
                f0Hz = Double.NaN,
                amplitude = Double.NaN,
                periodS = Double.POSITIVE_INFINITY,
            )
        assertEquals(3, cfg.validate().size)

        val badSweep = AudioCaptureConfig(sweepDurationS = Double.NaN)
        assertEquals(1, badSweep.validate().size)

        val excessivePeriod = AudioCaptureConfig(periodS = AudioCaptureConfig.MAX_PERIOD_S + 1.0)
        assertEquals(1, excessivePeriod.validate().size)
    }

    @Test
    fun perSensorMonotonicGateAllowsInterleavedAccelAndGyro() {
        val gate = PerSensorMonotonicGate()
        val accel = 1
        val gyro = 4
        assertTrue(gate.accept(gyro, 1_000L))
        // Interleaved accel sample with earlier timestamp than gyro MUST be accepted.
        assertTrue(gate.accept(accel, 950L))
        assertTrue(gate.accept(gyro, 1_004L))
        assertTrue(gate.accept(accel, 954L))
        // Out-of-order sample for the SAME sensor MUST be rejected.
        assertFalse(gate.accept(accel, 900L))
        assertFalse(gate.accept(gyro, 1_000L))
    }

    @Test
    fun sessionMetadataSerializesClockAndCameraFields() {
        val meta =
            SessionMetadata(
                sessionId = "session_test",
                mode = LoggerMode.PROFILING_SWEEP,
                deviceModel = "Pixel \"Test\"\u0007",
                sdkInt = 35,
                supportsUnprocessed = true,
                boottimeAnchorNs = 1000L,
                monotonicAnchorNs = 900L,
                clockOffsetBoottimeMinusMonotonicNs = 100L,
                audioConfig = AudioCaptureConfig(mode = LoggerMode.PROFILING_SWEEP),
                cameraMetadata =
                    CameraMetadataSnapshot(
                        cameraId = "0",
                        widthPx = 640,
                        heightPx = 480,
                        timestampSource = "REALTIME",
                        intrinsics = listOf(500f, 500f, 320f, 240f, 0f),
                        distortion = listOf(0f, 0f, 0f, 0f, 0f),
                        geometry =
                            CameraSensorGeometry(
                                preCorrectionActiveArraySize = listOf(4000, 3000),
                                activeArraySize = listOf(4000, 3000),
                                physicalSizeMm = listOf(6.4f, 4.8f),
                                focalLengthsMm = listOf(4.71f),
                                scalerCropRegion = listOf(0, 0, 4000, 3000),
                                sensorOrientationDeg = 90,
                                distortionCorrectionMode = "OFF",
                            ),
                    ),
                audioNegotiatedJson = """{"input_device_id":21,"output_device_id":3}""",
            )
        val json = meta.toJson()
        assertTrue(json.contains(""""schema_version": 2"""))
        assertTrue(json.contains(""""mode": "profiling_sweep""""))
        assertTrue(json.contains(""""clock_offset_boottime_minus_monotonic_ns": 100"""))
        assertTrue(json.contains(""""audio_negotiated": {"input_device_id":21,"output_device_id":3}"""))
        assertTrue(json.contains(""""timestamp_source":"REALTIME""""))
        assertTrue(json.contains(""""pre_correction_active_array_size":[4000,3000]"""))
        assertTrue(json.contains(""""active_array_size":[4000,3000]"""))
        assertTrue(json.contains(""""physical_size_mm":[6.400000,4.800000]"""))
        assertTrue(json.contains(""""focal_lengths_mm":[4.710000]"""))
        assertTrue(json.contains(""""scaler_crop_region":[0,0,4000,3000]"""))
        assertTrue(json.contains(""""sensor_orientation_deg":90"""))
        assertTrue(json.contains(""""distortion_correction_mode":"OFF""""))
        assertTrue(json.contains("""Pixel \"Test\"\u0007"""))
    }

    @Test
    fun sessionMetadataAllowsNullCameraGeometry() {
        val meta =
            SessionMetadata(
                sessionId = "session_v1_compat",
                mode = LoggerMode.SONAR_UP_DOWN,
                deviceModel = "TestDevice",
                sdkInt = 30,
                supportsUnprocessed = true,
                boottimeAnchorNs = 100L,
                monotonicAnchorNs = 90L,
                clockOffsetBoottimeMinusMonotonicNs = 10L,
                audioConfig = AudioCaptureConfig(),
                cameraMetadata =
                    CameraMetadataSnapshot(
                        cameraId = "0",
                        widthPx = 640,
                        heightPx = 480,
                        timestampSource = "REALTIME",
                        intrinsics = listOf(500f, 500f, 320f, 240f, 0f),
                        distortion = listOf(0f, 0f, 0f, 0f, 0f),
                        geometry = null,
                    ),
            )
        val json = meta.toJson()
        assertTrue(json.contains(""""schema_version": 2"""))
        assertTrue(json.contains(""""lens_distortion":[0.000000,0.000000,0.000000,0.000000,0.000000]}"""))
        assertFalse(json.contains(""""pre_correction_active_array_size""""))
    }

    @Test
    fun rejectsMalformedOrInjectedAudioNegotiatedJson() {
        val base =
            SessionMetadata(
                sessionId = "session_sec",
                mode = LoggerMode.SONAR_UP_DOWN,
                deviceModel = "TestDevice",
                sdkInt = 30,
                supportsUnprocessed = true,
                boottimeAnchorNs = 100L,
                monotonicAnchorNs = 90L,
                clockOffsetBoottimeMinusMonotonicNs = 10L,
                audioConfig = AudioCaptureConfig(),
                cameraMetadata = null,
            )
        assertTrue(base.copy(audioNegotiatedJson = null).toJson().contains(""""audio_negotiated": null"""))
        assertTrue(base.copy(audioNegotiatedJson = "{bad}").toJson().contains(""""audio_negotiated": null"""))
        val injectedJson = base.copy(audioNegotiatedJson = """{},"injected":true,{}""").toJson()
        assertTrue(injectedJson.contains(""""audio_negotiated": null"""))
        val escapedJson = base.copy(audioNegotiatedJson = """{"running":true,"last_error":"ok\"\\"}""").toJson()
        assertTrue(escapedJson.contains(""""audio_negotiated": {"running":true,"last_error":"ok\"\\"}"""))
    }
}
