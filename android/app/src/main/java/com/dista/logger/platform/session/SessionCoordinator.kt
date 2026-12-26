package com.dista.logger.platform.session

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.os.Build
import android.util.Log
import androidx.core.content.ContextCompat
import com.dista.logger.platform.audio.NativeAudioLogger
import com.dista.logger.platform.audio.SessionAudioFiles
import com.dista.logger.platform.camera.Camera2Logger
import com.dista.logger.platform.clock.ClockSyncAnchor
import com.dista.logger.platform.imu.ImuLogger
import java.io.File
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

data class CoordinatorSnapshot(
    val isRecording: Boolean,
    val sessionDirPath: String?,
    val audioStatusJson: String,
    val cameraFrames: Long,
    val imuSamples: Long,
    val supportsUnprocessed: Boolean,
    val lastError: String?,
)

class SessionCoordinator(
    private val context: Context,
) : AutoCloseable {
    private val lifecycleLock = Any()
    private val audioLogger = NativeAudioLogger()
    private val cameraLogger = Camera2Logger(context)
    private val imuLogger = ImuLogger(context)

    private var activeSessionDir: File? = null
    private var activeMetadata: SessionMetadata? = null
    private var measurementSession = false
    private val measurement = NativeSessionMeasurement()
    private var recording = false
    private var lastError: String? = null

    fun hasRequiredPermissions(): Boolean {
        val hasAudio =
            ContextCompat.checkSelfPermission(context, Manifest.permission.RECORD_AUDIO) ==
                PackageManager.PERMISSION_GRANTED
        val hasCamera =
            ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) ==
                PackageManager.PERMISSION_GRANTED
        val hasLegacyStorage =
            Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q ||
                ContextCompat.checkSelfPermission(context, Manifest.permission.WRITE_EXTERNAL_STORAGE) ==
                PackageManager.PERMISSION_GRANTED
        return hasAudio && hasCamera && hasLegacyStorage
    }

    fun startSession(
        audioConfig: AudioCaptureConfig,
        measure: Boolean = false,
    ): Boolean =
        synchronized(lifecycleLock) {
            val precheckError = validateStartPreconditions(audioConfig)
            val sessionDir =
                if (precheckError == null) {
                    prepareSessionDir(audioConfig, measure)
                } else {
                    lastError = precheckError
                    null
                }
            val started =
                if (sessionDir != null) {
                    launchSensors(sessionDir, audioConfig)
                } else {
                    false
                }
            if (started) {
                activeSessionDir = sessionDir
                measurementSession = measure
                recording = true
                lastError = null
            }
            started
        }

    fun stopSession() {
        synchronized(lifecycleLock) {
            if (!recording) {
                return
            }
            stopAllSensorsLocked()
            recording = false
        }
    }

    fun finishMeasurement(): MeasurementResult =
        synchronized(lifecycleLock) {
            val directory = activeSessionDir
            val metadata = activeMetadata
            val canFinishMeasurement = !recording && measurementSession
            if (!canFinishMeasurement || directory == null || metadata == null) {
                MeasurementResult(MeasurementStatus.INVALID_CAPTURE)
            } else {
                measurementSession = false
                val measured =
                    try {
                        measurement.measure(directory, metadata)
                    } catch (ex: IOException) {
                        Log.w(TAG, "Unable to read capture", ex)
                        MeasurementResult(MeasurementStatus.INVALID_CAPTURE)
                    }
                val result = MeasurementDiagnostics.publish(context, directory, measured)
                if (!writeMetadata(File(directory, "measurement_result.json"), result.toJson())) {
                    result.withStorageWarning("Unable to save result; raw capture retained")
                } else {
                    val rawFiles = listOf("audio_rx.wav", "camera_luma.bin")
                    val removed =
                        rawFiles
                            .map { name ->
                                val raw = File(directory, name)
                                !raw.exists() || raw.delete()
                            }.all { it }
                    if (removed) result else result.withStorageWarning("Unable to delete some raw capture files")
                }
            }
        }

    fun snapshot(): CoordinatorSnapshot =
        synchronized(lifecycleLock) {
            val audioJson = audioLogger.getStatusJson()
            if (recording && audioJson.contains("\"stream_error\":true")) {
                stopAllSensorsLocked()
                recording = false
                lastError = "Audio stream disconnected or encountered an I/O error"
            }
            CoordinatorSnapshot(
                isRecording = recording,
                sessionDirPath = activeSessionDir?.absolutePath,
                audioStatusJson = audioJson,
                cameraFrames = cameraLogger.getFrameCount(),
                imuSamples = imuLogger.getSampleCount(),
                supportsUnprocessed = NativeAudioLogger.supportsUnprocessed(context),
                lastError = lastError ?: cameraLogger.getLastError() ?: imuLogger.getLastError(),
            )
        }

    override fun close() {
        synchronized(lifecycleLock) {
            stopAllSensorsLocked()
            recording = false
            audioLogger.close()
        }
    }

    private fun stopAllSensorsLocked() {
        audioLogger.stop()
        cameraLogger.stop()
        imuLogger.stop()
    }

    private fun prepareSessionDir(
        audioConfig: AudioCaptureConfig,
        measure: Boolean,
    ): File? {
        val sessionId = buildSessionId(audioConfig.mode)
        val rootDir =
            if (measure) {
                File(context.filesDir, "measurements")
            } else {
                context.getExternalFilesDir("sessions") ?: File(context.filesDir, "sessions")
            }
        val sessionDir = File(rootDir, sessionId)
        if (!sessionDir.mkdirs()) {
            lastError = "Unable to create session directory"
            return null
        }
        return sessionDir
    }

    private fun launchSensors(
        sessionDir: File,
        audioConfig: AudioCaptureConfig,
    ): Boolean {
        val started = startSensorStreams(sessionDir, audioConfig)
        if (!started) {
            return false
        }
        val metadata = buildSessionMetadata(sessionDir.name, audioConfig, audioLogger.getStatusJson())
        if (!writeMetadata(File(sessionDir, "session_meta.json"), metadata.toJson())) {
            stopAllSensorsLocked()
            return false
        }
        activeMetadata = metadata
        return true
    }

    private fun startSensorStreams(
        sessionDir: File,
        audioConfig: AudioCaptureConfig,
    ): Boolean {
        val audioFiles =
            SessionAudioFiles(
                wavFile = File(sessionDir, "audio_rx.wav"),
                anchorsFile = File(sessionDir, "audio_anchors.csv"),
                txMetaFile = File(sessionDir, "audio_tx_meta.csv"),
            )
        var error: String? = null
        if (!audioLogger.start(audioConfig, audioFiles)) {
            error = "Failed to start Oboe full-duplex audio stream"
        } else if (!imuLogger.start(File(sessionDir, "imu.csv"))) {
            audioLogger.stop()
            error = imuLogger.getLastError() ?: "Failed to start IMU logger"
        } else if (!cameraLogger.start(File(sessionDir, "camera_luma.bin"), File(sessionDir, "camera_frames.csv"))) {
            stopAllSensorsLocked()
            error = cameraLogger.getLastError() ?: "Failed to start Camera2 logger"
        }
        if (error != null) {
            lastError = error
            return false
        }
        return true
    }

    private fun validateStartPreconditions(audioConfig: AudioCaptureConfig): String? =
        when {
            recording -> lastError ?: "Session already recording"
            !hasRequiredPermissions() -> "Required microphone, camera or legacy storage permission missing"
            else -> audioConfig.validate().takeIf { it.isNotEmpty() }?.joinToString("; ")
        }

    private fun buildSessionMetadata(
        sessionId: String,
        audioConfig: AudioCaptureConfig,
        audioNegotiatedJson: String,
    ): SessionMetadata {
        val clockAnchor = ClockSyncAnchor.measureMedianAnchor()
        return SessionMetadata(
            sessionId = sessionId,
            mode = audioConfig.mode,
            deviceModel = "${Build.MANUFACTURER} ${Build.MODEL}",
            sdkInt = Build.VERSION.SDK_INT,
            supportsUnprocessed = NativeAudioLogger.supportsUnprocessed(context),
            boottimeAnchorNs = clockAnchor.boottimeNs,
            monotonicAnchorNs = clockAnchor.monotonicNs,
            clockOffsetBoottimeMinusMonotonicNs = clockAnchor.offsetBoottimeMinusMonotonicNs,
            audioConfig = audioConfig,
            cameraMetadata = cameraLogger.queryBackCameraMetadata(),
            audioNegotiatedJson = audioNegotiatedJson,
        )
    }

    private fun buildSessionId(mode: LoggerMode): String {
        val ts = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        return "session_${ts}_${mode.wireName}"
    }

    private fun writeMetadata(
        file: File,
        json: String,
    ): Boolean =
        try {
            file.writeText(json)
            true
        } catch (ex: IOException) {
            lastError = ex.message ?: "Failed writing session metadata"
            Log.w(TAG, "Failed writing session metadata", ex)
            false
        }

    companion object {
        private const val TAG = "DistaSessionCoord"
    }
}
