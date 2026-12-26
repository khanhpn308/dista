package com.dista.logger.platform.session

import android.os.ParcelFileDescriptor
import android.util.Log
import androidx.annotation.Keep
import org.json.JSONObject
import java.io.File
import java.io.IOException

enum class MeasurementStatus(
    val message: String,
) {
    OK("Có kết quả ước lượng thực nghiệm"),
    INVALID_CAPTURE("Dữ liệu cảm biến hoặc hiệu chuẩn camera chưa đủ"),
    AUDIO_UNAVAILABLE("Không đọc được âm thanh hoặc timestamp âm thanh"),
    NO_ECHO("Không tìm thấy echo đủ chất lượng"),
    STATIC_INITIALIZATION_UNAVAILABLE("Giữ điện thoại yên và thẳng về phía tường khi bắt đầu"),
    BACKEND_FAILED("Module C không xử lý được phiên đo"),
    NO_FUSED_DISTANCE("Chưa có kết quả hợp nhất hợp lệ"),
}

data class MeasurementResult(
    val status: MeasurementStatus,
    val distanceM: Double? = null,
    val sigmaM: Double? = null,
    val sonarFrames: Int = 0,
    val keyframes: Int = 0,
    val acousticUpdates: Int = 0,
    val imuUpdates: Int = 0,
    val visualObservations: Int = 0,
    val storageWarning: String? = null,
    val diagnosticsWritten: Boolean = false,
    val diagnosticsLocation: String? = null,
) {
    fun withStorageWarning(message: String): MeasurementResult =
        copy(storageWarning = listOfNotNull(storageWarning, message).joinToString("; "))

    fun toJson(): String =
        JSONObject()
            .put("status", status.name)
            .put("distance_m", distanceM ?: JSONObject.NULL)
            .put("sigma_m", sigmaM ?: JSONObject.NULL)
            .put("sonar_frames", sonarFrames)
            .put("keyframes", keyframes)
            .put("acoustic_updates", acousticUpdates)
            .put("imu_updates", imuUpdates)
            .put("visual_observations", visualObservations)
            .put("diagnostics_written", diagnosticsWritten)
            .put("diagnostics_location", diagnosticsLocation ?: JSONObject.NULL)
            .toString(2)
}

@Keep
class NativeSessionMeasurement {
    private external fun nativeMeasure(
        fds: IntArray,
        geometry: IntArray,
        camera: DoubleArray,
        audio: DoubleArray,
        clockOffset: Long,
    ): DoubleArray?

    fun measure(
        directory: File,
        metadata: SessionMetadata,
    ): MeasurementResult {
        val cam = metadata.cameraMetadata ?: return MeasurementResult(MeasurementStatus.INVALID_CAPTURE)
        val geo = cam.geometry ?: return MeasurementResult(MeasurementStatus.INVALID_CAPTURE)
        val geometry = geometryValues(cam, geo)
        val camera = calibrationValues(cam, geo)
        val audio = audioValues(metadata.audioConfig)
        val names = listOf("audio_rx.wav", "audio_anchors.csv", "camera_luma.bin", "camera_frames.csv", "imu.csv")
        val files = mutableListOf<ParcelFileDescriptor>()
        var diagnostics: ParcelFileDescriptor? = null
        return try {
            names.forEach {
                files += ParcelFileDescriptor.open(File(directory, it), ParcelFileDescriptor.MODE_READ_ONLY)
            }
            diagnostics = openDiagnostics(directory)
            val result =
                nativeMeasure(
                    (files.map { it.fd } + (diagnostics?.fd ?: -1)).toIntArray(),
                    geometry,
                    camera,
                    audio,
                    metadata.clockOffsetBoottimeMinusMonotonicNs,
                )
            parseResult(result)
        } finally {
            diagnostics?.close()
            files.asReversed().forEach { it.close() }
        }
    }

    private fun openDiagnostics(directory: File): ParcelFileDescriptor? =
        try {
            ParcelFileDescriptor.open(
                File(directory, MeasurementDiagnostics.FILE_NAME),
                ParcelFileDescriptor.MODE_CREATE or ParcelFileDescriptor.MODE_WRITE_ONLY or
                    ParcelFileDescriptor.MODE_TRUNCATE,
            )
        } catch (ex: IOException) {
            Log.w("DistaMeasurement", "Unable to open diagnostics CSV", ex)
            null
        }

    private fun geometryValues(
        cam: CameraMetadataSnapshot,
        geo: CameraSensorGeometry,
    ): IntArray =
        (
            listOf(cam.widthPx, cam.heightPx) +
                geo.preCorrectionActiveArraySize.ifEmpty { geo.activeArraySize }.fixedInts(2) +
                geo.activeArraySize.fixedInts(2) +
                geo.scalerCropRegion.fixedInts(CROP_DIMENSIONS) +
                listOf(
                    geo.sensorOrientationDeg,
                    when (geo.distortionCorrectionMode) {
                        "FAST" -> 1
                        "HIGH_QUALITY" -> 2
                        else -> 0
                    },
                    if (cam.timestampSource == "REALTIME") 0 else 1,
                )
        ).toIntArray()

    private fun calibrationValues(
        cam: CameraMetadataSnapshot,
        geo: CameraSensorGeometry,
    ): DoubleArray =
        (
            cam.intrinsics.fixedDoubles(CALIBRATION_DIMENSIONS) +
                cam.distortion.fixedDoubles(CALIBRATION_DIMENSIONS) +
                listOf(geo.focalLengthsMm.firstOrNull()?.toDouble() ?: 0.0) +
                geo.physicalSizeMm.fixedDoubles(2)
        ).toDoubleArray()

    private fun audioValues(config: AudioCaptureConfig): DoubleArray =
        doubleArrayOf(
            config.sampleRateHz.toDouble(),
            config.f0Hz,
            config.bandwidthHz,
            config.chirpDurationS,
            config.interChirpGapS,
            config.periodS,
            config.amplitude,
        )

    private fun List<Int>.fixedInts(size: Int): List<Int> = if (this.size == size) this else List(size) { 0 }

    private fun List<Float>.fixedDoubles(size: Int): List<Double> =
        if (this.size == size) map { it.toDouble() } else List(size) { 0.0 }

    private fun parseResult(values: DoubleArray?): MeasurementResult {
        if (values == null || values.size != RESULT_SIZE || !values.all { it.isFinite() }) {
            return MeasurementResult(MeasurementStatus.BACKEND_FAILED)
        }
        val status =
            MeasurementStatus.entries.getOrNull(values[STATUS_INDEX].toInt()) ?: MeasurementStatus.BACKEND_FAILED
        if (status == MeasurementStatus.OK && (values[DISTANCE_INDEX] <= 0.0 || values[SIGMA_INDEX] < 0.0)) {
            return MeasurementResult(MeasurementStatus.NO_FUSED_DISTANCE)
        }
        return MeasurementResult(
            status = status,
            distanceM = values[DISTANCE_INDEX].takeIf { status == MeasurementStatus.OK },
            sigmaM = values[SIGMA_INDEX].takeIf { status == MeasurementStatus.OK },
            sonarFrames = values[SONAR_FRAMES_INDEX].toInt(),
            keyframes = values[KEYFRAMES_INDEX].toInt(),
            acousticUpdates = values[ACOUSTIC_UPDATES_INDEX].toInt(),
            imuUpdates = values[IMU_UPDATES_INDEX].toInt(),
            visualObservations = values[VISUAL_OBSERVATIONS_INDEX].toInt(),
            diagnosticsWritten = values[DIAGNOSTICS_WRITTEN_INDEX] == 1.0,
        )
    }

    companion object {
        private const val RESULT_SIZE = 9
        private const val CROP_DIMENSIONS = 4
        private const val CALIBRATION_DIMENSIONS = 5
        private const val STATUS_INDEX = 0
        private const val DISTANCE_INDEX = 1
        private const val SIGMA_INDEX = 2
        private const val SONAR_FRAMES_INDEX = 3
        private const val KEYFRAMES_INDEX = 4
        private const val ACOUSTIC_UPDATES_INDEX = 5
        private const val IMU_UPDATES_INDEX = 6
        private const val VISUAL_OBSERVATIONS_INDEX = 7
        private const val DIAGNOSTICS_WRITTEN_INDEX = 8

        init {
            System.loadLibrary("dista_logger_jni")
        }
    }
}
