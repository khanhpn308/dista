package com.dista.logger.platform.vio

import java.nio.ByteBuffer

data class VioFrontendStartConfig(
    val widthPx: Int,
    val heightPx: Int,
    val fxPx: Double,
    val fyPx: Double,
    val cxPx: Double,
    val cyPx: Double,
    val skewPx: Double = 0.0,
    val distortion: List<Double> = List(DISTORTION_COEFF_COUNT) { 0.0 },
    val sensorOrientationDeg: Int = DEFAULT_SENSOR_ORIENTATION_DEG,
    val distortionCorrectionMode: String = "OFF",
    val timestampSource: String = "REALTIME",
) {
    fun validate(): List<String> {
        val errors = mutableListOf<String>()
        if (widthPx <= 0 || heightPx <= 0) errors += "widthPx and heightPx must be positive"
        if (!isPositiveFinite(fxPx) || !isPositiveFinite(fyPx)) {
            errors += "fxPx and fyPx must be finite and positive"
        }
        if (!cxPx.isFinite() || !cyPx.isFinite() || !skewPx.isFinite()) {
            errors += "cxPx, cyPx, and skewPx must be finite"
        }
        if (distortion.size != DISTORTION_COEFF_COUNT || distortion.any { !it.isFinite() }) {
            errors += "distortion must have $DISTORTION_COEFF_COUNT finite coefficients"
        }
        validateMetadata(errors)
        return errors
    }

    private fun validateMetadata(errors: MutableList<String>) {
        if (sensorOrientationDeg !in VALID_ORIENTATIONS_DEG) {
            errors += "sensorOrientationDeg must be one of 0, 90, 180, 270"
        }
        if (distortionCorrectionMode !in VALID_DISTORTION_MODES) {
            errors += "distortionCorrectionMode must be one of OFF, FAST, HIGH_QUALITY"
        }
        if (timestampSource !in VALID_TIMESTAMP_SOURCES) {
            errors += "timestampSource must be one of REALTIME, UNKNOWN"
        }
    }

    private fun isPositiveFinite(value: Double): Boolean = value.isFinite() && value > 0.0

    companion object {
        const val DISTORTION_COEFF_COUNT = 5
        const val DEFAULT_SENSOR_ORIENTATION_DEG = 90
        private val VALID_ORIENTATIONS_DEG = setOf(0, 90, 180, 270)
        private val VALID_DISTORTION_MODES = setOf("OFF", "FAST", "HIGH_QUALITY")
        private val VALID_TIMESTAMP_SOURCES = setOf("REALTIME", "UNKNOWN")
    }
}

data class LumaFrameDescriptor(
    val buffer: ByteBuffer,
    val widthPx: Int,
    val heightPx: Int,
    val rowStride: Int,
    val pixelStride: Int,
    val timestampNs: Long,
)

/**
 * Thread-safe opt-in narrow JNI facade over the off-UI, off-RT C++17 VioFrontendWorker.
 * Uses direct ByteBuffer access for zero-copy luma ingress and never runs on Oboe's RT thread.
 */
class NativeVioFrontend : AutoCloseable {
    private val handleLock = Any()
    private var nativeHandle: Long = nativeCreate()

    private external fun nativeCreate(): Long

    private external fun nativeDestroy(handle: Long)

    @Suppress("LongParameterList")
    private external fun nativeStart(
        handle: Long,
        width: Int,
        height: Int,
        fx: Double,
        fy: Double,
        cx: Double,
        cy: Double,
        skew: Double,
        distortion: DoubleArray,
        sensorOrientationDeg: Int,
        distortionCorrectionMode: String,
        timestampSource: String,
    ): Boolean

    private external fun nativeStop(handle: Long)

    @Suppress("LongParameterList")
    private external fun nativePushLumaDirectBuffer(
        handle: Long,
        buffer: ByteBuffer,
        width: Int,
        height: Int,
        rowStride: Int,
        pixelStride: Int,
        timestampNs: Long,
    ): Boolean

    private external fun nativePushImuSample(
        handle: Long,
        sensorType: Int,
        timestampNs: Long,
        x: Double,
        y: Double,
        z: Double,
    ): Boolean

    private external fun nativeGetStatusJson(handle: Long): String

    fun start(config: VioFrontendStartConfig): Boolean {
        val errors = config.validate()
        require(errors.isEmpty()) { errors.joinToString("; ") }
        return synchronized(handleLock) {
            check(nativeHandle != 0L) { "NativeVioFrontend is already closed" }
            nativeStart(
                handle = nativeHandle,
                width = config.widthPx,
                height = config.heightPx,
                fx = config.fxPx,
                fy = config.fyPx,
                cx = config.cxPx,
                cy = config.cyPx,
                skew = config.skewPx,
                distortion = config.distortion.toDoubleArray(),
                sensorOrientationDeg = config.sensorOrientationDeg,
                distortionCorrectionMode = config.distortionCorrectionMode,
                timestampSource = config.timestampSource,
            )
        }
    }

    fun stop() {
        synchronized(handleLock) {
            if (nativeHandle != 0L) {
                nativeStop(nativeHandle)
            }
        }
    }

    fun pushLumaFrame(frame: LumaFrameDescriptor): Boolean {
        require(frame.buffer.isDirect) { "Luma ByteBuffer must be direct" }
        return synchronized(handleLock) {
            if (nativeHandle == 0L) {
                false
            } else {
                nativePushLumaDirectBuffer(
                    handle = nativeHandle,
                    buffer = frame.buffer,
                    width = frame.widthPx,
                    height = frame.heightPx,
                    rowStride = frame.rowStride,
                    pixelStride = frame.pixelStride,
                    timestampNs = frame.timestampNs,
                )
            }
        }
    }

    fun pushImuSample(
        sensorType: Int,
        timestampNs: Long,
        x: Double,
        y: Double,
        z: Double,
    ): Boolean =
        synchronized(handleLock) {
            if (nativeHandle == 0L) {
                false
            } else {
                nativePushImuSample(nativeHandle, sensorType, timestampNs, x, y, z)
            }
        }

    fun getStatusJson(): String =
        synchronized(handleLock) {
            if (nativeHandle != 0L) nativeGetStatusJson(nativeHandle) else "{}"
        }

    override fun close() {
        synchronized(handleLock) {
            if (nativeHandle != 0L) {
                val handle = nativeHandle
                nativeHandle = 0L
                nativeDestroy(handle)
            }
        }
    }

    companion object {
        const val SENSOR_TYPE_ACC = 0
        const val SENSOR_TYPE_GYRO = 1

        init {
            System.loadLibrary("dista_logger_jni")
        }
    }
}
