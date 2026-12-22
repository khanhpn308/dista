package com.dista.logger.platform.camera

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.ImageFormat
import android.hardware.camera2.CameraAccessException
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CaptureRequest
import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import com.dista.logger.platform.session.CameraMetadataSnapshot
import java.io.BufferedOutputStream
import java.io.BufferedWriter
import java.io.File
import java.io.FileOutputStream
import java.io.FileWriter
import java.io.IOException
import java.util.Locale
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference

/**
 * Logs Camera2 YUV_420_888 luma planes (640x480) on a dedicated HandlerThread.
 * Disables EIS/OIS/NR where supported and guarantees Image.close() in try/finally.
 */
class Camera2Logger(
    private val context: Context,
) {
    private var handlerThread: HandlerThread? = null
    private var handler: Handler? = null
    private var cameraDevice: CameraDevice? = null
    private var captureSession: CameraCaptureSession? = null
    private var imageReader: ImageReader? = null
    private var lumaStream: BufferedOutputStream? = null
    private var framesWriter: BufferedWriter? = null
    private var rowScratch: ByteArray = ByteArray(TARGET_WIDTH)
    private val frameCount = AtomicLong(0L)
    private val lastError = AtomicReference<String?>(null)

    fun queryBackCameraMetadata(): CameraMetadataSnapshot? {
        val manager = context.getSystemService(Context.CAMERA_SERVICE) as? CameraManager ?: return null
        return try {
            val camId = selectBackCameraId(manager) ?: return null
            val chars = manager.getCameraCharacteristics(camId)
            val tsSource =
                when (chars.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE)) {
                    CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME -> "REALTIME"
                    else -> "UNKNOWN"
                }
            val intr = chars.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)?.toList().orEmpty()
            val dist = chars.get(CameraCharacteristics.LENS_DISTORTION)?.toList().orEmpty()
            CameraMetadataSnapshot(
                cameraId = camId,
                widthPx = TARGET_WIDTH,
                heightPx = TARGET_HEIGHT,
                timestampSource = tsSource,
                intrinsics = intr,
                distortion = dist,
            )
        } catch (ex: CameraAccessException) {
            lastError.set(ex.message)
            Log.w(TAG, "Unable to query camera characteristics", ex)
            null
        }
    }

    @SuppressLint("MissingPermission")
    fun start(
        lumaFile: File,
        framesCsvFile: File,
    ): Boolean {
        val manager = context.getSystemService(Context.CAMERA_SERVICE) as? CameraManager ?: return false
        val camId =
            try {
                selectBackCameraId(manager)
            } catch (ex: CameraAccessException) {
                lastError.set(ex.message)
                Log.w(TAG, "Unable to enumerate cameras", ex)
                null
            } ?: return false

        val thread = HandlerThread("DistaCameraThread").apply { start() }
        val bgHandler = Handler(thread.looper)
        handlerThread = thread
        handler = bgHandler
        frameCount.set(0L)
        lastError.set(null)

        lumaStream = BufferedOutputStream(FileOutputStream(lumaFile), LUMA_BUFFER_BYTES)
        framesWriter =
            BufferedWriter(FileWriter(framesCsvFile)).apply {
                write("frame_id,t_boottime_ns,width,height\n")
            }

        val reader =
            ImageReader.newInstance(
                TARGET_WIDTH,
                TARGET_HEIGHT,
                ImageFormat.YUV_420_888,
                MAX_IMAGES,
            )
        reader.setOnImageAvailableListener(::onImageAvailable, bgHandler)
        imageReader = reader

        return try {
            manager.openCamera(camId, stateCallback(reader, bgHandler), bgHandler)
            true
        } catch (ex: CameraAccessException) {
            lastError.set(ex.message)
            Log.w(TAG, "Camera open failed", ex)
            stop()
            false
        } catch (ex: SecurityException) {
            lastError.set(ex.message)
            Log.w(TAG, "Camera permission denied", ex)
            stop()
            false
        }
    }

    fun stop() {
        try {
            captureSession?.close()
        } catch (ex: CameraAccessException) {
            Log.w(TAG, "Error closing capture session", ex)
        }
        captureSession = null
        cameraDevice?.close()
        cameraDevice = null
        imageReader?.close()
        imageReader = null

        try {
            lumaStream?.flush()
            lumaStream?.close()
            framesWriter?.flush()
            framesWriter?.close()
        } catch (ex: IOException) {
            lastError.set(ex.message)
            Log.w(TAG, "Error closing camera output files", ex)
        }
        lumaStream = null
        framesWriter = null

        handlerThread?.quitSafely()
        handlerThread?.join(THREAD_JOIN_TIMEOUT_MS)
        handlerThread = null
        handler = null
    }

    fun getFrameCount(): Long = frameCount.get()

    fun getLastError(): String? = lastError.get()

    private fun selectBackCameraId(manager: CameraManager): String? =
        manager.cameraIdList.firstOrNull { id ->
            val facing = manager.getCameraCharacteristics(id).get(CameraCharacteristics.LENS_FACING)
            facing == CameraCharacteristics.LENS_FACING_BACK
        } ?: manager.cameraIdList.firstOrNull()

    private fun stateCallback(
        reader: ImageReader,
        bgHandler: Handler,
    ): CameraDevice.StateCallback =
        object : CameraDevice.StateCallback() {
            override fun onOpened(camera: CameraDevice) {
                cameraDevice = camera
                startRepeatingCapture(camera, reader, bgHandler)
            }

            override fun onDisconnected(camera: CameraDevice) {
                camera.close()
                cameraDevice = null
            }

            override fun onError(
                camera: CameraDevice,
                error: Int,
            ) {
                lastError.set("CameraDevice error=$error")
                camera.close()
                cameraDevice = null
            }
        }

    @Suppress("DEPRECATION")
    private fun startRepeatingCapture(
        camera: CameraDevice,
        reader: ImageReader,
        bgHandler: Handler,
    ) {
        try {
            val request =
                camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD).apply {
                    addTarget(reader.surface)
                    set(
                        CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                        CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF,
                    )
                    set(
                        CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                        CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF,
                    )
                    set(CaptureRequest.NOISE_REDUCTION_MODE, CaptureRequest.NOISE_REDUCTION_MODE_OFF)
                }
            camera.createCaptureSession(
                listOf(reader.surface),
                object : CameraCaptureSession.StateCallback() {
                    override fun onConfigured(session: CameraCaptureSession) {
                        captureSession = session
                        try {
                            session.setRepeatingRequest(request.build(), null, bgHandler)
                        } catch (ex: CameraAccessException) {
                            lastError.set(ex.message)
                            Log.w(TAG, "Repeating request failed", ex)
                        }
                    }

                    override fun onConfigureFailed(session: CameraCaptureSession) {
                        lastError.set("CameraCaptureSession configuration failed")
                        Log.w(TAG, "Camera capture session configuration failed")
                    }
                },
                bgHandler,
            )
        } catch (ex: CameraAccessException) {
            lastError.set(ex.message)
            Log.w(TAG, "Capture session setup failed", ex)
        }
    }

    private fun onImageAvailable(reader: ImageReader) {
        val image = reader.acquireLatestImage() ?: return
        try {
            writeLumaPlane(image)
        } finally {
            image.close()
        }
    }

    private fun writeLumaPlane(image: Image) {
        val out = lumaStream ?: return
        val csv = framesWriter ?: return
        val yPlane = image.planes[0]
        val buf = yPlane.buffer
        val rowStride = yPlane.rowStride
        val pixelStride = yPlane.pixelStride
        if (rowScratch.size != image.width) {
            rowScratch = ByteArray(image.width)
        }

        try {
            for (row in 0 until image.height) {
                val base = row * rowStride
                if (pixelStride == 1) {
                    buf.position(base)
                    buf.get(rowScratch, 0, image.width)
                } else {
                    for (col in 0 until image.width) {
                        rowScratch[col] = buf.get(base + col * pixelStride)
                    }
                }
                out.write(rowScratch, 0, image.width)
            }
            val id = frameCount.incrementAndGet()
            csv.write(String.format(Locale.US, "%d,%d,%d,%d\n", id, image.timestamp, image.width, image.height))
        } catch (ex: IOException) {
            lastError.set(ex.message)
            Log.w(TAG, "Failed writing camera luma frame", ex)
        }
    }

    companion object {
        private const val TAG = "DistaCamera2Logger"
        private const val TARGET_WIDTH = 640
        private const val TARGET_HEIGHT = 480
        private const val MAX_IMAGES = 3
        private const val LUMA_BUFFER_BYTES = 65_536
        private const val THREAD_JOIN_TIMEOUT_MS = 1_000L
    }
}
