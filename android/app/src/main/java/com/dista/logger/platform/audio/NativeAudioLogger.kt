package com.dista.logger.platform.audio

import android.content.Context
import android.media.AudioDeviceInfo
import android.media.AudioManager
import android.os.ParcelFileDescriptor
import com.dista.logger.platform.session.AudioCaptureConfig
import com.dista.logger.platform.session.LoggerMode
import java.io.File

data class AudioRouteOption(
    val deviceId: Int,
    val label: String,
    val typeName: String,
)

data class SessionAudioFiles(
    val wavFile: File,
    val anchorsFile: File,
    val txMetaFile: File,
)

/**
 * Thread-safe narrow JNI facade over the C++17 Oboe full-duplex logger.
 * Passes TOCTOU-safe integer file descriptors via ParcelFileDescriptor (never raw paths).
 */
class NativeAudioLogger : AutoCloseable {
    private val handleLock = Any()
    private var nativeHandle: Long = nativeCreate()

    private external fun nativeCreate(): Long

    private external fun nativeDestroy(handle: Long)

    @Suppress("LongParameterList")
    private external fun nativeStart(
        handle: Long,
        mode: Int,
        sampleRateHz: Int,
        f0Hz: Double,
        bandwidthHz: Double,
        chirpDurationS: Double,
        interChirpGapS: Double,
        sweepStartHz: Double,
        sweepEndHz: Double,
        sweepDurationS: Double,
        periodS: Double,
        amplitude: Double,
        inputDeviceId: Int,
        outputDeviceId: Int,
        wavFd: Int,
        anchorsFd: Int,
        txMetaFd: Int,
    ): Boolean

    private external fun nativeStop(handle: Long)

    private external fun nativeGetStatusJson(handle: Long): String

    fun start(
        config: AudioCaptureConfig,
        files: SessionAudioFiles,
    ): Boolean {
        val validationErrors = config.validate()
        require(validationErrors.isEmpty()) { validationErrors.joinToString("; ") }

        val pfdMode =
            ParcelFileDescriptor.MODE_CREATE or
                ParcelFileDescriptor.MODE_WRITE_ONLY or
                ParcelFileDescriptor.MODE_TRUNCATE

        return synchronized(handleLock) {
            check(nativeHandle != 0L) { "NativeAudioLogger is already closed" }
            ParcelFileDescriptor.open(files.wavFile, pfdMode).use { wavPfd ->
                ParcelFileDescriptor.open(files.anchorsFile, pfdMode).use { anchorsPfd ->
                    ParcelFileDescriptor.open(files.txMetaFile, pfdMode).use { txPfd ->
                        nativeStart(
                            handle = nativeHandle,
                            mode = if (config.mode == LoggerMode.PROFILING_SWEEP) 1 else 0,
                            sampleRateHz = config.sampleRateHz,
                            f0Hz = config.f0Hz,
                            bandwidthHz = config.bandwidthHz,
                            chirpDurationS = config.chirpDurationS,
                            interChirpGapS = config.interChirpGapS,
                            sweepStartHz = config.sweepStartHz,
                            sweepEndHz = config.sweepEndHz,
                            sweepDurationS = config.sweepDurationS,
                            periodS = config.periodS,
                            amplitude = config.amplitude,
                            inputDeviceId = config.inputDeviceId,
                            outputDeviceId = config.outputDeviceId,
                            wavFd = wavPfd.fd,
                            anchorsFd = anchorsPfd.fd,
                            txMetaFd = txPfd.fd,
                        )
                    }
                }
            }
        }
    }

    fun stop() {
        synchronized(handleLock) {
            if (nativeHandle != 0L) {
                nativeStop(nativeHandle)
            }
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
        init {
            System.loadLibrary("dista_logger_jni")
        }

        fun supportsUnprocessed(context: Context): Boolean {
            val audioManager = context.getSystemService(Context.AUDIO_SERVICE) as? AudioManager
            return audioManager?.getProperty(AudioManager.PROPERTY_SUPPORT_AUDIO_SOURCE_UNPROCESSED) == "true"
        }

        fun listOutputRoutes(context: Context): List<AudioRouteOption> {
            val audioManager = context.getSystemService(Context.AUDIO_SERVICE) as? AudioManager ?: return emptyList()
            val builtIn =
                audioManager
                    .getDevices(AudioManager.GET_DEVICES_OUTPUTS)
                    .filter {
                        it.type == AudioDeviceInfo.TYPE_BUILTIN_SPEAKER ||
                            it.type == AudioDeviceInfo.TYPE_BUILTIN_EARPIECE
                    }.map { dev ->
                        val typeLabel =
                            if (dev.type == AudioDeviceInfo.TYPE_BUILTIN_EARPIECE) "Earpiece" else "Bottom Speaker"
                        AudioRouteOption(
                            deviceId = dev.id,
                            label = "$typeLabel (id=${dev.id})",
                            typeName = typeLabel,
                        )
                    }
            return listOf(AudioRouteOption(0, "Default Output", "Default")) + builtIn
        }

        fun listInputRoutes(context: Context): List<AudioRouteOption> {
            val audioManager = context.getSystemService(Context.AUDIO_SERVICE) as? AudioManager ?: return emptyList()
            val builtIn =
                audioManager
                    .getDevices(AudioManager.GET_DEVICES_INPUTS)
                    .filter { it.type == AudioDeviceInfo.TYPE_BUILTIN_MIC }
                    .map { dev ->
                        val addr = dev.address.ifBlank { "default" }
                        AudioRouteOption(
                            deviceId = dev.id,
                            label = "Mic $addr (id=${dev.id})",
                            typeName = "BUILTIN_MIC:$addr",
                        )
                    }
            return listOf(AudioRouteOption(0, "Default Mic", "Default")) + builtIn
        }
    }
}
