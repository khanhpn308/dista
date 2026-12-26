package com.dista.logger.ui

import android.app.Application
import android.os.SystemClock
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.dista.logger.platform.audio.AudioRouteOption
import com.dista.logger.platform.audio.NativeAudioLogger
import com.dista.logger.platform.session.AudioCaptureConfig
import com.dista.logger.platform.session.LoggerMode
import com.dista.logger.platform.session.MeasurementResult
import com.dista.logger.platform.session.SessionCoordinator
import kotlinx.coroutines.Job
import kotlinx.coroutines.asCoroutineDispatcher
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.util.concurrent.Executors

data class LoggerUiState(
    val mode: LoggerMode = LoggerMode.SONAR_UP_DOWN,
    val measurementMode: Boolean = true,
    val isProcessing: Boolean = false,
    val progress: Float = 0f,
    val measurement: MeasurementResult? = null,
    val isRecording: Boolean = false,
    val hasPermissions: Boolean = false,
    val supportsUnprocessed: Boolean = false,
    val outputRoutes: List<AudioRouteOption> = emptyList(),
    val inputRoutes: List<AudioRouteOption> = emptyList(),
    val selectedOutputId: Int = 0,
    val selectedInputId: Int = 0,
    val sessionDirPath: String? = null,
    val audioStatusJson: String = "{}",
    val cameraFrames: Long = 0L,
    val imuSamples: Long = 0L,
    val errorMessage: String? = null,
)

class LoggerViewModel(
    application: Application,
) : AndroidViewModel(application) {
    // Dedicated single-thread executor serializes all lifecycle & JNI calls off the Main thread.
    private val sessionExecutor = Executors.newSingleThreadExecutor()
    private val sessionDispatcher = sessionExecutor.asCoroutineDispatcher()
    private val coordinator = SessionCoordinator(application.applicationContext)
    private var pollJob: Job? = null

    private val mutableState = MutableStateFlow(initialState(application))
    val uiState: StateFlow<LoggerUiState> = mutableState.asStateFlow()

    private fun initialState(application: Application): LoggerUiState =
        LoggerUiState(
            hasPermissions = coordinator.hasRequiredPermissions(),
            supportsUnprocessed = NativeAudioLogger.supportsUnprocessed(application),
            outputRoutes = NativeAudioLogger.listOutputRoutes(application),
            inputRoutes = NativeAudioLogger.listInputRoutes(application),
        )

    fun refreshPermissions() {
        mutableState.update { it.copy(hasPermissions = coordinator.hasRequiredPermissions()) }
    }

    fun selectMeasurementMode(measure: Boolean) {
        if (!mutableState.value.isRecording && !mutableState.value.isProcessing) {
            mutableState.update {
                it.copy(measurementMode = measure, mode = LoggerMode.SONAR_UP_DOWN, measurement = null, progress = 0f)
            }
        }
    }

    fun selectMode(mode: LoggerMode) {
        if (!mutableState.value.isRecording && !mutableState.value.isProcessing) {
            mutableState.update { it.copy(mode = mode) }
        }
    }

    fun selectOutputRoute(deviceId: Int) {
        if (!mutableState.value.isRecording && !mutableState.value.isProcessing) {
            mutableState.update { it.copy(selectedOutputId = deviceId) }
        }
    }

    fun selectInputRoute(deviceId: Int) {
        if (!mutableState.value.isRecording && !mutableState.value.isProcessing) {
            mutableState.update { it.copy(selectedInputId = deviceId) }
        }
    }

    fun toggleRecording() {
        if (mutableState.value.isProcessing) return
        if (mutableState.value.isRecording) {
            stopRecording()
        } else {
            startRecording()
        }
    }

    private fun startRecording() {
        val current = mutableState.value
        val config =
            AudioCaptureConfig(
                mode = if (current.measurementMode) LoggerMode.SONAR_UP_DOWN else current.mode,
                inputDeviceId = current.selectedInputId,
                outputDeviceId = current.selectedOutputId,
            )
        mutableState.update { it.copy(isProcessing = true, measurement = null, progress = 0f) }
        viewModelScope.launch(sessionDispatcher) {
            val started = coordinator.startSession(config, current.measurementMode)
            val snap = coordinator.snapshot()
            mutableState.update {
                it.copy(
                    isRecording = started && snap.isRecording,
                    isProcessing = false,
                    hasPermissions = coordinator.hasRequiredPermissions(),
                    sessionDirPath = snap.sessionDirPath,
                    audioStatusJson = snap.audioStatusJson,
                    errorMessage = if (started) snap.lastError else (snap.lastError ?: "Start failed"),
                )
            }
            if (started) {
                startPolling()
            }
        }
    }

    private fun stopRecording() {
        val measure = mutableState.value.measurementMode
        mutableState.update { it.copy(isProcessing = true, isRecording = false) }
        pollJob?.cancel()
        pollJob = null
        viewModelScope.launch(sessionDispatcher) {
            coordinator.stopSession()
            val result = if (measure) coordinator.finishMeasurement() else null
            val snap = coordinator.snapshot()
            mutableState.update {
                it.copy(
                    isRecording = false,
                    isProcessing = false,
                    measurement = result,
                    progress = if (result != null) 1f else 0f,
                    sessionDirPath = snap.sessionDirPath,
                    audioStatusJson = snap.audioStatusJson,
                    cameraFrames = snap.cameraFrames,
                    imuSamples = snap.imuSamples,
                    errorMessage = snap.lastError,
                )
            }
        }
    }

    private fun startPolling() {
        pollJob?.cancel()
        pollJob =
            viewModelScope.launch(sessionDispatcher) {
                val startedAt = SystemClock.elapsedRealtime()
                while (isActive) {
                    val snap = coordinator.snapshot()
                    val elapsed = SystemClock.elapsedRealtime() - startedAt
                    val measure = mutableState.value.measurementMode
                    mutableState.update {
                        it.copy(
                            isRecording = snap.isRecording,
                            progress =
                                if (measure) (elapsed.toFloat() / MEASURE_DURATION_MS).coerceIn(0f, 1f) else 0f,
                            sessionDirPath = snap.sessionDirPath,
                            audioStatusJson = snap.audioStatusJson,
                            cameraFrames = snap.cameraFrames,
                            imuSamples = snap.imuSamples,
                            errorMessage = snap.lastError,
                        )
                    }
                    if (!snap.isRecording || (measure && elapsed >= MEASURE_DURATION_MS)) {
                        if (measure) stopRecording()
                        break
                    }
                    delay(POLL_INTERVAL_MS)
                }
            }
    }

    override fun onCleared() {
        pollJob?.cancel()
        // Run teardown strictly on the serialized background executor to prevent Main-thread ANR
        // and guarantee no concurrent JNI call races with nativeDestroy().
        sessionExecutor.execute {
            coordinator.close()
        }
        sessionExecutor.shutdown()
        super.onCleared()
    }

    companion object {
        private const val POLL_INTERVAL_MS = 250L
        private const val MEASURE_DURATION_MS = 6_000L
    }
}
