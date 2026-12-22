package com.dista.logger.ui

import android.app.Application
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.dista.logger.platform.audio.AudioRouteOption
import com.dista.logger.platform.audio.NativeAudioLogger
import com.dista.logger.platform.session.AudioCaptureConfig
import com.dista.logger.platform.session.LoggerMode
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

    fun selectMode(mode: LoggerMode) {
        if (!mutableState.value.isRecording) {
            mutableState.update { it.copy(mode = mode) }
        }
    }

    fun selectOutputRoute(deviceId: Int) {
        if (!mutableState.value.isRecording) {
            mutableState.update { it.copy(selectedOutputId = deviceId) }
        }
    }

    fun selectInputRoute(deviceId: Int) {
        if (!mutableState.value.isRecording) {
            mutableState.update { it.copy(selectedInputId = deviceId) }
        }
    }

    fun toggleRecording() {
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
                mode = current.mode,
                inputDeviceId = current.selectedInputId,
                outputDeviceId = current.selectedOutputId,
            )
        viewModelScope.launch(sessionDispatcher) {
            val started = coordinator.startSession(config)
            val snap = coordinator.snapshot()
            mutableState.update {
                it.copy(
                    isRecording = started && snap.isRecording,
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
        pollJob?.cancel()
        pollJob = null
        viewModelScope.launch(sessionDispatcher) {
            coordinator.stopSession()
            val snap = coordinator.snapshot()
            mutableState.update {
                it.copy(
                    isRecording = false,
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
                while (isActive) {
                    val snap = coordinator.snapshot()
                    mutableState.update {
                        it.copy(
                            isRecording = snap.isRecording,
                            sessionDirPath = snap.sessionDirPath,
                            audioStatusJson = snap.audioStatusJson,
                            cameraFrames = snap.cameraFrames,
                            imuSamples = snap.imuSamples,
                            errorMessage = snap.lastError,
                        )
                    }
                    if (!snap.isRecording) {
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
    }
}
