package com.dista.logger.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import com.dista.logger.platform.audio.AudioRouteOption
import com.dista.logger.platform.session.LoggerMode
import com.dista.logger.platform.session.MeasurementStatus
import java.util.Locale

data class LoggerScreenActions(
    val onRequestPermissions: () -> Unit,
    val onOpenSettings: () -> Unit,
    val onSelectMode: (LoggerMode) -> Unit,
    val onSelectMeasurementMode: (Boolean) -> Unit,
    val onSelectOutput: (Int) -> Unit,
    val onSelectInput: (Int) -> Unit,
    val onToggleRecording: () -> Unit,
)

@Composable
fun LoggerScreen(
    state: LoggerUiState,
    actions: LoggerScreenActions,
) {
    Column(
        modifier =
            Modifier
                .fillMaxSize()
                .verticalScroll(rememberScrollState())
                .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Text("Dista", style = MaterialTheme.typography.headlineLarge)
        Text(
            text = if (state.measurementMode) "Đo khoảng cách • Module C + D" else "Logger cảm biến",
            style = MaterialTheme.typography.bodyMedium,
        )
        MeasurementModeToggle(state, actions.onSelectMeasurementMode)

        CapabilityCard(state = state)

        if (!state.hasPermissions) {
            PermissionCard(
                onRequestPermissions = actions.onRequestPermissions,
                onOpenSettings = actions.onOpenSettings,
            )
        }

        if (state.measurementMode) {
            MeasurementCard(state)
        } else {
            ModeSelectorCard(
                selectedMode = state.mode,
                enabled = !state.isRecording && !state.isProcessing,
                onSelectMode = actions.onSelectMode,
            )
        }

        RouteSelectorCard(
            title = "Speaker Output Route",
            routes = state.outputRoutes,
            selectedId = state.selectedOutputId,
            enabled = !state.isRecording && !state.isProcessing,
            onSelect = actions.onSelectOutput,
        )

        RouteSelectorCard(
            title = "Microphone Input Route",
            routes = state.inputRoutes,
            selectedId = state.selectedInputId,
            enabled = !state.isRecording && !state.isProcessing,
            onSelect = actions.onSelectInput,
        )

        SessionButton(state, actions.onToggleRecording)

        if (!state.measurementMode) StatusCard(state = state) else state.errorMessage?.let { Text(it) }
    }
}

@Composable
private fun MeasurementModeToggle(state: LoggerUiState, onSelectMeasurementMode: (Boolean) -> Unit) {
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedButton(
            onClick = { onSelectMeasurementMode(true) },
            enabled = !state.isRecording && !state.isProcessing && !state.measurementMode,
        ) { Text("Đo khoảng cách") }
        OutlinedButton(
            onClick = { onSelectMeasurementMode(false) },
            enabled = !state.isRecording && !state.isProcessing && state.measurementMode,
        ) { Text("Logger") }
    }
}

@Composable
private fun SessionButton(state: LoggerUiState, onToggleRecording: () -> Unit) {
    Button(
        onClick = onToggleRecording,
        enabled = state.hasPermissions && !state.isProcessing,
        modifier =
            Modifier
                .fillMaxWidth()
                .semantics { contentDescription = if (state.isRecording) "Stop logging" else "Start logging" },
    ) {
        Text(
            when {
                state.isProcessing -> "ĐANG XỬ LÝ"
                state.measurementMode && state.isRecording -> "DỪNG VÀ TÍNH KẾT QUẢ"
                state.measurementMode -> "BẮT ĐẦU ĐO"
                state.isRecording -> "STOP RECORDING"
                else -> "START RECORDING"
            },
        )
    }
}

@Composable
private fun MeasurementCard(state: LoggerUiState) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(modifier = Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            val result = state.measurement
            val distance = result?.distanceM
            Text("Khoảng cách tới tường", style = MaterialTheme.typography.titleMedium)
            Text(
                if (distance == null) "— m" else String.format(Locale.US, "%.3f m", distance),
                style = MaterialTheme.typography.displayMedium,
            )
            if (state.isRecording) {
                LinearProgressIndicator(progress = { state.progress }, modifier = Modifier.fillMaxWidth())
                Text("Giữ yên 1 giây đầu, sau đó giữ hướng máy về tường.")
            } else if (state.isProcessing) {
                Text("Đang xử lý sonar, camera, IMU và hợp nhất Module C…")
            } else if (result != null) {
                val color =
                    if (result.status == MeasurementStatus.OK) {
                        MaterialTheme.colorScheme.primary
                    } else {
                        MaterialTheme.colorScheme.error
                    }
                Text(result.status.message, color = color)
                result.sigmaM?.let { Text(String.format(Locale.US, "Độ lệch chuẩn: %.3f m", it)) }
                Text("Echo chấp nhận: ${result.acousticUpdates} | IMU: ${result.imuUpdates}")
                Text("Keyframe: ${result.keyframes} | Quan sát ảnh: ${result.visualObservations}")
                result.storageWarning?.let { Text(it, color = MaterialTheme.colorScheme.error) }
            } else {
                Text("Hướng máy thẳng vào tường, giữ yên khi bắt đầu. Tự đo trong 6 giây.")
            }
            Text("Kết quả thực nghiệm sau khi xử lý, chưa hiệu chuẩn riêng thiết bị.")
        }
    }
}

@Composable
private fun CapabilityCard(state: LoggerUiState) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(modifier = Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            val unprocText = if (state.supportsUnprocessed) "SUPPORTED" else "NOT REPORTED"
            Text("UNPROCESSED Audio Source: $unprocText", style = MaterialTheme.typography.bodyMedium)
            val permText = if (state.hasPermissions) "GRANTED" else "MISSING"
            Text("Mic + Camera Permissions: $permText", style = MaterialTheme.typography.bodyMedium)
        }
    }
}

@Composable
private fun PermissionCard(
    onRequestPermissions: () -> Unit,
    onOpenSettings: () -> Unit,
) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(modifier = Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("Grant Microphone and Camera permissions to start logging.")
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(onClick = onRequestPermissions) { Text("Grant") }
                OutlinedButton(onClick = onOpenSettings) { Text("Settings") }
            }
        }
    }
}

@Composable
private fun ModeSelectorCard(
    selectedMode: LoggerMode,
    enabled: Boolean,
    onSelectMode: (LoggerMode) -> Unit,
) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(modifier = Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Text("Capture Mode", style = MaterialTheme.typography.titleSmall)
            LoggerMode.entries.forEach { mode ->
                val isSelected = mode == selectedMode
                if (isSelected) {
                    Button(
                        onClick = { onSelectMode(mode) },
                        enabled = enabled,
                        modifier = Modifier.fillMaxWidth(),
                    ) {
                        Text(mode.displayLabel)
                    }
                } else {
                    OutlinedButton(
                        onClick = { onSelectMode(mode) },
                        enabled = enabled,
                        modifier = Modifier.fillMaxWidth(),
                    ) {
                        Text(mode.displayLabel)
                    }
                }
            }
        }
    }
}

@Composable
private fun RouteSelectorCard(
    title: String,
    routes: List<AudioRouteOption>,
    selectedId: Int,
    enabled: Boolean,
    onSelect: (Int) -> Unit,
) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(modifier = Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Text(title, style = MaterialTheme.typography.titleSmall)
            routes.forEach { route ->
                val label = if (route.deviceId == selectedId) "Selected: ${route.label}" else route.label
                OutlinedButton(
                    onClick = { onSelect(route.deviceId) },
                    enabled = enabled,
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Text(label)
                }
            }
        }
    }
}

@Composable
private fun StatusCard(state: LoggerUiState) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(modifier = Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("Session Telemetry", style = MaterialTheme.typography.titleSmall)
            Text("Camera Frames: ${state.cameraFrames}")
            Text("IMU Samples: ${state.imuSamples}")
            Text("Audio JSON: ${state.audioStatusJson}", style = MaterialTheme.typography.bodySmall)
            state.sessionDirPath?.let { path ->
                Text("Saved to: $path", style = MaterialTheme.typography.bodySmall)
            }
            state.errorMessage?.let { err ->
                Text("Error: $err", color = MaterialTheme.colorScheme.error)
            }
        }
    }
}
