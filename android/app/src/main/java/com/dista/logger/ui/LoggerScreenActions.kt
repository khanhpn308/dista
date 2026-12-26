package com.dista.logger.ui

import com.dista.logger.platform.session.LoggerMode

data class LoggerScreenActions(
    val onRequestPermissions: () -> Unit,
    val onOpenSettings: () -> Unit,
    val onSelectMode: (LoggerMode) -> Unit,
    val onSelectMeasurementMode: (Boolean) -> Unit,
    val onSelectOutput: (Int) -> Unit,
    val onSelectInput: (Int) -> Unit,
    val onToggleRecording: () -> Unit,
)
