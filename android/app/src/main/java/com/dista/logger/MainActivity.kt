package com.dista.logger

import android.Manifest
import android.content.Intent
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.provider.Settings
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.activity.viewModels
import androidx.compose.material3.MaterialTheme
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.dista.logger.ui.LoggerScreen
import com.dista.logger.ui.LoggerScreenActions
import com.dista.logger.ui.LoggerViewModel

class MainActivity : ComponentActivity() {
    private val viewModel: LoggerViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContent {
            val state by viewModel.uiState.collectAsStateWithLifecycle()
            val permissionLauncher =
                rememberLauncherForActivityResult(
                    contract = ActivityResultContracts.RequestMultiplePermissions(),
                ) {
                    viewModel.refreshPermissions()
                }

            LaunchedEffect(Unit) {
                viewModel.refreshPermissions()
            }

            MaterialTheme {
                LoggerScreen(
                    state = state,
                    actions =
                        LoggerScreenActions(
                            onRequestPermissions = {
                                val permissions =
                                    mutableListOf(Manifest.permission.RECORD_AUDIO, Manifest.permission.CAMERA)
                                if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) {
                                    permissions += Manifest.permission.WRITE_EXTERNAL_STORAGE
                                }
                                permissionLauncher.launch(permissions.toTypedArray())
                            },
                            onOpenSettings = {
                                val intent =
                                    Intent(
                                        Settings.ACTION_APPLICATION_DETAILS_SETTINGS,
                                        Uri.fromParts("package", packageName, null),
                                    )
                                startActivity(intent)
                            },
                            onSelectMode = viewModel::selectMode,
                            onSelectMeasurementMode = viewModel::selectMeasurementMode,
                            onSelectOutput = viewModel::selectOutputRoute,
                            onSelectInput = viewModel::selectInputRoute,
                            onToggleRecording = viewModel::toggleRecording,
                        ),
                )
            }
        }
    }

    override fun onResume() {
        super.onResume()
        viewModel.refreshPermissions()
    }
}
