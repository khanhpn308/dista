package com.dista.logger.platform.session

import android.content.ContentResolver
import android.content.ContentValues
import android.content.Context
import android.net.Uri
import android.os.Build
import android.os.Environment
import android.provider.MediaStore
import android.util.Log
import androidx.annotation.RequiresApi
import java.io.File
import java.io.IOException

internal object MeasurementDiagnostics {
    const val FILE_NAME = "measurement_diagnostics.csv"
    private const val FOLDER = "Dista-Diagnostics"
    private const val TAG = "DistaDiagnostics"

    fun publish(
        context: Context,
        directory: File,
        result: MeasurementResult,
    ): MeasurementResult {
        val source = File(directory, FILE_NAME)
        if (!result.diagnosticsWritten || !source.isFile || source.length() == 0L) {
            return result.withStorageWarning("CSV chẩn đoán chưa được ghi hoàn chỉnh")
        }
        val name = "Dista-${directory.name}-${System.currentTimeMillis()}.csv"
        return try {
            val location =
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
                    publishDownloads(context, source, name)
                } else {
                    publishLegacy(source, name)
                }
            result.copy(diagnosticsLocation = location)
        } catch (ex: IOException) {
            Log.w(TAG, "Unable to publish diagnostics", ex)
            result.withStorageWarning("Không lưu được CSV vào Download/Dista-Diagnostics")
        } catch (ex: SecurityException) {
            Log.w(TAG, "No permission to publish diagnostics", ex)
            result.withStorageWarning("Không có quyền lưu CSV vào Download/Dista-Diagnostics")
        }
    }

    @RequiresApi(Build.VERSION_CODES.Q)
    private fun publishDownloads(
        context: Context,
        source: File,
        name: String,
    ): String {
        val relativePath = "${Environment.DIRECTORY_DOWNLOADS}/$FOLDER/"
        val resolver = context.contentResolver
        val values =
            ContentValues().apply {
                put(MediaStore.MediaColumns.DISPLAY_NAME, name)
                put(MediaStore.MediaColumns.MIME_TYPE, "text/csv")
                put(MediaStore.MediaColumns.RELATIVE_PATH, relativePath)
                put(MediaStore.MediaColumns.IS_PENDING, 1)
            }
        val uri =
            resolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
                ?: throw IOException("Unable to create diagnostics file")
        var published = false
        try {
            writePending(resolver, uri, source)
            published = true
            return "$relativePath$name"
        } finally {
            if (!published) {
                resolver.delete(uri, null, null)
            }
        }
    }

    @RequiresApi(Build.VERSION_CODES.Q)
    private fun writePending(
        resolver: ContentResolver,
        uri: Uri,
        source: File,
    ) {
        val output = resolver.openOutputStream(uri) ?: throw IOException("Unable to open diagnostics file")
        output.use { out -> source.inputStream().use { it.copyTo(out) } }
        val completed = ContentValues().apply { put(MediaStore.MediaColumns.IS_PENDING, 0) }
        if (resolver.update(uri, completed, null, null) != 1) {
            throw IOException("Unable to finalize diagnostics file")
        }
    }

    private fun publishLegacy(
        source: File,
        name: String,
    ): String {
        val folder = File(Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_DOWNLOADS), FOLDER)
        if (!folder.isDirectory && !folder.mkdirs()) {
            throw IOException("Unable to create diagnostics folder")
        }
        val target = File(folder, name)
        source.copyTo(target)
        return target.absolutePath
    }
}
