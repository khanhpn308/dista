package com.dista.logger.platform.imu

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.io.IOException
import java.util.Locale
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference

/**
 * Logs TYPE_ACCELEROMETER, TYPE_GYROSCOPE, and optional TYPE_AMBIENT_TEMPERATURE
 * on a dedicated HandlerThread using native CLOCK_BOOTTIME timestamps (200-400 Hz target).
 */
class ImuLogger(
    private val context: Context,
) : SensorEventListener {
    private var sensorManager: SensorManager? = null
    private var handlerThread: HandlerThread? = null
    private var writer: BufferedWriter? = null
    private val sampleCount = AtomicLong(0L)
    private val lastError = AtomicReference<String?>(null)

    @Volatile
    private var lastTimestampNs: Long = -1L

    fun start(outputFile: File): Boolean {
        val manager = context.getSystemService(Context.SENSOR_SERVICE) as? SensorManager ?: return false
        val accel = manager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
        val gyro = manager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
        val temp = manager.getDefaultSensor(Sensor.TYPE_AMBIENT_TEMPERATURE)
        if (accel == null && gyro == null) {
            return false
        }

        val thread = HandlerThread("DistaImuThread").apply { start() }
        val handler = Handler(thread.looper)
        val buffered =
            BufferedWriter(FileWriter(outputFile)).apply {
                write("t_boottime_ns,sensor_type,x,y,z\n")
            }

        sensorManager = manager
        handlerThread = thread
        writer = buffered
        sampleCount.set(0L)
        lastTimestampNs = -1L

        // Target ~250 Hz (4000 us); falls back gracefully to device fastest rate.
        accel?.let { manager.registerListener(this, it, TARGET_SAMPLING_PERIOD_US, handler) }
        gyro?.let { manager.registerListener(this, it, TARGET_SAMPLING_PERIOD_US, handler) }
        temp?.let { manager.registerListener(this, it, SensorManager.SENSOR_DELAY_NORMAL, handler) }
        return true
    }

    fun stop() {
        sensorManager?.unregisterListener(this)
        sensorManager = null
        try {
            writer?.flush()
            writer?.close()
        } catch (ex: IOException) {
            lastError.set(ex.message)
            Log.w(TAG, "Failed closing IMU log writer", ex)
        }
        writer = null
        handlerThread?.quitSafely()
        handlerThread?.join(THREAD_JOIN_TIMEOUT_MS)
        handlerThread = null
    }

    fun getSampleCount(): Long = sampleCount.get()

    override fun onSensorChanged(event: SensorEvent) {
        val out = writer ?: return
        val sensorLabel =
            when (event.sensor.type) {
                Sensor.TYPE_ACCELEROMETER -> "acc"
                Sensor.TYPE_GYROSCOPE -> "gyro"
                Sensor.TYPE_AMBIENT_TEMPERATURE -> "temp"
                else -> return
            }
        val ts = event.timestamp
        if (ts < lastTimestampNs && sensorLabel != "temp") {
            return
        }
        if (sensorLabel != "temp") {
            lastTimestampNs = ts
        }
        val x = event.values.getOrElse(0) { 0f }
        val y = event.values.getOrElse(1) { 0f }
        val z = event.values.getOrElse(2) { 0f }
        try {
            out.write(String.format(Locale.US, "%d,%s,%.6f,%.6f,%.6f\n", ts, sensorLabel, x, y, z))
            sampleCount.incrementAndGet()
        } catch (ex: IOException) {
            lastError.set(ex.message)
            Log.w(TAG, "Failed writing IMU sample", ex)
        }
    }

    override fun onAccuracyChanged(
        sensor: Sensor?,
        accuracy: Int,
    ) = Unit

    fun getLastError(): String? = lastError.get()

    companion object {
        private const val TAG = "DistaImuLogger"
        private const val TARGET_SAMPLING_PERIOD_US = 4_000
        private const val THREAD_JOIN_TIMEOUT_MS = 1_000L
    }
}
