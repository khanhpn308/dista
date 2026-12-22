package com.dista.logger.platform.clock

import android.os.SystemClock

data class ClockSyncSample(
    val boottimeNs: Long,
    val monotonicNs: Long,
    val offsetBoottimeMinusMonotonicNs: Long,
)

/**
 * Computes paired (CLOCK_BOOTTIME, CLOCK_MONOTONIC) anchor samples per ADR-001.
 * All Dista streams record canonical t_boottime_ns; the recorded offset lets offline
 * scripts align seamlessly with legacy CLOCK_MONOTONIC logs without sleep drift.
 */
object ClockSyncAnchor {
    private const val DEFAULT_SAMPLES = 5

    fun measureMedianAnchor(sampleCount: Int = DEFAULT_SAMPLES): ClockSyncSample {
        require(sampleCount > 0 && sampleCount % 2 == 1) { "sampleCount must be a positive odd integer" }
        val samples =
            List(sampleCount) {
                val monoBefore = System.nanoTime()
                val bootNs = SystemClock.elapsedRealtimeNanos()
                val monoAfter = System.nanoTime()
                val monoMid = monoBefore + ((monoAfter - monoBefore) / 2L)
                ClockSyncSample(
                    boottimeNs = bootNs,
                    monotonicNs = monoMid,
                    offsetBoottimeMinusMonotonicNs = bootNs - monoMid,
                )
            }
        val sortedOffsets = samples.sortedBy { it.offsetBoottimeMinusMonotonicNs }
        return sortedOffsets[sampleCount / 2]
    }
}
