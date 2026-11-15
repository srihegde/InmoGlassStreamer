package com.example.reconstruction.logging

import android.content.Context
import android.os.Debug
import android.os.PowerManager
import android.system.Os
import android.system.OsConstants
import java.io.File
import java.util.Locale

/**
 * The phone's load for utilization.csv, one [sample] (a CSV line in [LogKind.UTILIZATION]'s columns) at
 * a time, about once a second while a run is logged:
 * - `phoneNs`: [clock], the phone's elapsedRealtimeNanos;
 * - `cpuApp`: the app's CPU time ([cpuNs], user and system, all threads) over the time since the previous
 *   sample, in cores: 1.5 is one and a half cores busy. Empty in the first sample, which has nothing to
 *   compare with;
 * - `memAppBytes`: the app's memory, [memBytes] (the app passes its PSS);
 * - `thermalStatus` and `thermalHeadroom`: [thermal], PowerManager's status (0 none to 6 shutdown) and
 *   headroom (1.0 is where throttling starts), if known;
 * - `gpu`: the GPU's busy percentage from [gpu], or "unavailable" when Android doesn't let an app read
 *   it (most phones, without root).
 *
 * A figure that can't be read (a negative number, NaN or null) leaves its cell empty. The total CPU and
 * the NPU have no column: Android doesn't let apps read either (see run.json's "utilization"). Use from
 * one thread.
 */
class UtilizationSampler(
    private val clock: () -> Long,
    private val cpuNs: () -> Long,
    private val memBytes: () -> Long,
    private val thermal: () -> Pair<Int, Float?>,
    private val gpu: () -> String? = { null },
) {
    private var lastPhoneNs = 0L
    private var lastCpuNs = -1L

    fun sample(): String {
        val now = clock()
        val cpu = cpuNs()
        val cpuApp = if (cpu >= 0 && lastCpuNs >= 0 && now > lastPhoneNs) decimal((cpu - lastCpuNs).toDouble() / (now - lastPhoneNs)) else ""
        lastPhoneNs = now
        lastCpuNs = cpu
        val mem = memBytes().takeIf { it >= 0 }?.toString().orEmpty()
        val (status, headroom) = thermal()
        val headroomCell = headroom?.takeIf { it.isFinite() }?.let { decimal(it.toDouble()) }.orEmpty()
        return listOf(now.toString(), cpuApp, mem, status.takeIf { it >= 0 }?.toString().orEmpty(), headroomCell, gpu() ?: UNAVAILABLE)
            .joinToString(",")
    }

    companion object {
        const val UNAVAILABLE = "unavailable"

        /** Where phones that let apps read it keep the GPU's busy percentage (Adreno, Mali). */
        private val GPU_BUSY_FILES = listOf(
            File("/sys/class/kgsl/kgsl-3d0/gpu_busy_percentage"),
            File("/sys/kernel/gpu/gpu_busy"),
            File("/sys/class/misc/mali0/device/utilization"),
        )

        /**
         * This app's sampler: CPU time from /proc/self/stat, memory as its PSS (Debug.getPss, which
         * includes native memory such as ORB-SLAM3's and the depth model's), PowerManager's thermal
         * status and headroom, and the GPU's busy percentage from the file found readable at the first
         * sample, if any (see [lazyGpu]). [clock] is the phone's elapsedRealtimeNanos.
         */
        fun forApp(context: Context, clock: () -> Long): UtilizationSampler {
            val power = context.getSystemService(PowerManager::class.java)
            val ticksPerSecond = Os.sysconf(OsConstants._SC_CLK_TCK).takeIf { it > 0 } ?: DEFAULT_TICKS_PER_SECOND
            val stat = File("/proc/self/stat")
            return UtilizationSampler(
                clock,
                cpuNs = {
                    try {
                        cpuNsFromStat(stat.readText(), ticksPerSecond)
                    } catch (e: Exception) { // unreadable or unexpected
                        -1L
                    }
                },
                memBytes = { Debug.getPss().takeIf { it > 0 }?.let { it * BYTES_PER_KB } ?: -1L },
                thermal = { (power?.currentThermalStatus ?: -1) to power?.getThermalHeadroom(0) },
                gpu = lazyGpu(GPU_BUSY_FILES),
            )
        }

        /**
         * The CPU time, user and system, in a /proc/<pid>/stat line, in nanoseconds: fields 14 and 15, in
         * clock ticks. The second field, the command name in parentheses, may hold spaces and parentheses
         * itself, so the fields are counted from the last ')'.
         */
        fun cpuNsFromStat(line: String, ticksPerSecond: Long): Long {
            val fields = line.substring(line.lastIndexOf(')') + 1).trim().split(WHITESPACE)
            // fields[0] is field 3 (the state).
            val ticks = fields[UTIME_FIELD - 3].toLong() + fields[STIME_FIELD - 3].toLong()
            return ticks * NS_PER_S / ticksPerSecond
        }

        /**
         * The GPU's busy percentage from the first of [files] readable at the first call, where it is
         * looked for (on the sampler's thread), and from that file only after; null if none was.
         */
        fun lazyGpu(files: List<File>): () -> String? {
            val busy by lazy { findGpuBusyFile(files) }
            return { busy?.let { readGpuBusy(listOf(it)) } }
        }

        /** The first of [files] that can be read and holds a number, or null: the one to sample from then on. */
        fun findGpuBusyFile(files: List<File>): File? = files.firstOrNull { readGpuBusy(listOf(it)) != null }

        /** The first whole number in the first of [files] that can be read and holds one, e.g. "37" from "37 %"; null if none. */
        fun readGpuBusy(files: List<File>): String? {
            for (f in files) {
                val text = try {
                    f.readText()
                } catch (e: Exception) { // missing, or not readable by apps
                    continue
                }
                NUMBER.find(text)?.let { return it.value }
            }
            return null
        }

        private fun decimal(x: Double) = String.format(Locale.ROOT, "%.3f", x)

        private const val UTIME_FIELD = 14
        private const val STIME_FIELD = 15
        private const val NS_PER_S = 1_000_000_000L
        private const val DEFAULT_TICKS_PER_SECOND = 100L
        private const val BYTES_PER_KB = 1024L
        private val WHITESPACE = Regex("\\s+")
        private val NUMBER = Regex("\\d+")
    }
}
