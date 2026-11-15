package com.example.glass_transmitter

import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.os.BatteryManager
import android.os.Process
import android.os.SystemClock
import android.util.Log
import java.io.File
import java.io.IOException
import org.json.JSONObject

/**
 * Measures the glasses' load for [com.example.streamcore.StreamMessage.GlassesStats], about once a
 * second. App CPU and memory come from /proc; the whole device's CPU from /proc/stat where an app may
 * read it (Android 8 closed it to apps, so it is null unless the vendor left it open); battery level,
 * charging state and temperature from the battery broadcast. Android 9 offers apps no other
 * temperature: the thermal zones are closed to them and the thermal API arrived in Android 10. Rates
 * cover the time since the previous [sample].
 */
class GlassesStatsSampler(
    private val context: Context,
    private val clock: () -> Long = SystemClock::elapsedRealtimeNanos,
) {

    private val cores = Runtime.getRuntime().availableProcessors()
    private var lastNs = clock()
    private var lastCpuMs = Process.getElapsedCpuTime()
    private var lastEncodedBytes = 0L
    private var procStatClosed = false
    private var lastCpuTimes = readCpuTimes()

    /**
     * The stats JSON for now. [link] is null when no phone is connected; [encodedBytes] is the
     * running total of encoded frame bytes, from which the achieved bitrate is worked out.
     */
    fun sample(link: BluetoothSender.LinkStats?, targetBitrate: Int, encodedBytes: Long): String {
        val nowNs = clock()
        val cpuMs = Process.getElapsedCpuTime()
        val intervalNs = (nowNs - lastNs).coerceAtLeast(1)
        val cpuFraction = (cpuMs - lastCpuMs) * 1_000_000.0 / intervalNs / cores
        val achievedBitrate = ((encodedBytes - lastEncodedBytes) * 8 * 1e9 / intervalNs).toInt()
        val cpuTimes = readCpuTimes()
        val cpuTotal = lastCpuTimes?.let { before -> cpuTimes?.let { busyFraction(before, it) } }
        lastNs = nowNs
        lastCpuMs = cpuMs
        lastEncodedBytes = encodedBytes
        lastCpuTimes = cpuTimes

        // A sticky broadcast: passing no receiver just reads its latest value.
        val battery = context.registerReceiver(null, IntentFilter(Intent.ACTION_BATTERY_CHANGED))
        val level = battery?.getIntExtra(BatteryManager.EXTRA_LEVEL, -1) ?: -1
        val scale = battery?.getIntExtra(BatteryManager.EXTRA_SCALE, -1) ?: -1
        val tenthsC = battery?.getIntExtra(BatteryManager.EXTRA_TEMPERATURE, Int.MIN_VALUE) ?: Int.MIN_VALUE
        val plugged = battery?.getIntExtra(BatteryManager.EXTRA_PLUGGED, 0) ?: 0

        return json(
            cpuAppFraction = cpuFraction,
            cpuTotalFraction = cpuTotal,
            memAppBytes = appResidentBytes(),
            tempC = if (tenthsC == Int.MIN_VALUE) null else tenthsC / 10.0,
            batteryPct = if (level >= 0 && scale > 0) level * 100 / scale else -1,
            charging = plugged != 0,
            queueDepth = link?.queueDepth ?: 0,
            queueDrops = link?.queueDrops ?: 0L,
            bytesSent = link?.bytesSent ?: 0L,
            targetBitrate = targetBitrate,
            achievedBitrate = achievedBitrate,
        )
    }

    /** The app's resident memory (VmRSS), or -1 if /proc can't be read. */
    private fun appResidentBytes(): Long = try {
        File("/proc/self/status").useLines { lines ->
            lines.firstOrNull { it.startsWith("VmRSS:") }
                ?.split(Regex("\\s+"))
                ?.getOrNull(1)
                ?.toLongOrNull()
                ?.times(1024)
        } ?: -1L
    } catch (e: IOException) {
        Log.d(TAG, "Could not read /proc/self/status", e)
        -1L
    }

    /** /proc/stat's CPU line, or null where an app can't read it (logged once). */
    private fun readCpuTimes(): CpuTimes? {
        if (procStatClosed) return null
        return try {
            File("/proc/stat").useLines { lines -> lines.firstOrNull()?.let(::cpuTimes) }
        } catch (e: IOException) {
            procStatClosed = true
            Log.i(TAG, "/proc/stat can't be read (${e.message}); GlassesStats cpuTotal stays null")
            null
        }
    }

    /** The whole device's CPU time in clock ticks, from /proc/stat: busy, and all. */
    class CpuTimes(val busy: Long, val total: Long)

    companion object {
        private const val TAG = "GlassesStatsSampler"

        /**
         * /proc/stat's aggregate "cpu" line as [CpuTimes]: user, nice, system, irq, softirq and steal are
         * busy; idle and iowait are not. Null for any other line.
         */
        fun cpuTimes(line: String): CpuTimes? {
            val fields = line.trim().split(Regex("\\s+"))
            if (fields.firstOrNull() != "cpu" || fields.size < 5) return null
            val ticks = fields.drop(1).take(8).map { it.toLongOrNull() ?: return null }
            val idle = ticks[3] + ticks.getOrElse(4) { 0L }
            val total = ticks.sum()
            return CpuTimes(total - idle, total)
        }

        /** The busy share of all cores (0 to 1) between two readings; null if no time passed. */
        fun busyFraction(before: CpuTimes, after: CpuTimes): Double? {
            val total = after.total - before.total
            if (total <= 0) return null
            return ((after.busy - before.busy).toDouble() / total).coerceIn(0.0, 1.0)
        }

        /**
         * The JSON payload. [cpuAppFraction] is the app's share of all cores (0 to 1), [cpuTotalFraction]
         * the whole device's (0 to 1, null where /proc/stat is closed to apps), [memAppBytes] the app's
         * resident memory, [tempC] the battery temperature (null if unknown), [queueDepth] and
         * [queueDrops] the send queue's waiting and dropped frames, [bytesSent] the bytes written on
         * this connection, and the bitrates are in bits per second.
         */
        fun json(
            cpuAppFraction: Double,
            cpuTotalFraction: Double?,
            memAppBytes: Long,
            tempC: Double?,
            batteryPct: Int,
            charging: Boolean,
            queueDepth: Int,
            queueDrops: Long,
            bytesSent: Long,
            targetBitrate: Int,
            achievedBitrate: Int,
        ): String = JSONObject()
            .put("cpuApp", Math.round(cpuAppFraction * 10_000) / 10_000.0)
            .put("cpuTotal", cpuTotalFraction?.let { Math.round(it * 10_000) / 10_000.0 } ?: JSONObject.NULL)
            .put("memApp", memAppBytes)
            .put("tempC", tempC ?: JSONObject.NULL)
            .put("battery", batteryPct)
            .put("charging", charging)
            .put("queueDepth", queueDepth)
            .put("queueDrops", queueDrops)
            .put("bytesSent", bytesSent)
            .put("targetBitrate", targetBitrate)
            .put("achievedBitrate", achievedBitrate)
            .toString()
    }
}
