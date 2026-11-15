package com.example.reconstruction.link

import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import java.util.TreeMap
import kotlin.math.max

/**
 * One combined inertial reading for the tracker: the gyroscope at [tSec] (seconds on the IMU clock,
 * which is the glasses' clock) with the accelerometer interpolated to the same moment.
 */
class ImuMeasurement(
    val tSec: Double,
    val ax: Float,
    val ay: Float,
    val az: Float,
    val gx: Float,
    val gy: Float,
    val gz: Float,
)

/**
 * A video frame ([ptsUs] on the camera clock) with the IMU since the previous frame. A [dropped] frame
 * must not be tracked; its [imu] holds the readings handed out with it (possibly none), which belong to
 * the next frame that is tracked: ORB-SLAM3 integrates the IMU from one tracked frame to the next.
 */
class SyncedFrame(val ptsUs: Long, val imu: List<ImuMeasurement>, val dropped: Boolean)

/**
 * Pairs each video frame with the IMU readings the tracker needs for it. ORB-SLAM3 wants one
 * combined gyro and accelerometer reading at each gyro time, so the accelerometer is interpolated.
 *
 * Frame times are on the camera clock and IMU times are camera time plus [timeOffsetNs]. Rules:
 * - A frame is complete once a gyro sample at or after its time has arrived. Its [SyncedFrame.imu]
 *   ends with the first such sample, so the tracker always has a reading on each side of the frame.
 * - No gyro sample is handed out twice: the list starts strictly after the last gyro sample an
 *   earlier frame took (ORB-SLAM3 keeps the bracketing sample itself, and a repeat gives it a zero time
 *   step). The first frame has no earlier one, so it takes the 100 ms before it. A frame whose
 *   list would be empty, because an earlier frame already took the sample that ends it, is dropped.
 * - Each reading's accelerometer values are linear interpolations between the two accelerometer
 *   samples around the gyro time. Outside the accelerometer's range the nearest sample is used if it is
 *   at most 10 ms away. A gyro sample that has neither is in an accelerometer hole: the two samples
 *   around it are more than 20 ms apart, or it comes more than 10 ms before the first accelerometer
 *   sample (or there is none). It is skipped for good: never handed out, so the readings have a gap
 *   there, and passed over, so later frames don't run into it again. A frame whose range has a hole is
 *   dropped. A gyro sample more than 10 ms after the newest accelerometer sample makes the frame wait
 *   for more accelerometer data, which is probably late.
 * - Frames come out strictly in pts order. A frame that is still incomplete [waitLimitNs] after the
 *   first [poll] that saw it is dropped. The wait is timed on poll's own clock, so any clock that runs
 *   forwards works.
 * - A dropped frame is emitted with [SyncedFrame.dropped] and counted in [droppedFrames]. Its
 *   [SyncedFrame.imu] holds the readings of its range that could be built, in order, up to the first
 *   one that is still waiting for the accelerometer (or every one, for a frame that timed out waiting
 *   for a gyro sample at its time). The next frame starts right after the last gyro sample handed out
 *   or skipped, so nothing still to come is lost: readings that arrive late go to the next frame. A
 *   frame that is not after the last emitted one can no longer be placed in order and is ignored.
 *
 * Samples that are older than 10 s before the newest of their kind are discarded, so a stalled video
 * stream can't make the buffers grow without bound.
 *
 * Not thread-safe: use it from one worker thread. Only [droppedFrames] may be read from other threads.
 */
class ImuSync(val waitLimitNs: Long = 200_000_000, val timeOffsetNs: Long = 0) {
    private class PendingFrame {
        /** The `nowGlassesNs` of the first poll that saw this frame. */
        var firstPolledNs: Long? = null
    }

    private sealed interface Build {
        /** Not yet: there is no gyro sample at or after the frame, or a reading waits for the accelerometer. */
        object Incomplete : Build

        /**
         * The frame comes out, [dropped] or not, with [imu]; the gyro samples up to [doneToNs] are used up
         * (none if it is null). A frame that isn't dropped has every reading up to the sample that ends it.
         */
        class Done(val imu: List<ImuMeasurement>, val dropped: Boolean, val doneToNs: Long?) : Build
    }

    /** One gyro sample with the accelerometer at its time, or why it can't be had. */
    private sealed interface Reading {
        class Built(val m: ImuMeasurement) : Reading

        /** The accelerometer hasn't caught up with it yet. */
        object Wait : Reading

        /** It is in an accelerometer hole and never will be built. */
        object Hole : Reading
    }

    /** The readings built from a run of gyro samples, up to the last one reached ([doneToNs]). */
    private class Collected(val imu: List<ImuMeasurement>, val doneToNs: Long?, val sawHole: Boolean, val waiting: Boolean)

    private val gyro = TreeMap<Long, ImuSample>()
    private val accel = TreeMap<Long, ImuSample>()
    private val pending = TreeMap<Long, PendingFrame>()
    private var lastEmittedPtsUs: Long? = null

    /** Gyro samples at or before this have been handed out, or skipped in an accelerometer hole. */
    private var consumedNs: Long? = null

    /** How many frames have been emitted as dropped. */
    @Volatile
    var droppedFrames = 0
        private set

    /** How many IMU samples are being held. */
    internal val bufferedSamples: Int get() = gyro.size + accel.size

    /** Adds IMU samples in any order. A sample with the same kind and time as one already held is ignored. */
    fun addImu(samples: List<ImuSample>) {
        for (s in samples) {
            val held = when (s.kind) {
                ImuKind.GYRO -> gyro
                ImuKind.ACCEL -> accel
            }
            if (!held.containsKey(s.timestampNs)) held[s.timestampNs] = s
        }
        discardStale(gyro)
        discardStale(accel)
    }

    /** Adds a frame to wait for; [ptsUs] is its camera-clock time. */
    fun addFrame(ptsUs: Long) {
        val last = lastEmittedPtsUs
        if (last != null && ptsUs <= last) return
        if (!pending.containsKey(ptsUs)) pending[ptsUs] = PendingFrame()
    }

    /**
     * The frames that are ready, or have waited long enough to give up on, in pts order. [nowGlassesNs]
     * is the current time on any steady clock; call this after each [addImu] and [addFrame].
     */
    fun poll(nowGlassesNs: Long): List<SyncedFrame> {
        for (frame in pending.values) {
            if (frame.firstPolledNs == null) frame.firstPolledNs = nowGlassesNs
        }
        val out = ArrayList<SyncedFrame>()
        while (true) {
            val head = pending.firstEntry() ?: break
            val ptsUs = head.key
            val done = when (val b = build(ptsUs)) {
                is Build.Done -> b
                Build.Incomplete ->
                    if (nowGlassesNs - head.value.firstPolledNs!! >= waitLimitNs) timedOut(ptsUs) else break
            }
            pending.pollFirstEntry()
            lastEmittedPtsUs = ptsUs
            done.doneToNs?.let {
                val consumed = max(consumedNs ?: Long.MIN_VALUE, it)
                consumedNs = consumed
                consumeUpTo(consumed)
            }
            if (done.dropped) droppedFrames++
            out.add(SyncedFrame(ptsUs, done.imu, done.dropped))
        }
        return out
    }

    private fun imuTimeNs(ptsUs: Long) = ptsUs * 1_000 + timeOffsetNs

    /** Where the next frame's readings start: after the last gyro sample used up, or 100 ms before the first frame. */
    private fun afterNs(frameNs: Long) = consumedNs ?: (frameNs - FIRST_FRAME_HISTORY_NS)

    private fun build(ptsUs: Long): Build {
        val frameNs = imuTimeNs(ptsUs)
        val last = gyro.ceilingKey(frameNs) ?: return Build.Incomplete
        val afterNs = afterNs(frameNs)
        // An earlier frame already took everything up to the sample that ends this one.
        if (afterNs >= last) return Build.Done(emptyList(), dropped = true, doneToNs = null)
        val c = collect(afterNs, last)
        return when {
            c.sawHole -> Build.Done(c.imu, dropped = true, doneToNs = c.doneToNs)
            c.waiting -> Build.Incomplete
            else -> Build.Done(c.imu, dropped = false, doneToNs = last)
        }
    }

    /**
     * The frame at [ptsUs] waited too long: it is dropped with what can be built of its range, up to
     * the gyro sample that would end it or, without one, every gyro sample there is so far.
     */
    private fun timedOut(ptsUs: Long): Build.Done {
        val frameNs = imuTimeNs(ptsUs)
        val endNs = gyro.ceilingKey(frameNs) ?: frameNs
        val afterNs = afterNs(frameNs)
        if (afterNs >= endNs) return Build.Done(emptyList(), dropped = true, doneToNs = null)
        val c = collect(afterNs, endNs)
        return Build.Done(c.imu, dropped = true, doneToNs = c.doneToNs)
    }

    /**
     * Builds the readings for the gyro samples after [afterNs] up to [endNs], in order, skipping those
     * in a hole and stopping at the first that waits for the accelerometer.
     */
    private fun collect(afterNs: Long, endNs: Long): Collected {
        val out = ArrayList<ImuMeasurement>()
        var doneToNs: Long? = null
        var sawHole = false
        for (g in gyro.subMap(afterNs, false, endNs, true).values) {
            when (val r = reading(g)) {
                is Reading.Built -> out.add(r.m)
                Reading.Hole -> sawHole = true
                Reading.Wait -> return Collected(out, doneToNs, sawHole, waiting = true)
            }
            doneToNs = g.timestampNs
        }
        return Collected(out, doneToNs, sawHole, waiting = false)
    }

    /** The gyro sample [g] with the accelerometer at its time, or why that can't be had (see the class rules). */
    private fun reading(g: ImuSample): Reading {
        val t = g.timestampNs
        val before = accel.floorEntry(t)?.value
        val after = accel.ceilingEntry(t)?.value
        val ax: Float
        val ay: Float
        val az: Float
        if (before != null && after != null) {
            val span = after.timestampNs - before.timestampNs
            if (span > ACCEL_MAX_HOLE_NS) return Reading.Hole
            val w = if (span == 0L) 0.0 else (t - before.timestampNs).toDouble() / span
            ax = lerp(before.x, after.x, w)
            ay = lerp(before.y, after.y, w)
            az = lerp(before.z, after.z, w)
        } else if (before == null) {
            // The accelerometer starts after this gyro sample (or hasn't started): nothing later will fill that in.
            if (after == null || after.timestampNs - t > ACCEL_TOLERANCE_NS) return Reading.Hole
            ax = after.x
            ay = after.y
            az = after.z
        } else {
            // The accelerometer hasn't caught up with this gyro sample yet.
            if (t - before.timestampNs > ACCEL_TOLERANCE_NS) return Reading.Wait
            ax = before.x
            ay = before.y
            az = before.z
        }
        return Reading.Built(ImuMeasurement(t / 1e9, ax, ay, az, g.x, g.y, g.z))
    }

    private fun lerp(a: Float, b: Float, w: Double): Float = (a + (b - a) * w).toFloat()

    /**
     * Forgets the gyro samples handed out or skipped so far, up to [timeNs]. The gyro sample at [timeNs]
     * stays, so a frame that ends at that same sample is recognised as having nothing new, and so does
     * the accelerometer sample the next gyro sample interpolates from.
     */
    private fun consumeUpTo(timeNs: Long) {
        gyro.headMap(timeNs).clear()
        accel.floorKey(timeNs)?.let { accel.headMap(it).clear() }
    }

    private fun discardStale(samples: TreeMap<Long, ImuSample>) {
        if (samples.isNotEmpty()) samples.headMap(samples.lastKey() - RETENTION_NS).clear()
    }

    private companion object {
        const val ACCEL_TOLERANCE_NS = 10_000_000L
        const val ACCEL_MAX_HOLE_NS = 20_000_000L
        const val FIRST_FRAME_HISTORY_NS = 100_000_000L
        const val RETENTION_NS = 10_000_000_000L
    }
}
