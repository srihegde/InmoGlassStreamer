package com.example.reconstruction.link

import java.util.TreeMap

/** What [LinkMeter] saw over [periodNs]. Message maps are keyed by wire message type. */
data class LinkSnapshot(
    val periodNs: Long,
    val upBytes: Long,
    val downBytes: Long,
    val upMessages: Map<Int, Int>,
    val downMessages: Map<Int, Int>,
    val frames: Int,
    val maxGapMs: Double,
    val gapsMs: List<Double>,
)

/**
 * Counts what crosses the link in each direction (up is glasses to phone) and how far apart video
 * frames arrive, for the link log. [clock] gives nanoseconds and is used for the period length and the
 * frame arrival times.
 *
 * [snapshot] reports everything since the previous one (or since construction) and starts a new
 * period. Frame gaps are only measured between frames within a period, so a stall that spans a
 * snapshot shows up as a period with no frames, not as a gap.
 *
 * Called from the input thread and read from others, so every method is synchronized.
 */
class LinkMeter(val clock: () -> Long) {
    private var periodStartNs = clock()
    private var upBytes = 0L
    private var downBytes = 0L
    private val upMessages = TreeMap<Int, Int>()
    private val downMessages = TreeMap<Int, Int>()
    private var frames = 0
    private var lastFrameNs = 0L
    private val gapsMs = ArrayList<Double>()

    /** A message of wire type [type] and [bytes] bytes went glasses to phone. */
    @Synchronized
    fun onUplink(type: Int, bytes: Int) {
        upBytes += bytes
        upMessages.merge(type, 1, Int::plus)
    }

    /** A message of wire type [type] and [bytes] bytes went phone to glasses. */
    @Synchronized
    fun onDownlink(type: Int, bytes: Int) {
        downBytes += bytes
        downMessages.merge(type, 1, Int::plus)
    }

    /** A frame arrived, now. Only the arrival time counts; [ptsUs] says which frame, for the caller's own logs. */
    @Synchronized
    fun onFrameArrived(@Suppress("UNUSED_PARAMETER") ptsUs: Long) {
        val now = clock()
        if (frames > 0) gapsMs.add((now - lastFrameNs) / NS_PER_MS)
        lastFrameNs = now
        frames++
    }

    /** Everything since the previous snapshot; the counters start again from zero. */
    @Synchronized
    fun snapshot(): LinkSnapshot {
        val now = clock()
        val snapshot = LinkSnapshot(
            periodNs = now - periodStartNs,
            upBytes = upBytes,
            downBytes = downBytes,
            upMessages = upMessages.toMap(),
            downMessages = downMessages.toMap(),
            frames = frames,
            maxGapMs = gapsMs.maxOrNull() ?: 0.0,
            gapsMs = gapsMs.toList(),
        )
        periodStartNs = now
        upBytes = 0
        downBytes = 0
        upMessages.clear()
        downMessages.clear()
        frames = 0
        gapsMs.clear()
        return snapshot
    }

    private companion object {
        const val NS_PER_MS = 1_000_000.0
    }
}
