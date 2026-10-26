package com.example.reconstruction.session

import com.example.reconstruction.input.InputStatus

/** What the banner above Start says, in READY. */
enum class Banner {
    /** The depth model can't run on the chosen processor. */
    DEPTH_UNAVAILABLE,

    /** The input has sent no camera poses or intrinsics for a while. */
    NO_POSES,

    /** No input is connected: how to start the replay. */
    WAITING,

    /** The depth model is still opening, so Start waits for it. */
    DEPTH_PREPARING,

    CONNECTED,
}

/** The words for the status chip and the stats line, and which banner to show. */
object StatusText {
    /** How long an input may go without poses before the banner says so. */
    const val NO_POSES_NOTICE_MS = 2_000L

    /**
     * The banner for an input in [input] (null before its first report), without poses for
     * [noPosesForMs]. Depth model trouble outranks the input's status, and an input problem outranks
     * the depth model still opening: that only matters once the input is fine, when Start waits for it.
     */
    fun banner(input: InputStatus?, noPosesForMs: Long, depthOpening: Boolean, depthUnavailable: Boolean): Banner = when {
        depthUnavailable -> Banner.DEPTH_UNAVAILABLE
        input == InputStatus.NO_POSES && noPosesForMs >= NO_POSES_NOTICE_MS -> Banner.NO_POSES
        input == null || input == InputStatus.DISCONNECTED -> Banner.WAITING
        depthOpening -> Banner.DEPTH_PREPARING
        else -> Banner.CONNECTED
    }

    /** The chip's text; null in READY, where there is no chip. Input loss outranks tracking loss. */
    fun chip(state: SessionState): String? = when (state.phase) {
        Phase.READY -> null
        Phase.CAPTURING -> when {
            state.inputLost -> "Input lost"
            state.trackingLost -> "Tracking lost"
            else -> "Capturing ${clock(state.elapsedMs)}"
        }
        Phase.PAUSED -> "Paused ${clock(state.elapsedMs)}"
        Phase.DONE -> "Done · ${clock(state.elapsedMs)}"
    }

    /** E.g. "86 keyframes · 412 k points". Thousands and tenths of millions are rounded down. */
    fun stats(keyframes: Int, points: Int): String = "$keyframes keyframes · ${pointCount(points)}"

    /** [ms] as m:ss, rounded down to whole seconds. */
    fun clock(ms: Long): String {
        val totalSeconds = ms.coerceAtLeast(0) / 1_000
        return "${totalSeconds / 60}:${(totalSeconds % 60).toString().padStart(2, '0')}"
    }

    private fun pointCount(points: Int): String = when {
        points < 1_000 -> "$points points"
        points < 1_000_000 -> "${points / 1_000} k points"
        else -> {
            val tenths = points / 100_000
            "${tenths / 10}.${tenths % 10} M points"
        }
    }
}
