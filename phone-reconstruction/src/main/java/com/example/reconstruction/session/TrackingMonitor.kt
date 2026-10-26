package com.example.reconstruction.session

/**
 * Turns per-pose "tracking lost" readings into a steady warning: [update] says lost only once
 * tracking has been lost continuously for [thresholdMs], so a flicker doesn't flash the chip.
 */
class TrackingMonitor(private val thresholdMs: Long = 2_000) {
    private var lostSinceMs: Long? = null

    /** [lost] is the latest reading and [nowMs] when it was taken. True once lost for at least [thresholdMs] running. */
    fun update(lost: Boolean, nowMs: Long): Boolean {
        if (!lost) {
            lostSinceMs = null
            return false
        }
        val since = lostSinceMs ?: nowMs.also { lostSinceMs = it }
        return nowMs - since >= thresholdMs
    }
}
