package com.example.glass_transmitter.viewer

/**
 * Tells "tracking lost" from the poses alone, since the SDK has no tracking-state call. Tracking is lost
 * while the pose is all zeros (not connected, or the service is gone) or hasn't changed for
 * [frozenAfterNs], and back on the first changed, non-zero pose. Works on any float array: the 7-float
 * pose or the 16-float view matrix.
 *
 * Not thread-safe: call it from one thread.
 */
class PoseWatch(private val frozenAfterNs: Long = 500_000_000) {

    private var previous: FloatArray? = null
    private var changedAtNs = 0L
    private var tracking = false

    /** Feeds the latest pose; returns whether tracking is live. */
    fun onPose(pose: FloatArray, nowNs: Long): Boolean {
        val last = previous
        if (last == null || !last.contentEquals(pose)) {
            previous = pose.copyOf()
            changedAtNs = nowNs
            tracking = pose.any { it != 0f }
        } else if (nowNs - changedAtNs >= frozenAfterNs) {
            tracking = false
        }
        return tracking
    }
}
