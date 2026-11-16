package com.example.glass_transmitter.ar

internal fun isZero(values: FloatArray) = values.all { it == 0f }

/**
 * Whether a view matrix is the identity within float noise. Inmo's service returns views like that while
 * the tracker initialises, before jumping to the real pose; a tracked head never comes this close.
 */
internal fun isNearIdentity(m: FloatArray, tolerance: Float = NEAR_IDENTITY_TOLERANCE): Boolean =
    m.indices.all { i -> Math.abs(m[i] - if (i % 5 == 0) 1f else 0f) <= tolerance }

private const val NEAR_IDENTITY_TOLERANCE = 1e-3f

/**
 * Decides when the tracking check may anchor its cube. After connecting, the service gives zeros, then
 * views within float noise of the identity, then jumps to the real pose (44.6° in one frame in the phone
 * run), and the first second also repeats views. So the cube waits until real views (not zero, not
 * near the identity) have come without a break for [settleNs], and anchors on a frame whose view has
 * just changed, so tracking is live at that moment.
 */
internal class AnchorGate(private val settleNs: Long = SETTLE_NS) {
    private var realSinceNs = -1L
    private var previous: FloatArray? = null

    /** Feeds one frame's view; true once the cube may be anchored on it. */
    fun ready(view: FloatArray, nowNs: Long): Boolean {
        val last = previous
        previous = view
        if (isZero(view) || isNearIdentity(view)) {
            realSinceNs = -1L
            return false
        }
        if (realSinceNs < 0) realSinceNs = nowNs
        val changing = last != null && !last.contentEquals(view)
        return changing && nowNs - realSinceNs >= settleNs
    }

    private companion object {
        const val SETTLE_NS = 1_500_000_000L
    }
}
