package com.example.glass_transmitter.viewer

import com.example.glass_transmitter.ar.AnchorGate

/**
 * Whether the viewer may trust this frame's view matrix: it is usable ([isUsableView]), [PoseWatch] says
 * tracking is live, and [AnchorGate] has seen 1.5 s of real, changing views since tracking (re)started.
 * Until then the viewer hides the model and shows "Tracking lost". Any loss (zeros, a freeze, an unusable
 * view) makes tracking settle again from scratch, since the tracker jumps while it re-initialises.
 * [skip] (debug builds only) trusts any usable view, for measuring the renderer without live tracking.
 *
 * Not thread-safe: call it from one thread.
 */
class TrackingGate(private val skip: Boolean = false) {

    private val watch = PoseWatch()
    private var settle = AnchorGate()
    private var settled = false

    /** Feeds one frame's view; returns whether the viewer may use it. */
    fun onView(view: FloatArray, nowNs: Long): Boolean {
        val usable = isUsableView(view)
        if (skip) return usable
        val live = watch.onPose(view, nowNs)
        if (!usable || !live) {
            settled = false
            settle = AnchorGate()
            return false
        }
        if (!settled) settled = settle.ready(view, nowNs)
        return settled
    }
}

/**
 * Whether [view] can give a head pose: 16 finite floats whose gaze row has about unit length. A zero (or
 * otherwise broken) rotation gives a zero gaze, which would make the placement maths NaN.
 */
fun isUsableView(view: FloatArray): Boolean {
    if (view.size != 16 || !view.all { it.isFinite() }) return false
    val gazeLength = Vec3f(view[2], view[6], view[10]).length()
    return gazeLength in MIN_GAZE_LENGTH..MAX_GAZE_LENGTH
}

private const val MIN_GAZE_LENGTH = 0.5f
private const val MAX_GAZE_LENGTH = 1.5f
