package com.example.reconstruction.pipeline

import com.example.reconstruction.geometry.Pose

/**
 * Decides which posed frames are worth fusing. A frame is a candidate when the camera has moved at
 * least [minTranslationM] or turned at least [minRotationDeg] since the last *accepted* keyframe (or
 * none has been accepted yet), and the frame is not blurred: its sharpness is at least [blurRatio]
 * times the median of the last [sharpnessWindow] frames' (always true for the first few frames).
 *
 * A candidate is only a proposal; call [accepted] once one is actually taken for fusion, so motion
 * keeps being measured from what was fused, not from candidates that were dropped.
 *
 * Safe to use from more than one thread.
 */
class KeyframeSelector(
    val minTranslationM: Double = 0.10,
    val minRotationDeg: Double = 8.0,
    val blurRatio: Double = 0.6,
    val sharpnessWindow: Int = 30,
) {
    private val sharpnessHistory = ArrayDeque<Double>()
    private var lastAccepted: Pose? = null

    /** Whether a frame at [pose] with [sharpness] is a candidate. Every call adds [sharpness] to the history. */
    @Synchronized
    fun consider(pose: Pose, sharpness: Double): Boolean {
        val last = lastAccepted
        val moved = last == null ||
            pose.distanceTo(last) >= minTranslationM ||
            last.angleDegTo(pose) >= minRotationDeg
        val sharp = sharpnessHistory.size < MIN_SHARPNESS_SAMPLES || sharpness >= blurRatio * medianSharpness()
        sharpnessHistory.addLast(sharpness)
        while (sharpnessHistory.size > sharpnessWindow) sharpnessHistory.removeFirst()
        return moved && sharp
    }

    /** A keyframe at [pose] was taken for fusion: motion is measured from it from now on. */
    @Synchronized
    fun accepted(pose: Pose) {
        lastAccepted = pose
    }

    /** Forgets the accepted keyframe and the sharpness history, for a new capture. */
    @Synchronized
    fun reset() {
        sharpnessHistory.clear()
        lastAccepted = null
    }

    private fun medianSharpness(): Double {
        val sorted = sharpnessHistory.toDoubleArray().apply { sort() }
        val mid = sorted.size / 2
        return if (sorted.size % 2 == 1) sorted[mid] else (sorted[mid - 1] + sorted[mid]) / 2
    }

    private companion object {
        /** Until this many frames have been seen, there is no median to compare against. */
        const val MIN_SHARPNESS_SAMPLES = 5
    }
}
