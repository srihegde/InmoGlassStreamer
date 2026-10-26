package com.example.reconstruction.align

/**
 * Turns triangulated-to-predicted depth ratios into a depth scale. A keyframe's scale is the median of
 * its ratios; the scale applied is the median of the last [window] keyframe scales, so one bad keyframe
 * can't swing it. Not thread-safe.
 */
class ScaleEstimator(
    val minPoints: Int = 30,
    val window: Int = 10,
    val minScale: Double = 0.5,
    val maxScale: Double = 2.0,
) {
    private val recent = ArrayDeque<Double>()

    /** The median of the finite [ratios], or null if fewer than [minPoints] or outside [minScale, maxScale]. */
    fun keyframeScale(ratios: DoubleArray): Double? {
        val finite = ratios.filter { it.isFinite() }
        if (finite.size < minPoints) return null
        return median(finite).takeIf { it in minScale..maxScale }
    }

    /** Records [scale] unless it is null, and returns the scale to apply: the running median, or 1.0 before any. */
    fun accept(scale: Double?): Double {
        if (scale != null) {
            recent.addLast(scale)
            if (recent.size > window) recent.removeFirst()
        }
        return if (recent.isEmpty()) 1.0 else median(recent)
    }

    fun reset() = recent.clear()

    private fun median(values: Collection<Double>): Double {
        val sorted = values.sorted()
        val mid = sorted.size / 2
        return if (sorted.size % 2 == 1) sorted[mid] else (sorted[mid - 1] + sorted[mid]) / 2
    }
}
