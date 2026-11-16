package com.example.glass_transmitter.ar

import java.util.Locale

/**
 * Per-frame changes of the view matrix, drained once a second as
 * `[repeats,steps,maxStepMm,meanStepMm,maxStepDeg,meanStepDeg,maxCallMs]`: frames whose view equalled
 * the previous frame's, frames that moved, the largest and mean change in eye position (mm) and
 * rotation (degrees) between consecutive frames, and the slowest `viewMatrix()` call (ms).
 */
internal class FrameSteps {
    private var previous: FloatArray? = null
    private var repeats = 0
    private var steps = 0
    private var maxMm = 0.0
    private var sumMm = 0.0
    private var maxDeg = 0.0
    private var sumDeg = 0.0
    private var maxCallNs = 0L

    @Synchronized
    fun record(view: FloatArray, callNs: Long) {
        maxCallNs = maxOf(maxCallNs, callNs)
        val last = previous
        previous = view
        if (last == null) return
        if (last.contentEquals(view)) {
            repeats++
            return
        }
        steps++
        val mm = 1000.0 * distance(eyePosition(last), eyePosition(view))
        val deg = rotationBetween(last, view)
        maxMm = maxOf(maxMm, mm)
        sumMm += mm
        maxDeg = maxOf(maxDeg, deg)
        sumDeg += deg
    }

    @Synchronized
    fun drain(): String {
        val text = String.format(
            Locale.ROOT, "[%d,%d,%.2f,%.2f,%.3f,%.3f,%.2f]",
            repeats, steps, maxMm, if (steps > 0) sumMm / steps else 0.0,
            maxDeg, if (steps > 0) sumDeg / steps else 0.0, maxCallNs / 1e6,
        )
        repeats = 0
        steps = 0
        maxMm = 0.0
        sumMm = 0.0
        maxDeg = 0.0
        sumDeg = 0.0
        maxCallNs = 0L
        return text
    }

    private fun distance(a: DoubleArray, b: DoubleArray) = Math.sqrt((0..2).sumOf { (a[it] - b[it]) * (a[it] - b[it]) })
}

/** The eye's position in world coordinates, -Rᵀt, from a column-major world-to-eye matrix. */
internal fun eyePosition(view: FloatArray): DoubleArray = DoubleArray(3) { j ->
    -(view[j * 4].toDouble() * view[12] + view[j * 4 + 1].toDouble() * view[13] + view[j * 4 + 2].toDouble() * view[14])
}

/** The angle (degrees) of the rotation between two column-major view matrices. */
internal fun rotationBetween(a: FloatArray, b: FloatArray): Double {
    // trace(R_a R_bᵀ) = Σ a[c*4+r]·b[c*4+r] over the 3×3 block; atan2 keeps small angles accurate.
    var trace = 0.0
    val cross = DoubleArray(3)
    val ra = Array(3) { r -> DoubleArray(3) { c -> a[c * 4 + r].toDouble() } }
    val rb = Array(3) { r -> DoubleArray(3) { c -> b[c * 4 + r].toDouble() } }
    val m = Array(3) { r -> DoubleArray(3) { c -> (0..2).sumOf { k -> ra[r][k] * rb[c][k] } } }
    for (i in 0..2) trace += m[i][i]
    cross[0] = m[2][1] - m[1][2]
    cross[1] = m[0][2] - m[2][0]
    cross[2] = m[1][0] - m[0][1]
    val sin2 = Math.sqrt(cross.sumOf { it * it })
    return Math.toDegrees(Math.atan2(sin2 / 2, (trace - 1) / 2))
}
