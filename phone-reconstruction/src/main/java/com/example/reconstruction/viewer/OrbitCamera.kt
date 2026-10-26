package com.example.reconstruction.viewer

import com.example.reconstruction.geometry.Vec3
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.tan

/**
 * A camera that circles [target] at [distance], turning about [up] (yaw) and tilting towards it
 * (pitch, positive when looking down). While [autoFrame] is on, [frame] keeps a box in view; any
 * rotate or zoom turns it off, and [resetFraming] turns it back on.
 *
 * [fovYDeg] is the vertical field of view when the view is wider than tall. In a tall view it spans
 * the width instead, so the narrower side always sees [fovYDeg] and [frame] fits either way up.
 *
 * Not thread-safe.
 */
class OrbitCamera(var up: Vec3, val fovYDeg: Float = 60f) {

    var autoFrame = true

    var target = Vec3(0.0, 0.0, 0.0)
        private set

    var distance = MIN_FRAMED_DISTANCE_M
        private set

    var yawDeg = DEFAULT_YAW_DEG
        private set

    var pitchDeg = DEFAULT_PITCH_DEG
        private set

    /** The diagonal of the box last passed to [frame], for the far plane. */
    private var sceneDiagonal = 0.0

    /**
     * Centres the box from [min] to [max] and backs off until it fits, 10% to spare. Only while
     * [autoFrame]; the box's size is kept either way, so the far plane reaches all of it.
     */
    fun frame(min: Vec3, max: Vec3) {
        sceneDiagonal = (max - min).norm()
        if (!autoFrame) return
        target = (min + max) * 0.5
        val halfDiagonal = sceneDiagonal / 2
        val halfFov = Math.toRadians(fovYDeg / 2.0)
        distance = clampDistance(max(halfDiagonal / sin(halfFov) * FRAME_MARGIN, MIN_FRAMED_DISTANCE_M))
    }

    /** A drag of [dxPx], [dyPx] pixels: right turns the scene right, down tilts it to show more of the top. */
    fun rotate(dxPx: Float, dyPx: Float) {
        yawDeg -= dxPx * DEG_PER_PX
        pitchDeg = (pitchDeg + dyPx * DEG_PER_PX).coerceIn(-MAX_PITCH_DEG, MAX_PITCH_DEG)
        autoFrame = false
    }

    /** A pinch: [factor] above 1 moves closer. */
    fun zoom(factor: Float) {
        if (!(factor > 0f) || factor.isInfinite()) return
        distance = clampDistance(distance / factor)
        autoFrame = false
    }

    /** Goes back to the starting angle and lets the next [frame] fit the box again. */
    fun resetFraming() {
        yawDeg = DEFAULT_YAW_DEG
        pitchDeg = DEFAULT_PITCH_DEG
        autoFrame = true
    }

    fun eye(): Vec3 {
        val u = up.normalized()
        val (e1, e2) = perpendicularAxes(u)
        val yaw = Math.toRadians(yawDeg)
        val pitch = Math.toRadians(pitchDeg)
        val direction = (e1 * cos(yaw) + e2 * sin(yaw)) * cos(pitch) + u * sin(pitch)
        return target + direction * distance
    }

    fun view(): FloatArray = Mat4.lookAt(eye(), target, up)

    fun projection(aspect: Float): FloatArray {
        val verticalFovDeg = if (aspect >= 1f) {
            fovYDeg
        } else {
            val halfWidthTan = tan(Math.toRadians(fovYDeg / 2.0))
            Math.toDegrees(2 * atan(halfWidthTan / aspect)).toFloat()
        }
        // The near plane moves out with the distance, which keeps depth resolution where the scene is;
        // the far plane stays past every point of the box seen from anywhere on the orbit.
        val near = max(MIN_NEAR_M, distance * NEAR_PER_DISTANCE)
        val far = max(MIN_FAR_M, FAR_MARGIN * (distance + sceneDiagonal))
        return Mat4.perspective(verticalFovDeg, aspect, near.toFloat(), far.toFloat())
    }

    private fun clampDistance(d: Double) = d.coerceIn(MIN_DISTANCE_M, MAX_DISTANCE_M)

    private companion object {
        const val DEG_PER_PX = 0.3
        const val MAX_PITCH_DEG = 85.0
        const val MIN_DISTANCE_M = 0.2
        const val MAX_DISTANCE_M = 200.0
        const val MIN_FRAMED_DISTANCE_M = 1.0
        const val FRAME_MARGIN = 1.1
        const val DEFAULT_YAW_DEG = 0.0
        const val DEFAULT_PITCH_DEG = 30.0
        const val MIN_NEAR_M = 0.05
        const val NEAR_PER_DISTANCE = 0.01

        /** Covers the 10 m grid around the target, however close the camera is. */
        const val MIN_FAR_M = 50.0
        const val FAR_MARGIN = 3.0
    }
}

/**
 * Two unit vectors perpendicular to the unit vector [u] and to each other, always the same pair for
 * the same [u]. The camera's yaw 0 looks back along the first; the grid's lines run along both.
 */
internal fun perpendicularAxes(u: Vec3): Pair<Vec3, Vec3> {
    // Any axis not parallel to u will do; the least aligned one is the most accurate.
    val reference = listOf(Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0), Vec3(0.0, 0.0, 1.0)).minBy { abs(it.dot(u)) }
    val e1 = (reference - u * reference.dot(u)).normalized()
    return e1 to u.cross(e1)
}
