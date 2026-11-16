package com.example.glass_transmitter.viewer

/** What a swipe changes while adjusting, in the order a tap cycles through them. */
enum class AdjustValue { HEIGHT, DISTANCE, TURN, SIZE }

/**
 * The model's own frame, as the phone sent it: its bounding box and its unit [up] and [front] in the
 * capture's world. Up can be any direction (−y in OpenCV-style worlds). [front] is kept perpendicular to
 * [up].
 */
class ModelFit(boxMin: Vec3f, boxMax: Vec3f, up: Vec3f, front: Vec3f) {
    val up: Vec3f
    val front: Vec3f

    /** The longer side of the box's footprint, measured across the front and right axes. */
    val longestHorizontalM: Float

    /** The centre of the box's footprint, at the box's lowest point along [up]. */
    val baseCentre: Vec3f

    /** The scale at which the longest horizontal side is 40 cm; never above life-size. */
    val startScale: Float

    /** The scale at which the longest horizontal side is 10 cm; never above [startScale]. */
    val minScale: Float

    init {
        val (u, f, r) = orthonormalFrame(up, front)
        this.up = u
        this.front = f
        val corners = (0 until 8).map { i ->
            Vec3f(
                if (i and 1 == 0) boxMin.x else boxMax.x,
                if (i and 2 == 0) boxMin.y else boxMax.y,
                if (i and 4 == 0) boxMin.z else boxMax.z,
            )
        }
        fun extent(axis: Vec3f) = corners.maxOf { it.dot(axis) } - corners.minOf { it.dot(axis) }
        // A one-point (or flat) model has no footprint; treat it as 1 mm so the scales stay finite.
        longestHorizontalM = maxOf(extent(f), extent(r), MIN_EXTENT_M)
        val centre = (boxMin + boxMax) * 0.5f
        baseCentre = centre + u * (corners.minOf { it.dot(u) } - centre.dot(u))
        startScale = minOf(1f, START_SIZE_M / longestHorizontalM)
        minScale = minOf(MIN_SIZE_M / longestHorizontalM, startScale)
    }

    companion object {
        fun of(m: ReceivedModel) = ModelFit(Vec3f.of(m.boxMin), Vec3f.of(m.boxMax), Vec3f.of(m.up), Vec3f.of(m.front))

        private const val START_SIZE_M = 0.40f
        private const val MIN_SIZE_M = 0.10f
        private const val MIN_EXTENT_M = 0.001f
    }
}

/**
 * Where the model sits in Inmo's world. [anchor] is where its base centre goes, [gazeHorizontal] the
 * level gaze when it was placed (unit; the model's front faces back along it), [yawRad] the turn about
 * up on top of that, and [scale] its size. [placedFrom] is where the head was when it was placed, which
 * Distance can't come closer than [MIN_DISTANCE_M] to.
 */
data class Placement(
    val anchor: Vec3f,
    val gazeHorizontal: Vec3f,
    val yawRad: Float,
    val scale: Float,
    val placedFrom: Vec3f,
) {

    /** Model space to Inmo world: translate(anchor) · rotate(up, yaw) · scale · align · translate(−baseCentre). */
    fun modelMatrix(fit: ModelFit, inmoUp: Vec3f): FloatArray = Mat4.product(
        Mat4.translation(anchor),
        Mat4.rotation(inmoUp, yawRad),
        Mat4.scaling(scale),
        Mat4.align(fit.up, fit.front, inmoUp, -gazeHorizontal),
        Mat4.translation(-fit.baseCentre),
    )

    /** One swipe's change to [value]: up ([increase]) or down. */
    fun step(value: AdjustValue, increase: Boolean, fit: ModelFit, inmoUp: Vec3f): Placement {
        val sign = if (increase) 1f else -1f
        return when (value) {
            AdjustValue.HEIGHT -> copy(anchor = anchor + inmoUp * (sign * MOVE_STEP_M))
            AdjustValue.DISTANCE -> {
                // Measured along the level gaze from where the head was. A step in never ends closer
                // than the minimum, and never moves out a model that is already closer.
                val distance = (anchor - placedFrom).dot(gazeHorizontal)
                val target = if (increase) {
                    distance + MOVE_STEP_M
                } else {
                    maxOf(distance - MOVE_STEP_M, minOf(distance, MIN_DISTANCE_M))
                }
                copy(anchor = anchor + gazeHorizontal * (target - distance))
            }
            AdjustValue.TURN -> copy(yawRad = yawRad + sign * TURN_STEP_RAD)
            AdjustValue.SIZE -> {
                val scaled = if (increase) scale * SIZE_STEP else scale / SIZE_STEP
                copy(scale = scaled.coerceIn(fit.minScale, MAX_SCALE))
            }
        }
    }

    companion object {
        const val PREVIEW_DISTANCE_M = 1.2f
        const val MOVE_STEP_M = 0.02f
        const val MIN_DISTANCE_M = 0.3f
        const val SIZE_STEP = 1.1f
        const val MAX_SCALE = 1f
        val TURN_STEP_RAD = Math.toRadians(15.0).toFloat()
    }
}

/**
 * The see-through preview: the model's base 1.2 m along the [gaze] from [headPos], upright, front facing
 * the wearer, at the starting size. See [levelGaze] for [previousGazeHorizontal].
 */
fun previewPlacement(
    headPos: Vec3f,
    gaze: Vec3f,
    fit: ModelFit,
    inmoUp: Vec3f,
    previousGazeHorizontal: Vec3f? = null,
): Placement {
    val g = gaze.normalized()
    return Placement(
        anchor = headPos + g * Placement.PREVIEW_DISTANCE_M,
        gazeHorizontal = levelGaze(g, inmoUp, previousGazeHorizontal),
        yawRad = 0f,
        scale = fit.startScale,
        placedFrom = headPos,
    )
}

/**
 * The unit [gaze] without its [inmoUp] component, normalised. Looking (nearly) straight down or up leaves
 * less than [MIN_LEVEL_GAZE] of it, too little to trust, so [previous] is kept if there is one; otherwise
 * world −z, made level.
 */
fun levelGaze(gaze: Vec3f, inmoUp: Vec3f, previous: Vec3f?): Vec3f {
    horizontalPart(gaze, inmoUp, MIN_LEVEL_GAZE)?.let { return it.normalized() }
    if (previous != null) return previous
    return horizontalPart(Vec3f(0f, 0f, -1f), inmoUp)?.normalized() ?: anyPerpendicular(inmoUp)
}

private const val MIN_LEVEL_GAZE = 0.1f
