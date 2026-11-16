package com.example.glass_transmitter.viewer

/**
 * Small vector and matrix helpers for placing the model, in plain Kotlin so they run in JVM tests
 * (`android.opengl.Matrix` doesn't). Matrices are OpenGL-style: 16 floats, column-major.
 */
data class Vec3f(val x: Float, val y: Float, val z: Float) {
    operator fun plus(o: Vec3f) = Vec3f(x + o.x, y + o.y, z + o.z)
    operator fun minus(o: Vec3f) = Vec3f(x - o.x, y - o.y, z - o.z)
    operator fun times(s: Float) = Vec3f(x * s, y * s, z * s)
    operator fun unaryMinus() = Vec3f(-x, -y, -z)
    fun dot(o: Vec3f) = x * o.x + y * o.y + z * o.z
    fun cross(o: Vec3f) = Vec3f(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x)
    fun length() = Math.sqrt(dot(this).toDouble()).toFloat()
    fun normalized(): Vec3f = this * (1f / length())

    companion object {
        /** The first three floats of [a]. */
        fun of(a: FloatArray) = Vec3f(a[0], a[1], a[2])
    }
}

object Mat4 {
    fun identity() = FloatArray(16).also { it[0] = 1f; it[5] = 1f; it[10] = 1f; it[15] = 1f }

    fun translation(v: Vec3f) = identity().also { it[12] = v.x; it[13] = v.y; it[14] = v.z }

    fun scaling(s: Float) = FloatArray(16).also { it[0] = s; it[5] = s; it[10] = s; it[15] = 1f }

    /** A right-handed rotation by [angleRad] about the unit vector [axis]. */
    fun rotation(axis: Vec3f, angleRad: Float): FloatArray {
        val c = Math.cos(angleRad.toDouble()).toFloat()
        val s = Math.sin(angleRad.toDouble()).toFloat()
        val t = 1f - c
        val (x, y, z) = axis
        return rotation3(
            floatArrayOf(
                t * x * x + c, t * x * y - s * z, t * x * z + s * y,
                t * x * y + s * z, t * y * y + c, t * y * z - s * x,
                t * x * z - s * y, t * y * z + s * x, t * z * z + c,
            ),
        )
    }

    /**
     * The rotation that takes [fromUp] to [toUp] and [fromFront] to [toFront]. Each front is first made
     * perpendicular to its up (see [orthonormalFrame]), so the inputs needn't be exactly perpendicular.
     */
    fun align(fromUp: Vec3f, fromFront: Vec3f, toUp: Vec3f, toFront: Vec3f): FloatArray {
        val (fu, ff, fr) = orthonormalFrame(fromUp, fromFront)
        val (tu, tf, tr) = orthonormalFrame(toUp, toFront)
        // R = Σ to·fromᵀ over the three axes.
        val to = arrayOf(tr, tu, tf)
        val from = arrayOf(fr, fu, ff)
        return rotation3(FloatArray(9) { i ->
            val row = i / 3
            val col = i % 3
            to.indices.fold(0f) { sum, k -> sum + component(to[k], row) * component(from[k], col) }
        })
    }

    /** a · b. */
    fun multiply(a: FloatArray, b: FloatArray) = FloatArray(16) { i ->
        val col = i / 4
        val row = i % 4
        (0..3).fold(0f) { sum, k -> sum + a[k * 4 + row] * b[col * 4 + k] }
    }

    /** a · b · c · … */
    fun product(vararg ms: FloatArray): FloatArray = ms.reduce(::multiply)

    fun transformPoint(m: FloatArray, v: Vec3f) = Vec3f(
        m[0] * v.x + m[4] * v.y + m[8] * v.z + m[12],
        m[1] * v.x + m[5] * v.y + m[9] * v.z + m[13],
        m[2] * v.x + m[6] * v.y + m[10] * v.z + m[14],
    )

    fun transformDirection(m: FloatArray, v: Vec3f) = Vec3f(
        m[0] * v.x + m[4] * v.y + m[8] * v.z,
        m[1] * v.x + m[5] * v.y + m[9] * v.z,
        m[2] * v.x + m[6] * v.y + m[10] * v.z,
    )

    /** A 4×4 from a row-major 3×3. */
    private fun rotation3(r: FloatArray) = FloatArray(16).also { m ->
        for (row in 0..2) for (col in 0..2) m[col * 4 + row] = r[row * 3 + col]
        m[15] = 1f
    }

    private fun component(v: Vec3f, i: Int) = when (i) {
        0 -> v.x
        1 -> v.y
        else -> v.z
    }
}

/**
 * Unit up, front and right (front × up) from [up] and [front]: front loses its component along up. If
 * front is (nearly) parallel to up, any direction perpendicular to up stands in for it.
 */
fun orthonormalFrame(up: Vec3f, front: Vec3f): Triple<Vec3f, Vec3f, Vec3f> {
    val u = up.normalized()
    val f = horizontalPart(front, u)?.normalized() ?: anyPerpendicular(u)
    return Triple(u, f, f.cross(u))
}

/** [v] without its component along the unit vector [up], or null if almost nothing is left. */
fun horizontalPart(v: Vec3f, up: Vec3f, minLength: Float = 1e-6f): Vec3f? {
    val h = v - up * v.dot(up)
    return if (h.length() < minLength) null else h
}

/** Some unit vector perpendicular to the unit vector [v]. */
fun anyPerpendicular(v: Vec3f): Vec3f {
    val helper = if (Math.abs(v.x) < 0.9f) Vec3f(1f, 0f, 0f) else Vec3f(0f, 1f, 0f)
    return v.cross(helper).normalized()
}

/**
 * The head's world position and gaze (unit, the camera's −z in the world) from Inmo's world-to-eye view
 * matrix (`getViewMatrix()`; not `getPose()`, which uses a Z-up frame).
 */
fun headFromView(view: FloatArray): Pair<Vec3f, Vec3f> {
    // The rotation's rows are the eye's axes in world coordinates; the eye sits at −Rᵀt.
    val t = Vec3f(view[12], view[13], view[14])
    val column = { c: Int -> Vec3f(view[c * 4], view[c * 4 + 1], view[c * 4 + 2]) }
    val position = Vec3f(-column(0).dot(t), -column(1).dot(t), -column(2).dot(t))
    val gaze = -Vec3f(view[2], view[6], view[10])
    return Pair(position, gaze)
}
