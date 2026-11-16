package com.example.glass_transmitter.viewer

import org.junit.Test

/** The head's position and gaze from Inmo's world-to-eye view matrix. */
class ArMathTest {

    @Test
    fun headFromViewAtTheOrigin() {
        val identity = columnMajor(floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f), floatArrayOf(0f, 0f, 0f))

        val (position, gaze) = headFromView(identity)

        assertVec(Vec3f(0f, 0f, 0f), position)
        assertVec(Vec3f(0f, 0f, -1f), gaze)
    }

    @Test
    fun headFromViewOfAMovedAndTurnedEye() {
        // The eye at (1, 2, 3) turned 90° left about +y, so it looks down world -x.
        // World to eye: R = [[0,0,-1],[0,1,0],[1,0,0]], t = -R·eye = (3, -2, -1).
        val view = columnMajor(floatArrayOf(0f, 0f, -1f, 0f, 1f, 0f, 1f, 0f, 0f), floatArrayOf(3f, -2f, -1f))

        val (position, gaze) = headFromView(view)

        assertVec(Vec3f(1f, 2f, 3f), position)
        assertVec(Vec3f(-1f, 0f, 0f), gaze)
    }

    @Test
    fun headFromViewOfAnEyeLookingDown() {
        // The eye at (0, 1.5, 0) pitched 30° down: its forward is (0, -sin30, -cos30) in the world.
        val s = 0.5f
        val c = Math.sqrt(0.75).toFloat()
        // Rows of R are the eye's axes in the world: right (1,0,0), up (0,c,-s), back (0,s,c).
        val r = floatArrayOf(1f, 0f, 0f, 0f, c, -s, 0f, s, c)
        val eye = floatArrayOf(0f, 1.5f, 0f)
        val t = FloatArray(3) { row -> -(r[row * 3] * eye[0] + r[row * 3 + 1] * eye[1] + r[row * 3 + 2] * eye[2]) }

        val (position, gaze) = headFromView(columnMajor(r, t))

        assertVec(Vec3f(0f, 1.5f, 0f), position)
        assertVec(Vec3f(0f, -s, -c), gaze)
    }

    /** A column-major 4×4 from a row-major 3×3 rotation and a translation. */
    private fun columnMajor(rotation: FloatArray, translation: FloatArray) = FloatArray(16).also { m ->
        for (row in 0..2) for (col in 0..2) m[col * 4 + row] = rotation[row * 3 + col]
        for (row in 0..2) m[12 + row] = translation[row]
        m[15] = 1f
    }
}
