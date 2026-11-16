package com.example.glass_transmitter.ar

import org.junit.Assert.assertArrayEquals
import org.junit.Test

/** Where the tracking check puts its cube, from a world-to-eye view matrix. */
class AnchorInFrontTest {

    @Test
    fun eyeAtTheOriginLookingDownMinusZ() {
        val identity = columnMajor(floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f), floatArrayOf(0f, 0f, 0f))

        assertArrayEquals(floatArrayOf(0f, 0f, -1.2f), anchorInFront(identity, 1.2f), 1e-6f)
    }

    @Test
    fun movedAndTurnedEye() {
        // The eye at (1, 2, 3) turned 90° left about +y, so it looks down world -x.
        // World to eye: R = [[0,0,-1],[0,1,0],[1,0,0]], t = -R·eye = (3, -2, -1).
        val view = columnMajor(floatArrayOf(0f, 0f, -1f, 0f, 1f, 0f, 1f, 0f, 0f), floatArrayOf(3f, -2f, -1f))

        assertArrayEquals(floatArrayOf(-0.2f, 2f, 3f), anchorInFront(view, 1.2f), 1e-5f)
    }

    /** A column-major 4×4 from a row-major 3×3 rotation and a translation. */
    private fun columnMajor(rotation: FloatArray, translation: FloatArray) = FloatArray(16).also { m ->
        for (row in 0..2) for (col in 0..2) m[col * 4 + row] = rotation[row * 3 + col]
        for (row in 0..2) m[12 + row] = translation[row]
        m[15] = 1f
    }
}
