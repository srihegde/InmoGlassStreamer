package com.example.glass_transmitter.ar

import org.junit.Assert.assertEquals
import org.junit.Test

/** The tracking check's per-frame view-matrix measurements. */
class FrameStepsTest {

    @Test
    fun countsRepeatsAndMeasuresSteps() {
        val steps = FrameSteps()
        val start = view(yawDegrees = 0.0, eyeX = 0.0)
        steps.record(start, callNs = 1_000_000)
        steps.record(start.copyOf(), callNs = 2_500_000)
        steps.record(view(yawDegrees = 10.0, eyeX = 0.005), callNs = 1_000_000)

        assertEquals("[1,1,5.00,5.00,10.000,10.000,2.50]", steps.drain())
        assertEquals("[0,0,0.00,0.00,0.000,0.000,0.00]", steps.drain())
    }

    @Test
    fun smallRotationsStayAccurate() {
        assertEquals(0.01, rotationBetween(view(0.0, 0.0), view(0.01, 0.0)), 1e-4)
    }

    /** The view of an eye at (eyeX, 0, 0) turned [yawDegrees] about +y, column-major. */
    private fun view(yawDegrees: Double, eyeX: Double): FloatArray {
        val t = Math.toRadians(yawDegrees)
        val c = Math.cos(t)
        val s = Math.sin(t)
        // Eye to world is the turn about y; world to eye is its transpose, with t = -R·eye.
        val r = arrayOf(doubleArrayOf(c, 0.0, -s), doubleArrayOf(0.0, 1.0, 0.0), doubleArrayOf(s, 0.0, c))
        val m = FloatArray(16)
        for (row in 0..2) {
            for (col in 0..2) m[col * 4 + row] = r[row][col].toFloat()
            m[12 + row] = (-r[row][0] * eyeX).toFloat()
        }
        m[15] = 1f
        return m
    }
}
