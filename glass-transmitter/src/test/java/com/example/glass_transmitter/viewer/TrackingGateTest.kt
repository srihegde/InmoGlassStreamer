package com.example.glass_transmitter.viewer

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** When the viewer may trust a frame's view: live (PoseWatch), settled (AnchorGate) and usable. */
class TrackingGateTest {

    private var now = 0L

    /** A world-to-eye view turned [deg] about +Y, with the eye 1.6 m up. */
    private fun turned(deg: Double): FloatArray {
        val c = Math.cos(Math.toRadians(deg)).toFloat()
        val s = Math.sin(Math.toRadians(deg)).toFloat()
        return floatArrayOf(c, 0f, s, 0f, 0f, 1f, 0f, 0f, -s, 0f, c, 0f, 0f, -1.6f, 0f, 1f)
    }

    private fun feed(gate: TrackingGate, frames: Int, startDeg: Double): List<Boolean> =
        (0 until frames).map { i -> gate.onView(turned(startDeg + i * 0.01), now).also { now += FRAME_NS } }

    @Test
    fun zerosAreNotTracking() {
        val gate = TrackingGate()
        repeat(200) { assertFalse(gate.onView(FloatArray(16), now)); now += FRAME_NS }
    }

    @Test
    fun tracksOnlyAfterOneAndAHalfSecondsOfLiveViews() {
        val gate = TrackingGate()
        assertTrue(feed(gate, 90, 30.0).none { it })
        assertTrue(gate.onView(turned(31.0), now))
        now += FRAME_NS
        // Settled: a single repeated frame doesn't lose it.
        assertTrue(gate.onView(turned(31.0), now))
        now += FRAME_NS
        assertTrue(feed(gate, 30, 32.0).all { it })
    }

    @Test
    fun aNonFiniteViewIsLostAndMustSettleAgain() {
        val gate = TrackingGate()
        feed(gate, 100, 30.0)
        assertTrue(gate.onView(turned(31.0), now))
        now += FRAME_NS
        assertFalse(gate.onView(turned(31.5).also { it[13] = Float.NaN }, now))
        now += FRAME_NS
        assertTrue(feed(gate, 90, 32.0).none { it })
        assertTrue(gate.onView(turned(33.0), now))
    }

    @Test
    fun aViewWithoutRotationIsNotUsable() {
        // Zero rotation but a translation: the gaze would be zero, its direction NaN.
        val noRotation = FloatArray(16).also { it[12] = 0.1f; it[15] = 1f }
        assertFalse(isUsableView(noRotation))
        assertFalse(isUsableView(FloatArray(16)))
        assertFalse(isUsableView(turned(10.0).also { it[0] = Float.POSITIVE_INFINITY }))
        assertTrue(isUsableView(turned(10.0)))
    }

    @Test
    fun aFrozenViewIsLostAndMustSettleAgain() {
        val gate = TrackingGate()
        feed(gate, 100, 30.0)
        val frozen = turned(31.0)
        assertTrue(gate.onView(frozen, now))
        repeat(31) { now += FRAME_NS; gate.onView(frozen, now) }
        assertFalse(gate.onView(frozen, now))
        now += FRAME_NS
        assertTrue(feed(gate, 90, 32.0).none { it })
        assertTrue(gate.onView(turned(33.0), now))
    }

    @Test
    fun skippingTheGateTrustsAnyUsableView() {
        val gate = TrackingGate(skip = true)
        assertTrue(gate.onView(Mat4.identity(), now))
        assertTrue(gate.onView(Mat4.identity(), now + 10 * NANOS_PER_SECOND))
        assertFalse(gate.onView(FloatArray(16), now))
    }

    private companion object {
        const val FRAME_NS = 16_666_667L
        const val NANOS_PER_SECOND = 1_000_000_000L
    }
}
