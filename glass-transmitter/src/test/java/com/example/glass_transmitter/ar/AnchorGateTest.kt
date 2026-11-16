package com.example.glass_transmitter.ar

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** When the tracking check may anchor its cube: only on settled, real tracking. */
class AnchorGateTest {

    @Test
    fun nearIdentityAllowsFloatNoiseOnly() {
        assertTrue(isNearIdentity(identity()))
        assertTrue(isNearIdentity(identity().also { it[12] = 1e-6f; it[0] = 0.9999999f }))
        assertFalse(isNearIdentity(turned(1.0)))
        assertFalse(isNearIdentity(identity().also { it[13] = 0.01f }))
    }

    @Test
    fun theTrackersInitViewsNeverAnchor() {
        val gate = AnchorGate()
        var now = 0L
        repeat(60) { assertFalse(gate.ready(FloatArray(16), now)); now += FRAME_NS }
        // What the session saw: views within float noise of the identity before the init jump.
        repeat(180) { i -> assertFalse(gate.ready(identity().also { it[14] = i * 1e-7f }, now)); now += FRAME_NS }
    }

    @Test
    fun anchorsAfterOneAndAHalfSecondsOfRealTracking() {
        val gate = AnchorGate()
        var now = 0L
        // 1.5 s of frames, each a slightly different real view: not yet.
        repeat(90) { i -> assertFalse("frame $i", gate.ready(turned(30.0 + i * 0.01), now)); now += FRAME_NS }
        assertTrue(gate.ready(turned(31.0), now))
    }

    @Test
    fun aNearIdentityViewRestartsTheWait() {
        val gate = AnchorGate()
        var now = 0L
        repeat(80) { i -> gate.ready(turned(30.0 + i * 0.01), now); now += FRAME_NS }
        assertFalse(gate.ready(identity(), now))
        now += FRAME_NS
        repeat(90) { i -> assertFalse(gate.ready(turned(31.0 + i * 0.01), now)); now += FRAME_NS }
        assertTrue(gate.ready(turned(32.0), now))
    }

    @Test
    fun aFrozenViewWaitsUntilTrackingMovesAgain() {
        val gate = AnchorGate()
        var now = 0L
        val frozen = turned(30.0)
        repeat(120) { assertFalse(gate.ready(frozen.copyOf(), now)); now += FRAME_NS }
        assertTrue(gate.ready(turned(30.01), now))
    }

    private fun identity() = FloatArray(16).also { for (i in 0..3) it[i * 5] = 1f }

    /** A real view: turned [degrees] about +y, eye 1 cm off the origin. Column-major. */
    private fun turned(degrees: Double): FloatArray {
        val t = Math.toRadians(degrees)
        return identity().also {
            it[0] = Math.cos(t).toFloat()
            it[8] = Math.sin(t).toFloat()
            it[2] = -Math.sin(t).toFloat()
            it[10] = Math.cos(t).toFloat()
            it[12] = 0.01f
        }
    }

    private companion object {
        const val FRAME_NS = 16_666_667L
    }
}
