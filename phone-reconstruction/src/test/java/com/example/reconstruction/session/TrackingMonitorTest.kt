package com.example.reconstruction.session

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class TrackingMonitorTest {
    @Test
    fun notLostBeforeThreshold() {
        val m = TrackingMonitor()
        assertFalse(m.update(true, 0))
        assertFalse(m.update(true, 1_999))
    }

    @Test
    fun lostAtThreshold() {
        val m = TrackingMonitor()
        assertFalse(m.update(true, 0))
        assertTrue(m.update(true, 2_000))
        assertTrue(m.update(true, 5_000))
    }

    @Test
    fun goodFrameResets() {
        val m = TrackingMonitor()
        assertFalse(m.update(true, 0))
        assertTrue(m.update(true, 2_500))
        assertFalse(m.update(false, 2_600))
        assertFalse(m.update(true, 2_700)) // a fresh loss starts counting again
        assertFalse(m.update(true, 4_699))
        assertTrue(m.update(true, 4_700))
    }

    @Test
    fun goodFramesAreNeverLost() {
        val m = TrackingMonitor()
        assertFalse(m.update(false, 0))
        assertFalse(m.update(false, 10_000))
    }

    @Test
    fun customThreshold() {
        val m = TrackingMonitor(thresholdMs = 500)
        assertFalse(m.update(true, 100))
        assertFalse(m.update(true, 599))
        assertTrue(m.update(true, 600))
    }
}
