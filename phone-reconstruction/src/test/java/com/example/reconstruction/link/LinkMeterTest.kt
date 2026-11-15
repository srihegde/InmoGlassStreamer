package com.example.reconstruction.link

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class LinkMeterTest {
    private val ms = 1_000_000L
    private var now = 0L
    private val meter = LinkMeter { now }

    @Test
    fun countsBytesPerDirection() {
        meter.onUplink(3, 1_000)
        meter.onUplink(3, 500)
        meter.onUplink(8, 20)
        meter.onDownlink(12, 40)
        now = 1_000 * ms
        val s = meter.snapshot()
        assertEquals(1_520L, s.upBytes)
        assertEquals(40L, s.downBytes)
        assertEquals(mapOf(3 to 2, 8 to 1), s.upMessages)
        assertEquals(mapOf(12 to 1), s.downMessages)
        assertEquals(1_000 * ms, s.periodNs)
    }

    @Test
    fun gapsBetweenFramesReported() {
        for (t in listOf(0L, 33L, 66L, 266L)) {
            now = t * ms
            meter.onFrameArrived(t * 1_000)
        }
        now = 300 * ms
        val s = meter.snapshot()
        assertEquals(4, s.frames)
        assertEquals(listOf(33.0, 33.0, 200.0), s.gapsMs)
        assertEquals(200.0, s.maxGapMs, 1e-9)
    }

    @Test
    fun fewerThanTwoFramesHaveNoGap() {
        assertEquals(0.0, meter.snapshot().maxGapMs, 0.0)
        now = 50 * ms
        meter.onFrameArrived(0)
        now = 100 * ms
        val s = meter.snapshot()
        assertEquals(1, s.frames)
        assertTrue(s.gapsMs.isEmpty())
        assertEquals(0.0, s.maxGapMs, 0.0)
    }

    @Test
    fun snapshotResetsCounters() {
        meter.onUplink(3, 100)
        meter.onDownlink(12, 10)
        meter.onFrameArrived(0)
        now = 33 * ms
        meter.onFrameArrived(33_000)
        now = 1_000 * ms
        meter.snapshot()

        now = 1_500 * ms
        val second = meter.snapshot()
        assertEquals(500 * ms, second.periodNs)
        assertEquals(0L, second.upBytes)
        assertEquals(0L, second.downBytes)
        assertTrue(second.upMessages.isEmpty())
        assertTrue(second.downMessages.isEmpty())
        assertEquals(0, second.frames)
        assertEquals(0.0, second.maxGapMs, 0.0)
        assertTrue(second.gapsMs.isEmpty())
    }

    @Test
    fun gapsAreMeasuredWithinAPeriodOnly() {
        now = 100 * ms
        meter.onFrameArrived(0)
        now = 200 * ms
        meter.snapshot()
        // The first frame of the next period has nothing before it in that period.
        now = 5_000 * ms
        meter.onFrameArrived(1)
        now = 5_033 * ms
        meter.onFrameArrived(2)
        now = 5_100 * ms
        val s = meter.snapshot()
        assertEquals(2, s.frames)
        assertEquals(listOf(33.0), s.gapsMs)
    }

    @Test
    fun snapshotIsNotChangedByLaterTraffic() {
        meter.onUplink(3, 10)
        val s = meter.snapshot()
        meter.onUplink(3, 10)
        assertEquals(mapOf(3 to 1), s.upMessages)
        assertEquals(10L, s.upBytes)
    }
}
