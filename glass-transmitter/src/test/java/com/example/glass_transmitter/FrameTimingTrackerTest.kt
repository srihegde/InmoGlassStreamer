package com.example.glass_transmitter

import com.example.streamcore.StreamMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class FrameTimingTrackerTest {

    private val tracker = FrameTimingTracker(capacity = 4)

    @Test
    fun fullSequenceYieldsOneFrameTiming() {
        tracker.onSensor(33_333L, sensorNs = 33_333_000L, arrivalNs = 58_000_000L)
        tracker.onEncodeIn(33_333L, 59_000_000L)
        tracker.onEncodeOut(33_333L, 71_000_000L, size = 12_345, key = true)
        tracker.onEnqueue(33_333L, 72_000_000L)

        val timing = tracker.onWrite(33_333L, startNs = 73_000_000L, endNs = 80_000_000L)

        assertEquals(
            StreamMessage.FrameTiming(
                ptsUs = 33_333L,
                sensorNs = 33_333_000L,
                arrivalNs = 58_000_000L,
                encodeInNs = 59_000_000L,
                encodeOutNs = 71_000_000L,
                enqueueNs = 72_000_000L,
                writeStartNs = 73_000_000L,
                writeEndNs = 80_000_000L,
                sizeBytes = 12_345,
                keyframe = true,
            ),
            timing,
        )
        assertNull("one message per frame", tracker.onWrite(33_333L, 81_000_000L, 82_000_000L))
    }

    @Test
    fun interleavedFramesAreKeptApart() {
        tracker.onSensor(1L, 1_000L, 2_000L)
        tracker.onSensor(2L, 2_000L, 3_000L)
        tracker.onEncodeIn(1L, 4_000L)
        tracker.onEncodeIn(2L, 5_000L)
        tracker.onEncodeOut(2L, 6_000L, 20, false)
        tracker.onEncodeOut(1L, 7_000L, 10, true)
        tracker.onEnqueue(1L, 8_000L)
        tracker.onEnqueue(2L, 9_000L)

        assertEquals(StreamMessage.FrameTiming(2L, 2_000L, 3_000L, 5_000L, 6_000L, 9_000L, 10_000L, 11_000L, 20, false), tracker.onWrite(2L, 10_000L, 11_000L))
        assertEquals(StreamMessage.FrameTiming(1L, 1_000L, 2_000L, 4_000L, 7_000L, 8_000L, 12_000L, 13_000L, 10, true), tracker.onWrite(1L, 12_000L, 13_000L))
    }

    @Test
    fun missingStagesGiveNoMessage() {
        tracker.onSensor(1L, 1_000L, 2_000L)
        tracker.onEncodeOut(1L, 3_000L, 100, false)
        tracker.onEnqueue(1L, 4_000L)

        assertNull("no encoder-input time", tracker.onWrite(1L, 5_000L, 6_000L))
        assertNull("never seen", tracker.onWrite(99L, 5_000L, 6_000L))
    }

    @Test
    fun framesThatNeverReachTheSocketAreForgotten() {
        for (pts in 1L..5L) completeUpToEnqueue(pts)

        assertNull("the oldest of five was dropped to keep four", tracker.onWrite(1L, 100L, 200L))
        assertEquals(5L, tracker.onWrite(5L, 100L, 200L)?.ptsUs)
    }

    private fun completeUpToEnqueue(pts: Long) {
        tracker.onSensor(pts, pts * 10, pts * 10 + 1)
        tracker.onEncodeIn(pts, pts * 10 + 2)
        tracker.onEncodeOut(pts, pts * 10 + 3, 1, false)
        tracker.onEnqueue(pts, pts * 10 + 4)
    }
}
