package com.example.glass_transmitter.viewer

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** Telling "tracking lost" from poses that are zero or have stopped changing. */
class PoseWatchTest {

    private val watch = PoseWatch()

    private fun pose(i: Int) = floatArrayOf(0.01f * i, 0.5f, -0.2f, 0f, 0f, 0f, 1f)

    @Test
    fun zerosAreNotTracking() {
        assertFalse(watch.onPose(FloatArray(7), 0L))
        assertFalse(watch.onPose(FloatArray(16), MS))
        assertTrue(watch.onPose(pose(1), 2 * MS))
        assertFalse(watch.onPose(FloatArray(7), 3 * MS))
    }

    @Test
    fun frozenFor500msIsLost() {
        assertTrue(watch.onPose(pose(1), 0L))
        assertTrue(watch.onPose(pose(1), 499 * MS))
        assertFalse(watch.onPose(pose(1), 500 * MS))
        assertFalse(watch.onPose(pose(1), 2_000 * MS))
    }

    @Test
    fun recoversOnChange() {
        watch.onPose(pose(1), 0L)
        assertFalse(watch.onPose(pose(1), 600 * MS))

        assertTrue(watch.onPose(pose(2), 610 * MS))
        // The freeze timer restarts from the change.
        assertTrue(watch.onPose(pose(2), 1_000 * MS))
        assertFalse(watch.onPose(pose(2), 1_110 * MS))
    }

    @Test
    fun recoversAfterZerosEvenOnTheSamePoseAsBefore() {
        watch.onPose(pose(1), 0L)
        assertFalse(watch.onPose(FloatArray(7), 10 * MS))

        assertTrue(watch.onPose(pose(1), 20 * MS))
    }

    @Test
    fun stillTrackingUnder500ms() {
        var now = 0L
        // Poses that change on most frames, with the occasional repeat seen on the device.
        for (i in 0 until 120) {
            assertTrue(watch.onPose(pose(i / 2), now))
            now += 16 * MS
        }
    }

    @Test
    fun acceptsTheViewMatrix() {
        val view = FloatArray(16).also { it[0] = 1f; it[5] = 1f; it[10] = 1f; it[15] = 1f; it[13] = -1.5f }

        assertTrue(watch.onPose(view, 0L))
        assertFalse(watch.onPose(view.copyOf(), 500 * MS))
        assertTrue(watch.onPose(view.copyOf().also { it[12] = 0.001f }, 510 * MS))
    }

    private companion object {
        const val MS = 1_000_000L
    }
}
