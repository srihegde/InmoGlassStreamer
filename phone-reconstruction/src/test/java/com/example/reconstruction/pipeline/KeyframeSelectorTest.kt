package com.example.reconstruction.pipeline

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class KeyframeSelectorTest {
    private val sharp = 100.0

    private fun at(x: Double, turnDeg: Double = 0.0) =
        Pose(Vec3(x, 0.0, 0.0), Quat.fromAxisAngle(Vec3(0.0, 1.0, 0.0), Math.toRadians(turnDeg)))

    @Test
    fun firstFrameAccepted() {
        assertTrue(KeyframeSelector().consider(at(0.0), sharp))
    }

    @Test
    fun smallMotionRejected() {
        val s = KeyframeSelector()
        s.accepted(at(0.0))
        assertFalse(s.consider(at(0.05, turnDeg = 3.0), sharp))
    }

    @Test
    fun translationTriggers() {
        val s = KeyframeSelector()
        s.accepted(at(0.0))
        assertTrue(s.consider(at(0.11), sharp))
    }

    @Test
    fun rotationTriggers() {
        val s = KeyframeSelector()
        s.accepted(at(0.0))
        assertTrue(s.consider(at(0.0, turnDeg = 9.0), sharp))
    }

    @Test
    fun blurryFrameRejected() {
        val s = KeyframeSelector()
        // No keyframe accepted yet, so every frame has moved enough: only sharpness decides.
        repeat(10) { assertTrue(s.consider(at(0.0), sharp)) }
        assertFalse(s.consider(at(0.0), 30.0))
        assertTrue("0.7 of the median is sharp enough", s.consider(at(0.0), 70.0))
    }

    @Test
    fun motionMeasuredFromAcceptedNotCandidate() {
        val s = KeyframeSelector()
        s.accepted(at(0.0))
        assertTrue(s.consider(at(0.11), sharp)) // a candidate, but the pipeline never took it
        assertTrue("0.15 m from the accepted keyframe, though 4 cm from the candidate", s.consider(at(0.15), sharp))
        s.accepted(at(0.15))
        assertFalse(s.consider(at(0.2), sharp))
    }
}
