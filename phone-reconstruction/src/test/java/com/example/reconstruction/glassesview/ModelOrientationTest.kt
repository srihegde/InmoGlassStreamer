package com.example.reconstruction.glassesview

import com.example.reconstruction.export.KeyframeRecord
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.pipeline.StageTimings
import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.sqrt

class ModelOrientationTest {
    private val up = Vec3(0.0, -1.0, 0.0)

    @Test
    fun frontIsHorizontal() {
        val front = ModelOrientation.front(up, Vec3(0.2, -0.5, 0.84))

        assertEquals(0.0, front.dot(up), 1e-9)
        assertEquals(1.0, front.norm(), 1e-9)
        // It keeps the camera's heading.
        assertEquals(0.2 / sqrt(0.2 * 0.2 + 0.84 * 0.84), front.x, 1e-9)
    }

    @Test
    fun frontFallsBackWhenLookingStraightDown() {
        val front = ModelOrientation.front(up, Vec3(0.02, -0.999, 0.01))

        assertEquals(Vec3(1.0, 0.0, 0.0), front)
    }

    @Test
    fun frontFallsBackWhenNull() {
        val front = ModelOrientation.front(up, null)

        assertEquals(Vec3(1.0, 0.0, 0.0), front)
    }

    @Test
    fun frontUsesWorldZWhenUpIsAlongX() {
        val front = ModelOrientation.front(Vec3(1.0, 0.0, 0.0), null)

        assertEquals(0.0, front.dot(Vec3(1.0, 0.0, 0.0)), 1e-9)
        assertEquals(Vec3(0.0, 0.0, 1.0), front)
    }

    @Test
    fun frontIsPerpendicularForTiltedUp() {
        val tilted = Vec3(0.3, -0.9, 0.1).normalized()

        val front = ModelOrientation.front(tilted, Vec3(0.0, 0.0, 1.0))

        assertEquals(0.0, front.dot(tilted), 1e-9)
        assertEquals(1.0, front.norm(), 1e-9)
    }

    private fun keyframe(rotation: Quat) = KeyframeRecord(
        timestampUs = 0, position = Vec3(1.0, 2.0, 3.0), rotation = rotation,
        scaleApplied = 1.0, perKeyframeScale = null,
        timings = StageTimings(0, 0, 0, 0),
    )

    @Test
    fun cameraForwardOfIdentityPoseIsPlusZ() {
        val forward = keyframe(Quat(1.0, 0.0, 0.0, 0.0)).cameraForward()

        assertEquals(Vec3(0.0, 0.0, 1.0), forward)
    }

    @Test
    fun cameraForwardFollowsRotation() {
        // 90 degrees about +y (camera-to-world) takes the camera's +z to world +x.
        val s = sqrt(0.5)
        val forward = keyframe(Quat(s, 0.0, s, 0.0)).cameraForward()

        assertEquals(1.0, forward.x, 1e-9)
        assertEquals(0.0, forward.y, 1e-9)
        assertEquals(0.0, forward.z, 1e-9)
    }
}
