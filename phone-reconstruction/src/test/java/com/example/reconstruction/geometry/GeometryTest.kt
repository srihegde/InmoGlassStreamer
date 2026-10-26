package com.example.reconstruction.geometry

import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking
import org.junit.Assert.assertEquals
import org.junit.Test

class GeometryTest {
    private fun assertVec(expected: Vec3, actual: Vec3, tolerance: Double = 1e-9) {
        assertEquals("x", expected.x, actual.x, tolerance)
        assertEquals("y", expected.y, actual.y, tolerance)
        assertEquals("z", expected.z, actual.z, tolerance)
    }

    private val pose = Pose(Vec3(1.0, -2.0, 0.5), Quat.fromAxisAngle(Vec3(1.0, 2.0, -0.5), 1.1))

    @Test
    fun rotateMatchesAxisAngle() {
        val quarterTurnAboutZ = Quat.fromAxisAngle(Vec3(0.0, 0.0, 1.0), Math.PI / 2)
        assertVec(Vec3(0.0, 1.0, 0.0), quarterTurnAboutZ.rotate(Vec3(1.0, 0.0, 0.0)))
    }

    @Test
    fun inverseTransformUndoesTransform() {
        val p = Vec3(0.3, 4.0, -1.2)
        assertVec(p, pose.inverseTransform(pose.transform(p)))
        // Camera-to-world: the camera's origin lands on its position in the world.
        assertVec(pose.position, pose.transform(Vec3(0.0, 0.0, 0.0)))
    }

    @Test
    fun rotationRowMajorMatchesRotate() {
        val m = pose.rotationRowMajor()
        val v = Vec3(0.7, -0.1, 2.0)
        val product = Vec3(
            m[0] * v.x + m[1] * v.y + m[2] * v.z,
            m[3] * v.x + m[4] * v.y + m[5] * v.z,
            m[6] * v.x + m[7] * v.y + m[8] * v.z,
        )
        assertVec(pose.rotation.rotate(v), product, tolerance = 1e-6)
        val t = pose.translation()
        assertVec(pose.position, Vec3(t[0].toDouble(), t[1].toDouble(), t[2].toDouble()), tolerance = 1e-6)
    }

    @Test
    fun fromMessageNormalisesQuaternion() {
        // 0.5% too long, which the stream reader still accepts.
        val q = Quat.fromAxisAngle(Vec3(0.0, 1.0, 1.0), 0.8)
        val k = 1.005f
        val message = StreamMessage.CameraPose(
            0L, 1f, 2f, 3f,
            q.w.toFloat() * k, q.x.toFloat() * k, q.y.toFloat() * k, q.z.toFloat() * k,
            Tracking.GOOD,
        )
        val r = Pose.from(message).rotation
        assertEquals(1.0, Math.sqrt(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z), 1e-12)
        assertEquals(q.w, r.w, 1e-6)
        assertEquals(q.x, r.x, 1e-6)
        assertEquals(q.y, r.y, 1e-6)
        assertEquals(q.z, r.z, 1e-6)
    }
}
