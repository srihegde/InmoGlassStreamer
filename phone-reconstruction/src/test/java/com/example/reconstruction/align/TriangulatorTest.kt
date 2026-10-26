package com.example.reconstruction.align

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.streamcore.StreamMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class TriangulatorTest {

    /** TUM fr3's colour camera. */
    private val k = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)
    private val identity = Quat(1.0, 0.0, 0.0, 0.0)
    private val poseA = Pose(Vec3(0.0, 0.0, 0.0), identity)
    private val poseB = Pose(Vec3(0.2, 0.0, 0.0), identity)
    private val point = Vec3(0.3, -0.1, 2.0)

    /** [p] in [pose]'s image, ignoring which side of the camera it is on. */
    private fun project(p: Vec3, pose: Pose): Pair<Double, Double> {
        val c = pose.inverseTransform(p)
        return k.fx * c.x / c.z + k.cx to k.fy * c.y / c.z + k.cy
    }

    private fun matchOf(p: Vec3, duB: Double = 0.0, dvB: Double = 0.0): Match {
        val (uA, vA) = project(p, poseA)
        val (uB, vB) = project(p, poseB)
        return Match(uA.toFloat(), vA.toFloat(), (uB + duB).toFloat(), (vB + dvB).toFloat())
    }

    @Test
    fun recoversExactPoint() {
        val t = Triangulator.triangulate(matchOf(point), poseA, poseB, k)
        assertNotNull(t)
        assertEquals(point.x, t!!.pointWorld.x, 1e-6)
        assertEquals(point.y, t.pointWorld.y, 1e-6)
        assertEquals(point.z, t.pointWorld.z, 1e-6)
        assertEquals(2.0, t.depthInB, 1e-6)
    }

    @Test
    fun rejectsLowParallax() {
        // 0.2 m of baseline at 50 m is about 0.23 degrees of parallax.
        assertNull(Triangulator.triangulate(matchOf(Vec3(0.3, -0.1, 50.0)), poseA, poseB, k))
    }

    @Test
    fun rejectsInconsistentMatch() {
        // The baseline is along x, so the epipolar lines are image rows: a shift along a row is just
        // another depth. Shifting B's pixel 10 px off its row makes the rays miss each other.
        assertNull(Triangulator.triangulate(matchOf(point, dvB = 10.0), poseA, poseB, k))
    }

    @Test
    fun rejectsPointBehindCamera() {
        assertNull(Triangulator.triangulate(matchOf(Vec3(0.3, -0.1, -2.0)), poseA, poseB, k))
    }
}
