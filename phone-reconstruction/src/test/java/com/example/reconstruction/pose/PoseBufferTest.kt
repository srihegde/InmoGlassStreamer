package com.example.reconstruction.pose

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

class PoseBufferTest {
    private fun pose(t: Long, x: Float, q: FloatArray = floatArrayOf(1f, 0f, 0f, 0f), tr: Tracking = Tracking.GOOD) =
        StreamMessage.CameraPose(t, x, 0f, 0f, q[0], q[1], q[2], q[3], tr)

    private fun found(lookup: PoseLookup): Pose {
        assertTrue("expected Found, got $lookup", lookup is PoseLookup.Found)
        return (lookup as PoseLookup.Found).pose
    }

    @Test
    fun interpolatesMidway() { // x 0 -> 1, rotation 0 -> 90 deg about z
        val b = PoseBuffer()
        val s = Math.sqrt(0.5).toFloat()
        b.add(pose(0, 0f))
        b.add(pose(100_000, 1f, floatArrayOf(s, 0f, 0f, s)))
        val p = found(b.poseAt(50_000))
        assertEquals(0.5, p.position.x, 1e-6)
        assertEquals(45.0, p.angleDegTo(Pose.from(pose(0, 0f))), 1e-4)
    }

    @Test
    fun exactTimestamp() {
        val b = PoseBuffer()
        b.add(pose(0, 0f))
        b.add(pose(100_000, 1f))
        assertEquals(0.0, found(b.poseAt(0)).position.x, 0.0)
    }

    @Test
    fun missingBeforeFirstPose() {
        val b = PoseBuffer()
        b.add(pose(100_000, 0f))
        b.add(pose(200_000, 1f))
        assertSame(PoseLookup.Missing, b.poseAt(50_000))
    }

    @Test
    fun missingWhenGapTooLarge() {
        val b = PoseBuffer()
        b.add(pose(0, 0f))
        b.add(pose(300_000, 1f))
        assertSame(PoseLookup.Missing, b.poseAt(150_000))
    }

    @Test
    fun trackingLostWhenNeighbourNotGood() {
        val b = PoseBuffer()
        b.add(pose(0, 0f))
        b.add(pose(100_000, 1f, tr = Tracking.LIMITED))
        assertSame(PoseLookup.TrackingLost, b.poseAt(50_000))
    }

    @Test
    fun outOfOrderInsertion() {
        val b = PoseBuffer()
        b.add(pose(100_000, 1f))
        b.add(pose(0, 0f))
        assertEquals(0.5, found(b.poseAt(50_000)).position.x, 1e-6)
    }

    @Test
    fun duplicateTimestampReplaces() {
        val b = PoseBuffer()
        b.add(pose(0, 5f))
        b.add(pose(0, 0f))
        b.add(pose(100_000, 1f))
        assertEquals(0.5, found(b.poseAt(50_000)).position.x, 1e-6)
    }

    @Test
    fun shortestPathAcrossSignFlip() {
        val q = Quat.fromAxisAngle(Vec3(0.2, -1.0, 0.4), 1.0)
        val plus = floatArrayOf(q.w.toFloat(), q.x.toFloat(), q.y.toFloat(), q.z.toFloat())
        val minus = FloatArray(4) { -plus[it] }
        val b = PoseBuffer()
        b.add(pose(0, 0f, plus))
        b.add(pose(100_000, 0f, minus))
        val p = found(b.poseAt(50_000))
        assertTrue(p.angleDegTo(Pose.from(pose(0, 0f, plus))) < 1e-6)
    }

    @Test
    fun acceptsNegativeTimestamps() { // replayed recordings have poses before the first frame
        val b = PoseBuffer()
        b.add(pose(-50_000, 0f))
        b.add(pose(50_000, 1f))
        assertEquals(0.5, found(b.poseAt(0)).position.x, 1e-6)
    }

    @Test
    fun dropsOldestBeyondCapacity() {
        val b = PoseBuffer(capacity = 3)
        for (k in 0..3) b.add(pose(k * 100_000L, k.toFloat()))
        assertSame(PoseLookup.Missing, b.poseAt(50_000))
        assertEquals(1.5, found(b.poseAt(150_000)).position.x, 1e-6)
    }

    @Test
    fun latestGoodSkipsPosesThatAreNotGood() {
        val b = PoseBuffer()
        b.add(pose(0, 0f))
        b.add(pose(100_000, 1f))
        b.add(pose(200_000, 2f, tr = Tracking.LOST))
        assertEquals(1.0, b.latestGood()!!.position.x, 0.0)
        b.clear()
        assertEquals(null, b.latestGood())
    }
}
