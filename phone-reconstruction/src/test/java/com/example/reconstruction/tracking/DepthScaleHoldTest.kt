package com.example.reconstruction.tracking

import com.example.reconstruction.depth.DepthInput
import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.Framing
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.pipeline.FusionHold
import com.example.reconstruction.pipeline.Keyframe
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class DepthScaleHoldTest {
    private val frame = I420Frame(64, 48, ByteArray(64 * 48), ByteArray(32 * 24), ByteArray(32 * 24))
    private val input: DepthInput = DepthPreprocessor.prepare(frame, StreamMessage.CameraIntrinsics(50f, 50f, 32f, 24f, null), Framing.PAD)

    /** Depth 3 m wherever the model image shows the frame. */
    private val depth = FloatArray(DepthPreprocessor.SIZE * DepthPreprocessor.SIZE).also { d ->
        val f = input.framing
        for (row in f.validTop until f.validBottom) for (col in f.validLeft until f.validRight) d[row * DepthPreprocessor.SIZE + col] = 3f
    }

    /** 120 points over the frame (a reliable sample needs 100) at map depth 3 / [trueScale]. */
    private fun points(trueScale: Double, count: Int = 120) = FloatArray(count * 3) { i ->
        when (i % 3) {
            0 -> 2f + (i / 3 % 12) * 5f
            1 -> 2f + (i / 3 / 12) * 4.5f
            else -> (3.0 / trueScale).toFloat()
        }
    }

    private fun keyframe(i: Int, token: Int, trueScale: Double = 2.0, points: FloatArray = points(trueScale)): FusionHold.Ready {
        val raw = Pose(Vec3(0.1 * i, 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0))
        val k = Keyframe(frame, 1_000L * i, raw, FrameTrack(raw, points, token, null))
        return FusionHold.Ready(k, input, depth, 5)
    }

    @Test
    fun keyframesAreKeptUntilTheScaleSettlesThenFusedAtScaledPoses() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val token = scale.follow(scale.restart(), 0)!!
        val hold = DepthScaleHold(scale)
        for (i in 0 until 4) {
            val r = hold.afterDepth(keyframe(i, token))
            assertTrue("held", r.fuse.isEmpty())
            assertEquals(0, r.dropped)
        }
        val released = hold.afterDepth(keyframe(4, token))
        assertEquals(listOf(0L, 1_000L, 2_000L, 3_000L, 4_000L), released.fuse.map { it.keyframe.timestampUs })
        assertEquals(listOf(0.0, 0.2, 0.4, 0.6, 0.8), released.fuse.map { Math.round(it.keyframe.pose.position.x * 1e6) / 1e6 })
        // Then live, at the running scale.
        val live = hold.afterDepth(keyframe(5, token)).fuse.single()
        assertEquals(1.0, live.keyframe.pose.position.x, 1e-6)
        assertEquals("the kept depth is the one measured", 3f, live.metricDepth.max())
    }

    @Test
    fun keyframesOfAMapGivenUpOnAreDropped() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val g = scale.restart()
        val first = scale.follow(g, 0)!!
        val hold = DepthScaleHold(scale)
        repeat(3) { hold.afterDepth(keyframe(it, first)) }
        val second = scale.follow(g, 1)!!
        val r = hold.afterDepth(keyframe(3, second, trueScale = 1.5))
        assertEquals("the three kept from map 0", 3, r.dropped)
        assertEquals("a late keyframe of map 0", 1, hold.afterDepth(keyframe(4, first)).dropped)
        repeat(3) { hold.afterDepth(keyframe(5 + it, second, trueScale = 1.5)) }
        val released = hold.afterDepth(keyframe(8, second, trueScale = 1.5))
        assertEquals(listOf(3_000L, 5_000L, 6_000L, 7_000L, 8_000L), released.fuse.map { it.keyframe.timestampUs })
        assertEquals(1.5 * 0.8, released.fuse.last().keyframe.pose.position.x, 1e-5)
    }

    @Test
    fun atMostTheCapIsKept() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val token = scale.follow(scale.restart(), 0)!!
        val hold = DepthScaleHold(scale, maxKept = 3)
        val noPoints = FloatArray(0)
        val drops = (0 until 5).map { hold.afterDepth(keyframe(it, token, points = noPoints)).dropped }
        assertEquals(listOf(0, 0, 0, 1, 1), drops)
    }

    @Test
    fun aKeyframeWithoutATrackIsFusedAsItIs() {
        val hold = DepthScaleHold(MapScale(newDepthScale = ::quickDepthScale))
        val k = Keyframe(frame, 7L, Pose(Vec3(1.0, 2.0, 3.0), Quat(1.0, 0.0, 0.0, 0.0)))
        val ready = FusionHold.Ready(k, input, depth, 5)
        assertTrue(hold.afterDepth(ready).fuse.single() === ready)
    }

    @Test
    fun keyframesStillKeptWhenTheCaptureEndsAreDropped() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val token = scale.follow(scale.restart(), 0)!!
        val hold = DepthScaleHold(scale)
        repeat(3) { assertTrue(hold.afterDepth(keyframe(it, token)).fuse.isEmpty()) }
        assertEquals(3, hold.dropHeld())
        assertEquals(0, hold.dropHeld())
    }

    /** A hold on map 0 whose scale settled at 2.0 on keyframes 0 to 4, with the samples it reports. */
    private fun settledHold(): Triple<DepthScaleHold, Int, MutableList<ScaleSampleRecord>> {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val token = scale.follow(scale.restart(), 0)!!
        val records = mutableListOf<ScaleSampleRecord>()
        val hold = DepthScaleHold(scale, onSample = { records += it })
        repeat(5) { hold.afterDepth(keyframe(it, token)) }
        return Triple(hold, token, records)
    }

    @Test
    fun aKeyframeWhoseSampleDisagreesWithTheScaleIsDropped() {
        val (hold, token, _) = settledHold()
        val r = hold.afterDepth(keyframe(5, token, trueScale = 6.0))
        assertTrue(r.fuse.isEmpty())
        assertEquals(1, r.dropped)
        assertEquals("then live again", 1, hold.afterDepth(keyframe(6, token)).fuse.size)
    }

    @Test
    fun whileTheScaleIsUncertainAgreeingKeyframesAreKeptAndFusedOnceItIsRestored() {
        val (hold, token, _) = settledHold()
        repeat(3) { assertEquals(1, hold.afterDepth(keyframe(5 + it, token, trueScale = 6.0)).dropped) }
        val noPoints = hold.afterDepth(keyframe(8, token, points = FloatArray(0)))
        assertTrue("a keyframe without a sample waits too", noPoints.fuse.isEmpty())
        assertEquals(0, noPoints.dropped)
        assertTrue("one agreeing sample doesn't restore it", hold.afterDepth(keyframe(9, token)).fuse.isEmpty())
        val released = hold.afterDepth(keyframe(10, token)).fuse
        assertEquals(listOf(8_000L, 9_000L, 10_000L), released.map { it.keyframe.timestampUs })
        assertEquals("at the settled scale", 2.0, released.last().keyframe.pose.position.x, 1e-6)
    }

    @Test
    fun everyKeyframeReportsItsScaleSample() {
        val (hold, token, records) = settledHold()
        repeat(3) { hold.afterDepth(keyframe(5 + it, token, trueScale = 6.0)) }
        hold.afterDepth(keyframe(8, token, points = FloatArray(0)))
        repeat(2) { hold.afterDepth(keyframe(9 + it, token)) }
        assertEquals(
            List(4) { ScaleOutcome.MEASURING } + ScaleOutcome.SETTLED + ScaleOutcome.DISAGREED + ScaleOutcome.DISAGREED +
                ScaleOutcome.UNCERTAIN + ScaleOutcome.NO_SAMPLE + ScaleOutcome.AGREED + ScaleOutcome.RESTORED,
            records.map { it.outcome },
        )
        assertEquals((0..10).map { 1_000L * it }, records.map { it.ptsUs })
        val settled = records[4]
        assertEquals(ScaleSampleRecord(4_000L, 0, 120, settled.sample, 0.0, 0.4, ScaleOutcome.SETTLED, settled.scale), settled.copy(travel = Math.round(settled.travel * 1e9) / 1e9))
        assertEquals(2.0, settled.sample!!, 1e-5)
        assertEquals(2.0, settled.scale!!, 1e-5)
        assertEquals(6.0, records[5].sample!!, 1e-4)
        assertEquals("the scale is kept", 2.0, records[5].scale!!, 1e-5)
        assertEquals(ScaleSampleRecord(8_000L, 0, 0, null, null, records[8].travel, ScaleOutcome.NO_SAMPLE, records[8].scale), records[8])
        assertEquals("the camera's distance from the map's origin, in map units", 0.8, records[8].travel, 1e-9)
    }

    @Test
    fun anUnreliableSampleIsntCountedAndItsKeyframeGoesOnAsOneWithoutASample() {
        val (hold, token, records) = settledHold()
        // 60 points: under the 100 a reliable sample needs, and at a scale that would disagree.
        val r = hold.afterDepth(keyframe(5, token, points = points(6.0, count = 60)))
        assertEquals(ScaleOutcome.UNRELIABLE, records.last().outcome)
        assertEquals(6.0, records.last().sample!!, 1e-4)
        assertEquals("fused, at the settled scale", 1, r.fuse.size)
        assertEquals(0, r.dropped)
        assertEquals(1.0, r.fuse.single().keyframe.pose.position.x, 1e-6)
    }

    @Test
    fun withTheRealRulesSamplesNearTheMapsOriginWaitAndTenFartherOnesSettleIt() {
        val scale = MapScale()
        val token = scale.follow(scale.restart(), 0)!!
        val records = mutableListOf<ScaleSampleRecord>()
        val hold = DepthScaleHold(scale, maxKept = 30, onSample = { records += it })
        // Keyframe i is 0.1 i map units from the origin: 0 to 4 are under 0.5, then 10 count.
        val released = (0 until 15).map { hold.afterDepth(keyframe(it, token)).fuse }
        assertEquals(List(5) { ScaleOutcome.WAITING } + List(9) { ScaleOutcome.MEASURING } + ScaleOutcome.SETTLED, records.map { it.outcome })
        assertTrue(released.dropLast(1).all { it.isEmpty() })
        assertEquals("every kept keyframe, at the scale", (0 until 15).map { 1_000L * it }, released.last().map { it.keyframe.timestampUs })
    }
}
