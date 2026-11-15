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

    /** 40 points over the frame at map depth 3 / [trueScale]. */
    private fun points(trueScale: Double) = FloatArray(40 * 3) { i ->
        when (i % 3) {
            0 -> 4f + (i / 3 % 8) * 7f
            1 -> 4f + (i / 3 / 8) * 9f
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
        val scale = MapScale()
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
        val scale = MapScale()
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
        val scale = MapScale()
        val token = scale.follow(scale.restart(), 0)!!
        val hold = DepthScaleHold(scale, maxKept = 3)
        val noPoints = FloatArray(0)
        val drops = (0 until 5).map { hold.afterDepth(keyframe(it, token, points = noPoints)).dropped }
        assertEquals(listOf(0, 0, 0, 1, 1), drops)
    }

    @Test
    fun aKeyframeWithoutATrackIsFusedAsItIs() {
        val hold = DepthScaleHold(MapScale())
        val k = Keyframe(frame, 7L, Pose(Vec3(1.0, 2.0, 3.0), Quat(1.0, 0.0, 0.0, 0.0)))
        val ready = FusionHold.Ready(k, input, depth, 5)
        assertTrue(hold.afterDepth(ready).fuse.single() === ready)
    }

    @Test
    fun keyframesStillKeptWhenTheCaptureEndsAreDropped() {
        val scale = MapScale()
        val token = scale.follow(scale.restart(), 0)!!
        val hold = DepthScaleHold(scale)
        repeat(3) { assertTrue(hold.afterDepth(keyframe(it, token)).fuse.isEmpty()) }
        assertEquals(3, hold.dropHeld())
        assertEquals(0, hold.dropHeld())
    }
}
