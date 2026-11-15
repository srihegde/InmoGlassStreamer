package com.example.reconstruction.tracking

import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.Framing
import com.example.reconstruction.depth.ModelFraming
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class DepthScaleTest {
    private val size = DepthPreprocessor.SIZE

    /** The framing DepthPreprocessor uses for a 640 x 480 frame under [framing]. */
    private fun framingFor(framing: Framing, width: Int = 640, height: Int = 480): ModelFraming {
        val frame = I420Frame(width, height, ByteArray(width * height), ByteArray(width * height / 4), ByteArray(width * height / 4))
        val k = StreamMessage.CameraIntrinsics(500f, 500f, width / 2f, height / 2f, null)
        return DepthPreprocessor.prepare(frame, k, framing).framing
    }

    /**
     * A synthetic depth map in model pixels: depth [depthOf] (u, v), where (u, v) is the camera pixel the
     * model pixel shows, inside the framing's valid rectangle; 0 in the padding.
     */
    private fun depthMap(framing: ModelFraming, depthOf: (Float, Float) -> Float): FloatArray {
        val depth = FloatArray(size * size)
        for (row in framing.validTop until framing.validBottom) {
            for (col in framing.validLeft until framing.validRight) {
                depth[row * size + col] = depthOf(framing.imageX(col.toFloat()), framing.imageY(row.toFloat()))
            }
        }
        return depth
    }

    /** Points on a grid over the 640 x 480 image, each with map depth [zOf] (u, v). */
    private fun gridPoints(zOf: (Float, Float) -> Float, step: Int = 40): FloatArray {
        val out = ArrayList<Float>()
        for (v in 20 until 480 step step) for (u in 20 until 640 step step) {
            out += u.toFloat()
            out += v.toFloat()
            out += zOf(u.toFloat(), v.toFloat())
        }
        return out.toFloatArray()
    }

    @Test
    fun sampleIsTheRatioOfModelDepthToMapDepthWithPadding() {
        val framing = framingFor(Framing.PAD)
        // A slanted scene: depth varies across the image, so a wrong pixel lookup gives a wrong ratio.
        val metric = { u: Float, v: Float -> 1f + u / 200f + v / 300f }
        val depth = depthMap(framing, metric)
        val points = gridPoints({ u, v -> metric(u, v) / 2.5f })
        assertEquals(2.5, DepthScale.sample(points, depth, framing)!!, 0.03)
    }

    @Test
    fun sampleMapsPixelsThroughACroppingFramingToo() {
        val framing = framingFor(Framing.CROP)
        val metric = { u: Float, v: Float -> 2f + u / 100f }
        val depth = depthMap(framing, metric)
        // Points left and right of the centred square fall outside the model image and are skipped.
        val points = gridPoints({ u, v -> metric(u, v) * 0.4f })
        assertEquals(2.5, DepthScale.sample(points, depth, framing)!!, 0.03)
    }

    @Test
    fun aPixelIsLookedUpWhereThePreprocessorPutsIt() {
        val framing = framingFor(Framing.PAD)
        // Depth is 1 everywhere except the one model pixel that shows camera pixel (100, 60).
        val depth = depthMap(framing) { _, _ -> 1f }
        val col = Math.round(framing.modelX(100f))
        val row = Math.round(framing.modelY(60f))
        depth[row * size + col] = 7f
        val points = FloatArray(30 * 3) { i -> if (i % 3 == 0) 100f else if (i % 3 == 1) 60f else 1f }
        assertEquals(7.0, DepthScale.sample(points, depth, framing)!!, 1e-6)
    }

    @Test
    fun tooFewPointsWithDepthGiveNoSample() {
        val framing = framingFor(Framing.PAD)
        val depth = depthMap(framing) { _, _ -> 3f }
        val points = FloatArray(29 * 3) { i -> if (i % 3 == 2) 1f else 100f }
        assertNull(DepthScale.sample(points, depth, framing))
        assertEquals(3.0, DepthScale.sample(points + floatArrayOf(200f, 200f, 1f), depth, framing)!!, 1e-6)
    }

    @Test
    fun pointsWithoutUsableDepthOrRatioAreLeftOut() {
        val framing = framingFor(Framing.PAD)
        val depth = depthMap(framing) { u, _ -> if (u < 320f) 0f else 2f }
        val good = FloatArray(30 * 3) { i -> if (i % 3 == 0) 400f else if (i % 3 == 1) 100f else 1f }
        val bad = floatArrayOf(
            100f, 100f, 1f, // no model depth there
            400f, 100f, 0f, // behind or on the camera
            400f, 100f, -1f,
            400f, 100f, 1000f, // ratio 0.002, under 0.05
            400f, 100f, 0.01f, // ratio 200, over 20
            -50f, 100f, 1f, // outside the image
            400f, 100f, Float.NaN,
        )
        val repeated = (0 until 10).fold(FloatArray(0)) { acc, _ -> acc + bad }
        assertEquals(2.0, DepthScale.sample(good + repeated, depth, framing)!!, 1e-6)
    }

    @Test
    fun theSampleIsTheMedianSoOutliersDontMoveIt() {
        val framing = framingFor(Framing.PAD)
        val depth = depthMap(framing) { _, _ -> 4f }
        val inliers = FloatArray(40 * 3) { i -> if (i % 3 == 0) 300f else if (i % 3 == 1) 200f else 2f }
        val outliers = FloatArray(15 * 3) { i -> if (i % 3 == 0) 300f else if (i % 3 == 1) 200f else 0.3f }
        assertEquals(2.0, DepthScale.sample(inliers + outliers, depth, framing)!!, 1e-6)
    }

    @Test
    fun scaleSettlesAfterFiveSamplesWithinTenPercent() {
        val s = DepthScale()
        for (x in listOf(2.0, 2.05, 1.98, 2.02)) assertFalse(s.add(x))
        assertNull("not settled with four", s.scale)
        assertTrue("the fifth settles it", s.add(2.01))
        assertTrue(s.settled)
        assertEquals(2.01, s.scale!!, 1e-9)
        assertFalse("settling is reported once", s.add(2.0))
        assertEquals(6, s.samples)
    }

    @Test
    fun aWideSpreadDoesntSettle() {
        val s = DepthScale()
        for (x in listOf(1.0, 2.0, 1.5, 3.0, 0.8, 2.5)) s.add(x)
        assertFalse(s.settled)
        assertNull(s.scale)
    }

    @Test
    fun theSpreadIsRobustToAFewWildSamples() {
        val s = DepthScale()
        for (x in listOf(9.0, 2.0, 2.02, 0.1, 1.98, 2.01, 2.0)) s.add(x)
        assertTrue(s.settled)
        assertEquals(2.0, s.scale!!, 1e-9)
    }

    @Test
    fun theScaleIsTheRunningMedianOfTheLatestSamples() {
        val s = DepthScale(window = 5)
        for (x in listOf(2.0, 2.0, 2.0, 2.0, 2.0)) s.add(x)
        assertEquals(2.0, s.scale!!, 1e-9)
        // It follows a slow drift, and stays settled.
        for (x in listOf(2.2, 2.2, 2.2)) s.add(x)
        assertEquals(2.2, s.scale!!, 1e-9)
        assertTrue(s.settled)
    }

    @Test
    fun resetStartsANewMapsScale() {
        val s = DepthScale()
        repeat(5) { s.add(3.0) }
        s.reset()
        assertFalse(s.settled)
        assertNull(s.scale)
        assertEquals(0, s.samples)
    }
}
