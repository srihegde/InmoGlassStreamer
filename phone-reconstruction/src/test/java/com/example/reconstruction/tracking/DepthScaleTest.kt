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

    /** A camera far enough from its map's origin for samples to count. */
    private val FAR = 1.0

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
    fun scaleSettlesAfterTenSamplesWithinTenPercent() {
        val s = DepthScale()
        for (x in listOf(2.0, 2.05, 1.98, 2.02, 2.0, 1.99, 2.03, 2.01, 1.97)) assertFalse(s.add(x, FAR))
        assertNull("not settled with nine", s.scale)
        assertTrue("the tenth settles it", s.add(2.01, FAR))
        assertTrue(s.settled)
        assertEquals(2.005, s.scale!!, 1e-9)
        assertFalse("settling is reported once", s.add(2.0, FAR))
        assertEquals(11, s.samples)
    }

    @Test
    fun samplesTakenBeforeTheCameraHasMovedFarEnoughDontCount() {
        // Replays of 2026-11-22: early samples come from map points triangulated over a short baseline and read
        // low (EuRoC: 0.96 rising to 2.0 over the first 0.4 map units, against 2.15 true).
        val s = DepthScale()
        repeat(12) { assertEquals(ScaleOutcome.WAITING, s.take(1.0, 0.49)) }
        assertNull(s.scale)
        assertEquals("they are still counted as taken", 12, s.samples)
        repeat(9) { assertEquals(ScaleOutcome.MEASURING, s.take(2.0, 0.5)) }
        assertEquals(ScaleOutcome.SETTLED, s.take(2.0, 0.6))
        assertEquals("the early samples aren't in it", 2.0, s.scale!!, 1e-9)
        assertEquals("once settled, the distance doesn't matter", ScaleOutcome.AGREED, s.take(2.0, 0.0))
    }

    @Test
    fun aWideSpreadDoesntSettle() {
        val s = DepthScale()
        for (x in listOf(1.0, 2.0, 1.5, 3.0, 0.8, 2.5, 1.2, 2.8, 1.7, 0.9, 2.2)) s.add(x, FAR)
        assertFalse(s.settled)
        assertNull(s.scale)
    }

    @Test
    fun theSpreadIsRobustToAFewWildSamples() {
        val s = DepthScale()
        for (x in listOf(9.0, 2.0, 2.02, 0.1, 1.98, 2.01, 2.0, 1.99, 2.0, 2.01, 1.99, 2.0)) s.add(x, FAR)
        assertTrue(s.settled)
        assertEquals(2.0, s.scale!!, 1e-9)
    }

    @Test
    fun onceSettledTheScaleIsTheMedianOfEveryAgreeingSampleNotJustTheLatest() {
        // A median of the latest 20 followed Metric3D's view-to-view bias (EuRoC: 1.38-2.32 after settling at 2.08);
        // the median of them all stays within 8%.
        val s = DepthScale(window = 5, minSamples = 5)
        repeat(5) { s.add(2.0, FAR) }
        repeat(4) { s.add(2.4, FAR) }
        assertEquals("nine samples: still the 2.0s", 2.0, s.scale!!, 1e-9)
        s.add(2.4, FAR)
        assertEquals("ten: the middle of both", 2.2, s.scale!!, 1e-9)
        assertTrue(s.settled)
    }

    @Test
    fun aMeasurementGivesTheSampleThePointsUsedAndTheirSpread() {
        val framing = framingFor(Framing.PAD)
        val depth = depthMap(framing) { _, _ -> 4f }
        // Ratios 2 (20 points), 2.5 (10) and 1.6 (10): median 2; deviations 0 (20), 0.5 and 0.4, median 0.2: spread 0.1.
        val at = { n: Int, z: Float -> FloatArray(n * 3) { i -> if (i % 3 == 0) 300f else if (i % 3 == 1) 200f else z } }
        val unusable = floatArrayOf(-50f, 100f, 1f)
        val m = DepthScale.measure(at(20, 2f) + at(10, 1.6f) + at(10, 2.5f) + unusable, depth, framing)
        assertEquals(2.0, m.sample!!, 1e-6)
        assertEquals("the unusable point isn't counted", 40, m.points)
        assertEquals(0.1, m.spread!!, 1e-6)
        val few = DepthScale.measure(at(29, 2f), depth, framing)
        assertNull("too few points: no sample", few.sample)
        assertEquals(29, few.points)
        assertNull(few.spread)
    }

    @Test
    fun aMeasurementIsReliableWithEnoughPointsThatAgree() {
        // Every wild sample in the replays (0.17 to 7.4 against about 1.2) had under 100 points or a spread over 0.3.
        assertTrue(DepthScale.Measurement(2.0, 100, 0.25).reliable)
        assertFalse("too few points", DepthScale.Measurement(2.0, 99, 0.05).reliable)
        assertFalse("its points disagree", DepthScale.Measurement(2.0, 400, 0.26).reliable)
        assertFalse("no sample", DepthScale.Measurement(null, 20, null).reliable)
    }

    /** The rows of a recorded scale-samples fixture (sample, points, spread, travel), comments and header left out. */
    private fun recorded(name: String): List<Pair<DepthScale.Measurement, Double>> =
        javaClass.classLoader!!.getResourceAsStream(name)!!.bufferedReader().readLines()
            .filter { !it.startsWith("#") && !it.startsWith("sample") && it.isNotBlank() }
            .map { line ->
                val c = line.split(",")
                DepthScale.Measurement(c[0].toDouble(), c[1].toInt(), c[2].toDouble()) to c[3].toDouble()
            }

    @Test
    fun onARecordedEurocReplayTheScaleSettlesNearTheTruthAndStaysThere() {
        val samples = recorded("scale-samples-euroc-v101-2026-11-22.csv")
        val truth = 2.15 // EuRoC's map scale over the run: 2.09-2.24 m per map unit
        val s = DepthScale()
        var settled: Double? = null
        val after = ArrayList<Double>()
        for ((m, travel) in samples) {
            if (!m.reliable) continue
            if (s.take(m.sample!!, travel) == ScaleOutcome.SETTLED) settled = s.scale
            if (settled != null) after += s.scale!!
        }
        assertEquals("settled within 5% of the truth", 1.0, settled!! / truth, 0.05)
        assertTrue("stays within 10% of where it settled", after.all { Math.abs(it / settled - 1) < 0.10 })
        assertEquals("ends within 15% of the truth", 1.0, s.scale!! / truth, 0.15)

        // The rule before 2026-11-22 (5 samples, taken anywhere) settled at half the truth on the same samples.
        val before = DepthScale(minSamples = 5, minTravel = 0.0)
        val first = samples.first { (m, travel) -> before.take(m.sample!!, travel) == ScaleOutcome.SETTLED }
        assertTrue("${before.scale}", before.scale!! / truth < 0.5 && first.second < 0.5)
    }

    /** A scale settled at 2.0 on ten equal samples. */
    private fun settledAtTwo() = DepthScale().also { s -> repeat(10) { s.add(2.0, FAR) } }

    @Test
    fun samplesAreMeasuringUntilOneSettlesTheScale() {
        val s = DepthScale()
        repeat(9) { assertEquals(ScaleOutcome.MEASURING, s.take(2.0, FAR)) }
        assertEquals(ScaleOutcome.SETTLED, s.take(2.0, FAR))
        assertEquals(ScaleOutcome.AGREED, s.take(2.1, FAR))
    }

    @Test
    fun onceSettledASampleFarFromTheScaleIsLeftOut() {
        val s = settledAtTwo()
        assertEquals(ScaleOutcome.DISAGREED, s.take(4.0, FAR))
        assertEquals(2.0, s.scale!!, 1e-9)
        assertFalse(s.uncertain)
        assertEquals("it still counts as a sample taken", 11, s.samples)
    }

    @Test
    fun aJumpOfTheSamplesNoLongerMovesTheScale() {
        // Replay 2 of the live capture: the running median climbed from 1.46 to 8.1 within one map.
        val s = DepthScale()
        repeat(10) { s.add(1.46, FAR) }
        for (x in listOf(3.5, 4.0, 6.0, 8.1, 8.1, 8.1, 8.1, 8.1, 8.1, 8.1, 8.1, 8.1, 8.1, 8.1, 8.1)) s.add(x, FAR)
        assertEquals(1.46, s.scale!!, 1e-9)
    }

    @Test
    fun threeDisagreeingSamplesInARowMakeTheScaleUncertain() {
        val s = settledAtTwo()
        assertEquals(ScaleOutcome.DISAGREED, s.take(4.0, FAR))
        assertEquals(ScaleOutcome.DISAGREED, s.take(1.0, FAR))
        assertFalse(s.uncertain)
        assertEquals(ScaleOutcome.UNCERTAIN, s.take(4.0, FAR))
        assertTrue(s.uncertain)
        assertTrue("still settled, at the same value", s.settled)
        assertEquals(2.0, s.scale!!, 1e-9)
        assertEquals("reported once", ScaleOutcome.DISAGREED, s.take(4.0, FAR))
    }

    @Test
    fun anAgreeingSampleBreaksTheDisagreeingStreak() {
        val s = settledAtTwo()
        for (x in listOf(4.0, 4.0, 2.0, 4.0, 4.0)) s.take(x, FAR)
        assertFalse(s.uncertain)
    }

    @Test
    fun twoAgreeingSamplesInARowRestoreAnUncertainScale() {
        val s = settledAtTwo()
        repeat(3) { s.take(4.0, FAR) }
        assertEquals(ScaleOutcome.AGREED, s.take(2.05, FAR))
        assertEquals("a disagreeing one starts the count again", ScaleOutcome.DISAGREED, s.take(4.0, FAR))
        assertEquals(ScaleOutcome.AGREED, s.take(2.05, FAR))
        assertTrue(s.uncertain)
        assertEquals(ScaleOutcome.RESTORED, s.take(1.98, FAR))
        assertFalse(s.uncertain)
        assertEquals("the agreeing samples joined the median", 2.0, s.scale!!, 1e-9)
    }

    @Test
    fun theAgreementBoundsAreInclusive() {
        // A factor of 1.5 either way (tuned on the replays of 2026-11-22: 1.15 rejected most of the depth model's noise).
        for ((x, agrees) in listOf(3.0 to true, 2.0 / 1.5 to true, 3.01 to false, 1.33 to false)) {
            val s = settledAtTwo()
            assertEquals("$x", if (agrees) ScaleOutcome.AGREED else ScaleOutcome.DISAGREED, s.take(x, FAR))
        }
    }

    @Test
    fun resetForgetsAnUncertainScale() {
        val s = settledAtTwo()
        repeat(3) { s.take(4.0, FAR) }
        s.reset()
        assertFalse(s.uncertain)
    }

    @Test
    fun resetStartsANewMapsScale() {
        val s = DepthScale()
        repeat(10) { s.add(3.0, FAR) }
        s.reset()
        assertFalse(s.settled)
        assertNull(s.scale)
        assertEquals(0, s.samples)
    }
}
