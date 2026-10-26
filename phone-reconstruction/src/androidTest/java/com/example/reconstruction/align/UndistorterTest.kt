package com.example.reconstruction.align

import androidx.test.ext.junit.runners.AndroidJUnit4
import com.example.streamcore.Distortion
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.opencv.android.OpenCVLoader
import kotlin.math.abs
import kotlin.math.roundToInt

/** Runs the real OpenCV remap on a straight line seen through barrel distortion. */
@RunWith(AndroidJUnit4::class)
class UndistorterTest {

    private val pinhole = StreamMessage.CameraIntrinsics(500f, 500f, 319.5f, 239.5f, null)
    private val barrel = pinhole.copy(distortion = Distortion(-0.2f, 0f, 0f, 0f, 0f))

    @Before
    fun loadOpenCv() = assertTrue("OpenCV didn't load", OpenCVLoader.initLocal())

    /**
     * A bright band 3 px thick along row [lineV] of the pinhole image, drawn into a distorted image by
     * sending dense samples of the band through the pinhole-to-distorted forward map.
     */
    private fun distortedLine(lineV: Double): I420Frame {
        val k1 = barrel.distortion!!.k1
        val y = ByteArray(W * H) { 16 }
        var u = -40.0
        while (u <= W + 40) {
            var v = lineV - 1.5
            while (v <= lineV + 1.5) {
                val x = (u - pinhole.cx) / pinhole.fx
                val yn = (v - pinhole.cy) / pinhole.fy
                val factor = 1 + k1 * (x * x + yn * yn)
                val col = (pinhole.fx * x * factor + pinhole.cx).roundToInt()
                val row = (pinhole.fy * yn * factor + pinhole.cy).roundToInt()
                if (col in 0 until W && row in 0 until H) y[row * W + col] = 235.toByte()
                v += 0.25
            }
            u += 0.25
        }
        return I420Frame(W, H, y, ByteArray(W * H / 4) { -128 }, ByteArray(W * H / 4) { -128 })
    }

    /** For each column in [cols], the brightness-weighted mean row of the band, searched within [rows]. */
    private fun bandCentres(luma: ByteArray, cols: IntRange, rows: IntRange): List<Pair<Double, Double>> =
        cols.map { col ->
            var weight = 0.0
            var sum = 0.0
            for (row in rows) {
                val w = ((luma[row * W + col].toInt() and 0xFF) - 16).coerceAtLeast(0).toDouble()
                weight += w
                sum += w * row
            }
            col.toDouble() to sum / weight
        }

    /** The least-squares line through [points], and the largest distance (in rows) of a point from it. */
    private fun fitLine(points: List<Pair<Double, Double>>): Pair<Double, Double> {
        val n = points.size
        val mu = points.sumOf { it.first } / n
        val mv = points.sumOf { it.second } / n
        val slope = points.sumOf { (it.first - mu) * (it.second - mv) } / points.sumOf { (it.first - mu) * (it.first - mu) }
        val maxResidual = points.maxOf { abs(it.second - (mv + slope * (it.first - mu))) }
        return mv to maxResidual
    }

    @Test
    fun straightensDistortedLine() {
        val distorted = distortedLine(LINE_V)
        val cols = 40 until W - 40
        val rows = 60 until 160
        val (_, bentBy) = fitLine(bandCentres(distorted.y, cols, rows))
        assertTrue("the distorted band should be curved, but is within $bentBy px of a line", bentBy > 3.0)

        val undistorter = Undistorter(barrel)
        assertTrue(undistorter.active)
        val out = undistorter.apply(distorted)
        assertEquals(W, out.width)
        assertEquals(H, out.height)
        assertEquals(W * H / 4, out.u.size)

        val (meanRow, residual) = fitLine(bandCentres(out.y, cols, rows))
        assertTrue("the undistorted band is up to $residual px from a straight line", residual < 1.0)
        assertEquals("the band is back on its pinhole row", LINE_V, meanRow, 1.0)
    }

    @Test
    fun inactiveWithoutDistortion() {
        val undistorter = Undistorter(pinhole)
        assertFalse(undistorter.active)
        val frame = I420Frame(W, H, ByteArray(W * H), ByteArray(W * H / 4), ByteArray(W * H / 4))
        assertSame(frame, undistorter.apply(frame))
    }

    private companion object {
        const val W = 640
        const val H = 480
        const val LINE_V = 100.0
    }
}
