package com.example.reconstruction.depth

import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.YuvConverter
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class DepthPreprocessorTest {
    private val tum = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)

    private fun grey(w: Int = 640, h: Int = 480, y: Int = 126) =
        I420Frame(w, h, ByteArray(w * h) { y.toByte() }, ByteArray(w * h / 4) { 128.toByte() }, ByteArray(w * h / 4) { 128.toByte() })

    @Test
    fun cropMapsImageCentreToModelCentre() {
        val f = DepthPreprocessor.prepare(grey(), tum, Framing.CROP).framing
        assertEquals(223.5f, f.modelX(319.5f), 1e-4f)
        assertEquals(223.5f, f.modelY(239.5f), 1e-4f)
    }

    @Test
    fun cropScalesIntrinsics() {
        val k = DepthPreprocessor.prepare(grey(), tum, Framing.CROP).intrinsics
        assertEquals(499.7067f, k.fx, 1e-3f)
        assertEquals(503.2533f, k.fy, 1e-3f)
        assertEquals(224.06f, k.cx, 1e-2f)
        assertEquals(231.06f, k.cy, 1e-2f)
    }

    @Test
    fun padKeepsWholeImageAndMarksValidRect() {
        val f = DepthPreprocessor.prepare(grey(), tum, Framing.PAD).framing
        assertEquals(0.7f, f.scale, 1e-6f)
        assertEquals(listOf(0, 56, 448, 392), listOf(f.validLeft, f.validTop, f.validRight, f.validBottom))
    }

    @Test
    fun normalizesWithImageNetStatistics() {
        val chw = DepthPreprocessor.prepare(grey(), tum, Framing.CROP).chw
        val n = 448 * 448
        assertEquals(0.0741f, chw[0], 0.02f)
        assertEquals(0.2052f, chw[n], 0.02f)
        assertEquals(0.4265f, chw[2 * n], 0.02f)
    }

    @Test
    fun padRegionIsZeroAfterNormalization() {
        val chw = DepthPreprocessor.prepare(grey(), tum, Framing.PAD).chw
        val n = 448 * 448
        assertEquals(0f, chw[0], 1e-4f)
        assertEquals(0f, chw[n], 1e-4f)
        assertEquals(0f, chw[2 * n], 1e-4f)
    }

    @Test
    fun toMetricScalesByNetworkFocalOver1000() {
        // fx' 500 at 448 px is a focal of 500 * 616 / 448 = 687.5 at the network's native 616 px.
        assertEquals(1.375f, DepthPreprocessor.toMetric(floatArrayOf(2f), ModelIntrinsics(500f, 500f, 0f, 0f))[0], 1e-6f)
    }

    @Test
    fun maskOutsideValidZeroesPadding() {
        val framing = DepthPreprocessor.prepare(grey(), tum, Framing.PAD).framing
        val depth = FloatArray(448 * 448) { 1f }
        DepthPreprocessor.maskOutsideValid(depth, framing)
        assertEquals(0f, depth[0], 0f)
        assertEquals(1f, depth[224 * 448 + 224], 0f)
    }

    @Test
    fun rgbIsInterleavedRowMajor() {
        val w = 64
        val h = 64
        val red = 0xFFFF0000.toInt()
        val blue = 0xFF0000FF.toInt()
        val frame = YuvConverter.argbToI420(IntArray(w * h) { if (it % w < w / 2) red else blue }, w, h)
        val rgb = DepthPreprocessor.prepare(frame, tum, Framing.CROP).rgb
        assertEquals(448 * 448 * 3, rgb.size)
        assertTrue((rgb[0].toInt() and 0xFF) > 150)
        assertTrue((rgb[2].toInt() and 0xFF) < 100)
        assertTrue((rgb[rgb.size - 1].toInt() and 0xFF) > 150)
    }
}
