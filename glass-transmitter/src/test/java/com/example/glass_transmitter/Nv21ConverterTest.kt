package com.example.glass_transmitter

import java.nio.ByteBuffer
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Test

class Nv21ConverterTest {

    @Test
    fun byteCountCoversLumaAndInterleavedChroma() {
        assertEquals(4 * 2 + 2 * 2 * 1, Nv21Converter.byteCount(4, 2))
        assertEquals(640 * 480 * 3 / 2, Nv21Converter.byteCount(640, 480))
    }

    @Test
    fun packsPlanarPlanesAndSkipsRowPadding() {
        // 4x2 luma with two padding bytes per row, chroma planes 2x1 with one padding byte.
        val y = ByteBuffer.wrap(byteArrayOf(1, 2, 3, 4, 0, 0, 5, 6, 7, 8, 0, 0))
        val u = ByteBuffer.wrap(byteArrayOf(10, 11, 0))
        val v = ByteBuffer.wrap(byteArrayOf(20, 21, 0))
        val out = ByteArray(Nv21Converter.byteCount(4, 2))

        Nv21Converter.fromYuv420(
            y = y, yRowStride = 6,
            u = u, v = v, uvRowStride = 3, uvPixelStride = 1,
            width = 4, height = 2, out = out,
        )

        assertArrayEquals(byteArrayOf(1, 2, 3, 4, 5, 6, 7, 8, 20, 10, 21, 11), out)
    }

    @Test
    fun packsSemiPlanarPlanesSharingOneInterleavedBuffer() {
        val y = ByteBuffer.wrap(byteArrayOf(1, 2, 3, 4, 5, 6, 7, 8))
        // One V/U interleaved plane, as semi-planar cameras report it: v starts at the
        // first byte, u at the second, both with pixel stride 2.
        val chroma = byteArrayOf(20, 10, 21, 11)
        val v = ByteBuffer.wrap(chroma)
        val u = ByteBuffer.wrap(chroma).apply { position(1) }.slice()
        val out = ByteArray(Nv21Converter.byteCount(4, 2))

        Nv21Converter.fromYuv420(
            y = y, yRowStride = 4,
            u = u, v = v, uvRowStride = 4, uvPixelStride = 2,
            width = 4, height = 2, out = out,
        )

        assertArrayEquals(byteArrayOf(1, 2, 3, 4, 5, 6, 7, 8, 20, 10, 21, 11), out)
    }

    @Test
    fun leavesCallerBufferPositionAlone() {
        val y = ByteBuffer.wrap(byteArrayOf(1, 2, 3, 4, 5, 6, 7, 8))
        val u = ByteBuffer.wrap(byteArrayOf(10, 11))
        val v = ByteBuffer.wrap(byteArrayOf(20, 21))

        Nv21Converter.fromYuv420(
            y = y, yRowStride = 4,
            u = u, v = v, uvRowStride = 2, uvPixelStride = 1,
            width = 4, height = 2, out = ByteArray(12),
        )

        assertEquals(0, y.position())
    }

    @Test(expected = IllegalArgumentException::class)
    fun rejectsTooSmallOutputBuffer() {
        val y = ByteBuffer.wrap(ByteArray(8))
        val u = ByteBuffer.wrap(ByteArray(2))
        val v = ByteBuffer.wrap(ByteArray(2))

        Nv21Converter.fromYuv420(
            y = y, yRowStride = 4,
            u = u, v = v, uvRowStride = 2, uvPixelStride = 1,
            width = 4, height = 2, out = ByteArray(11),
        )
    }
}
