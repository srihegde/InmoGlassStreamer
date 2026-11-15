package com.example.streamcore

import java.nio.ByteBuffer
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Test

class YuvConverterTest {

    @Test
    fun convertsWhiteBlackAndRedToBt601Values() {
        assertColor(0xFFFFFFFF.toInt(), y = 235, u = 128, v = 128)
        assertColor(0xFF000000.toInt(), y = 16, u = 128, v = 128)
        assertColor(0xFFFF0000.toInt(), y = 82, u = 90, v = 240)
    }

    @Test
    fun keepsLumaPerPixelAndAveragesChromaPerBlock() {
        val white = 0xFFFFFFFF.toInt()
        val black = 0xFF000000.toInt()
        val frame = YuvConverter.argbToI420(intArrayOf(white, black, black, white), width = 2, height = 2)

        assertArrayEquals(bytes(235, 16, 16, 235), frame.y)
        // The block averages to mid grey, which carries no colour.
        assertArrayEquals(bytes(128), frame.u)
        assertArrayEquals(bytes(128), frame.v)
    }

    @Test
    fun producesI420PlaneSizes() {
        val frame = YuvConverter.argbToI420(IntArray(4 * 2), width = 4, height = 2)

        assertEquals(8, frame.y.size)
        assertEquals(2, frame.u.size)
        assertEquals(2, frame.v.size)
    }

    @Test(expected = IllegalArgumentException::class)
    fun rejectsOddDimensions() {
        YuvConverter.argbToI420(IntArray(3 * 2), width = 3, height = 2)
    }

    @Test(expected = IllegalArgumentException::class)
    fun rejectsPixelCountThatDoesNotMatchSize() {
        YuvConverter.argbToI420(IntArray(3), width = 2, height = 2)
    }

    @Test
    fun writePlaneSkipsRowPadding() {
        // 2x2 plane into a buffer whose rows are 3 bytes wide.
        val destination = ByteBuffer.allocate(6)

        YuvConverter.writePlane(bytes(1, 2, 3, 4), 2, 2, destination, rowStride = 3, pixelStride = 1)

        assertArrayEquals(bytes(1, 2, 0, 3, 4, 0), destination.array())
    }

    @Test
    fun writePlaneInterleavesSemiPlanarChroma() {
        // Semi-planar layout: U and V are two views of one interleaved plane, pixel stride 2.
        val shared = ByteArray(4)
        val uView = ByteBuffer.wrap(shared)
        val vView = ByteBuffer.wrap(shared, 1, 3).slice()

        YuvConverter.writePlane(bytes(10, 11), 2, 1, uView, rowStride = 4, pixelStride = 2)
        YuvConverter.writePlane(bytes(20, 21), 2, 1, vView, rowStride = 4, pixelStride = 2)

        assertArrayEquals(bytes(10, 20, 11, 21), shared)
    }

    @Test
    fun writeContiguousLaysOutPlanarI420() {
        val frame = I420Frame(2, 2, y = bytes(1, 2, 3, 4), u = bytes(10), v = bytes(20))
        val destination = ByteBuffer.allocate(6)

        YuvConverter.writeContiguous(frame, destination, semiPlanar = false)

        assertArrayEquals(bytes(1, 2, 3, 4, 10, 20), destination.array())
    }

    @Test
    fun writeContiguousLaysOutSemiPlanarNv12() {
        val frame = I420Frame(4, 2, y = bytes(1, 2, 3, 4, 5, 6, 7, 8), u = bytes(10, 11), v = bytes(20, 21))
        val destination = ByteBuffer.allocate(12)

        YuvConverter.writeContiguous(frame, destination, semiPlanar = true)

        assertArrayEquals(bytes(1, 2, 3, 4, 5, 6, 7, 8, 10, 20, 11, 21), destination.array())
    }

    @Test
    fun readPlaneSkipsRowPadding() {
        val source = ByteBuffer.wrap(bytes(1, 2, 0, 3, 4, 0))

        assertArrayEquals(bytes(1, 2, 3, 4), YuvConverter.readPlane(source, 2, 2, rowStride = 3, pixelStride = 1))
    }

    @Test
    fun readPlaneSeparatesSemiPlanarChroma() {
        // U and V as two views of one interleaved plane, the way cameras often deliver them.
        val shared = bytes(10, 20, 11, 21)
        val uView = ByteBuffer.wrap(shared)
        val vView = ByteBuffer.wrap(shared, 1, 3).slice()

        assertArrayEquals(bytes(10, 11), YuvConverter.readPlane(uView, 2, 1, rowStride = 4, pixelStride = 2))
        assertArrayEquals(bytes(20, 21), YuvConverter.readPlane(vView, 2, 1, rowStride = 4, pixelStride = 2))
    }

    @Test
    fun readPlaneSeparatesPaddedSemiPlanarRows() {
        // Two rows of interleaved chroma, each padded to 6 bytes; the V view ends at its last pixel.
        val shared = bytes(10, 20, 11, 21, 0, 0, 12, 22, 13, 23, 0, 0)
        val uView = ByteBuffer.wrap(shared, 0, 10).slice()
        val vView = ByteBuffer.wrap(shared, 1, 9).slice()

        assertArrayEquals(bytes(10, 11, 12, 13), YuvConverter.readPlane(uView, 2, 2, rowStride = 6, pixelStride = 2))
        assertArrayEquals(bytes(20, 21, 22, 23), YuvConverter.readPlane(vView, 2, 2, rowStride = 6, pixelStride = 2))
    }

    @Test
    fun readPlaneOfNoPixelsIsEmpty() {
        val source = ByteBuffer.wrap(bytes(10, 20, 11, 21))

        assertEquals(0, YuvConverter.readPlane(source, 0, 2, rowStride = 4, pixelStride = 2).size)
        assertEquals(0, YuvConverter.readPlane(source, 2, 0, rowStride = 4, pixelStride = 2).size)
    }

    @Test
    fun writePlaneLeavesDestinationPositionAndPaddingAlone() {
        val destination = ByteBuffer.wrap(bytes(9, 9, 9, 9, 9, 9, 9))

        YuvConverter.writePlane(bytes(1, 2, 3, 4), 2, 2, destination, rowStride = 3, pixelStride = 1, offset = 1)

        assertArrayEquals(bytes(9, 1, 2, 9, 3, 4, 9), destination.array())
        assertEquals(0, destination.position())
    }

    @Test
    fun readPlaneLeavesSourcePositionAlone() {
        val source = ByteBuffer.wrap(bytes(1, 2, 3, 4))

        YuvConverter.readPlane(source, 2, 2, rowStride = 2, pixelStride = 1)

        assertEquals(0, source.position())
    }

    private fun assertColor(argb: Int, y: Int, u: Int, v: Int) {
        val frame = YuvConverter.argbToI420(IntArray(4) { argb }, width = 2, height = 2)
        assertArrayEquals("Y for ${Integer.toHexString(argb)}", bytes(y, y, y, y), frame.y)
        assertArrayEquals("U for ${Integer.toHexString(argb)}", bytes(u), frame.u)
        assertArrayEquals("V for ${Integer.toHexString(argb)}", bytes(v), frame.v)
    }

    private fun bytes(vararg values: Int) = ByteArray(values.size) { values[it].toByte() }
}
