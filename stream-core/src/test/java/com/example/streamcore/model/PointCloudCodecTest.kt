package com.example.streamcore.model

import java.util.Random
import java.util.zip.CRC32
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class PointCloudCodecTest {

    private fun randomCloud(count: Int, sx: Float, sy: Float, sz: Float, seed: Long = 7L): Pair<FloatArray, ByteArray> {
        val random = Random(seed)
        val positions = FloatArray(3 * count)
        for (i in 0 until count) {
            positions[3 * i] = (random.nextFloat() - 0.5f) * sx
            positions[3 * i + 1] = random.nextFloat() * sy
            positions[3 * i + 2] = (random.nextFloat() - 0.5f) * sz
        }
        val colors = ByteArray(3 * count).also { random.nextBytes(it) }
        return positions to colors
    }

    @Test
    fun roundTripErrorWithinOneStep() {
        val count = 10_000
        val (positions, colors) = randomCloud(count, 6f, 3f, 4f)

        val encoded = PointCloudCodec.encode(positions, colors, count)
        val decoded = PointCloudCodec.decode(encoded.payload, encoded.pointCount, encoded.boxMin, encoded.boxMax)

        assertEquals(count, decoded.pointCount)
        assertEquals(3 * count, decoded.positions.size)
        for (i in 0 until count) {
            for (axis in 0..2) {
                val step = (encoded.boxMax[axis] - encoded.boxMin[axis]) / 65535f
                val error = Math.abs(decoded.positions[3 * i + axis] - positions[3 * i + axis])
                assertTrue("point $i axis $axis off by $error, step $step", error <= step)
            }
        }
        assertArrayEquals(colors, decoded.colors)
    }

    @Test
    fun boxIsTheExactExtentOfTheInput() {
        val positions = floatArrayOf(1f, -2f, 3f, -4f, 5f, -6f, 0f, 0f, 0f)

        val encoded = PointCloudCodec.encode(positions, ByteArray(9), 3)

        assertArrayEquals(floatArrayOf(-4f, -2f, -6f), encoded.boxMin, 0f)
        assertArrayEquals(floatArrayOf(1f, 5f, 3f), encoded.boxMax, 0f)
    }

    @Test
    fun payloadIsNineBytesPerPoint() {
        val (positions, colors) = randomCloud(1_000, 2f, 2f, 2f)

        val encoded = PointCloudCodec.encode(positions, colors, 1_000)

        assertEquals(9, PointCloudCodec.BYTES_PER_POINT)
        assertEquals(9_000, encoded.payload.size)
        assertEquals(1_000, encoded.pointCount)
    }

    @Test
    fun layoutIsBigEndianQuantisedPositionsThenRgb() {
        // The extremes of the box quantise to 0 and 65535; the middle of x to round(0.5 * 65535) = 32768.
        val positions = floatArrayOf(0f, 0f, 0f, 2f, 4f, 8f, 1f, 2f, 4f)
        val colors = byteArrayOf(1, 2, 3, -1, -2, -3, 10, 20, 30)

        val payload = PointCloudCodec.encode(positions, colors, 3).payload

        val expected = byteArrayOf(
            0, 0, 0, 0, 0, 0, 1, 2, 3,
            -1, -1, -1, -1, -1, -1, -1, -2, -3,
            0x80.toByte(), 0, 0x80.toByte(), 0, 0x80.toByte(), 0, 10, 20, 30,
        )
        assertArrayEquals(expected, payload)
    }

    @Test
    fun flatAxisRoundTripsExactly() {
        val count = 500
        val (positions, colors) = randomCloud(count, 4f, 4f, 4f)
        for (i in 0 until count) positions[3 * i + 2] = 1.25f

        val encoded = PointCloudCodec.encode(positions, colors, count)
        val decoded = PointCloudCodec.decode(encoded.payload, count, encoded.boxMin, encoded.boxMax)

        for (i in 0 until count) {
            val z = decoded.positions[3 * i + 2]
            assertFalse("z is NaN at $i", z.isNaN())
            assertEquals(1.25f, z, 0f)
        }
    }

    @Test
    fun singlePointRoundTrips() {
        val encoded = PointCloudCodec.encode(floatArrayOf(1.5f, -2.5f, 0.125f), byteArrayOf(9, 8, 7), 1)

        val decoded = PointCloudCodec.decode(encoded.payload, 1, encoded.boxMin, encoded.boxMax)

        assertEquals(1, decoded.pointCount)
        assertArrayEquals(floatArrayOf(1.5f, -2.5f, 0.125f), decoded.positions, 0f)
        assertArrayEquals(byteArrayOf(9, 8, 7), decoded.colors)
    }

    @Test
    fun onlyTheFirstCountPointsAreEncoded() {
        val positions = floatArrayOf(0f, 0f, 0f, 1f, 1f, 1f, 1000f, 1000f, 1000f)

        val encoded = PointCloudCodec.encode(positions, ByteArray(9), 2)

        assertEquals(18, encoded.payload.size)
        assertArrayEquals(floatArrayOf(1f, 1f, 1f), encoded.boxMax, 0f)
    }

    @Test
    fun crcMatchesJavaCrc32() {
        val (positions, colors) = randomCloud(300, 5f, 5f, 5f)
        val encoded = PointCloudCodec.encode(positions, colors, 300)
        val expected = CRC32().also { it.update(encoded.payload, 0, encoded.payload.size) }.value

        assertEquals(expected, encoded.crc32)
        assertEquals(expected, PointCloudCodec.crc32(encoded.payload))
        assertTrue(encoded.crc32 in 0L..0xFFFF_FFFFL)
        assertEquals(0L, PointCloudCodec.crc32(ByteArray(0)))
    }

    @Test(expected = IllegalArgumentException::class)
    fun zeroPointsRejected() {
        PointCloudCodec.encode(FloatArray(3), ByteArray(3), 0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun nonFiniteRejected() {
        PointCloudCodec.encode(floatArrayOf(0f, Float.NaN, 0f), ByteArray(3), 1)
    }

    @Test(expected = IllegalArgumentException::class)
    fun infiniteRejected() {
        PointCloudCodec.encode(floatArrayOf(0f, 0f, Float.POSITIVE_INFINITY), ByteArray(3), 1)
    }

    @Test(expected = IllegalArgumentException::class)
    fun encodeRejectsArraysShorterThanCount() {
        PointCloudCodec.encode(FloatArray(3), ByteArray(3), 2)
    }

    @Test
    fun decodeRejectsWrongLength() {
        val box = floatArrayOf(0f, 0f, 0f) to floatArrayOf(1f, 1f, 1f)
        for (size in listOf(0, 17, 19, 27)) {
            val error = runCatching {
                PointCloudCodec.decode(ByteArray(size), 2, box.first, box.second)
            }.exceptionOrNull()
            assertTrue("size $size: expected IllegalArgumentException, got $error", error is IllegalArgumentException)
        }
    }

    @Test(expected = IllegalArgumentException::class)
    fun decodeRejectsZeroCount() {
        PointCloudCodec.decode(ByteArray(0), 0, floatArrayOf(0f, 0f, 0f), floatArrayOf(1f, 1f, 1f))
    }

    @Test(expected = IllegalArgumentException::class)
    fun decodeRejectsABoxThatIsNotThreeFiniteOrderedValues() {
        PointCloudCodec.decode(ByteArray(9), 1, floatArrayOf(0f, 0f), floatArrayOf(1f, 1f, 1f))
    }

    @Test(expected = IllegalArgumentException::class)
    fun decodeRejectsAnInvertedBox() {
        PointCloudCodec.decode(ByteArray(9), 1, floatArrayOf(2f, 0f, 0f), floatArrayOf(1f, 1f, 1f))
    }
}
