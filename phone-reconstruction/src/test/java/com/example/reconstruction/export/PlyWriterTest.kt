package com.example.reconstruction.export

import com.example.reconstruction.fusion.BlockPoints
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.fail
import org.junit.Test
import java.io.ByteArrayOutputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder

class PlyWriterTest {
    private val header = listOf(
        "ply",
        "format binary_little_endian 1.0",
        "comment InmoGlassStreamer room model (metres, world frame of the input poses)",
        "element vertex %d",
        "property float x",
        "property float y",
        "property float z",
        "property float nx",
        "property float ny",
        "property float nz",
        "property uchar red",
        "property uchar green",
        "property uchar blue",
        "end_header",
        "",
    ).joinToString("\n")

    private fun block(key: Long, points: Int) = BlockPoints(
        key,
        FloatArray(3 * points) { it.toFloat() },
        FloatArray(3 * points) { if (it % 3 == 2) 1f else 0f },
        ByteArray(3 * points) { it.toByte() },
    )

    private fun write(blocks: Iterable<BlockPoints>): Pair<Int, ByteArray> {
        val out = ByteArrayOutputStream()
        val count = PlyWriter.write(out, blocks)
        return count to out.toByteArray()
    }

    @Test
    fun headerIsExact() {
        val (count, bytes) = write(emptyList())
        assertEquals(0, count)
        assertEquals(header.format(0), bytes.toString(Charsets.US_ASCII))
    }

    @Test
    fun vertexCountMatches() {
        val (count, bytes) = write(listOf(block(1, 2), block(2, 0), block(3, 3)))
        assertEquals(5, count)
        val head = header.format(5)
        assertEquals(head, bytes.copyOf(head.length).toString(Charsets.US_ASCII))
        assertEquals(head.length + 5 * 27, bytes.size)
    }

    @Test
    fun firstVertexDecodesLittleEndian() {
        val b = BlockPoints(
            7,
            floatArrayOf(1.5f, -2f, 3f),
            floatArrayOf(0f, 0f, -1f),
            byteArrayOf(10, 20, 30),
        )
        val (_, bytes) = write(listOf(b))
        val v = ByteBuffer.wrap(bytes, header.format(1).length, 27).order(ByteOrder.LITTLE_ENDIAN)
        assertEquals(listOf(1.5f, -2f, 3f), List(3) { v.float })
        assertEquals(listOf(0f, 0f, -1f), List(3) { v.float })
        assertEquals(listOf(10, 20, 30), List(3) { v.get().toInt() and 0xFF })
    }

    @Test
    fun vertexOrderFollowsTheBlocksAndLargeModelsSpanBuffers() {
        // More points than one internal buffer holds, so the chunk boundary is crossed.
        val n = 5_000
        val b = BlockPoints(
            1,
            FloatArray(3 * n) { (it / 3).toFloat() },
            FloatArray(3 * n),
            ByteArray(3 * n) { (it / 3).toByte() },
        )
        val (count, bytes) = write(listOf(b))
        assertEquals(n, count)
        val body = ByteBuffer.wrap(bytes, header.format(n).length, n * 27).order(ByteOrder.LITTLE_ENDIAN)
        for (i in 0 until n) {
            val at = header.format(n).length + i * 27
            assertEquals("x of vertex $i", i.toFloat(), body.getFloat(at), 0f)
            assertEquals("red of vertex $i", (i.toByte()), body.get(at + 24))
        }
    }

    @Test
    fun blocksMadeOnDemandAreWrittenAsTheyCome() {
        // A source that makes each block only when asked, as the saver reads the volume, and keeps none.
        var made = 0
        val onDemand = Iterable { (1L..3L).asSequence().map { key -> made++; block(key, key.toInt()) }.iterator() }
        val (count, bytes) = write(onDemand)
        assertEquals(6, count)
        assertArrayEquals(write(listOf(block(1, 1), block(2, 2), block(3, 3))).second, bytes)
        assertEquals("each block is made twice: once to count it, once to write it", 6, made)
    }

    @Test
    fun aSourceThatChangesBetweenThePassesIsRefused() {
        // The header would promise a different number of vertices than the body holds.
        var pass = 0
        val changing = Iterable { pass++; listOf(block(1, if (pass == 1) 2 else 3)).iterator() }
        try {
            write(changing)
            fail("expected IllegalStateException")
        } catch (_: IllegalStateException) {
        }
    }
}
