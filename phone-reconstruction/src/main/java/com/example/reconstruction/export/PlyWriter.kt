package com.example.reconstruction.export

import com.example.reconstruction.fusion.BlockPoints
import java.io.OutputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder

/**
 * Writes points as a binary little-endian PLY that MeshLab, CloudCompare and Open3D open: x, y, z and
 * the normal as floats, then red, green, blue as bytes, 27 bytes per vertex.
 */
object PlyWriter {
    private const val BYTES_PER_VERTEX = 27
    private const val VERTICES_PER_CHUNK = 4096

    /**
     * Writes every point of [blocks] to [out], which is neither flushed nor closed, and returns how many
     * points were written. [blocks] is read twice, first to count the points for the header and then to
     * write them, one block at a time: a source that makes each block when asked for it (see
     * [com.example.reconstruction.fusion.blocksOneAtATime]) never has the whole model in memory. Throws
     * [IllegalStateException] if the second pass gives a different number of points from the first.
     */
    fun write(out: OutputStream, blocks: Iterable<BlockPoints>): Int {
        var total = 0L
        for (b in blocks) total += pointsIn(b)
        require(total <= Int.MAX_VALUE) { "$total points is too many" }
        out.write(header(total.toInt()).toByteArray(Charsets.US_ASCII))

        val chunk = ByteBuffer.allocate(VERTICES_PER_CHUNK * BYTES_PER_VERTEX).order(ByteOrder.LITTLE_ENDIAN)
        var written = 0L
        for (b in blocks) {
            val points = pointsIn(b)
            for (i in 0 until points) {
                val at = 3 * i
                for (c in 0 until 3) chunk.putFloat(b.positions[at + c])
                for (c in 0 until 3) chunk.putFloat(b.normals[at + c])
                for (c in 0 until 3) chunk.put(b.colors[at + c])
                if (!chunk.hasRemaining()) flush(chunk, out)
            }
            written += points
        }
        flush(chunk, out)
        check(written == total) { "The model changed while it was written: the header says $total points, but $written followed" }
        return total.toInt()
    }

    private fun pointsIn(b: BlockPoints): Int {
        require(b.normals.size == b.positions.size && b.colors.size == b.positions.size) {
            "Block ${b.key} has ${b.positions.size} position, ${b.normals.size} normal and ${b.colors.size} colour values"
        }
        return b.positions.size / 3
    }

    private fun flush(chunk: ByteBuffer, out: OutputStream) {
        out.write(chunk.array(), 0, chunk.position())
        chunk.clear()
    }

    private fun header(vertices: Int): String = listOf(
        "ply",
        "format binary_little_endian 1.0",
        "comment InmoGlassStreamer room model (metres, world frame of the input poses)",
        "element vertex $vertices",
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
}
