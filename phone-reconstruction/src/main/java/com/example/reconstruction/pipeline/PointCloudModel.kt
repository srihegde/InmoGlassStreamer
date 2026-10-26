package com.example.reconstruction.pipeline

import com.example.reconstruction.fusion.BlockPoints
import com.example.reconstruction.viewer.PointSnapshot
import java.nio.ByteBuffer
import java.nio.FloatBuffer

/**
 * The model's surface points, kept per fusion block: each [apply] replaces the blocks fusion says
 * have changed, so the whole cloud is never rebuilt from the volume. Safe to use from more than one
 * thread.
 */
class PointCloudModel {
    private val byKey = HashMap<Long, BlockPoints>()
    private var count = 0

    val pointCount: Int
        @Synchronized get() = count

    /** Puts each of [blocks] in place of the block with its key; a block with no points removes the key. */
    @Synchronized
    fun apply(blocks: List<BlockPoints>) {
        for (block in blocks) {
            val old = if (block.positions.isEmpty()) byKey.remove(block.key) else byKey.put(block.key, block)
            count += block.positions.size / 3 - (old?.positions?.size ?: 0) / 3
        }
    }

    /** A copy of every point, for the viewer; later changes to the model don't touch it. */
    @Synchronized
    fun snapshot(): PointSnapshot {
        val positions = FloatArray(3 * count)
        val colors = ByteArray(3 * count)
        var offset = 0
        for (block in byKey.values) {
            block.positions.copyInto(positions, offset)
            block.colors.copyInto(colors, offset)
            offset += block.positions.size
        }
        return PointSnapshot(FloatBuffer.wrap(positions), ByteBuffer.wrap(colors), count)
    }

    /** Every block with points, as of now. */
    @Synchronized
    fun allBlocks(): Collection<BlockPoints> = ArrayList(byKey.values)

    @Synchronized
    fun clear() {
        byKey.clear()
        count = 0
    }

    companion object {
        /**
         * What one point costs on the Java heap, roughly: 27 bytes in its block here (position, normal
         * and colour) and 15 in each [snapshot] (position and colour), of which up to three are alive at
         * once (the one the view draws, the newest one published and the one being made), so 72, plus
         * each block's share of objects, array headers and its map entry, a few bytes a point at tens of
         * points a block. Saving adds nothing that grows with the model: it streams the volume.
         */
        const val HEAP_BYTES_PER_POINT = 80L

        /**
         * How many points the model may hold on a Java heap of at most [maxHeapBytes]
         * (`Runtime.maxMemory()`): what 3/5 of it holds at [HEAP_BYTES_PER_POINT], leaving the rest for
         * frames, depth maps and the rest of the app. The native volume has its own, larger budget, so
         * without this the heap would run out first.
         */
        fun pointBudget(maxHeapBytes: Long): Int =
            (maxHeapBytes / 5 * 3 / HEAP_BYTES_PER_POINT).coerceAtMost(Int.MAX_VALUE.toLong()).toInt()
    }
}
