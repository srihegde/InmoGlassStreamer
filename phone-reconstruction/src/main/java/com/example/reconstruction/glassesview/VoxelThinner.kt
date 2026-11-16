package com.example.reconstruction.glassesview

import com.example.reconstruction.fusion.BlockPoints
import kotlin.math.cbrt
import kotlin.math.max
import kotlin.math.min

/**
 * A model cut down to what is sent to the glasses: [positions] (x, y, z per point, metres) and
 * [colors] (r, g, b per point), [count] points. [voxelM] is the voxel the points were averaged over,
 * or 0 if the model was small enough to be kept as it was. [sourcePoints] is how many finite points the
 * model had before thinning.
 */
class ThinnedModel(val positions: FloatArray, val colors: ByteArray, val count: Int, val voxelM: Float, val sourcePoints: Int)

/** Thins a point cloud to a point budget by averaging the points in each cell of a grid. */
object VoxelThinner {
    private const val GROWTH = 1.25f

    /** The search stops once the result has this share of the budget. */
    private const val ENOUGH = 0.9

    /** The search stops after this many passes, if something fits by then. */
    private const val MAX_PASSES = 12

    /** Bisection stops when the sizes that bracket the answer are this close (ratio). */
    private const val CLOSE = 1.01f

    /** A box thinner than this share of its longest side counts as that thick, so the volume is never ~0. */
    private const val MIN_THICKNESS = 0.1

    /** Each of a voxel's three indices has this many bits in its packed key. */
    private const val INDEX_BITS = 21
    private const val INDEX_MAX = (1L shl INDEX_BITS) - 1

    /**
     * Thins the points of [blocks] to at most [maxPoints] (non-finite points are dropped). [blocks]
     * is called once for each pass over the points (at least two when thinning is needed), and every
     * call must give the same points. Each point of the result is the mean position and colour of the
     * points in one voxel.
     *
     * The voxel search starts at the size that would give [maxPoints] cells if the points filled the
     * box round them. Real models are surfaces, which fill far fewer cells than that, so the search
     * goes both ways: a pass over the budget grows the voxel by 25%, a pass under it shrinks it by
     * 25%, and once one size is too small and another fits it bisects between them. It keeps the
     * smallest voxel that fits and stops at [ENOUGH] of [maxPoints] or after [MAX_PASSES] passes; if no
     * size has fitted by then it keeps growing until one does, so the result never exceeds the budget.
     * A box thinner than 10% of its longest side counts as that thick when the start is worked out, so
     * a flat cloud (a wall) doesn't start at a near-zero voxel.
     */
    fun thin(blocks: () -> Iterable<BlockPoints>, maxPoints: Int): ThinnedModel {
        require(maxPoints > 0) { "maxPoints must be positive: $maxPoints" }

        val box = Box()
        var total = 0L
        for (block in blocks()) {
            checkLayout(block)
            total += box.add(block.positions)
        }
        if (total <= maxPoints) return copyAll(blocks, total.toInt())

        val longest = max(box.extent(0), max(box.extent(1), box.extent(2)))
        val thick = max(longest * MIN_THICKNESS, 1e-3)
        val volume = max(box.extent(0), thick) * max(box.extent(1), thick) * max(box.extent(2), thick)
        // Indices must fit their bits; a voxel this small could not give fewer points anyway.
        val floor = (longest / INDEX_MAX).toFloat()
        var voxel = max(cbrt(volume / maxPoints).toFloat(), floor)

        var best: ThinnedModel? = null
        var tooSmall = 0f // the largest voxel seen to leave too many points; 0 if none yet
        var fits = 0f // the smallest voxel seen to fit; 0 if none yet
        var passes = 0
        while (true) {
            val model = thinOnce(blocks, box, voxel, maxPoints, total.toInt())
            passes++
            if (model != null) {
                if (best == null || voxel < best.voxelM) best = model
                fits = voxel
                if (model.count >= ENOUGH * maxPoints) break
            } else {
                tooSmall = voxel
            }
            if (passes >= MAX_PASSES && best != null) break
            voxel = when {
                tooSmall > 0f && fits > 0f -> {
                    if (fits <= tooSmall * CLOSE) break
                    (tooSmall + fits) / 2
                }
                model == null -> voxel * GROWTH
                voxel <= floor -> break // can't shrink further
                else -> max(voxel / GROWTH, floor)
            }
        }
        return checkNotNull(best)
    }

    private fun checkLayout(block: BlockPoints) {
        require(block.positions.size % 3 == 0 && block.colors.size == block.positions.size) {
            "block ${block.key} has ${block.positions.size} position values and ${block.colors.size} colour bytes"
        }
    }

    private fun finite(p: FloatArray, i: Int) = p[3 * i].isFinite() && p[3 * i + 1].isFinite() && p[3 * i + 2].isFinite()

    private fun copyAll(blocks: () -> Iterable<BlockPoints>, count: Int): ThinnedModel {
        val positions = FloatArray(3 * count)
        val colors = ByteArray(3 * count)
        var n = 0
        for (block in blocks()) {
            checkLayout(block)
            val p = block.positions
            for (i in 0 until p.size / 3) {
                if (!finite(p, i)) continue
                check(n < count) { "the points changed between passes" }
                p.copyInto(positions, 3 * n, 3 * i, 3 * i + 3)
                block.colors.copyInto(colors, 3 * n, 3 * i, 3 * i + 3)
                n++
            }
        }
        check(n == count) { "the points changed between passes" }
        return ThinnedModel(positions, colors, count, 0f, count)
    }

    /** One pass at [voxel]; null as soon as it is clear that it leaves more than [maxPoints] points. */
    private fun thinOnce(blocks: () -> Iterable<BlockPoints>, box: Box, voxel: Float, maxPoints: Int, sourcePoints: Int): ThinnedModel? {
        val cells = Cells(min(maxPoints, 1 shl 16))
        val inv = 1.0 / voxel
        for (block in blocks()) {
            val p = block.positions
            val c = block.colors
            for (i in 0 until p.size / 3) {
                val x = p[3 * i].toDouble()
                val y = p[3 * i + 1].toDouble()
                val z = p[3 * i + 2].toDouble()
                if (!finite(p, i)) continue
                val ix = ((x - box.min[0]) * inv).toLong().coerceIn(0, INDEX_MAX)
                val iy = ((y - box.min[1]) * inv).toLong().coerceIn(0, INDEX_MAX)
                val iz = ((z - box.min[2]) * inv).toLong().coerceIn(0, INDEX_MAX)
                val key = (ix shl (2 * INDEX_BITS)) or (iy shl INDEX_BITS) or iz
                val cell = cells.cellOf(key)
                if (cells.size > maxPoints) return null
                cells.add(
                    cell, x, y, z,
                    c[3 * i].toInt() and 0xFF, c[3 * i + 1].toInt() and 0xFF, c[3 * i + 2].toInt() and 0xFF,
                )
            }
        }
        return cells.toModel(voxel, sourcePoints)
    }

    /** The bounding box of the finite points. */
    private class Box {
        val min = doubleArrayOf(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE)
        private val max = doubleArrayOf(-Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE)

        /** Grows the box over the finite points of [positions]; returns how many there were. */
        fun add(positions: FloatArray): Int {
            var n = 0
            for (i in 0 until positions.size / 3) {
                if (!finite(positions, i)) continue
                n++
                for (axis in 0..2) {
                    val v = positions[3 * i + axis].toDouble()
                    if (v < min[axis]) min[axis] = v
                    if (v > max[axis]) max[axis] = v
                }
            }
            return n
        }

        /** The length of the box along [axis]; 0 if there are no points. */
        fun extent(axis: Int): Double = if (max[axis] >= min[axis]) max[axis] - min[axis] else 0.0
    }

    /**
     * The occupied voxels, numbered from 0 in the order they are first met, found by their packed key
     * in an open-addressing table so no point allocates. Each holds the sums of its points.
     */
    private class Cells(initialCapacity: Int) {
        private var table = LongArray(tableSizeFor(initialCapacity))
        private var tableCell = IntArray(table.size) { EMPTY }
        private var sums = DoubleArray(3 * initialCapacity)
        private var colorSums = IntArray(3 * initialCapacity)
        private var counts = IntArray(initialCapacity)

        var size = 0
            private set

        fun cellOf(key: Long): Int {
            var slot = hash(key) and (table.size - 1)
            while (true) {
                val cell = tableCell[slot]
                if (cell == EMPTY) break
                if (table[slot] == key) return cell
                slot = (slot + 1) and (table.size - 1)
            }
            if (size == counts.size) growCells()
            table[slot] = key
            tableCell[slot] = size
            if (2 * (size + 1) > table.size) rehash(size + 1)
            return size++
        }

        fun add(cell: Int, x: Double, y: Double, z: Double, r: Int, g: Int, b: Int) {
            sums[3 * cell] += x
            sums[3 * cell + 1] += y
            sums[3 * cell + 2] += z
            colorSums[3 * cell] += r
            colorSums[3 * cell + 1] += g
            colorSums[3 * cell + 2] += b
            counts[cell]++
        }

        fun toModel(voxel: Float, sourcePoints: Int): ThinnedModel {
            val positions = FloatArray(3 * size)
            val colors = ByteArray(3 * size)
            for (cell in 0 until size) {
                val n = counts[cell]
                for (axis in 0..2) {
                    positions[3 * cell + axis] = (sums[3 * cell + axis] / n).toFloat()
                    colors[3 * cell + axis] = ((colorSums[3 * cell + axis] + n / 2) / n).toByte()
                }
            }
            return ThinnedModel(positions, colors, size, voxel, sourcePoints)
        }

        private fun growCells() {
            val capacity = counts.size * 2
            sums = sums.copyOf(3 * capacity)
            colorSums = colorSums.copyOf(3 * capacity)
            counts = counts.copyOf(capacity)
        }

        /** Doubles the table, putting every key (cell numbers stay as they are) in its new slot. */
        private fun rehash(cellsAfter: Int) {
            val oldKeys = table
            val oldCells = tableCell
            table = LongArray(tableSizeFor(cellsAfter * 2))
            tableCell = IntArray(table.size) { EMPTY }
            for (i in oldKeys.indices) {
                if (oldCells[i] == EMPTY) continue
                var slot = hash(oldKeys[i]) and (table.size - 1)
                while (tableCell[slot] != EMPTY) slot = (slot + 1) and (table.size - 1)
                table[slot] = oldKeys[i]
                tableCell[slot] = oldCells[i]
            }
        }

        private fun hash(key: Long): Int {
            val h = key * -0x61c8864680b583ebL
            return (h ushr 32).toInt() xor h.toInt()
        }

        private companion object {
            const val EMPTY = -1

            /** A power of two, at least twice [cells], so the table is never more than half full. */
            fun tableSizeFor(cells: Int): Int = Integer.highestOneBit(max(cells, 8) * 2 - 1) shl 1
        }
    }
}
