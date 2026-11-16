package com.example.reconstruction.glassesview

import com.example.reconstruction.fusion.BlockPoints
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random

class VoxelThinnerTest {
    private fun block(key: Long, positions: FloatArray, colors: ByteArray) =
        BlockPoints(key, positions, FloatArray(positions.size), colors)

    private fun randomRoom(points: Int, perBlock: Int = 1000): List<BlockPoints> {
        val random = Random(7)
        return (0 until points / perBlock).map { b ->
            val positions = FloatArray(3 * perBlock)
            val colors = ByteArray(3 * perBlock)
            for (i in 0 until perBlock) {
                positions[3 * i] = random.nextFloat() * 5f
                positions[3 * i + 1] = random.nextFloat() * 2.5f
                positions[3 * i + 2] = random.nextFloat() * 4f
                for (c in 0..2) colors[3 * i + c] = random.nextInt(256).toByte()
            }
            block(b.toLong(), positions, colors)
        }
    }

    @Test
    fun underBudgetIsUnchanged() {
        val random = Random(1)
        val positions = FloatArray(1500) { random.nextFloat() * 3f }
        val colors = ByteArray(1500) { random.nextInt(256).toByte() }
        // Split over two blocks to check the blocks are joined in order.
        val blocks = listOf(
            block(1, positions.copyOfRange(0, 600), colors.copyOfRange(0, 600)),
            block(2, positions.copyOfRange(600, 1500), colors.copyOfRange(600, 1500)),
        )

        val model = VoxelThinner.thin({ blocks }, 1000)

        assertEquals(500, model.count)
        assertArrayEquals(positions, model.positions)
        assertTrue(colors.contentEquals(model.colors))
    }

    @Test
    fun thinsToBudget() {
        val blocks = randomRoom(300_000)

        val model = VoxelThinner.thin({ blocks }, 100_000)

        assertTrue("count ${model.count} voxel ${model.voxelM}", model.count in 1..100_000)
        assertTrue("count ${model.count} voxel ${model.voxelM}", model.count >= 50_000)
        assertEquals(3 * model.count, model.positions.size)
        assertEquals(3 * model.count, model.colors.size)
        assertTrue(model.voxelM > 0f)
    }

    @Test
    fun voxelAveragesColour() {
        val blocks = listOf(
            block(
                1,
                floatArrayOf(0.10f, 0.10f, 0.10f, 0.12f, 0.14f, 0.16f, 5f, 5f, 5f),
                byteArrayOf(-1, 0, 0, 0, 0, -1, 0, 100, 0),
            ),
        )

        // Three points, budget two: the far point is its own voxel, the close pair shares one.
        val model = VoxelThinner.thin({ blocks }, 2)

        assertEquals(2, model.count)
        val pair = (0 until 2).first { model.positions[3 * it] < 1f }
        assertEquals(0.11f, model.positions[3 * pair], 1e-5f)
        assertEquals(0.12f, model.positions[3 * pair + 1], 1e-5f)
        assertEquals(0.13f, model.positions[3 * pair + 2], 1e-5f)
        assertEquals(128, model.colors[3 * pair].toInt() and 0xFF)
        assertEquals(0, model.colors[3 * pair + 1].toInt() and 0xFF)
        assertEquals(128, model.colors[3 * pair + 2].toInt() and 0xFF)
    }

    @Test
    fun flatCloudStillThins() {
        // A wall: no thickness, so the box has no volume to take a cube root of.
        val random = Random(3)
        val n = 20_000
        val positions = FloatArray(3 * n)
        for (i in 0 until n) {
            positions[3 * i] = random.nextFloat() * 4f
            positions[3 * i + 1] = random.nextFloat() * 2f
        }
        val blocks = listOf(block(1, positions, ByteArray(3 * n)))

        val model = VoxelThinner.thin({ blocks }, 5_000)

        assertTrue("count ${model.count}", model.count in 3_500..5_000)
    }

    @Test
    fun surfaceCloudUsesTheBudget() {
        // 300k points on the six faces of a 5 x 2.5 x 4 m box, as a scanned room is: surfaces, not a
        // filled volume, so the first guess at the voxel is far too large.
        val random = Random(11)
        val n = 300_000
        val dims = floatArrayOf(5f, 2.5f, 4f)
        val areas = floatArrayOf(dims[1] * dims[2], dims[0] * dims[2], dims[0] * dims[1])
        val totalArea = 2 * areas.sum()
        val positions = FloatArray(3 * n)
        val colors = ByteArray(3 * n)
        for (i in 0 until n) {
            var pick = random.nextFloat() * totalArea
            var axis = 0
            while (axis < 2 && pick >= 2 * areas[axis]) {
                pick -= 2 * areas[axis]
                axis++
            }
            for (a in 0..2) positions[3 * i + a] = random.nextFloat() * dims[a]
            positions[3 * i + axis] = if (random.nextBoolean()) 0f else dims[axis]
            for (c in 0..2) colors[3 * i + c] = random.nextInt(256).toByte()
        }
        val blocks = listOf(block(1, positions, colors))

        val model = VoxelThinner.thin({ blocks }, 100_000)

        assertTrue("count ${model.count} voxel ${model.voxelM}", model.count in 70_000..100_000)
    }

    @Test
    fun nonFinitePointsAreDroppedUnderBudgetToo() {
        val blocks = listOf(
            block(
                1,
                floatArrayOf(1f, 2f, 3f, Float.NaN, 0f, 0f, 4f, 5f, 6f, 0f, Float.POSITIVE_INFINITY, 0f),
                byteArrayOf(1, 2, 3, 9, 9, 9, 4, 5, 6, 9, 9, 9),
            ),
        )

        val model = VoxelThinner.thin({ blocks }, 1000)

        assertEquals(2, model.count)
        assertTrue(floatArrayOf(1f, 2f, 3f, 4f, 5f, 6f).contentEquals(model.positions))
        assertTrue(byteArrayOf(1, 2, 3, 4, 5, 6).contentEquals(model.colors))
    }

    @Test
    fun emptyInputGivesEmptyModel() {
        val model = VoxelThinner.thin({ emptyList() }, 1000)

        assertEquals(0, model.count)
        assertEquals(0, model.positions.size)
    }

    private fun assertArrayEquals(expected: FloatArray, actual: FloatArray) {
        assertTrue(expected.contentEquals(actual))
    }
}
