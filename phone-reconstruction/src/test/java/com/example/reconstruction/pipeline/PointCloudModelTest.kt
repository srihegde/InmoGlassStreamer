package com.example.reconstruction.pipeline

import com.example.reconstruction.fusion.BlockPoints
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class PointCloudModelTest {
    /** [n] points in block [key], all at x = [x], coloured [x] in red. */
    private fun block(key: Long, n: Int, x: Float = key.toFloat()) = BlockPoints(
        key,
        positions = FloatArray(3 * n) { if (it % 3 == 0) x else 0f },
        normals = FloatArray(3 * n) { if (it % 3 == 2) 1f else 0f },
        colors = ByteArray(3 * n) { if (it % 3 == 0) x.toInt().toByte() else 0 },
    )

    @Test
    fun applyReplacesBlock() {
        val model = PointCloudModel()
        model.apply(listOf(block(1, 3, x = 5f)))
        model.apply(listOf(block(1, 2, x = 7f)))
        assertEquals(2, model.pointCount)
        val only = model.allBlocks().single()
        assertEquals(1L, only.key)
        assertEquals(7f, only.positions[0], 0f)
    }

    @Test
    fun emptyBlockRemovesKey() {
        val model = PointCloudModel()
        model.apply(listOf(block(1, 3), block(2, 4)))
        model.apply(listOf(block(1, 0)))
        assertEquals(4, model.pointCount)
        assertEquals(listOf(2L), model.allBlocks().map { it.key })
    }

    @Test
    fun snapshotCountMatches() {
        val model = PointCloudModel()
        model.apply(listOf(block(1, 3), block(2, 5)))
        val snapshot = model.snapshot()
        assertEquals(8, snapshot.count)
        assertEquals(24, snapshot.positions.limit())
        assertEquals(24, snapshot.colors.limit())
        val xs = FloatArray(8) { snapshot.positions[3 * it] }.sorted()
        assertEquals(listOf(1f, 1f, 1f, 2f, 2f, 2f, 2f, 2f), xs)
        val reds = ByteArray(8) { snapshot.colors[3 * it] }.sorted()
        assertArrayEquals(byteArrayOf(1, 1, 1, 2, 2, 2, 2, 2), reds.toByteArray())

        model.clear()
        assertEquals(0, model.pointCount)
        assertEquals(0, model.snapshot().count)
        assertTrue(model.allBlocks().isEmpty())
    }

    @Test
    fun pointBudgetIsTheHeapsShareForPointsOverTheirCost() {
        val mib = 1L shl 20
        // 3/5 of the heap, at 80 bytes a point.
        assertEquals("a large heap of 512 MiB", 4_026_531, PointCloudModel.pointBudget(512 * mib))
        assertEquals("a default heap of 256 MiB", 2_013_265, PointCloudModel.pointBudget(256 * mib))
        assertEquals("never more than an Int holds", Int.MAX_VALUE, PointCloudModel.pointBudget(Long.MAX_VALUE))
    }
}
