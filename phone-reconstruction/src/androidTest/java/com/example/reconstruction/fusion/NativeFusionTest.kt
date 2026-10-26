package com.example.reconstruction.fusion

import androidx.test.ext.junit.runners.AndroidJUnit4
import com.example.reconstruction.depth.ModelIntrinsics
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import org.junit.runner.RunWith

/** Runs the real librecon.so through [NativeFusion], on a synthetic flat wall. */
@RunWith(AndroidJUnit4::class)
class NativeFusionTest {

    private val size = 448
    private val k = ModelIntrinsics(fx = 400f, fy = 400f, cx = 223.5f, cy = 223.5f)
    private val identity = Pose(Vec3(0.0, 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0))
    private val settings = FusionSettings(
        voxelSize = 0.02f,
        minDepth = 0.3f,
        maxDepth = 8.0f,
        memoryBudgetBytes = 1L shl 30,
    )

    private fun flatDepth(metres: Float) = FloatArray(size * size) { metres }

    private fun greyRgb() = ByteArray(size * size * 3) { 128.toByte() }

    @Test
    fun integratesSyntheticPlane() {
        NativeFusion(settings).use { fusion ->
            // The weight of a voxel must pass the 0.5 extraction threshold, which takes a few frames.
            repeat(3) {
                val outcome = fusion.integrate(flatDepth(2.0f), greyRgb(), k, identity)
                assertTrue("no block updated", outcome.blocksUpdated > 0)
                assertFalse(outcome.budgetReached)
            }

            val changed = fusion.takeChangedBlocks()
            assertTrue("no changed blocks", changed.isNotEmpty())
            assertTrue(fusion.blockCount >= changed.size)
            assertEquals("changed blocks are forgotten once taken", 0, fusion.takeChangedBlocks().size)

            val blocks = changed.map { fusion.extractBlock(it) }
            val pointCount = blocks.sumOf { it.positions.size / 3 }
            assertTrue("no points extracted", pointCount > 0)
            for (block in blocks) {
                assertEquals(block.positions.size, block.normals.size)
                assertEquals(block.positions.size, block.colors.size)
                for (i in 2 until block.positions.size step 3) {
                    assertEquals("z of point ${i / 3}", 2.0f, block.positions[i], 0.01f)
                }
                // The wall faces the camera, so its normals are along z.
                for (i in 2 until block.normals.size step 3) {
                    assertEquals(1.0f, Math.abs(block.normals[i]), 0.05f)
                }
                assertTrue(block.colors.all { it == 128.toByte() })
            }

            val keys = fusion.blockKeys()
            assertEquals("every block once", fusion.blockCount, keys.toSet().size)
            assertEquals(keys.size, fusion.blockCount)
            val all = fusion.blocksOneAtATime().filter { it.positions.isNotEmpty() }
            assertEquals(blocks.count { it.positions.isNotEmpty() }, all.size)
            assertEquals(pointCount, all.sumOf { it.positions.size / 3 })
        }
    }

    @Test
    fun clearEmptiesTheVolume() {
        NativeFusion(settings).use { fusion ->
            fusion.integrate(flatDepth(2.0f), greyRgb(), k, identity)
            assertTrue(fusion.blockCount > 0)

            fusion.clear()

            assertEquals(0, fusion.blockCount)
            assertEquals(0, fusion.takeChangedBlocks().size)
            assertEquals(0, fusion.blockKeys().size)
        }
    }

    @Test
    fun filterDepthZeroesDepthOutsideTheRange() {
        NativeFusion(settings).use { fusion ->
            val depth = flatDepth(2.0f)
            depth[0] = 0.1f // nearer than minDepth
            depth[1] = 20f // farther than maxDepth
            depth[2] = Float.NaN
            val middle = (size / 2) * size + size / 2

            fusion.filterDepth(depth, size, size)

            assertEquals(0f, depth[0], 0f)
            assertEquals(0f, depth[1], 0f)
            assertEquals(0f, depth[2], 0f)
            assertEquals(2.0f, depth[middle], 0f)
        }
    }

    @Test
    fun rejectsArraysThatAreTooShort() {
        NativeFusion(settings).use { fusion ->
            expectIllegalArgument { fusion.integrate(FloatArray(10), greyRgb(), k, identity) }
            expectIllegalArgument { fusion.integrate(flatDepth(2.0f), ByteArray(10), k, identity) }
            expectIllegalArgument { fusion.filterDepth(FloatArray(10), size, size) }
            assertEquals(0, fusion.blockCount)
        }
    }

    @Test
    fun useAfterCloseThrows() {
        val fusion = NativeFusion(settings)
        fusion.close()

        expectIllegalState { fusion.blockCount }
        expectIllegalState { fusion.clear() }
        expectIllegalState { fusion.takeChangedBlocks() }
        expectIllegalState { fusion.extractBlock(0L) }
        expectIllegalState { fusion.blockKeys() }
        expectIllegalState { fusion.filterDepth(flatDepth(2.0f), size, size) }
        expectIllegalState { fusion.integrate(flatDepth(2.0f), greyRgb(), k, identity) }
        // Closing again is harmless.
        fusion.close()
    }

    private fun expectIllegalState(block: () -> Unit) {
        try {
            block()
            fail("expected IllegalStateException")
        } catch (_: IllegalStateException) {
        }
    }

    private fun expectIllegalArgument(block: () -> Unit) {
        try {
            block()
            fail("expected IllegalArgumentException")
        } catch (_: IllegalArgumentException) {
        }
    }
}
