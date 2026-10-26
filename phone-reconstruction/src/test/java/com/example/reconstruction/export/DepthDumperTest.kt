package com.example.reconstruction.export

import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.ModelFraming
import com.example.reconstruction.depth.ModelIntrinsics
import org.json.JSONArray
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder

class DepthDumperTest {
    @get:Rule val folder = TemporaryFolder()

    private val size = DepthPreprocessor.SIZE
    private val framing = ModelFraming(scale = 0.7f, tx = 0f, ty = 56f, validLeft = 0, validTop = 56, validRight = 448, validBottom = 392)
    private val k = ModelIntrinsics(374.78f, 377.44f, 224f, 173.3f)

    private fun depth(value: Float) = FloatArray(size * size) { value + it % 7 }

    @Test
    fun writesOneLittleEndianFloatFilePerFrameAndAnIndex() {
        val dumper = DepthDumper(folder.root, "room-2026-10-23-1432")
        dumper.dump(33_333, depth(1.5f), framing, k, 1.25)
        dumper.dump(66_666, depth(2.5f), framing, k, 0.9)
        dumper.finish()

        val dir = File(folder.root, "room-2026-10-23-1432-depth")
        val first = File(dir, "33333.f32")
        assertEquals(size * size * 4L, first.length())
        val values = ByteBuffer.wrap(first.readBytes()).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer()
        assertEquals(1.5f, values.get(0), 0f)
        assertEquals(1.5f + 3, values.get(10), 0f)
        assertTrue(File(dir, "66666.f32").exists())

        val frames = JSONArray(File(dir, "frames.json").readText())
        assertEquals(2, frames.length())
        val f = frames.getJSONObject(0)
        assertEquals(33_333L, f.getLong("t_us"))
        assertEquals("the scale is recorded, not applied to the dump", 1.25, f.getDouble("scale_applied"), 0.0)
        val fr = f.getJSONObject("framing")
        assertEquals(0.7, fr.getDouble("scale"), 1e-6)
        assertEquals(0.0, fr.getDouble("tx"), 0.0)
        assertEquals(56.0, fr.getDouble("ty"), 0.0)
        val valid = fr.getJSONArray("valid")
        assertEquals(listOf(0, 56, 448, 392), List(4) { valid.getInt(it) })
        assertEquals(374.78, f.getDouble("fx"), 1e-3)
        assertEquals(377.44, f.getDouble("fy"), 1e-3)
        assertEquals(224.0, f.getDouble("cx"), 1e-3)
        assertEquals(173.3, f.getDouble("cy"), 1e-3)
        assertEquals(66_666L, frames.getJSONObject(1).getLong("t_us"))
    }

    @Test
    fun nothingIsCreatedBeforeTheFirstFrame() {
        DepthDumper(folder.root, "room-x")
        assertFalse(File(folder.root, "room-x-depth").exists())
    }

    @Test(expected = IllegalArgumentException::class)
    fun rejectsDepthOfTheWrongSize() {
        DepthDumper(folder.root, "room-x").dump(1, FloatArray(10), framing, k, 1.0)
    }
}
