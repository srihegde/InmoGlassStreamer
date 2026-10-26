package com.example.reconstruction.export

import com.example.reconstruction.depth.Framing
import com.example.reconstruction.fusion.BlockPoints
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.settings.Processor
import com.example.reconstruction.settings.ReconSettings
import com.example.streamcore.StreamMessage
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.io.IOException
import java.io.OutputStream

class ModelSaverTest {
    @get:Rule val folder = TemporaryFolder()

    private val blocks = listOf(
        BlockPoints(1, FloatArray(6), FloatArray(6), ByteArray(6)),
        BlockPoints(2, FloatArray(3), FloatArray(3), ByteArray(3)),
    )

    private val record = SessionRecord(
        appVersion = "1.0",
        source = "test",
        startedAt = "2026-10-23T14:32:00",
        durationS = 1.0,
        settings = ReconSettings(),
        processor = Processor.CPU,
        framing = Framing.PAD,
        intrinsics = StreamMessage.CameraIntrinsics(500f, 500f, 320f, 240f, null),
        imageWidth = 640,
        imageHeight = 480,
        worldUp = Vec3(0.0, 0.0, 1.0),
        keyframes = emptyList(),
        skippedCandidates = 0,
        points = 0,
    )

    @Test
    fun writesPlyAndJson() {
        val dir = File(folder.root, "models") // doesn't exist yet
        val result = ModelSaver(dir).save("room-2026-10-23-1432", blocks, record)

        assertEquals(SaveResult.Saved("room-2026-10-23-1432.ply"), result)
        val ply = File(dir, "room-2026-10-23-1432.ply")
        val header = "element vertex 3\n"
        assertTrue(ply.readBytes().toString(Charsets.ISO_8859_1).contains(header))
        assertTrue(ply.length() > 3 * 27)
        val json = JSONObject(File(dir, "room-2026-10-23-1432.json").readText())
        assertEquals("the sidecar counts the points actually written", 3, json.getInt("points"))
        assertEquals("1.0", json.getString("app_version"))
    }

    @Test
    fun failingStreamReturnsFailedWithMessage() {
        val dir = folder.newFolder("models")
        val saver = ModelSaver(dir, open = { throw IOException("No space left on device") })
        assertEquals(SaveResult.Failed("No space left on device"), saver.save("room-x", blocks, record))
    }

    @Test
    fun aFailedSaveLeavesNoHalfWrittenFiles() {
        val dir = folder.newFolder("models")
        // The PLY is written, then the sidecar can't be.
        val saver = ModelSaver(dir, open = { f ->
            if (f.extension == "json") throw IOException("disk full")
            f.outputStream()
        })
        assertEquals(SaveResult.Failed("disk full"), saver.save("room-x", blocks, record))
        assertEquals(emptyList<String>(), dir.list()!!.toList())
    }

    @Test
    fun aStreamThatFailsMidWriteIsReportedToo() {
        val dir = folder.newFolder("models")
        val saver = ModelSaver(dir, open = {
            object : OutputStream() {
                override fun write(b: Int) = throw IOException("Input/output error")
                override fun write(b: ByteArray, off: Int, len: Int) = throw IOException("Input/output error")
            }
        })
        assertEquals(SaveResult.Failed("Input/output error"), saver.save("room-x", blocks, record))
    }

    @Test
    fun runningOutOfMemoryIsReportedAndLeavesNoFiles() {
        val dir = folder.newFolder("models")
        // The PLY is written, then there is no memory left for the sidecar.
        val saver = ModelSaver(dir, open = { f ->
            if (f.extension == "json") throw OutOfMemoryError("Failed to allocate")
            f.outputStream()
        })
        assertEquals(SaveResult.Failed(ModelSaver.OUT_OF_MEMORY), saver.save("room-x", blocks, record))
        assertEquals(emptyList<String>(), dir.list()!!.toList())
    }

    @Test
    fun unusableFolderIsReported() {
        val notAFolder = folder.newFile("models")
        val result = ModelSaver(notAFolder).save("room-x", blocks, record)
        assertTrue(result is SaveResult.Failed)
        assertFalse((result as SaveResult.Failed).message.isBlank())
    }
}
