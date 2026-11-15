package com.example.reconstruction.calibration

import java.io.File
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder

class CalibrationStoreTest {
    @get:Rule
    val folder = TemporaryFolder()

    private val warnings = mutableListOf<String>()

    private fun store(dir: File = folder.root) = CalibrationStore(dir) { warnings += it }

    private fun write(name: String, text: String = CalibrationFixtures.json()): File =
        File(folder.root, name).also { it.writeText(text) }

    /** The fixture as the calibration of [deviceId] at [width] x [height]. */
    private fun json(deviceId: String, width: Int, height: Int): String =
        CalibrationFixtures.obj().put("deviceId", deviceId).put("width", width).put("height", height).toString()

    @Test
    fun findsByDeviceAndResolution() {
        write("glasses-1_640x480.json")
        write("glasses-1_1280x720.json", json("glasses-1", 1280, 720))
        write("glasses-2_640x480.json", json("glasses-2", 640, 480))

        val found = store().find("glasses-1", 1280, 720)
        assertNotNull(found)
        assertEquals("glasses-1", found!!.deviceId)
        assertEquals(1280, found.width)
        assertEquals(720, found.height)
        assertEquals("glasses-2", store().find("glasses-2", 640, 480)!!.deviceId)
        assertEquals(CalibrationFixtures.calibration(), store().find("glasses-1", 640, 480))
        assertTrue(warnings.isEmpty())
    }

    @Test
    fun findReturnsNullWhenThereIsNoFile() {
        write("glasses-1_640x480.json")
        assertNull(store().find("glasses-1", 320, 240))
        assertNull(store().find("glasses-3", 640, 480))
        assertTrue(warnings.isEmpty())
    }

    @Test
    fun aMissingFolderHoldsNothing() {
        val missing = File(folder.root, "nope")
        assertNull(store(missing).find("glasses-1", 640, 480))
        assertEquals(emptyList<Calibration>(), store(missing).all())
        assertTrue(warnings.isEmpty())
    }

    @Test
    fun ignoresAMalformedFileAndSaysSo() {
        write("glasses-1_640x480.json", "{ not json")
        assertNull(store().find("glasses-1", 640, 480))
        assertEquals(1, warnings.size)
        assertTrue(warnings[0], warnings[0].contains("glasses-1_640x480.json"))
    }

    @Test
    fun ignoresAFileThatIsNotACalibration() {
        write("glasses-1_640x480.json", CalibrationFixtures.obj().apply { remove("T_imu_cam") }.toString())
        assertNull(store().find("glasses-1", 640, 480))
        assertEquals(emptyList<Calibration>(), store().all())
        assertEquals(2, warnings.size)
        assertTrue(warnings[0], warnings[0].contains("T_imu_cam"))
    }

    @Test
    fun ignoresAFileWhoseContentsDoNotMatchItsName() {
        write("glasses-1_640x480.json", json("glasses-2", 640, 480))
        write("glasses-1_1280x720.json", json("glasses-1", 640, 480))
        write("glasses-1_320x240.json", json("glasses-1", 320, 480))

        assertNull(store().find("glasses-1", 640, 480))
        assertNull(store().find("glasses-1", 1280, 720))
        assertNull(store().find("glasses-1", 320, 240))
        assertEquals(emptyList<Calibration>(), store().all())
        assertEquals(6, warnings.size)
        assertTrue(warnings[0], warnings[0].contains("glasses-1_640x480.json"))
    }

    @Test
    fun anIdThatIsAPathIsNeverLookedUp() {
        File(folder.root, "sub").mkdir()
        File(folder.root, "sub/x_640x480.json").writeText(json("../sub/x", 640, 480))
        write("outside_640x480.json", json("../outside", 640, 480))
        val store = store(File(folder.root, "sub"))

        assertNull(store.find("../sub/x", 640, 480))
        assertNull(store.find("../outside", 640, 480))
        assertNull(store.find("a\\b", 640, 480))
        assertNull(store.find("", 640, 480))
    }

    @Test
    fun allListsTheGoodFilesInOrder() {
        write("glasses-2_640x480.json", json("glasses-2", 640, 480))
        write("glasses-1_1280x720.json", json("glasses-1", 1280, 720))
        write("glasses-1_640x480.json")
        write("broken_640x480.json", "[]")
        write("notes.txt", "not a calibration")
        File(folder.root, "glasses-1_320x240.json").mkdir() // a folder is not a file

        val all = store().all()

        assertEquals(
            listOf(Triple("glasses-1", 640, 480), Triple("glasses-1", 1280, 720), Triple("glasses-2", 640, 480)),
            all.map { Triple(it.deviceId, it.width, it.height) },
        )
        assertEquals(1, warnings.size) // only the broken one
    }
}
