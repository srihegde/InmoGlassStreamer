package com.example.reconstruction.export

import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.time.LocalDateTime

class ModelFilesTest {
    @get:Rule val folder = TemporaryFolder()

    private val start = LocalDateTime.of(2026, 10, 23, 14, 32, 59)

    @Test
    fun namesFromStartTime() {
        assertEquals("room-2026-10-23-1432", ModelFiles.baseName(start, emptySet()))
        assertEquals("room-2026-01-05-0907", ModelFiles.baseName(LocalDateTime.of(2026, 1, 5, 9, 7), emptySet()))
    }

    @Test
    fun collisionAddsSuffix() {
        val first = "room-2026-10-23-1432"
        assertEquals("$first-2", ModelFiles.baseName(start, setOf(first)))
        assertEquals("$first-3", ModelFiles.baseName(start, setOf(first, "$first-2")))
        assertEquals("another minute is free", first, ModelFiles.baseName(start, setOf("room-2026-10-23-1431")))
    }

    @Test
    fun existingNamesAreBaseNamesOfEveryFileAFinishedSaveLeaves() {
        folder.newFile("room-2026-10-23-1432.ply")
        folder.newFile("room-2026-10-23-1432.json")
        folder.newFolder("room-2026-10-23-1432-depth")
        folder.newFile("room-2026-10-23-1433-2.ply")
        assertEquals(setOf("room-2026-10-23-1432", "room-2026-10-23-1433-2"), ModelFiles.existingIn(folder.root))
        assertEquals(emptySet<String>(), ModelFiles.existingIn(folder.root.resolve("not-there")))
    }
}
