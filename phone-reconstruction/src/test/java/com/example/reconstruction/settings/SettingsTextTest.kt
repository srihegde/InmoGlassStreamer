package com.example.reconstruction.settings

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class SettingsTextTest {
    @Test
    fun detailFormat() {
        assertEquals("2 cm points", SettingsText.detail(ReconSettings(voxelOverrideM = 0.02f)))
        // Without an override the room size decides.
        assertEquals("2 cm points", SettingsText.detail(ReconSettings()))
        assertEquals("4 cm points", SettingsText.detail(ReconSettings(roomSize = RoomPreset.AUDITORIUM)))
        assertEquals("5 cm points", SettingsText.detail(ReconSettings(voxelOverrideM = 0.05f)))
    }

    @Test
    fun depthRangeFormat() {
        assertEquals("up to 8 m", SettingsText.depthRange(ReconSettings(depthRangeOverrideM = 8f)))
        assertEquals("up to 8 m", SettingsText.depthRange(ReconSettings()))
        assertEquals("up to 12 m", SettingsText.depthRange(ReconSettings(roomSize = RoomPreset.AUDITORIUM)))
        assertEquals("up to 4 m", SettingsText.depthRange(ReconSettings(depthRangeOverrideM = 4f)))
        // A stored value that isn't one of the choices still reads sensibly.
        assertEquals("up to 7.5 m", SettingsText.depthRange(ReconSettings(depthRangeOverrideM = 7.5f)))
    }

    @Test
    fun noteOnlyWithoutOverride() {
        assertEquals("set by room size", SettingsText.overrideNote(isOverride = false))
        assertNull(SettingsText.overrideNote(isOverride = true))
    }

    @Test
    fun choicesAreTheOnesTheSheetOffers() {
        assertEquals(listOf(1, 2, 3, 4, 5), SettingsText.DETAIL_CHOICES_CM)
        assertEquals(listOf(4, 5, 6, 8, 10, 12, 15), SettingsText.DEPTH_RANGE_CHOICES_M)
        // Every preset's own values are among the choices, so the sheet can show them selected.
        for (preset in RoomPreset.entries) {
            assertNotNull(SettingsText.DETAIL_CHOICES_CM.firstOrNull { it / 100f == preset.voxelSizeM })
            assertNotNull(SettingsText.DEPTH_RANGE_CHOICES_M.firstOrNull { it.toFloat() == preset.maxDepthM })
        }
    }
}
