package com.example.reconstruction.settings

import com.example.reconstruction.calibration.CalibrationFixtures
import com.example.streamcore.StreamSettings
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
    fun pointsToGlassesInThousands() {
        assertEquals(listOf("50k", "100k", "200k"), ReconSettings.POINTS_TO_GLASSES_CHOICES.map(SettingsText::thousands))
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

    @Test
    fun streamChoicesAreTheGlobalConstraintsTable() {
        assertEquals(listOf(320 to 240, 640 to 480, 1280 to 720), SettingsText.RESOLUTION_CHOICES)
        assertEquals(listOf(15, 24, 30), SettingsText.FPS_CHOICES)
        assertEquals(listOf(500_000, 1_000_000, 1_500_000, 2_000_000, 3_000_000), SettingsText.BITRATE_CHOICES_BPS)
        assertEquals(listOf(500, 1000, 2000), SettingsText.KEYFRAME_CHOICES_MS)
        // The defaults are among the choices, so the sheet can show them selected.
        val d = StreamSettings()
        assertNotNull(SettingsText.RESOLUTION_CHOICES.firstOrNull { it == d.width to d.height })
        assertNotNull(SettingsText.FPS_CHOICES.firstOrNull { it == d.fps })
        assertNotNull(SettingsText.BITRATE_CHOICES_BPS.firstOrNull { it == d.bitrateBps })
        assertNotNull(SettingsText.KEYFRAME_CHOICES_MS.firstOrNull { it == d.keyframeIntervalMs })
    }

    @Test
    fun bitrateInMbps() {
        assertEquals(
            listOf("0.5", "1", "1.5", "2", "3"),
            SettingsText.BITRATE_CHOICES_BPS.map { SettingsText.megabitsPerSecond(it) },
        )
        assertEquals("2.25", SettingsText.megabitsPerSecond(2_250_000))
    }

    @Test
    fun keyframeIntervalInSeconds() {
        assertEquals(listOf("0.5", "1", "2"), SettingsText.KEYFRAME_CHOICES_MS.map { SettingsText.seconds(it) })
        assertEquals("1.5", SettingsText.seconds(1500))
    }

    @Test
    fun calibratedResolutionsAreThoseOfTheDeviceSmallestFirst() {
        val c = CalibrationFixtures.calibration()
        val all = listOf(
            c.copy(width = 1280, height = 720),
            c.copy(deviceId = "glasses-2", width = 320, height = 240),
            c,
            c.copy(width = 320, height = 240),
        )
        assertEquals(listOf(320 to 240, 640 to 480, 1280 to 720), SettingsText.calibratedResolutions(all, "glasses-1"))
        assertEquals(listOf(320 to 240), SettingsText.calibratedResolutions(all, "glasses-2"))
        assertEquals(emptyList<Pair<Int, Int>>(), SettingsText.calibratedResolutions(all, "glasses-3"))
        assertEquals(emptyList<Pair<Int, Int>>(), SettingsText.calibratedResolutions(emptyList(), "glasses-1"))
    }
}
