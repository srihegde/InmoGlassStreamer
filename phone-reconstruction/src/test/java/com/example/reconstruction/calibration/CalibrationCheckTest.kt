package com.example.reconstruction.calibration

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class CalibrationCheckTest {
    private var nowMs = 10_000L
    private var resolution = 640 to 480
    private val lookups = mutableListOf<Triple<String, Int, Int>>()

    /** The calibrations "on the phone", by device and size. */
    private val installed = mutableSetOf<Triple<String, Int, Int>>()

    private val check = CalibrationCheck(
        find = { id, w, h ->
            lookups += Triple(id, w, h)
            if (Triple(id, w, h) in installed) CalibrationFixtures.calibration() else null
        },
        // As MainActivity's for a replay: its own Config's size once that has come.
        resolution = { stream -> stream ?: resolution },
        clock = { nowMs },
    )

    @Test
    fun theAnswerIsKeptForASecondForTheSameGlassesAndResolution() {
        assertFalse(check.has("glasses-1"))
        installed += Triple("glasses-1", 640, 480)
        nowMs += 999
        assertFalse("still the kept answer", check.has("glasses-1"))
        assertEquals(1, lookups.size)
        nowMs += 1
        assertTrue("looked up again after a second", check.has("glasses-1"))
        assertEquals(2, lookups.size)
    }

    @Test
    fun aNewResolutionIsLookedUpAtOnce() {
        installed += Triple("glasses-1", 1280, 720)
        assertFalse(check.has("glasses-1"))
        resolution = 1280 to 720
        assertTrue(check.has("glasses-1"))
        assertEquals(listOf(Triple("glasses-1", 640, 480), Triple("glasses-1", 1280, 720)), lookups)
    }

    @Test
    fun otherGlassesAreLookedUpAtOnce() {
        installed += Triple("glasses-2", 640, 480)
        assertFalse(check.has("glasses-1"))
        assertTrue(check.has("glasses-2"))
        assertEquals(2, lookups.size)
    }

    @Test
    fun theStreamsOwnSizeIsLookedUpWhenTheResolutionRuleTakesIt() {
        installed += Triple("replay-1", 752, 480)
        assertFalse("at the Settings resolution", check.has("replay-1"))
        assertTrue("at the replay's Config size", check.has("replay-1", 752 to 480))
        assertEquals(Triple("replay-1", 752, 480), lookups.last())
    }
}
