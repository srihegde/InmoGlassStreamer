package com.example.reconstruction.tracking

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class MapScaleTest {
    private fun settle(scale: MapScale, token: Int, value: Double = 2.0) {
        repeat(5) { scale.addSample(token, value) }
    }

    @Test
    fun theFollowedMapsScaleSettlesAndLocksIt() {
        val settled = mutableListOf<Pair<Double, Int>>()
        val scale = MapScale(onSettled = { s, n -> settled += s to n })
        val g = scale.restart()
        val token = scale.follow(g, 4)!!
        assertEquals("the same map keeps its token", token, scale.follow(g, 4))
        assertNull(scale.scaleFor(token))
        assertNull(scale.lockedMap(g))
        settle(scale, token)
        assertTrue(scale.isLocked)
        assertEquals(2.0, scale.scaleFor(token)!!, 1e-12)
        assertEquals(4, scale.lockedMap(g))
        assertEquals(listOf(2.0 to 5), settled)
    }

    @Test
    fun anotherMapBeforeTheLockStartsAgainAndTheOldTokenNoLongerCounts() {
        val scale = MapScale()
        val g = scale.restart()
        val first = scale.follow(g, 0)!!
        repeat(4) { scale.addSample(first, 2.0) }
        val second = scale.follow(g, 1)!!
        assertNotEquals(first, second)
        assertFalse(scale.isCurrent(first))
        assertFalse("a late sample of the old map is ignored", scale.addSample(first, 2.0))
        assertNull(scale.scaleFor(second))
        settle(scale, second, 3.0)
        assertEquals(3.0, scale.scaleFor(second)!!, 1e-12)
        assertEquals(listOf(MapScale.MapRecord(0, 4, null), MapScale.MapRecord(1, 5, 3.0)), scale.records)
        assertEquals(9, scale.totalSamples)
    }

    @Test
    fun onceLockedOtherMapsDontCount() {
        val scale = MapScale()
        val g = scale.restart()
        val token = scale.follow(g, 0)!!
        settle(scale, token)
        assertNull(scale.follow(g, 1))
        assertTrue(scale.isCurrent(token))
        assertEquals(0, scale.lockedMap(g))
    }

    @Test
    fun aRestartedTrackerStartsAgainUnlessLockedAndTheOldOnesFramesAreIgnored() {
        val scale = MapScale()
        val old = scale.restart()
        val token = scale.follow(old, 0)!!
        scale.addSample(token, 2.0)
        val new = scale.restart()
        assertFalse(scale.isCurrent(token))
        assertNull("the old tracker's frames", scale.follow(old, 0))
        val again = scale.follow(new, 0)!!
        settle(scale, again)
        assertTrue(scale.isLocked)

        val newer = scale.restart()
        assertTrue("locked: kept", scale.isCurrent(again))
        assertNull("not the tracker it settled with", scale.lockedMap(newer))
        assertNull(scale.follow(newer, 0))
    }

    /** A locked map at 2.0, then carried over into an older map: its next samples check the carried scale. */
    private fun carried(checks: MutableList<Pair<Double, Boolean>>): Triple<MapScale, Int, Int> {
        val scale = MapScale(onCarryover = { r, ok -> checks += r to ok })
        val g = scale.restart()
        val token = scale.follow(g, 1)!!
        settle(scale, token)
        assertTrue(scale.startCarryoverCheck(g))
        assertTrue(scale.checkingCarryover)
        assertNull("held while checked", scale.scaleFor(token))
        return Triple(scale, g, token)
    }

    @Test
    fun aCarryOverTheNewSamplesAgreeWithGoesOn() {
        val checks = mutableListOf<Pair<Double, Boolean>>()
        val (scale, g, token) = carried(checks)
        assertFalse(scale.addSample(token, 2.2))
        assertFalse(scale.addSample(token, 1.7))
        assertTrue("the third sample decides", scale.addSample(token, 2.3))
        assertEquals(listOf(1.1 to true), checks.map { Math.round(it.first * 1000) / 1000.0 to it.second })
        assertFalse(scale.checkingCarryover)
        assertFalse(scale.carryoverRejected(g))
        assertEquals("the samples joined the running median", 2.0, scale.scaleFor(token)!!, 1e-9)
        assertEquals(8, scale.records.single().samples)
    }

    @Test
    fun aCarryOverTheNewSamplesDisagreeWithGivesTheMapUp() {
        val checks = mutableListOf<Pair<Double, Boolean>>()
        val (scale, g, token) = carried(checks)
        repeat(2) { assertFalse(scale.addSample(token, 3.0)) }
        assertFalse(scale.addSample(token, 2.6))
        assertEquals(listOf(1.5 to false), checks)
        assertTrue(scale.carryoverRejected(g))
        assertFalse("its keyframes no longer count", scale.isCurrent(token))
        assertNull(scale.scaleFor(token))
        assertFalse("nor a second check", scale.startCarryoverCheck(g))
    }

    @Test
    fun theCarryOverRatioBoundsAreInclusive() {
        for ((sample, ok) in listOf(1.6 to true, 2.5 to true, 1.58 to false, 2.52 to false)) {
            val checks = mutableListOf<Pair<Double, Boolean>>()
            val (scale, _, token) = carried(checks)
            repeat(3) { scale.addSample(token, sample) }
            assertEquals("$sample", ok, checks.single().second)
        }
    }
}
