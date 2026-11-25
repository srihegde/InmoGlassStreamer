package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class TrackingPolicyTest {
    private val pose = Pose(Vec3(1.0, 2.0, 3.0), Quat(1.0, 0.0, 0.0, 0.0))

    private fun result(state: TrackState, mapId: Int = 0) =
        TrackResult(state, if (state == TrackState.TRACKING || state == TrackState.INITIALISING) pose else null, mapId, 1.0)

    /** The first result after ORB-SLAM3 merged map [from] (tracked, keeping its id) into map [into]. */
    private fun merged(from: Int, into: Int, state: TrackState = TrackState.TRACKING, keptFromFrame: Boolean = false) =
        TrackResult(state, if (state == TrackState.TRACKING) pose else null, from, 1.0, merge = MapMerge(from, into, keptFromFrame))

    /** The gate after each of [results], fed in order to one policy. */
    private fun gates(vararg results: TrackResult): List<FusionGate> {
        val policy = TrackingPolicy()
        return results.map { policy.update(it) }
    }

    @Test
    fun waitsForTheFirstTrackedFrame() {
        assertEquals(
            listOf(FusionGate.WAITING_INIT, FusionGate.WAITING_INIT, FusionGate.WAITING_INIT, FusionGate.WAITING_INIT, FusionGate.OPEN),
            gates(
                result(TrackState.NOT_INITIALISED),
                result(TrackState.INITIALISING),
                result(TrackState.LOST),
                result(TrackState.INITIALISING),
                result(TrackState.TRACKING),
            ),
        )
    }

    @Test
    fun aNewMapBeforeTheFirstTrackedFrameKeepsWaitingAndTheMapThatTracksFirstCounts() {
        assertEquals(
            listOf(FusionGate.WAITING_INIT, FusionGate.WAITING_INIT, FusionGate.WAITING_INIT, FusionGate.OPEN, FusionGate.OPEN),
            gates(
                result(TrackState.INITIALISING, mapId = 0),
                result(TrackState.NEW_MAP, mapId = 1),
                result(TrackState.INITIALISING, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
            ),
        )
    }

    @Test
    fun lostPausesUntilTheSameMapTracksAgain() {
        assertEquals(
            listOf(FusionGate.OPEN, FusionGate.PAUSED_LOST, FusionGate.PAUSED_LOST, FusionGate.OPEN),
            gates(
                result(TrackState.TRACKING, mapId = 3),
                result(TrackState.LOST, mapId = 3),
                result(TrackState.LOST, mapId = 3),
                result(TrackState.TRACKING, mapId = 3),
            ),
        )
    }

    @Test
    fun anotherMapStaysPausedUntilTheFirstReturns() {
        assertEquals(
            listOf(
                FusionGate.OPEN,
                FusionGate.PAUSED_LOST,
                FusionGate.PAUSED_NEW_MAP,
                FusionGate.PAUSED_NEW_MAP,
                FusionGate.PAUSED_NEW_MAP,
                FusionGate.PAUSED_LOST,
                FusionGate.PAUSED_NEW_MAP,
                FusionGate.OPEN,
            ),
            gates(
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.LOST, mapId = 0),
                result(TrackState.NEW_MAP, mapId = 1),
                result(TrackState.INITIALISING, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
                result(TrackState.LOST, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
                result(TrackState.TRACKING, mapId = 0), // the original map came back
            ),
        )
    }

    @Test
    fun trackingInAnotherMapWithoutANewMapResultIsPausedToo() {
        assertEquals(
            listOf(FusionGate.OPEN, FusionGate.PAUSED_NEW_MAP, FusionGate.PAUSED_NEW_MAP, FusionGate.OPEN),
            gates(
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.TRACKING, mapId = 2),
                result(TrackState.INITIALISING, mapId = 2),
                result(TrackState.TRACKING, mapId = 0),
            ),
        )
    }

    @Test
    fun aResetOfTheFirstMapNeverOpensAgain() {
        // ORB-SLAM3 resets a map in place: same id, a new first keyframe and a new world frame. The
        // original world never comes back, so neither does fusion.
        assertEquals(
            listOf(
                FusionGate.OPEN,
                FusionGate.PAUSED_NEW_MAP,
                FusionGate.PAUSED_NEW_MAP,
                FusionGate.PAUSED_NEW_MAP,
                FusionGate.PAUSED_NEW_MAP,
                FusionGate.PAUSED_NEW_MAP,
            ),
            gates(
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.NEW_MAP, mapId = 0),
                result(TrackState.NOT_INITIALISED, mapId = 0),
                result(TrackState.INITIALISING, mapId = 0),
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.LOST, mapId = 0),
            ),
        )
    }

    @Test
    fun aFrameStillInitialisingInTheFirstMapKeepsTheGate() {
        assertEquals(
            listOf(FusionGate.OPEN, FusionGate.OPEN, FusionGate.PAUSED_LOST, FusionGate.PAUSED_LOST),
            gates(
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.INITIALISING, mapId = 0),
                result(TrackState.LOST, mapId = 0),
                result(TrackState.NOT_INITIALISED, mapId = 0),
            ),
        )
    }

    @Test
    fun theGateIsRemembered() {
        val policy = TrackingPolicy()
        assertEquals(FusionGate.WAITING_INIT, policy.gate)
        policy.update(result(TrackState.TRACKING, mapId = 4))
        assertEquals(FusionGate.OPEN, policy.gate)
        policy.update(result(TrackState.LOST, mapId = 4))
        assertEquals(FusionGate.PAUSED_LOST, policy.gate)
    }

    @Test
    fun aPolicyPausedForGoodNeverOpens() {
        val policy = TrackingPolicy(pausedForGood = true)
        assertEquals(FusionGate.PAUSED_NEW_MAP, policy.gate)
        val seen = listOf(result(TrackState.INITIALISING), result(TrackState.TRACKING), result(TrackState.LOST), result(TrackState.TRACKING))
            .map { policy.update(it) }
        assertEquals(List(4) { FusionGate.PAUSED_NEW_MAP }, seen)
        // The final fix wave's ruling: after a clock jump with something fused, not even a merge brings it back.
        assertEquals(FusionGate.PAUSED_NEW_MAP, policy.update(merged(from = 1, into = 0)))
        assertEquals(0, policy.fusionResumes)
    }

    /**
     * Camera-only: the gate, and whether the scale is being measured, after each of [results]; just before
     * result [settle].first, the reconstruction settles the scale of map [settle].second.
     */
    private fun cameraOnlyGates(scale: MapScale, settle: Pair<Int, Int>, vararg results: TrackResult): List<Pair<FusionGate, Boolean>> {
        val g = scale.restart()
        val policy = TrackingPolicy(scale = scale, generation = g)
        return results.mapIndexed { i, r ->
            if (i == settle.first) repeat(5) { scale.addSample(scale.follow(g, settle.second)!!, 2.0, FAR_ENOUGH) }
            policy.update(r) to policy.measuringScale
        }
    }

    @Test
    fun cameraOnlyWaitsForTheScaleToSettleWhileMeasuring() {
        val w = FusionGate.WAITING_INIT
        assertEquals(
            listOf(w to false, w to true, w to false, w to true, FusionGate.OPEN to false, FusionGate.PAUSED_LOST to false, FusionGate.OPEN to false),
            cameraOnlyGates(
                MapScale(newDepthScale = ::quickDepthScale), settle = 4 to 0,
                result(TrackState.NOT_INITIALISED),
                result(TrackState.TRACKING),
                result(TrackState.LOST),
                result(TrackState.TRACKING),
                result(TrackState.TRACKING),
                result(TrackState.LOST),
                result(TrackState.TRACKING),
            ),
        )
    }

    @Test
    fun cameraOnlyLostEndsMeasuringUntilTheMapIsTrackedAgain() {
        val w = FusionGate.WAITING_INIT
        assertEquals(
            listOf(w to true, w to false, w to false, w to true),
            cameraOnlyGates(
                MapScale(newDepthScale = ::quickDepthScale), settle = 99 to 0,
                result(TrackState.TRACKING),
                result(TrackState.LOST),
                result(TrackState.LOST),
                result(TrackState.TRACKING),
            ),
        )
    }

    @Test
    fun cameraOnlyANewMapBeforeAnythingFusedBecomesTheMap() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val w = FusionGate.WAITING_INIT
        assertEquals(
            listOf(w to true, w to false, w to true, FusionGate.OPEN to false),
            cameraOnlyGates(
                scale, settle = 3 to 1,
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.NEW_MAP, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
            ),
        )
        assertEquals(listOf(0, 1), scale.records.map { it.mapId })
    }

    @Test
    fun cameraOnlyOnceTheScaleSettledAnotherMapPausesForGood() {
        assertEquals(
            listOf(FusionGate.WAITING_INIT, FusionGate.OPEN, FusionGate.PAUSED_NEW_MAP, FusionGate.PAUSED_NEW_MAP),
            cameraOnlyGates(
                MapScale(newDepthScale = ::quickDepthScale), settle = 1 to 0,
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.NEW_MAP, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
            ).map { it.first },
        )
    }

    @Test
    fun cameraOnlyANewMapRightAfterTheScaleSettledIsNotTheModelsMap() {
        // The scale settled (and the kept keyframes were fused) just before the tracker started a new map.
        assertEquals(
            listOf(FusionGate.WAITING_INIT, FusionGate.PAUSED_NEW_MAP, FusionGate.PAUSED_NEW_MAP),
            cameraOnlyGates(
                MapScale(newDepthScale = ::quickDepthScale), settle = 1 to 0,
                result(TrackState.TRACKING, mapId = 0),
                result(TrackState.NEW_MAP, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
            ).map { it.first },
        )
    }

    @Test
    fun cameraOnlyAMapResetInPlaceStartsItsScaleAgain() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val g = scale.restart()
        val policy = TrackingPolicy(scale = scale, generation = g)
        policy.update(result(TrackState.TRACKING, mapId = 0))
        val before = scale.follow(g, 0)!!
        repeat(4) { scale.addSample(before, 2.0, FAR_ENOUGH) }
        // ORB-SLAM3 reset map 0: same id, a new first keyframe.
        assertEquals(FusionGate.WAITING_INIT, policy.update(result(TrackState.NEW_MAP, mapId = 0)))
        assertEquals(FusionGate.WAITING_INIT, policy.update(result(TrackState.TRACKING, mapId = 0)))
        assertFalse("the samples from before the reset don't count", scale.isCurrent(before))
        assertFalse(scale.addSample(scale.follow(g, 0)!!, 2.0, FAR_ENOUGH).releases)
        assertEquals(listOf(MapScale.MapRecord(0, 4, null), MapScale.MapRecord(0, 1, null)), scale.records)
    }

    @Test
    fun aMergeIntoTheFirstMapResumesAndASecondLossPausesAgain() {
        val policy = TrackingPolicy()
        val seen = listOf(
            result(TrackState.TRACKING, mapId = 0),
            result(TrackState.LOST, mapId = 0),
            result(TrackState.NEW_MAP, mapId = 1),
            result(TrackState.TRACKING, mapId = 1),
            result(TrackState.INITIALISING, mapId = 1), // ORB-SLAM3 is merging map 1 into map 0
            merged(from = 1, into = 0),
            result(TrackState.TRACKING, mapId = 1),
            result(TrackState.LOST, mapId = 1),
            result(TrackState.NEW_MAP, mapId = 2),
            result(TrackState.TRACKING, mapId = 2),
            merged(from = 2, into = 1),
        ).map { policy.update(it) to policy.resumedNow }
        val p = FusionGate.PAUSED_NEW_MAP
        assertEquals(
            listOf(
                FusionGate.OPEN to false, FusionGate.PAUSED_LOST to false, p to false, p to false, p to false,
                FusionGate.OPEN to true, FusionGate.OPEN to false, FusionGate.PAUSED_LOST to false, p to false, p to false,
                FusionGate.OPEN to true,
            ),
            seen,
        )
        assertEquals(2, policy.fusionResumes)
    }

    @Test
    fun aMergeIntoAnotherMapStaysPausedUntilTheMergedMapMergesIntoTheFirst() {
        val policy = TrackingPolicy()
        val seen = listOf(
            result(TrackState.TRACKING, mapId = 0),
            result(TrackState.NEW_MAP, mapId = 1),
            result(TrackState.NEW_MAP, mapId = 2),
            merged(from = 2, into = 1),
            result(TrackState.TRACKING, mapId = 2),
            merged(from = 2, into = 0, state = TrackState.LOST),
            result(TrackState.TRACKING, mapId = 2),
        ).map { policy.update(it) }
        val p = FusionGate.PAUSED_NEW_MAP
        assertEquals(listOf(FusionGate.OPEN, p, p, p, p, FusionGate.PAUSED_LOST, FusionGate.OPEN), seen)
        assertEquals("resumed once the merged map was tracked", 1, policy.fusionResumes)
    }

    @Test
    fun aMergeOfTheFirstMapIntoAnotherPausesForGood() {
        // Its world frame and units became the other map's, which the model wasn't built in.
        val policy = TrackingPolicy()
        val seen = listOf(
            result(TrackState.TRACKING, mapId = 3),
            result(TrackState.INITIALISING, mapId = 3),
            merged(from = 3, into = 1),
            result(TrackState.TRACKING, mapId = 3),
            result(TrackState.NEW_MAP, mapId = 4),
            merged(from = 4, into = 3),
        ).map { policy.update(it) }
        assertEquals(listOf(FusionGate.OPEN, FusionGate.OPEN) + List(4) { FusionGate.PAUSED_NEW_MAP }, seen)
        assertEquals(0, policy.fusionResumes)
        assertTrue("for good", policy.pausedForGood)
        assertNull(policy.firstMap)
    }

    @Test
    fun theFirstMapMergedIntoAnotherWithItsFrameKeptCarriesOn() {
        // The tracker kept its frame and units (the fix round's ruling): fusion never pauses, so nothing resumes.
        val policy = TrackingPolicy()
        val seen = listOf(
            result(TrackState.TRACKING, mapId = 3),
            result(TrackState.INITIALISING, mapId = 3),
            merged(from = 3, into = 1, keptFromFrame = true),
            result(TrackState.TRACKING, mapId = 3),
            result(TrackState.NEW_MAP, mapId = 4),
            merged(from = 4, into = 3),
        ).map { policy.update(it) }
        assertEquals(List(4) { FusionGate.OPEN } + listOf(FusionGate.PAUSED_NEW_MAP, FusionGate.OPEN), seen)
        assertEquals("only the merge back after the loss resumes", 1, policy.fusionResumes)
        assertFalse(policy.pausedForGood)
        assertEquals(4, policy.firstMap)
    }

    @Test
    fun aResetInPlaceIsAPauseForGood() {
        val policy = TrackingPolicy()
        policy.update(result(TrackState.TRACKING, mapId = 0))
        assertEquals(0, policy.firstMap)
        assertFalse(policy.pausedForGood)
        policy.update(result(TrackState.NEW_MAP, mapId = 1))
        assertFalse("a new map can still be merged back", policy.pausedForGood)
        policy.update(result(TrackState.NEW_MAP, mapId = 0))
        assertTrue(policy.pausedForGood)
    }

    @Test
    fun cameraOnlyAMergeIntoAMapThatIsntTheLockedOneDoesntOpenTheGate() {
        // The policy and the map scale disagree on which map is the model's: unscaled poses mustn't be fused.
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val g = scale.restart()
        val policy = TrackingPolicy(scale = scale, generation = g)
        policy.update(result(TrackState.TRACKING, mapId = 0))
        val token = scale.follow(g, 0)!!
        repeat(5) { scale.addSample(token, 2.5, FAR_ENOUGH) }
        policy.update(result(TrackState.TRACKING, mapId = 0))
        policy.update(result(TrackState.NEW_MAP, mapId = 1))
        scale.merged(g, 9, 0) // something else renamed the locked map meanwhile
        assertEquals(FusionGate.PAUSED_NEW_MAP, policy.update(merged(from = 1, into = 0)))
        assertTrue(policy.pausedForGood)
    }

    @Test
    fun cameraOnlyAMergeIntoTheLockedMapResumesInItsFrameWithItsScale() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val g = scale.restart()
        val policy = TrackingPolicy(scale = scale, generation = g)
        policy.update(result(TrackState.TRACKING, mapId = 0))
        val token = scale.follow(g, 0)!!
        repeat(5) { scale.addSample(token, 2.5, FAR_ENOUGH) }
        assertEquals(FusionGate.OPEN, policy.update(result(TrackState.TRACKING, mapId = 0)))
        assertEquals(FusionGate.PAUSED_NEW_MAP, policy.update(result(TrackState.NEW_MAP, mapId = 1)))
        assertNull("the new map isn't measured", scale.follow(g, 1))
        assertEquals(FusionGate.OPEN, policy.update(merged(from = 1, into = 0)))
        assertTrue(policy.resumedNow)
        // The merged map is the locked one now: the same token and scale, under the newer id.
        assertEquals(token, scale.follow(g, 1))
        assertEquals(2.5, scale.scaleFor(token)!!, 0.0)
        assertEquals(1, scale.lockedMap(g))
        assertNull(scale.follow(g, 0))
        assertEquals(listOf(MapScale.MapRecord(1, 5, 2.5)), scale.records)
        // A second loss pauses again.
        assertEquals(FusionGate.PAUSED_NEW_MAP, policy.update(result(TrackState.NEW_MAP, mapId = 2)))
        assertEquals(FusionGate.PAUSED_NEW_MAP, policy.update(result(TrackState.TRACKING, mapId = 2)))
        assertEquals(FusionGate.OPEN, policy.update(merged(from = 2, into = 1)))
        assertEquals(2, policy.fusionResumes)
    }

    @Test
    fun cameraOnlyAMergeBeforeTheScaleSettledStartsTheScaleAgain() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val w = FusionGate.WAITING_INIT
        assertEquals(
            listOf(w to true, w to false, w to true, FusionGate.OPEN to false),
            cameraOnlyGates(
                scale, settle = 3 to 1,
                result(TrackState.TRACKING, mapId = 1),
                merged(from = 1, into = 0), // map 1 changed frame and units: its samples don't count
                result(TrackState.TRACKING, mapId = 1),
                result(TrackState.TRACKING, mapId = 1),
            ),
        )
        assertEquals(listOf(1, 1), scale.records.map { it.mapId })
    }

    /** Camera-only: map 1 settled at 2.0 and is open; then it is carried over into map 0. */
    private fun carriedOver(): Triple<MapScale, TrackingPolicy, Int> {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val g = scale.restart()
        val policy = TrackingPolicy(scale = scale, generation = g)
        policy.update(result(TrackState.TRACKING, mapId = 1))
        val token = scale.follow(g, 1)!!
        repeat(5) { scale.addSample(token, 2.0, FAR_ENOUGH) }
        assertEquals(FusionGate.OPEN, policy.update(result(TrackState.TRACKING, mapId = 1)))
        assertEquals("held while the carried scale is checked", FusionGate.WAITING_INIT, policy.update(merged(from = 1, into = 0, keptFromFrame = true)))
        assertTrue("the banner says the scale is being measured", policy.measuringScale)
        assertEquals(FusionGate.WAITING_INIT, policy.update(result(TrackState.TRACKING, mapId = 1)))
        return Triple(scale, policy, token)
    }

    @Test
    fun cameraOnlyACarryOverOpensAgainOnceItsSamplesAgree() {
        val (scale, policy, token) = carriedOver()
        repeat(3) { scale.addSample(token, 2.1, FAR_ENOUGH) }
        assertEquals(FusionGate.OPEN, policy.update(result(TrackState.TRACKING, mapId = 1)))
        assertFalse(policy.measuringScale)
        assertFalse(policy.pausedForGood)
        assertEquals("it never paused", 0, policy.fusionResumes)
    }

    @Test
    fun cameraOnlyACarryOverWhoseSamplesDisagreePausesForGood() {
        val (scale, policy, token) = carriedOver()
        repeat(3) { scale.addSample(token, 1.0, FAR_ENOUGH) }
        assertEquals(FusionGate.PAUSED_NEW_MAP, policy.update(result(TrackState.TRACKING, mapId = 1)))
        assertTrue(policy.pausedForGood)
        assertFalse(policy.measuringScale)
        assertEquals(FusionGate.PAUSED_NEW_MAP, policy.update(merged(from = 2, into = 1)))
    }

    @Test
    fun cameraOnlyAnUncertainScaleWaitsUntilItIsRestored() {
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val g = scale.restart()
        val policy = TrackingPolicy(scale = scale, generation = g)
        policy.update(result(TrackState.TRACKING, mapId = 0))
        val token = scale.follow(g, 0)!!
        repeat(5) { scale.addSample(token, 2.0, FAR_ENOUGH) }
        assertEquals(FusionGate.OPEN, policy.update(result(TrackState.TRACKING, mapId = 0)))
        repeat(3) { scale.addSample(token, 5.0, FAR_ENOUGH) }
        assertEquals(FusionGate.WAITING_INIT, policy.update(result(TrackState.TRACKING, mapId = 0)))
        assertTrue("the banner says the scale is being measured", policy.measuringScale)
        assertFalse(policy.pausedForGood)
        repeat(2) { scale.addSample(token, 2.0, FAR_ENOUGH) }
        assertEquals(FusionGate.OPEN, policy.update(result(TrackState.TRACKING, mapId = 0)))
        assertFalse(policy.measuringScale)
        assertEquals("it never paused", 0, policy.fusionResumes)
    }
}
