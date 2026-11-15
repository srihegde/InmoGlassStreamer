package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class SlamResultInterpreterTest {
    private val up = Vec3(0.0, 0.0, 1.0)
    private val identity = Pose(Vec3(0.0, 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0))

    /** A camera looking along world +x, upright (its y axis, down in OpenCV axes, along world -z). */
    private val levelCamera = Quat.fromAxisAngle(up, -Math.PI / 2) * Quat.fromAxisAngle(Vec3(1.0, 0.0, 0.0), -Math.PI / 2)
    private val origin = Pose(Vec3(5.0, -3.0, 2.0), Quat.fromAxisAngle(up, 0.7) * levelCamera * Quat.fromAxisAngle(Vec3(1.0, 0.0, 0.0), 0.2))
    private val camera = Pose(Vec3(5.5, -2.0, 2.3), Quat.fromAxisAngle(up, 1.9) * levelCamera * Quat.fromAxisAngle(Vec3(1.0, 2.0, 0.5), 0.4))

    private fun frame(
        orbState: Int = SlamFrame.OK,
        tracked: Boolean = true,
        mapId: Long = 0,
        imuInitialised: Boolean = true,
        viba2Done: Boolean = true,
        originKfId: Long? = 0,
        cameraToWorld: Pose = camera,
        originToWorld: Pose = origin,
        valid: Boolean = true,
        points: FloatArray? = null,
    ) = SlamFrame(
        orbState = orbState,
        statusValid = valid,
        cameraToWorld = if (valid && tracked) cameraToWorld else null,
        mapId = mapId,
        imuInitialised = imuInitialised,
        inertialBA1Done = viba2Done,
        inertialBA2Done = viba2Done,
        originKfId = if (valid) originKfId else null,
        originToWorld = if (valid && originKfId != null) originToWorld else null,
        trackedPoints = if (valid && tracked) points else null,
    )

    /** A camera-only frame: monocular ORB-SLAM3 never initialises an IMU. */
    private fun mono(
        orbState: Int = SlamFrame.OK,
        tracked: Boolean = true,
        mapId: Long = 0,
        originKfId: Long? = 0,
        cameraToWorld: Pose = camera,
        originToWorld: Pose = origin,
        points: FloatArray? = null,
    ) = frame(orbState, tracked, mapId, imuInitialised = false, viba2Done = false, originKfId, cameraToWorld, originToWorld, points = points)

    private fun cameraOnly() = SlamResultInterpreter(TrackingMode.CAMERA)

    private fun notInitialised(mapId: Long = 0) =
        frame(orbState = SlamFrame.NOT_INITIALIZED, tracked = false, mapId = mapId, imuInitialised = false, viba2Done = false, originKfId = null)

    private fun assertVec(expected: Vec3, actual: Vec3, tolerance: Double = 1e-9) {
        assertEquals("x", expected.x, actual.x, tolerance)
        assertEquals("y", expected.y, actual.y, tolerance)
        assertEquals("z", expected.z, actual.z, tolerance)
    }

    private fun assertPose(expected: Pose, actual: Pose) {
        assertVec(expected.position, actual.position)
        assertEquals("angle between", 0.0, expected.angleDegTo(actual), 1e-6)
    }

    @Test
    fun noMapYetIsNotInitialised() {
        val r = SlamResultInterpreter().interpret(notInitialised(), trackMs = 12.5)
        assertEquals(TrackState.NOT_INITIALISED, r.state)
        assertNull(r.cameraToWorld)
        assertEquals(0, r.mapId)
        assertEquals(12.5, r.trackMs, 0.0)
    }

    @Test
    fun trackedBeforeViba2IsInitialisingWithAPose() {
        val r = SlamResultInterpreter().interpret(frame(viba2Done = false), 1.0)
        assertEquals(TrackState.INITIALISING, r.state)
        assertNotNull(r.cameraToWorld)
    }

    @Test
    fun trackedAfterViba2IsTracking() {
        val r = SlamResultInterpreter().interpret(frame(), 1.0)
        assertEquals(TrackState.TRACKING, r.state)
        assertNotNull(r.cameraToWorld)
    }

    @Test
    fun imuInitialisedIsNotEnoughForTracking() {
        // ORB-SLAM3 marks the IMU initialised before its first inertial BA has moved the map.
        val r = SlamResultInterpreter().interpret(frame(imuInitialised = true, viba2Done = false), 1.0)
        assertEquals(TrackState.INITIALISING, r.state)
    }

    @Test
    fun untrackedInAMapIsLost() {
        val interpreter = SlamResultInterpreter()
        interpreter.interpret(frame(), 1.0)
        for (orbState in listOf(SlamFrame.RECENTLY_LOST, SlamFrame.LOST)) {
            val r = interpreter.interpret(frame(orbState = orbState, tracked = false), 1.0)
            assertEquals(TrackState.LOST, r.state)
            assertNull(r.cameraToWorld)
            assertEquals(0, r.mapId)
        }
    }

    @Test
    fun frameThatNeverReachedTheMapIsLost() {
        // ORB-SLAM3 keeps its last state (OK) when it returns early, for example to reset the map.
        val interpreter = SlamResultInterpreter()
        interpreter.interpret(frame(mapId = 3), 1.0)
        val r = interpreter.interpret(frame(orbState = SlamFrame.OK, valid = false), 1.0)
        assertEquals(TrackState.LOST, r.state)
        assertNull(r.cameraToWorld)
        assertEquals("the last map seen", 3, r.mapId)
    }

    @Test
    fun newMapIdIsNewMapOnceThenInitialisingUntilItsViba2() {
        val interpreter = SlamResultInterpreter()
        interpreter.interpret(frame(), 1.0)
        val switched = interpreter.interpret(notInitialised(mapId = 1), 1.0)
        assertEquals(TrackState.NEW_MAP, switched.state)
        assertEquals(1, switched.mapId)
        assertEquals(TrackState.NOT_INITIALISED, interpreter.interpret(notInitialised(mapId = 1), 1.0).state)
        assertEquals(TrackState.INITIALISING, interpreter.interpret(frame(mapId = 1, originKfId = 40, viba2Done = false), 1.0).state)
        val settled = interpreter.interpret(frame(mapId = 1, originKfId = 40), 1.0)
        assertEquals(TrackState.TRACKING, settled.state)
        assertEquals(1, settled.mapId)
    }

    @Test
    fun resetOfTheSameMapIsNewMapOnce() {
        val interpreter = SlamResultInterpreter()
        interpreter.interpret(frame(originKfId = 0), 1.0)
        // A reset empties the map but keeps its id.
        assertEquals(TrackState.NEW_MAP, interpreter.interpret(notInitialised(mapId = 0), 1.0).state)
        assertEquals(TrackState.NOT_INITIALISED, interpreter.interpret(notInitialised(mapId = 0), 1.0).state)
        assertEquals(TrackState.INITIALISING, interpreter.interpret(frame(originKfId = 57, viba2Done = false), 1.0).state)
    }

    @Test
    fun aDifferentFirstKeyframeInTheSameMapIsNewMap() {
        val interpreter = SlamResultInterpreter()
        interpreter.interpret(frame(originKfId = 0), 1.0)
        val r = interpreter.interpret(frame(originKfId = 57, viba2Done = false), 1.0)
        assertEquals(TrackState.NEW_MAP, r.state)
        assertNotNull("tracked in the new map", r.cameraToWorld)
        assertEquals(TrackState.INITIALISING, interpreter.interpret(frame(originKfId = 57, viba2Done = false), 1.0).state)
    }

    @Test
    fun returningToAMapSeenBeforeIsNotNewMap() {
        val interpreter = SlamResultInterpreter()
        interpreter.interpret(frame(mapId = 0, originKfId = 0), 1.0)
        interpreter.interpret(frame(mapId = 1, originKfId = 40, viba2Done = false), 1.0)
        val back = interpreter.interpret(frame(mapId = 0, originKfId = 0), 1.0)
        assertEquals(TrackState.TRACKING, back.state)
        assertEquals(0, back.mapId)
    }

    @Test
    fun forgetStartsOver() {
        val interpreter = SlamResultInterpreter()
        interpreter.interpret(frame(mapId = 0), 1.0)
        interpreter.forget()
        // After a reset ORB-SLAM3's next map has a new id; it is the first one, not a new one.
        assertEquals(TrackState.NOT_INITIALISED, interpreter.interpret(notInitialised(mapId = 1), 1.0).state)
        assertEquals(Vec3(0.0, -1.0, 0.0), interpreter.worldUp)
    }

    @Test
    fun withTheFirstKeyframeAtTheOriginPosesAreUnchanged() {
        val r = SlamResultInterpreter().interpret(frame(originToWorld = identity, imuInitialised = false, viba2Done = false), 1.0)
        assertPose(camera, r.cameraToWorld!!)
    }

    @Test
    fun reanchoringCancelsAMoveOfTheWholeMapInTranslationAndYaw() {
        // VIBA's gauge drift: the map, its first keyframe included, turns about the vertical and shifts.
        val drift = Pose(Vec3(40.0, -151.0, 0.3), Quat.fromAxisAngle(up, 2.4))
        fun moved(p: Pose) = Pose(drift.transform(p.position), drift.rotation * p.rotation)

        val before = SlamResultInterpreter().interpret(frame(), 1.0).cameraToWorld!!
        val after = SlamResultInterpreter().interpret(frame(cameraToWorld = moved(camera), originToWorld = moved(origin)), 1.0).cameraToWorld!!
        assertPose(before, after)
    }

    @Test
    fun reanchoringPutsTheFirstKeyframeAtTheOriginFacingAlongY() {
        val r = SlamResultInterpreter().interpret(frame(cameraToWorld = origin), 1.0).cameraToWorld!!
        assertVec(Vec3(0.0, 0.0, 0.0), r.position)
        // Its viewing direction, flattened, is along +y and its right along +x: x right, y ahead, z up.
        val forward = r.rotation.rotate(Vec3(0.0, 0.0, 1.0))
        assertEquals(0.0, forward.x, 1e-9)
        assertEquals(true, forward.y > 0.0)
    }

    @Test
    fun reanchoringKeepsGravity() {
        // Only a turn about the vertical is removed, so the camera's tilt against up is unchanged.
        val r = SlamResultInterpreter().interpret(frame(), 1.0).cameraToWorld!!
        assertVec(camera.rotation.conjugate().rotate(up), r.rotation.conjugate().rotate(up))
    }

    @Test
    fun reanchoringWorksLookingStraightDown() {
        // The viewing direction has no heading here; the camera's right still does.
        val down = Pose(Vec3(1.0, 2.0, 1.5), Quat.fromAxisAngle(up, 0.3) * Quat.fromAxisAngle(Vec3(1.0, 0.0, 0.0), Math.PI))
        val drift = Pose(Vec3(-2.0, 7.0, 0.0), Quat.fromAxisAngle(up, -1.1))
        fun moved(p: Pose) = Pose(drift.transform(p.position), drift.rotation * p.rotation)
        val before = SlamResultInterpreter().interpret(frame(originToWorld = down), 1.0).cameraToWorld!!
        val after = SlamResultInterpreter().interpret(frame(cameraToWorld = moved(camera), originToWorld = moved(down)), 1.0).cameraToWorld!!
        assertPose(before, after)
    }

    @Test
    fun worldUpIsZOnceTheImuIsInitialised() {
        val interpreter = SlamResultInterpreter()
        // Before, the world is the first camera's frame, and up is roughly its -y.
        assertEquals(Vec3(0.0, -1.0, 0.0), interpreter.worldUp)
        interpreter.interpret(frame(imuInitialised = false, viba2Done = false), 1.0)
        assertEquals(Vec3(0.0, -1.0, 0.0), interpreter.worldUp)
        interpreter.interpret(frame(imuInitialised = true, viba2Done = false), 1.0)
        assertEquals(up, interpreter.worldUp)
    }

    @Test
    fun fromNativeReadsTheLayoutSlamJniWrites() {
        val out = DoubleArray(SlamFrame.SIZE)
        out[0] = SlamFrame.OK.toDouble()
        out[1] = 1.0 // status valid
        out[2] = 1.0 // frame tracked
        out[3] = 2.0 // map id
        out[4] = 1.0 // IMU initialised
        out[5] = 1.0 // VIBA 1 done
        out[6] = 0.0 // VIBA 2 done
        out[7] = 1.0 // has a first keyframe
        out[8] = 17.0 // its id
        doubleArrayOf(1.0, 2.0, 3.0, 0.5, 0.5, 0.5, 0.5).copyInto(out, 9)
        doubleArrayOf(-1.0, 0.0, 4.0, 1.0, 0.0, 0.0, 0.0).copyInto(out, 16)

        val f = SlamFrame.fromNative(out)
        assertEquals(SlamFrame.OK, f.orbState)
        assertEquals(true, f.statusValid)
        assertEquals(2L, f.mapId)
        assertEquals(true, f.imuInitialised)
        assertEquals(true, f.inertialBA1Done)
        assertEquals(false, f.inertialBA2Done)
        assertEquals(17L, f.originKfId)
        assertEquals(Pose(Vec3(1.0, 2.0, 3.0), Quat(0.5, 0.5, 0.5, 0.5)), f.cameraToWorld)
        assertEquals(Pose(Vec3(-1.0, 0.0, 4.0), Quat(1.0, 0.0, 0.0, 0.0)), f.originToWorld)
    }

    @Test
    fun fromNativeDropsWhatAnUntrackedFrameDoesNotHave() {
        val out = DoubleArray(SlamFrame.SIZE)
        out[0] = SlamFrame.NOT_INITIALIZED.toDouble()
        out[1] = 1.0
        out[3] = 0.0
        out[12] = 1.0 // a stale quaternion must not become a pose
        val f = SlamFrame.fromNative(out)
        assertNull(f.cameraToWorld)
        assertNull(f.originKfId)
        assertNull(f.originToWorld)
    }

    @Test
    fun cameraOnlyTrackedFrameIsTrackingWithoutAnyInertialStage() {
        val r = cameraOnly().interpret(mono(), 1.0)
        assertEquals(TrackState.TRACKING, r.state)
        assertNotNull(r.cameraToWorld)
    }

    @Test
    fun cameraOnlyKeepsTheNotInitialisedLostAndNewMapRules() {
        val interpreter = cameraOnly()
        assertEquals(TrackState.NOT_INITIALISED, interpreter.interpret(notInitialised(), 1.0).state)
        assertEquals(TrackState.TRACKING, interpreter.interpret(mono(), 1.0).state)
        assertEquals(TrackState.LOST, interpreter.interpret(mono(orbState = SlamFrame.RECENTLY_LOST, tracked = false), 1.0).state)
        val switched = interpreter.interpret(mono(mapId = 1, originKfId = 30), 1.0)
        assertEquals(TrackState.NEW_MAP, switched.state)
        assertEquals(1, switched.mapId)
        assertEquals(TrackState.TRACKING, interpreter.interpret(mono(mapId = 1, originKfId = 30), 1.0).state)
        assertEquals(TrackState.NEW_MAP, interpreter.interpret(mono(mapId = 1, originKfId = 31), 1.0).state)
    }

    @Test
    fun cameraOnlyReanchoringPutsTheFirstKeyframesCameraFrameAtTheOrigin() {
        val r = cameraOnly().interpret(mono(cameraToWorld = origin), 1.0).cameraToWorld!!
        assertPose(identity, r)
    }

    @Test
    fun cameraOnlyReanchoringCancelsAnyRigidMoveOfTheWholeMap() {
        // No gravity: bundle adjustment may turn the map about any axis, first keyframe included.
        val drift = Pose(Vec3(3.0, -1.0, 8.0), Quat.fromAxisAngle(Vec3(0.3, 1.0, -0.6).normalized(), 1.3))
        fun moved(p: Pose) = Pose(drift.transform(p.position), drift.rotation * p.rotation)
        val before = cameraOnly().interpret(mono(), 1.0).cameraToWorld!!
        val after = cameraOnly().interpret(mono(cameraToWorld = moved(camera), originToWorld = moved(origin)), 1.0).cameraToWorld!!
        assertPose(before, after)
        // The camera relative to the first keyframe.
        assertPose(Pose(origin.inverseTransform(camera.position), (origin.rotation.conjugate() * camera.rotation).normalized()), before)
    }

    @Test
    fun cameraOnlyWorldUpIsTheFirstCamerasUp() {
        val interpreter = cameraOnly()
        interpreter.interpret(mono(), 1.0)
        assertEquals(Vec3(0.0, -1.0, 0.0), interpreter.worldUp)
    }

    @Test
    fun trackedPointsComeWithATrackedFrameOnly() {
        val points = floatArrayOf(320f, 240f, 1.5f, 10f, 20f, 0.8f)
        val interpreter = cameraOnly()
        assertEquals(points.toList(), interpreter.interpret(mono(points = points), 1.0).trackedPoints!!.toList())
        assertNull(interpreter.interpret(mono(orbState = SlamFrame.LOST, tracked = false, points = points), 1.0).trackedPoints)
        assertNull("not with a new map's first frame", interpreter.interpret(mono(mapId = 2, points = points), 1.0).trackedPoints)
    }

    /** [f] during or after a merge: [count] merges started, the latest of map [from] into map [into]. */
    /**
     * [f] during or after a merge: [count] merges started, the latest of map [from] into map [into], with that
     * merge's [scale] and the two maps' first keyframes' current poses. With the IMU the from map's first
     * keyframe is the merged map's own, so it defaults to [f]'s.
     */
    private fun merging(
        f: SlamFrame,
        count: Int,
        finished: Boolean,
        from: Long,
        into: Long,
        intoOrigin: Pose?,
        fromOrigin: Pose? = f.originToWorld,
        scale: Double = 1.0,
    ) = SlamFrame(
        f.orbState, f.statusValid, f.cameraToWorld, f.mapId, f.imuInitialised, f.inertialBA1Done, f.inertialBA2Done,
        f.originKfId, f.originToWorld, f.trackedPoints,
        mergeCount = count, mergeFinished = finished, mergeFromId = from, mergeIntoId = into, mergeIntoOriginToWorld = intoOrigin,
        mergeScale = scale, mergeFromOriginToWorld = fromOrigin,
    )

    /** A similarity of the world: points scaled by [scale], turned by [turn], then moved by [shift]. */
    private class Similarity(val scale: Double, val turn: Quat, val shift: Vec3) {
        fun of(p: Pose) = Pose(turn.rotate(p.position) * scale + shift, (turn * p.rotation).normalized())
    }

    @Test
    fun fromNativeReadsTheMergeFields() {
        val out = DoubleArray(SlamFrame.SIZE)
        out[0] = SlamFrame.OK.toDouble()
        out[1] = 1.0
        out[23] = 3.0 // merges started
        out[24] = 1.0 // the latest finished
        out[25] = 5.0 // from
        out[26] = 2.0 // into
        out[27] = 1.0 // the into map's first keyframe is in the active map
        out[28] = 40.0 // its id
        doubleArrayOf(1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0).copyInto(out, 29)
        out[36] = 0.5 // the merge's scale
        out[37] = 1.0 // the from map's first keyframe is reported
        out[38] = 12.0 // its id
        doubleArrayOf(-4.0, 5.0, 6.0, 0.0, 1.0, 0.0, 0.0).copyInto(out, 39)
        val f = SlamFrame.fromNative(out)
        assertEquals(0.5, f.mergeScale, 0.0)
        assertEquals(Pose(Vec3(-4.0, 5.0, 6.0), Quat(0.0, 1.0, 0.0, 0.0)), f.mergeFromOriginToWorld)
        assertEquals(3, f.mergeCount)
        assertEquals(true, f.mergeFinished)
        assertEquals(5L, f.mergeFromId)
        assertEquals(2L, f.mergeIntoId)
        assertEquals(Pose(Vec3(1.0, 2.0, 3.0), Quat(1.0, 0.0, 0.0, 0.0)), f.mergeIntoOriginToWorld)
        out[27] = 0.0
        out[37] = 0.0
        assertNull(SlamFrame.fromNative(out).mergeIntoOriginToWorld)
        assertNull(SlamFrame.fromNative(out).mergeFromOriginToWorld)
        out[36] = 0.0
        assertEquals("no scale means none", 1.0, SlamFrame.fromNative(out).mergeScale, 0.0)
        out[1] = 0.0
        assertEquals("an invalid status has no merge", 0, SlamFrame.fromNative(out).mergeCount)
    }

    @Test
    fun cameraOnlyMergeIsReportedOnceFinishedAndPosesCarryOnTheEarlierMaps() {
        // As upstream's MergeLocal does it: map 1 keeps its id but becomes map 0's object, first keyframe and all.
        val interpreter = cameraOnly()
        val inMap0 = interpreter.interpret(mono(), 1.0)
        assertEquals(TrackState.NEW_MAP, interpreter.interpret(mono(mapId = 1, originKfId = 111, originToWorld = camera), 1.0).state)
        assertEquals(TrackState.TRACKING, interpreter.interpret(mono(mapId = 1, originKfId = 111, originToWorld = camera), 1.0).state)

        val started = interpreter.interpret(merging(mono(mapId = 1, originKfId = 0), 1, false, from = 1, into = 0, intoOrigin = origin), 1.0)
        assertEquals("the map is being moved: not a reset, not fused", TrackState.INITIALISING, started.state)
        assertNull(started.merge)
        assertNull(started.trackedPoints)

        val finished = interpreter.interpret(merging(mono(mapId = 1, originKfId = 0, points = floatArrayOf(1f, 2f, 3f)), 1, true, 1, 0, origin), 1.0)
        assertEquals(TrackState.TRACKING, finished.state)
        assertEquals(MapMerge(fromMapId = 1, intoMapId = 0), finished.merge)
        assertEquals(1, finished.mapId)
        assertPose(inMap0.cameraToWorld!!, finished.cameraToWorld!!)

        val after = interpreter.interpret(merging(mono(mapId = 1, originKfId = 0), 1, true, 1, 0, origin), 1.0)
        assertEquals(TrackState.TRACKING, after.state)
        assertNull("reported once", after.merge)
        assertEquals("a reset after the merge still is one", TrackState.NEW_MAP, interpreter.interpret(merging(mono(mapId = 1, originKfId = 300), 1, true, 1, 0, null), 1.0).state)
    }

    @Test
    fun aMergeThatStartsAndFinishesBetweenTwoFramesIsReported() {
        val interpreter = cameraOnly()
        interpreter.interpret(mono(), 1.0)
        interpreter.interpret(mono(mapId = 4, originKfId = 50), 1.0)
        val r = interpreter.interpret(merging(mono(mapId = 4, originKfId = 0), 2, true, from = 4, into = 0, intoOrigin = origin), 1.0)
        assertEquals(TrackState.TRACKING, r.state)
        assertEquals(MapMerge(4, 0), r.merge)
    }

    @Test
    fun inertialMergeAnchorsWhereTheEarlierMapWasAnchored() {
        // As upstream's MergeLocal2 does it: map 1 keeps its object and first keyframe, moved into map 0's world,
        // and takes map 0's keyframes, whose first one is followed from then on.
        val interpreter = SlamResultInterpreter()
        val before = interpreter.interpret(frame(), 1.0).cameraToWorld!!
        val newOrigin = Pose(Vec3(9.0, 1.0, 2.0), Quat.fromAxisAngle(up, 2.2) * levelCamera)
        assertEquals(TrackState.NEW_MAP, interpreter.interpret(frame(mapId = 1, originKfId = 70, originToWorld = newOrigin), 1.0).state)
        val r = interpreter.interpret(merging(frame(mapId = 1, originKfId = 70, originToWorld = newOrigin), 1, true, 1, 0, origin), 1.0)
        assertEquals(TrackState.TRACKING, r.state)
        assertEquals(MapMerge(1, 0), r.merge)
        assertPose(before, r.cameraToWorld!!)

        // A later move of the whole map about the vertical is still cancelled, though map 0's first keyframe isn't reported now.
        val drift = Pose(Vec3(0.4, -2.0, 0.0), Quat.fromAxisAngle(up, 0.9))
        fun moved(p: Pose) = Pose(drift.transform(p.position), drift.rotation * p.rotation)
        val later = interpreter.interpret(frame(mapId = 1, originKfId = 70, cameraToWorld = moved(camera), originToWorld = moved(newOrigin)), 1.0)
        assertPose(before, later.cameraToWorld!!)

        // Merged again (map 2 into map 1): the anchor goes on through map 1's.
        val third = Pose(Vec3(-4.0, 3.0, 2.0), Quat.fromAxisAngle(up, -1.0) * levelCamera)
        interpreter.interpret(frame(mapId = 2, originKfId = 90, originToWorld = third), 1.0)
        val again = interpreter.interpret(merging(frame(mapId = 2, originKfId = 90, originToWorld = third), 2, true, 2, 1, newOrigin), 1.0)
        assertEquals(MapMerge(2, 1), again.merge)
        assertPose(before, again.cameraToWorld!!)
    }

    @Test
    fun inertialMergeThatCantBeAnchoredIsANewMap() {
        val interpreter = SlamResultInterpreter()
        interpreter.interpret(frame(), 1.0)
        interpreter.interpret(frame(mapId = 1, originKfId = 70), 1.0)
        val r = interpreter.interpret(merging(frame(mapId = 1, originKfId = 70), 1, true, 1, 0, intoOrigin = null), 1.0)
        assertEquals(TrackState.NEW_MAP, r.state)
        assertNull(r.merge)
    }

    @Test
    fun fromNativeKeepsTrackedPointsOnlyForATrackedFrame() {
        val out = DoubleArray(SlamFrame.SIZE)
        out[0] = SlamFrame.OK.toDouble()
        out[1] = 1.0
        out[2] = 1.0
        out[15] = 1.0 // the camera's quaternion w
        val points = floatArrayOf(1f, 2f, 3f)
        assertEquals(points.toList(), SlamFrame.fromNative(out, points).trackedPoints!!.toList())
        out[2] = 0.0
        assertNull(SlamFrame.fromNative(out, points).trackedPoints)
    }

    @Test
    fun theOutputLayoutIsAsLongAsSlamJniWritesIt() {
        // slam_jni.cpp fills kOutSize doubles into an array of SlamFrame.SIZE: they must agree.
        val jni = java.io.File("src/main/cpp/slam/slam_jni.cpp").readText()
        val size = Regex("""constexpr int kOutSize = (\d+);""").find(jni)!!.groupValues[1].toInt()
        assertEquals(size, SlamFrame.SIZE)
        val last = Regex("""constexpr int kOutMergeFromOriginPose = (\d+);""").find(jni)!!.groupValues[1].toInt()
        assertEquals("the last pose ends the array", SlamFrame.SIZE, last + 7)
    }

    @Test
    fun cameraOnlyKeptMapMergedIntoAnOlderOneCarriesOnInItsOwnFrameAndUnits() {
        // Map 1, the kept one, is merged into the older map 0 (MergeLocal): the merged map is map 0's object, in
        // its world and units, and map 1's keyframes moved there by a Sim3 that halves its distances.
        val interpreter = cameraOnly()
        val olderOrigin = Pose(Vec3(-3.0, 0.5, 1.0), Quat.fromAxisAngle(Vec3(0.2, 1.0, 0.1).normalized(), 0.8))
        interpreter.interpret(mono(mapId = 0, originKfId = 0, originToWorld = olderOrigin), 1.0)
        interpreter.interpret(mono(mapId = 1, originKfId = 50), 1.0)
        interpreter.keepFrameOf(1)
        val camera2 = Pose(Vec3(6.5, -1.0, 2.0), Quat.fromAxisAngle(up, 0.3) * camera.rotation)
        val before = interpreter.interpret(mono(mapId = 1, originKfId = 50), 1.0).cameraToWorld!!
        val before2 = interpreter.interpret(mono(mapId = 1, originKfId = 50, cameraToWorld = camera2), 1.0).cameraToWorld!!

        val sim = Similarity(0.5, Quat.fromAxisAngle(Vec3(1.0, -0.3, 0.4).normalized(), 2.1), Vec3(10.0, -2.0, 4.0))
        fun merged(cam: Pose, finished: Boolean, points: FloatArray? = null) = merging(
            mono(mapId = 1, originKfId = 0, cameraToWorld = sim.of(cam), originToWorld = olderOrigin, points = points),
            1, finished, from = 1, into = 0, intoOrigin = olderOrigin, fromOrigin = sim.of(origin), scale = 0.5,
        )
        assertEquals(TrackState.INITIALISING, interpreter.interpret(merged(camera, false), 1.0).state)
        val r = interpreter.interpret(merged(camera, true, floatArrayOf(10f, 20f, 1.5f)), 1.0)
        assertEquals(TrackState.TRACKING, r.state)
        assertEquals(MapMerge(1, 0, keptFromFrame = true), r.merge)
        assertPose(before, r.cameraToWorld!!)
        assertEquals("depths back in map 1's units", listOf(10f, 20f, 3f), r.trackedPoints!!.toList())
        assertPose(before2, interpreter.interpret(merged(camera2, true), 1.0).cameraToWorld!!)

        // A later merge of a newer map into it carries on that frame and those units.
        val third = Pose(Vec3(1.0, 1.0, 1.0), Quat(1.0, 0.0, 0.0, 0.0))
        interpreter.interpret(mono(mapId = 2, originKfId = 90, originToWorld = third), 1.0)
        val again = merging(
            mono(mapId = 2, originKfId = 0, cameraToWorld = sim.of(camera2), originToWorld = olderOrigin),
            2, true, from = 2, into = 1, intoOrigin = olderOrigin, fromOrigin = third, scale = 0.7,
        )
        val r2 = interpreter.interpret(again, 1.0)
        assertEquals(MapMerge(2, 1), r2.merge)
        assertPose(before2, r2.cameraToWorld!!)
    }

    @Test
    fun withoutAKeptFrameAMapMergedIntoAnOlderOneGoesOnInTheOlderMapsFrame() {
        val interpreter = cameraOnly()
        val olderOrigin = Pose(Vec3(-3.0, 0.5, 1.0), Quat(1.0, 0.0, 0.0, 0.0))
        interpreter.interpret(mono(mapId = 0, originKfId = 0, originToWorld = olderOrigin), 1.0)
        interpreter.interpret(mono(mapId = 1, originKfId = 50), 1.0)
        val r = interpreter.interpret(
            merging(mono(mapId = 1, originKfId = 0, originToWorld = olderOrigin), 1, true, 1, 0, olderOrigin, origin, scale = 0.5), 1.0,
        )
        assertEquals(MapMerge(1, 0, keptFromFrame = false), r.merge)
        assertPose(Pose(olderOrigin.inverseTransform(camera.position), (olderOrigin.rotation.conjugate() * camera.rotation).normalized()), r.cameraToWorld!!)
    }

    @Test
    fun inertialMergeFollowsTheEarlierFirstKeyframeThroughALaterRescaling() {
        val interpreter = SlamResultInterpreter()
        val before = interpreter.interpret(frame(), 1.0).cameraToWorld!!
        val newOrigin = Pose(Vec3(9.0, 1.0, 2.0), Quat.fromAxisAngle(up, 2.2) * levelCamera)
        interpreter.interpret(frame(mapId = 1, originKfId = 70, originToWorld = newOrigin), 1.0)
        val r = interpreter.interpret(merging(frame(mapId = 1, originKfId = 70, originToWorld = newOrigin), 1, true, 1, 0, origin), 1.0)
        assertPose(before, r.cameraToWorld!!)
        // Local mapping's scale refinement turns the whole map about the vertical and scales it by 1.3.
        val refined = Similarity(1.3, Quat.fromAxisAngle(up, 0.4), Vec3(0.5, 0.0, -1.0))
        val after = interpreter.interpret(
            merging(frame(mapId = 1, originKfId = 70, cameraToWorld = refined.of(camera), originToWorld = refined.of(newOrigin)), 1, true, 1, 0, refined.of(origin)),
            1.0,
        ).cameraToWorld!!
        assertPose(Pose(before.position * 1.3, before.rotation), after)
    }

    @Test
    fun inertialMergeFinishedWhileAnotherMapIsTrackedIsStillAnchored() {
        val interpreter = SlamResultInterpreter()
        val before = interpreter.interpret(frame(), 1.0).cameraToWorld!!
        val o1 = Pose(Vec3(9.0, 1.0, 2.0), Quat.fromAxisAngle(up, 2.2) * levelCamera)
        val o2 = Pose(Vec3(-2.0, 4.0, 2.0), Quat.fromAxisAngle(up, -0.6) * levelCamera)
        interpreter.interpret(frame(mapId = 1, originKfId = 70, originToWorld = o1), 1.0)
        interpreter.interpret(merging(frame(mapId = 1, originKfId = 70, originToWorld = o1), 1, false, 1, 0, origin), 1.0)
        // Lost: map 2 starts before the merge of map 1 into map 0 is seen finished; its keyframes are still read.
        interpreter.interpret(merging(frame(mapId = 2, originKfId = 90, originToWorld = o2), 1, false, 1, 0, origin, fromOrigin = o1), 1.0)
        val seen = interpreter.interpret(merging(frame(mapId = 2, originKfId = 90, originToWorld = o2), 1, true, 1, 0, origin, fromOrigin = o1), 1.0)
        assertEquals(MapMerge(1, 0), seen.merge)
        // Map 2 is merged into map 1 later: the poses carry on map 0's.
        val r = interpreter.interpret(merging(frame(mapId = 2, originKfId = 90, originToWorld = o2), 2, true, 2, 1, o1, fromOrigin = o2), 1.0)
        assertEquals(MapMerge(2, 1), r.merge)
        assertPose(before, r.cameraToWorld!!)
    }

    @Test
    fun cameraOnlyTwoCarryOversInARowKeepTheAnchorWhereItWas() {
        // The kept map 2 is merged into map 1 (its distances × 0.5), then the merged map into map 0 (× 0.7).
        val interpreter = cameraOnly()
        val o0 = Pose(Vec3(-3.0, 0.5, 1.0), Quat.fromAxisAngle(Vec3(0.2, 1.0, 0.1).normalized(), 0.8))
        val o1 = Pose(Vec3(4.0, -2.0, 0.0), Quat.fromAxisAngle(Vec3(1.0, 0.0, 0.3).normalized(), -1.2))
        interpreter.interpret(mono(mapId = 0, originKfId = 0, originToWorld = o0), 1.0)
        interpreter.interpret(mono(mapId = 1, originKfId = 60, originToWorld = o1), 1.0)
        interpreter.interpret(mono(mapId = 2, originKfId = 90), 1.0)
        interpreter.keepFrameOf(2)
        val before = interpreter.interpret(mono(mapId = 2, originKfId = 90), 1.0).cameraToWorld!!

        val s1 = Similarity(0.5, Quat.fromAxisAngle(Vec3(1.0, -0.3, 0.4).normalized(), 2.1), Vec3(10.0, -2.0, 4.0))
        val first = interpreter.interpret(
            merging(mono(mapId = 2, originKfId = 60, cameraToWorld = s1.of(camera), originToWorld = o1), 1, true, 2, 1, o1, s1.of(origin), 0.5), 1.0,
        )
        assertEquals(MapMerge(2, 1, keptFromFrame = true), first.merge)
        assertPose(before, first.cameraToWorld!!)

        // Now the whole merged map (map 1's world, with map 2's keyframes in it) goes into map 0's world.
        val s2 = Similarity(0.7, Quat.fromAxisAngle(Vec3(0.3, 0.9, -0.2).normalized(), -0.9), Vec3(-1.0, 3.0, 2.5))
        val second = interpreter.interpret(
            merging(mono(mapId = 2, originKfId = 0, cameraToWorld = s2.of(s1.of(camera)), originToWorld = o0), 2, true, 2, 0, o0, s2.of(o1), 0.7), 1.0,
        )
        assertEquals(MapMerge(2, 0, keptFromFrame = true), second.merge)
        assertPose(before, second.cameraToWorld!!)
    }

    @Test
    fun inertialChainedMergeFollowsALaterRescalingToo() {
        val interpreter = SlamResultInterpreter()
        val before = interpreter.interpret(frame(), 1.0).cameraToWorld!!
        val o1 = Pose(Vec3(9.0, 1.0, 2.0), Quat.fromAxisAngle(up, 2.2) * levelCamera)
        val o2 = Pose(Vec3(-2.0, 4.0, 2.0), Quat.fromAxisAngle(up, -0.6) * levelCamera)
        interpreter.interpret(frame(mapId = 1, originKfId = 70, originToWorld = o1), 1.0)
        interpreter.interpret(merging(frame(mapId = 1, originKfId = 70, originToWorld = o1), 1, true, 1, 0, origin), 1.0)
        interpreter.interpret(frame(mapId = 2, originKfId = 90, originToWorld = o2), 1.0)
        val chained = interpreter.interpret(merging(frame(mapId = 2, originKfId = 90, originToWorld = o2), 2, true, 2, 1, o1), 1.0)
        assertPose(before, chained.cameraToWorld!!)
        // Scale refinement: the whole map turned about the vertical and scaled by 1.3; map 0's first keyframe is
        // no longer reported, so its offset from map 1's is scaled by how much map 1's moved from map 2's.
        val refined = Similarity(1.3, Quat.fromAxisAngle(up, 0.4), Vec3(0.5, 0.0, -1.0))
        val after = interpreter.interpret(
            merging(frame(mapId = 2, originKfId = 90, cameraToWorld = refined.of(camera), originToWorld = refined.of(o2)), 2, true, 2, 1, refined.of(o1)),
            1.0,
        ).cameraToWorld!!
        assertPose(Pose(before.position * 1.3, before.rotation), after)
    }
}
