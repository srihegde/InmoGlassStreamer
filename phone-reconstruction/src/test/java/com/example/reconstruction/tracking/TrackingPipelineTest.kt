package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.link.ImuMeasurement
import com.example.reconstruction.link.ImuSync
import com.example.reconstruction.pose.PoseBuffer
import com.example.reconstruction.pose.PoseLookup
import com.example.reconstruction.video.DecodedFrame
import com.example.streamcore.I420Frame
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Collections
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Semaphore
import java.util.concurrent.TimeUnit
import kotlin.math.roundToLong

class TrackingPipelineTest {
    /** What the tracker was given for one frame. */
    private class Call(val index: Int, val tSec: Double, val gray: ByteArray, val width: Int, val height: Int, val imu: List<ImuMeasurement>)

    /**
     * A tracker whose answer for each frame comes from [script], by frame index (the frame's time says
     * which it is, so dropped frames don't shift the script). The pose of frame i is at x = i. While
     * [hold] is set, tracking frame [holdIndex] waits for it.
     */
    private inner class ScriptedTracker(private val script: (index: Int) -> Pair<TrackState, Int>) : Tracker {
        val calls: MutableList<Call> = Collections.synchronizedList(mutableListOf())
        val entered = Semaphore(0)
        @Volatile var hold: CountDownLatch? = null
        @Volatile var holdIndex = 0
        @Volatile var failIndex = -1
        @Volatile var closed = false

        override fun track(gray: ByteArray, width: Int, height: Int, tSec: Double, imu: List<ImuMeasurement>): TrackResult {
            val index = indexAt(tSec)
            calls += Call(index, tSec, gray.copyOf(), width, height, imu.toList())
            entered.release()
            if (index == holdIndex) hold?.let { assertTrue("the test never released the tracker", it.await(5, TimeUnit.SECONDS)) }
            if (index == failIndex) throw IllegalStateException("simulated tracking failure")
            val (state, mapId) = script(index)
            val pose = if (state == TrackState.TRACKING || state == TrackState.INITIALISING) poseOf(index) else null
            return TrackResult(state, pose, mapId, 30.0, if (state == TrackState.TRACKING) points else null)
        }

        /** The tracked points every TRACKING frame comes with (a camera-only tracker's). */
        @Volatile var points: FloatArray? = null

        override fun reset() = throw AssertionError("The pipeline must never reset the tracker")

        override val worldUp = Vec3(0.0, 0.0, 1.0)

        override fun close() {
            closed = true
        }

        val indices: List<Int> get() = synchronized(calls) { calls.map { it.index } }
    }

    private val ms = 1_000_000L
    private var nowNs = 0L
    private var imuSentToMs = 0L
    private val results: MutableList<Pair<Long, TrackResult>> = Collections.synchronizedList(mutableListOf())
    private val gates: MutableList<FusionGate> = Collections.synchronizedList(mutableListOf())
    private val delivered = Semaphore(0)

    /** Exact-time lookups only, so a test sees which frames' poses went in. */
    private val poses = PoseBuffer(maxGapUs = 1)
    private val pipelines = mutableListOf<TrackingPipeline>()

    @After
    fun closePipelines() = pipelines.forEach(TrackingPipeline::close)

    /** Frame i is at 100 + 50 i ms (20 Hz). */
    private fun frameMs(i: Int) = 100L + 50L * i

    private fun ptsUs(i: Int) = frameMs(i) * 1_000

    private fun indexAt(tSec: Double) = (((tSec * 1_000).roundToLong() - 100) / 50).toInt()

    private fun poseOf(i: Int) = Pose(Vec3(i.toDouble(), 0.5, -0.25), Quat(1.0, 0.0, 0.0, 0.0))

    private fun pipeline(
        tracker: Tracker,
        imuSync: ImuSync = ImuSync(),
        streamFps: () -> Int? = { null },
        pausedForGood: Boolean = false,
        scale: MapScale? = null,
        generation: Int = 0,
        up: WorldUp? = null,
    ): TrackingPipeline {
        lateinit var p: TrackingPipeline
        p = TrackingPipeline(
            tracker, imuSync,
            onPose = { pts, r ->
                results += pts to r
                gates += p.gate
                delivered.release()
            },
            glassesNow = { nowNs },
            poses = poses,
            streamFps = streamFps,
            pausedForGood = pausedForGood,
            scale = scale,
            generation = generation,
            up = up,
        )
        return p.also { pipelines += it }
    }

    /** Gyro and accelerometer every 5 ms from [fromMs] to [toMs]; the gyro's x is the time in ms. */
    private fun imuBatch(fromMs: Long, toMs: Long) = StreamMessage.ImuBatch(
        (fromMs..toMs step 5).flatMap { t ->
            listOf(ImuSample(ImuKind.GYRO, t * ms, t.toFloat(), 0f, 0f), ImuSample(ImuKind.ACCEL, t * ms, 0f, 0f, 9.8f))
        },
    )

    /** A 4 x 2 frame whose luma bytes are all [i], at frame i's time. */
    private fun frame(i: Int) = DecodedFrame(I420Frame(4, 2, ByteArray(8) { i.toByte() }, ByteArray(2), ByteArray(2)), ptsUs(i))

    /** The IMU up to just past frame [i] (so its sync can finish), then the frame. */
    private fun feed(p: TrackingPipeline, i: Int, imu: Boolean = true) {
        if (imu) sendImuTo(p, frameMs(i) + 5)
        p.onFrame(frame(i))
    }

    private fun sendImuTo(p: TrackingPipeline, toMs: Long) {
        if (toMs <= imuSentToMs) return
        p.onImu(imuBatch(imuSentToMs + 5, toMs))
        imuSentToMs = toMs
    }

    private fun awaitResults(count: Int) {
        val arrived = delivered.tryAcquire(count, 5, TimeUnit.SECONDS)
        assertTrue("expected $count more results; there are ${results.size} in all", arrived)
    }

    /** Feeds frames [range] one at a time, each once the previous one is tracked, so the queue never drops any. */
    private fun feedInTurn(p: TrackingPipeline, range: IntRange) {
        for (i in range) {
            feed(p, i)
            awaitResults(1)
        }
    }

    private fun posedFrames(range: IntRange) = range.filter { poses.poseAt(ptsUs(it)) is PoseLookup.Found }

    @Test
    fun posesReachPoseBufferOnlyWhenOpen() {
        val tracker = ScriptedTracker { i ->
            when (i) {
                0, 1 -> TrackState.NOT_INITIALISED to 0
                2, 3 -> TrackState.INITIALISING to 0
                else -> TrackState.TRACKING to 0
            }
        }
        val p = pipeline(tracker)
        feedInTurn(p, 0..6)

        assertEquals("every frame's result is reported", (0..6).map(::ptsUs), results.map { it.first })
        assertEquals(listOf(4, 5, 6), posedFrames(0..6))
        for (i in 4..6) {
            val found = poses.poseAt(ptsUs(i)) as PoseLookup.Found
            assertEquals(i.toDouble(), found.pose.position.x, 1e-6)
            assertEquals(0.5, found.pose.position.y, 1e-6)
        }
        assertEquals(List(4) { FusionGate.WAITING_INIT } + List(3) { FusionGate.OPEN }, gates.toList())
        assertEquals(FusionGate.OPEN, p.gate)
    }

    @Test
    fun lostPausesAndSameMapResumes() {
        val tracker = ScriptedTracker { i -> (if (i in 3..4) TrackState.LOST else TrackState.TRACKING) to 7 }
        val p = pipeline(tracker)
        feedInTurn(p, 0..6)

        assertEquals(listOf(0, 1, 2, 5, 6), posedFrames(0..6))
        assertEquals(
            listOf(FusionGate.OPEN, FusionGate.OPEN, FusionGate.OPEN, FusionGate.PAUSED_LOST, FusionGate.PAUSED_LOST, FusionGate.OPEN, FusionGate.OPEN),
            gates.toList(),
        )
    }

    @Test
    fun newMapStaysPaused() {
        val tracker = ScriptedTracker { i ->
            when (i) {
                0, 1 -> TrackState.TRACKING to 0
                2 -> TrackState.LOST to 0
                3 -> TrackState.NEW_MAP to 1
                4 -> TrackState.INITIALISING to 1
                else -> TrackState.TRACKING to 1
            }
        }
        val p = pipeline(tracker)
        feedInTurn(p, 0..7)

        assertEquals(listOf(0, 1), posedFrames(0..7))
        assertEquals(FusionGate.PAUSED_NEW_MAP, p.gate)
        assertEquals(List(3) { FusionGate.PAUSED_NEW_MAP }, gates.takeLast(3))
    }

    @Test
    fun framesWithoutImuAreDropped() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val p = pipeline(tracker, ImuSync(waitLimitNs = 200 * ms))
        feed(p, 0)
        awaitResults(1)

        // Only part of frame 1's IMU comes in time (up to 140 ms, nothing at or after its 150 ms): frame 2
        // arrives more than the wait limit later, before any more IMU, so frame 1 is dropped.
        sendImuTo(p, 140)
        p.onFrame(frame(1))
        nowNs += 300 * ms
        p.onFrame(frame(2))
        // The rest of the IMU arrives late.
        sendImuTo(p, frameMs(2) + 5)
        awaitResults(1)

        assertEquals(listOf(0, 2), tracker.indices)
        assertEquals(1, p.droppedFrames)
        assertEquals(listOf(0, 2), posedFrames(0..2))
        // Frame 2 carries what frame 1 was handed (105-140 ms) and its own readings: its IMU starts right
        // after frame 0's last sample (100 ms), with nothing lost or repeated.
        val frame2 = tracker.calls.single { it.index == 2 }.imu.map { (it.tSec * 1_000).roundToLong() }
        assertEquals((105L..200L step 5).toList(), frame2)
    }

    @Test
    fun aLongStretchOfDroppedFramesCarriesOnlyTheLastSecondOfImu() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val p = pipeline(tracker, ImuSync(waitLimitNs = 200 * ms))
        feed(p, 0)
        awaitResults(1)

        // For 2 s the IMU lags the video by 250 ms, past the 200 ms wait: every frame times out with the
        // readings that have come, which carry on to the next one.
        for (i in 1..40) {
            sendImuTo(p, frameMs(i) - 250)
            p.onFrame(frame(i))
            nowNs += 300 * ms
        }
        // Then it catches up, and frame 40 is tracked.
        sendImuTo(p, frameMs(40) + 5)
        awaitResults(1)

        assertEquals(listOf(0, 40), tracker.indices)
        assertEquals(39, p.droppedFrames)
        // Frames 1-39 carried 105-1850 ms; only the last second of that reaches frame 40, then its own.
        val imu = tracker.calls.single { it.index == 40 }.imu.map { (it.tSec * 1_000).roundToLong() }
        assertTrue("starts ${imu.first()} ms", imu.first() in 850L..855L)
        assertEquals((imu.first()..frameMs(40) step 5).toList(), imu)
        assertEquals("the readings before it are counted", ((imu.first() - 105) / 5).toInt(), p.trimmedImuReadings)
    }

    @Test
    fun queueKeepsAtMostThree() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val hold = CountDownLatch(1)
        tracker.hold = hold
        tracker.holdIndex = 0
        val p = pipeline(tracker)
        feed(p, 0)
        assertTrue(tracker.entered.tryAcquire(5, TimeUnit.SECONDS))

        // Frame 0 is being tracked; of the six that arrive meanwhile only the newest three wait.
        for (i in 1..6) feed(p, i)
        assertEquals(3, p.queueDepth)
        assertEquals(3, p.droppedFrames)

        hold.countDown()
        awaitResults(4)
        assertEquals(listOf(0, 4, 5, 6), tracker.indices)
        assertEquals(0, p.queueDepth)
        assertEquals(3, p.droppedFrames)
    }

    @Test
    fun aQueueDroppedFramesImuReachesTheNextTrackedFrame() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val hold = CountDownLatch(1)
        tracker.hold = hold
        tracker.holdIndex = 0
        val p = pipeline(tracker)
        feed(p, 0)
        assertTrue(tracker.entered.tryAcquire(5, TimeUnit.SECONDS))
        for (i in 1..6) feed(p, i)
        hold.countDown()
        awaitResults(4)

        val calls = synchronized(tracker.calls) { tracker.calls.toList() }
        // Each frame's IMU ends at the gyro sample at its own time. Frame 4 also carries the IMU of
        // frames 1, 2 and 3, which were dropped: from just after frame 0's last sample (100 ms) up to its
        // own (300 ms), every 5 ms.
        val frame4 = calls.single { it.index == 4 }.imu.map { (it.tSec * 1_000).roundToLong() }
        assertEquals((105L..300L step 5).toList(), frame4)
        // Across the frames tracked, the IMU runs on without a gap or a repeat.
        val all = calls.flatMap { c -> c.imu.map { (it.tSec * 1_000).roundToLong() } }
        assertEquals((5L..frameMs(6) step 5).toList(), all)
        // The gyro values travel with their times.
        for (c in calls) for (m in c.imu) assertEquals((m.tSec * 1_000).toFloat(), m.gx, 1e-3f)
    }

    @Test
    fun frameTimeIsOnTheImuClock() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        // IMU time = camera time + offset: with a 20 ms offset, frame 0 (camera 100 ms) is at IMU 120 ms.
        val p = pipeline(tracker, ImuSync(timeOffsetNs = 20 * ms))
        sendImuTo(p, 130)
        p.onFrame(frame(0))
        awaitResults(1)

        val call = tracker.calls.single()
        assertEquals(0.120, call.tSec, 1e-12)
        assertEquals("the frame's IMU ends at its IMU-clock time", 120L, (call.imu.last().tSec * 1_000).roundToLong())
        assertEquals("the pose is filed at the frame's own (camera) time", ptsUs(0), results.single().first)
    }

    @Test
    fun theTrackerGetsACopyOfTheRawLuma() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val hold = CountDownLatch(1)
        tracker.hold = hold
        tracker.holdIndex = 0
        val p = pipeline(tracker)
        feed(p, 0)
        assertTrue(tracker.entered.tryAcquire(5, TimeUnit.SECONDS))
        sendImuTo(p, frameMs(1) + 5)
        val f = frame(1)
        p.onFrame(f)
        f.image.y.fill(99) // the decoder's buffer may be reused once onFrame returns
        hold.countDown()
        awaitResults(2)

        val call = tracker.calls.single { it.index == 1 }
        assertArrayEquals(ByteArray(8) { 1 }, call.gray)
        assertEquals(4, call.width)
        assertEquals(2, call.height)
    }

    @Test
    fun aFrameTheTrackerFailsOnIsSkipped() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        tracker.failIndex = 1
        val p = pipeline(tracker)
        feed(p, 0)
        awaitResults(1)
        feed(p, 1)
        assertTrue(tracker.entered.tryAcquire(2, 5, TimeUnit.SECONDS)) // frames 0 and 1 reached the tracker
        feed(p, 2)
        awaitResults(1)

        assertEquals(listOf(0, 1, 2), tracker.indices)
        assertEquals(listOf(ptsUs(0), ptsUs(2)), results.map { it.first })
        assertEquals(listOf(0, 2), posedFrames(0..2))
    }

    @Test
    fun closeStopsTheWorkerAndClosesTheTracker() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val p = pipeline(tracker)
        feed(p, 0)
        awaitResults(1)

        p.close()
        assertTrue(tracker.closed)
        feed(p, 1)
        Thread.sleep(50)
        assertEquals(listOf(0), tracker.indices)
        assertFalse("nothing is reported after close", delivered.tryAcquire())
        p.close() // twice is fine
    }

    @Test
    fun aStreamFasterThan20FpsTracksEveryOtherFrameWithContinuousImu() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val p = pipeline(tracker, streamFps = { 30 })
        for (i in 0..8) {
            feed(p, i)
            if (i % 2 == 0) awaitResults(1)
        }

        assertEquals("frames 0, 2, 4... by arrival", listOf(0, 2, 4, 6, 8), tracker.indices)
        assertEquals(4, p.scheduledSkips)
        assertEquals("a skipped frame isn't a drop", 0, p.droppedFrames)
        assertEquals(0, p.queueDroppedFrames)
        // Each tracked frame carries the readings of the frame skipped before it: no gap, no repeat.
        val calls = synchronized(tracker.calls) { tracker.calls.toList() }
        assertEquals((5L..frameMs(8) step 5).toList(), calls.flatMap { c -> c.imu.map { (it.tSec * 1_000).roundToLong() } })
        assertEquals((frameMs(0) + 5..frameMs(2) step 5).toList(), calls[1].imu.map { (it.tSec * 1_000).roundToLong() })
        assertEquals("only tracked frames get poses", listOf(0, 2, 4, 6, 8), posedFrames(0..8))
    }

    @Test
    fun a20FpsStreamTracksEveryFrame() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val p = pipeline(tracker, streamFps = { 20 })
        feedInTurn(p, 0..5)

        assertEquals((0..5).toList(), tracker.indices)
        assertEquals(0, p.scheduledSkips)
    }

    @Test
    fun theScheduleStartsOnceTheRateIsKnownAndStaysOnArrivalOrder() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        var fps: Int? = null
        val p = pipeline(tracker, streamFps = { fps })
        // Until the stream's rate is measured every frame is tracked.
        feedInTurn(p, 0..2)
        fps = 30
        // Arrival 3 is odd, so it is skipped; then 4 and 6 are tracked, whatever the queue holds.
        for (i in 3..6) {
            feed(p, i)
            if (i % 2 == 0) awaitResults(1)
        }

        assertEquals(listOf(0, 1, 2, 4, 6), tracker.indices)
        assertEquals(2, p.scheduledSkips)
    }

    @Test
    fun queueDropsAreCountedApartFromTheSyncsDrops() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val hold = CountDownLatch(1)
        tracker.hold = hold
        tracker.holdIndex = 0
        val sync = ImuSync()
        val p = pipeline(tracker, sync)
        feed(p, 0)
        assertTrue(tracker.entered.tryAcquire(5, TimeUnit.SECONDS))
        for (i in 1..5) feed(p, i)
        hold.countDown()
        awaitResults(4)

        assertEquals(2, p.queueDroppedFrames)
        assertEquals(0, sync.droppedFrames)
        assertEquals(2, p.droppedFrames)
    }

    @Test
    fun aQueueEvictionCapsTheEvictedFramesImuAtOneSecond() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val hold = CountDownLatch(1)
        tracker.hold = hold
        tracker.holdIndex = 0
        val p = pipeline(tracker)
        feed(p, 0)
        assertTrue(tracker.entered.tryAcquire(5, TimeUnit.SECONDS))
        // Frame 1, then frame 41 two seconds later with every reading in between, then 42 to 44: the
        // queue evicts frame 1 and then frame 41, whose readings span 2 s.
        feed(p, 1)
        for (i in 41..44) feed(p, i)
        hold.countDown()
        awaitResults(4)

        assertEquals(listOf(0, 42, 43, 44), tracker.indices)
        val frame42 = tracker.calls.single { it.index == 42 }.imu.map { (it.tSec * 1_000).roundToLong() }
        // Frame 41's readings are kept for the last second before it (1150-2150 ms), then frame 42's own.
        assertEquals((frameMs(41) - 1_000..frameMs(42) step 5).toList(), frame42)
        assertEquals("the readings from 105 ms to a second before frame 41 are trimmed", ((frameMs(41) - 1_000 - 105) / 5).toInt(), p.trimmedImuReadings)
    }

    @Test
    fun aFrameTheTrackerThrowsOnPassesItsImuToTheNextFrame() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        tracker.failIndex = 1
        val p = pipeline(tracker)
        feed(p, 0)
        awaitResults(1)
        feed(p, 1)
        assertTrue(tracker.entered.tryAcquire(2, 5, TimeUnit.SECONDS))
        feed(p, 2)
        awaitResults(1)

        val frame2 = tracker.calls.single { it.index == 2 }.imu.map { (it.tSec * 1_000).roundToLong() }
        assertEquals("frame 1's readings, then frame 2's", (frameMs(0) + 5..frameMs(2) step 5).toList(), frame2)
    }

    @Test
    fun aPipelinePausedForGoodNeverOpensTheGate() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val p = pipeline(tracker, pausedForGood = true)
        feedInTurn(p, 0..3)

        assertEquals(FusionGate.PAUSED_NEW_MAP, p.gate)
        assertEquals(List(4) { FusionGate.PAUSED_NEW_MAP }, gates.toList())
        assertEquals(emptyList<Int>(), posedFrames(0..3))
    }

    private val identity4 = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)

    @Test
    fun cameraOnlyWaitsForTheScaleThenScalesThePoses() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        tracker.points = floatArrayOf(1f, 2f, 3f)
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val g = scale.restart()
        val p = pipeline(tracker, scale = scale, generation = g, up = WorldUp(identity4))
        feedInTurn(p, 0..2)
        assertEquals(List(3) { FusionGate.WAITING_INIT }, gates.toList())
        assertTrue(p.measuringScale)
        assertEquals("nothing fused before the scale settles", emptyList<Int>(), posedFrames(0..2))
        assertTrue("map units, no scale", results.all { it.second.scale == null })
        assertEquals(2.0, results[2].second.cameraToWorld!!.position.x, 1e-9)
        // Kept for the keyframe selection, with their points.
        val kept = p.trackAt(ptsUs(1))!!
        assertEquals(1.0, kept.rawPose.position.x, 1e-9)
        assertEquals(listOf(1f, 2f, 3f), kept.points.toList())

        repeat(5) { scale.addSample(kept.token, 2.0, FAR_ENOUGH) }
        feedInTurn(p, 3..4)
        assertEquals(FusionGate.OPEN, p.gate)
        assertEquals(listOf(3, 4), posedFrames(0..4))
        val found = poses.poseAt(ptsUs(4)) as PoseLookup.Found
        assertEquals("the translation times the scale", 8.0, found.pose.position.x, 1e-6)
        assertEquals(1.0, found.pose.position.y, 1e-6)
        assertEquals(2.0, results.last().second.scale!!, 1e-12)
        assertEquals(2.0, p.trackAt(ptsUs(4))!!.scale!!, 1e-12)
        // The accelerometer reads +z: the map's up, as the frames are unrotated.
        assertEquals(Vec3(0.0, 0.0, 1.0), p.worldUp)
    }

    @Test
    fun cameraOnlyTracksFramesTheSyncCantGiveImu() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val scale = MapScale(newDepthScale = ::quickDepthScale)
        val p = pipeline(tracker, ImuSync(waitLimitNs = 10 * ms), scale = scale, generation = scale.restart())
        // No IMU at all: each frame times out in the sync, and is tracked anyway.
        for (i in 0..2) {
            p.onFrame(frame(i))
            nowNs += 20 * ms
            p.onImu(StreamMessage.ImuBatch(emptyList()))
        }
        awaitResults(2)
        assertEquals(listOf(0, 1), tracker.indices.take(2))
        assertEquals(0, p.droppedFrames)
    }

    @Test
    fun theImuPathDoesntKeepFramesOrScale() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        tracker.points = floatArrayOf(1f, 2f, 3f)
        val p = pipeline(tracker)
        feedInTurn(p, 0..1)
        assertEquals(null, p.trackAt(ptsUs(1)))
        assertFalse(p.measuringScale)
    }

    @Test
    fun onFrameSaysWhetherTheFrameWillBeTracked() {
        val tracker = ScriptedTracker { TrackState.TRACKING to 0 }
        val p = pipeline(tracker, streamFps = { 30 })
        sendImuTo(p, frameMs(1) + 5)
        assertTrue(p.onFrame(frame(0)))
        assertFalse("skipped by the schedule", p.onFrame(frame(1)))
        p.close()
        assertFalse("closed", p.onFrame(frame(2)))
    }
}
