package com.example.reconstruction.capture

import com.example.reconstruction.calibration.Calibration
import com.example.reconstruction.calibration.CalibrationFixtures
import com.example.reconstruction.depth.DEFAULT_FRAMING
import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.input.InputInfo
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.input.PoseSource
import com.example.reconstruction.input.StreamSession
import com.example.reconstruction.link.ImuMeasurement
import com.example.reconstruction.logging.CaptureLogging
import com.example.reconstruction.logging.LogKind
import com.example.reconstruction.logging.RunFiles
import com.example.reconstruction.logging.Stage
import com.example.reconstruction.pipeline.FakeDepthModel
import com.example.reconstruction.pipeline.FakeFusion
import com.example.reconstruction.session.CaptureBanner
import com.example.reconstruction.session.Phase
import com.example.reconstruction.session.SessionController
import com.example.reconstruction.session.StatusText
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.tracking.DepthScale
import com.example.reconstruction.tracking.FusionGate
import com.example.reconstruction.tracking.MapMerge
import com.example.reconstruction.tracking.SlamFrame
import com.example.reconstruction.tracking.SlamResultInterpreter
import com.example.reconstruction.tracking.TrackResult
import com.example.reconstruction.tracking.TrackState
import com.example.reconstruction.tracking.Tracker
import com.example.reconstruction.tracking.TrackingMode
import com.example.reconstruction.tracking.quickDepthScale
import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.reconstruction.viewer.SceneSnapshot
import com.example.streamcore.I420Frame
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import com.example.streamcore.Tracking
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.time.LocalDateTime
import java.time.OffsetDateTime
import java.time.ZoneOffset
import java.util.Collections
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executor
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.Semaphore
import java.util.concurrent.TimeUnit
import kotlin.math.roundToLong

/** Captures whose poses come from the phone's tracker (project 2), through [CaptureCoordinator]. */
class CaptureCoordinatorTrackingTest {
    /**
     * Answers each frame from [script] by frame index (read from the frame's time), with the camera at
     * x = 0.2 m per frame. Closing is recorded with its thread. While [hold] is set, tracking frame
     * [holdIndex] signals [held] and waits for it.
     */
    private inner class FakeTracker(private val script: (index: Int) -> Pair<TrackState, Int>) : Tracker {
        val grays: MutableList<ByteArray> = Collections.synchronizedList(mutableListOf())
        val closed = CountDownLatch(1)
        @Volatile var closedOn: Thread? = null
        @Volatile var hold: CountDownLatch? = null
        @Volatile var holdIndex = -1
        val held = CountDownLatch(1)

        /** While set, close() waits for it. */
        @Volatile var closeHold: CountDownLatch? = null

        override fun track(gray: ByteArray, width: Int, height: Int, tSec: Double, imu: List<ImuMeasurement>): TrackResult {
            val index = indexAt(tSec)
            grays += gray.copyOf()
            if (index == holdIndex) {
                held.countDown()
                hold?.let { assertTrue("the test never released the tracker", it.await(5, TimeUnit.SECONDS)) }
            }
            val (state, mapId) = script(index)
            val pose = if (state == TrackState.TRACKING || state == TrackState.INITIALISING) poseOf(index) else null
            return TrackResult(state, pose, mapId, 25.0, if (state == TrackState.TRACKING) points else null, merge = merges[index])
        }

        /** The merges reported, by frame index. */
        @Volatile var merges: Map<Int, MapMerge> = emptyMap()

        /** The tracked points every TRACKING frame comes with, as a camera-only tracker's do. */
        @Volatile var points: FloatArray? = null

        override fun reset() = throw AssertionError("The coordinator must never reset the tracker")

        override val worldUp = Vec3(0.0, 0.0, 1.0)

        override fun close() {
            closeHold?.let { assertTrue("the test never released close", it.await(5, TimeUnit.SECONDS)) }
            closedOn = Thread.currentThread()
            closed.countDown()
        }
    }

    private class FakeListener : CaptureCoordinator.Listener {
        val scenes: MutableList<SceneSnapshot> = Collections.synchronizedList(mutableListOf())
        val saveStates: MutableList<CaptureCoordinator.SaveState> = Collections.synchronizedList(mutableListOf())
        override fun onScene(scene: SceneSnapshot) {
            scenes += scene
        }
        override fun onInsetFrame(frame: I420Frame) = Unit
        override fun onInputStatus(status: InputStatus, noPosesForMs: Long) = Unit
        override fun onStats(keyframes: Int, points: Int) = Unit
        override fun onSaveState(state: CaptureCoordinator.SaveState) {
            saveStates += state
        }
    }

    private object NoDecoder : FrameSink {
        override fun decode(frame: StreamMessage.Frame) = true
        override fun close() = Unit
    }

    /** The test thread stands in for the main thread: work posted to it runs in [runMain]. */
    private val mainQueue = LinkedBlockingQueue<Runnable>()
    private val mainThread = Executor { mainQueue.add(it) }

    private fun runMain() {
        while (true) (mainQueue.poll() ?: return).run()
    }

    @get:Rule val folder = TemporaryFolder()

    private val ms = 1_000_000L
    private val listener = FakeListener()
    private val depth = FakeDepthModel()
    private val fusions: MutableList<FakeFusion> = Collections.synchronizedList(mutableListOf())
    private val coordinators = mutableListOf<CaptureCoordinator>()
    private val results = Semaphore(0)
    private val resultsSeen: MutableList<Pair<Long, TrackResult>> = Collections.synchronizedList(mutableListOf())

    /** What the coordinator asked for: each tracker's calibration and frame rate, and the phone's calibrations looked up. */
    private val opened: MutableList<Triple<Calibration, Int, Thread>> = Collections.synchronizedList(mutableListOf())
    private val lookedUp = mutableListOf<Triple<String, Int, Int>>()
    private val trackers: MutableList<FakeTracker> = Collections.synchronizedList(mutableListOf())
    private val askedAlignment = mutableListOf<StreamMessage.CameraIntrinsics>()
    private val openedModes: MutableList<TrackingMode> = Collections.synchronizedList(mutableListOf())

    /** Most tests here are about the camera + motion sensors path; the camera-only ones are at the end. */
    private val imuMode = ReconSettings(trackingMode = TrackingMode.CAMERA_IMU)

    @After
    fun closeCoordinators() = coordinators.forEach(CaptureCoordinator::close)

    private fun newCoordinator(
        controller: SessionController,
        settings: ReconSettings = imuMode,
        autostart: Boolean = false,
        phoneCalibration: Calibration? = null,
        calibrationAvailable: Boolean = phoneCalibration != null,
        logging: CaptureLogging = CaptureLogging({ null }, System::nanoTime, { OffsetDateTime.of(2026, 10, 30, 20, 15, 0, 0, ZoneOffset.UTC) }, "unknown"),
        depthScale: () -> DepthScale = ::quickDepthScale,
        openTracker: (Calibration, Int) -> Tracker,
    ) = CaptureCoordinator(
        { 5_000L }, controller, listener, mainThread, { depth }, { settings }, autostart = autostart,
        fusionFactory = { FakeFusion().also { fusions += it } },
        alignmentFactory = { k -> askedAlignment += k; null },
        modelsDir = { File(folder.root, "models") },
        wallClock = { LocalDateTime.of(2026, 10, 30, 20, 15, 0) },
        calibrationAvailable = { _, _ -> calibrationAvailable },
        trackerFactory = { c, fps, mode ->
            opened += Triple(c, fps, Thread.currentThread())
            openedModes += mode
            openTracker(c, fps)
        },
        findCalibration = { id, w, h ->
            synchronized(lookedUp) { lookedUp += Triple(id, w, h) }
            phoneCalibration
        },
        onTrackResult = { pts, r ->
            resultsSeen += pts to r
            results.release()
        },
        logging = logging,
        depthScaleFactory = depthScale,
    ).also { coordinators += it }

    private lateinit var coordinator: CaptureCoordinator
    private val controller = SessionController({ 5_000L }, autostart = false) { coordinator.onPhaseChanged(it) }

    private fun scripted(script: (index: Int) -> Pair<TrackState, Int>): (Calibration, Int) -> Tracker =
        { _, _ -> FakeTracker(script).also { trackers += it } }

    /** A replay's calibration (radtan with no distortion unless [distorted]) for 64 x 48 frames. */
    private fun replayCalibration(distorted: Boolean = false, deviceId: String = "replay-1"): String {
        val o = CalibrationFixtures.obj()
        o.put("deviceId", deviceId)
        o.put("width", 64)
        o.put("height", 48)
        o.put("timeOffsetS", 0.0)
        if (!distorted) {
            val d = o.getJSONObject("distortion")
            for (k in listOf("k1", "k2", "p1", "p2", "k3")) d.put(k, 0.0)
        }
        return o.toString()
    }

    /** Frame i is at 1 s + 50 i ms. */
    private fun frameMs(i: Int) = 1_000L + 50L * i

    private fun ptsUs(i: Int) = frameMs(i) * 1_000

    private fun indexAt(tSec: Double) = (((tSec * 1_000).roundToLong() - 1_000) / 50).toInt()

    private fun poseOf(i: Int) = Pose(Vec3(0.2 * i, 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0))

    private var imuSentToMs = 0L

    /** Gyro and accelerometer every 5 ms after the last batch, up to [toMs]. */
    private fun imuTo(toMs: Long): StreamMessage.ImuBatch {
        val from = if (imuSentToMs == 0L) toMs - 100 else imuSentToMs + 5
        imuSentToMs = toMs
        return StreamMessage.ImuBatch(
            (from..toMs step 5).flatMap { t ->
                listOf(ImuSample(ImuKind.GYRO, t * ms, 0f, 0f, 0f), ImuSample(ImuKind.ACCEL, t * ms, 0f, 0f, 9.8f))
            },
        )
    }

    private fun frameImage(i: Int) =
        I420Frame(64, 48, ByteArray(64 * 48) { (it + i).toByte() }, ByteArray(32 * 24) { -128 }, ByteArray(32 * 24) { -128 })

    /** Connects a replay that brings IMU and its own calibration, as convert_euroc.py writes it. */
    private fun connectReplay(calibrationJson: String = replayCalibration(), c: SessionController = controller): StreamSession {
        coordinator.onConnected()
        val session = coordinator.newSession { _, _, _ -> NoDecoder }
        session.handle(StreamMessage.DeviceInfo("""{"model":"EuRoC","deviceId":"replay-1"}"""))
        session.handle(StreamMessage.Config(64, 48, 0))
        session.handle(StreamMessage.CalibrationInfo(calibrationJson))
        session.handle(imuTo(frameMs(0) - 20))
        coordinator.tick()
        assertEquals(PoseSource.TRACKER, coordinator.poseSource)
        assertEquals(InputStatus.READY, c.state.input)
        return session
    }

    /** Starts the capture and waits until its tracker is open. */
    private fun startTracking() {
        assertTrue(controller.start())
        runMain()
        awaitTrue("the tracker opened") { coordinator.tracking != null }
    }

    /**
     * The IMU up to just past frame [i], then the frame, as the input and decoder deliver them. Waits for
     * the frame's result, then for any keyframe chosen meanwhile to be fused, so none is replaced by a
     * newer one while it waits.
     */
    private fun feed(i: Int) {
        coordinator.onImu(imuTo(frameMs(i) + 10))
        coordinator.onFrame(DecodedFrame(frameImage(i), ptsUs(i)))
        assertTrue("frame $i was tracked", results.tryAcquire(5, TimeUnit.SECONDS))
        runMain()
        coordinator.pipeline?.drain()
    }

    private fun awaitTrue(what: String, condition: () -> Boolean) {
        val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5)
        while (!condition()) {
            if (System.nanoTime() > deadline) throw AssertionError("Timed out waiting until $what")
            Thread.sleep(2)
        }
    }

    private val scene: SceneSnapshot get() = listener.scenes.last()

    private fun fusedXsCm(): List<Long> = fusions.flatMap { f -> f.poses.map { Math.round(it.position.x * 100) } }

    @Test
    fun theTrackersPosesAreFusedOnceTheGateOpens() {
        coordinator = newCoordinator(controller, openTracker = scripted { i -> (if (i < 3) TrackState.INITIALISING else TrackState.TRACKING) to 0 })
        connectReplay()
        startTracking()
        assertEquals("the init hint shows from Start", FusionGate.WAITING_INIT, controller.state.fusionGate)

        for (i in 0..7) feed(i)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        // A frame is considered for a keyframe once the tracker has posed it, by the time the next arrives.
        feed(8)

        assertEquals("only TRACKING poses, at their own frames", listOf(60L, 80L, 100L, 120L, 140L), fusedXsCm())
        assertEquals(1.6, scene.currentPose!!.position.x, 1e-6)
        assertEquals(9, resultsSeen.size)
        assertEquals((0..8).map(::ptsUs), resultsSeen.map { it.first })
    }

    @Test
    fun theTrackerGetsTheStreamsCalibrationBeforeThePhones() {
        val phone = CalibrationFixtures.calibration()
        coordinator = newCoordinator(controller, phoneCalibration = phone, openTracker = scripted { TrackState.INITIALISING to 0 })
        connectReplay()
        startTracking()

        val (calibration, fps, _) = opened.single()
        assertEquals("replay-1", calibration.deviceId)
        assertEquals(64, calibration.width)
        assertEquals("no frames yet to measure the replay's rate: the configured one", 30, fps)
        assertTrue("the phone's calibrations aren't consulted", synchronized(lookedUp) { lookedUp.isEmpty() })
    }

    @Test
    fun aReplayIsTrackedAtTheRateItsFramesArrive() {
        coordinator = newCoordinator(controller, openTracker = scripted { TrackState.INITIALISING to 0 })
        connectReplay()
        // The replay plays from the moment it connects: 20 Hz, with one frame missing.
        for (i in (0..9) - 4) coordinator.onFrame(DecodedFrame(frameImage(i), ptsUs(i)))
        startTracking()

        assertEquals(20, opened.single().second)
    }

    @Test
    fun glassesUseThePhonesCalibrationAtTheConfiguredResolution() {
        val phone = CalibrationFixtures.calibration()
        val settings = imuMode.copy(stream = StreamSettings(width = 640, height = 480, fps = 24))
        coordinator = newCoordinator(controller, settings, phoneCalibration = phone, openTracker = scripted { TrackState.INITIALISING to 0 })
        coordinator.onConnected()
        val session = coordinator.newSession { _, _, _ -> NoDecoder }
        session.handle(StreamMessage.DeviceInfo("""{"model":"Inmo Air2","deviceId":"glasses-1","imu":true}"""))
        coordinator.tick()
        assertEquals(InputStatus.READY, controller.state.input)
        startTracking()

        assertEquals(Triple("glasses-1", 640, 480), synchronized(lookedUp) { lookedUp.last() })
        val (calibration, fps, _) = opened.single()
        assertEquals(phone, calibration)
        assertEquals(24, fps)
        // The glasses send no intrinsics: the depth path and the view take the calibration's.
        val k = phone.toIntrinsicsMessage()
        assertEquals(listOf(k.copy(distortion = null)), askedAlignment)
        assertEquals(k, scene.intrinsics)

        // The saved model records the calibration's intrinsics at its size, though no Config came yet.
        controller.stop()
        runMain()
        awaitTrue("the model was saved") { listener.saveStates.lastOrNull() is CaptureCoordinator.SaveState.Saved }
        val saved = listener.saveStates.last() as CaptureCoordinator.SaveState.Saved
        val json = JSONObject(File(File(folder.root, "models"), saved.fileName.replace(".ply", ".json")).readText())
        assertEquals(640, json.getJSONObject("intrinsics").getInt("width"))
        assertEquals(480, json.getJSONObject("intrinsics").getInt("height"))
        assertEquals(458.654, json.getJSONObject("intrinsics").getDouble("fx"), 1e-3)
    }

    @Test
    fun theDepthPathUndistortsWithTheCalibrationAndTheTrackerGetsTheRawLuma() {
        // Nothing is tracked, so no keyframe is undistorted here (that needs OpenCV on the phone).
        coordinator = newCoordinator(controller, openTracker = scripted { TrackState.INITIALISING to 0 })
        connectReplay(replayCalibration(distorted = true))
        startTracking()

        val k = Calibration.fromJson(replayCalibration(distorted = true)).toIntrinsicsMessage()
        assertTrue("the calibration is distorted", k.distortion!!.k1 != 0f)
        assertEquals("depth and alignment see a pinhole camera: keyframes are undistorted once", listOf(k.copy(distortion = null)), askedAlignment)

        feed(0)
        assertArrayEquals("the tracker sees the frame exactly as decoded", frameImage(0).y, trackers.single().grays.single())
    }

    @Test
    fun gateChangesReachTheController() {
        coordinator = newCoordinator(
            controller,
            openTracker = scripted { i ->
                when (i) {
                    1 -> TrackState.LOST to 0
                    3 -> TrackState.NEW_MAP to 1
                    in 4..9 -> TrackState.TRACKING to 1
                    else -> TrackState.TRACKING to 0
                }
            },
        )
        connectReplay()
        startTracking()

        val seen = (0..4).map { i ->
            feed(i)
            controller.state.fusionGate to controller.state.trackingLost
        }
        assertEquals(
            listOf(
                FusionGate.OPEN to false,
                FusionGate.PAUSED_LOST to true,
                FusionGate.OPEN to false,
                FusionGate.PAUSED_NEW_MAP to true,
                FusionGate.PAUSED_NEW_MAP to true,
            ),
            seen,
        )
        assertEquals("Tracking lost", com.example.reconstruction.session.StatusText.chip(controller.state))
    }

    @Test
    fun stopClosesTheTrackerOffTheMainThreadAndTheNextStartOpensANewOne() {
        coordinator = newCoordinator(controller, openTracker = scripted { TrackState.TRACKING to 0 })
        connectReplay()
        startTracking()
        feed(0)
        val first = trackers.single()

        controller.stop()
        runMain()
        assertTrue(first.closed.await(5, TimeUnit.SECONDS))
        assertNull(coordinator.tracking)
        assertNull(controller.state.fusionGate)
        val testThread = Thread.currentThread()
        assertNotSame("opened off the main thread", testThread, opened.single().third)
        assertNotSame("closed off the main thread", testThread, first.closedOn)

        controller.newCapture()
        startTracking()
        assertEquals(2, trackers.size)
        assertNotSame(first, trackers.last())
        assertEquals(FusionGate.WAITING_INIT, controller.state.fusionGate)
    }

    @Test
    fun aTrackerStillOpeningWhenStopIsPressedIsClosed() {
        val release = CountDownLatch(1)
        coordinator = newCoordinator(controller) { _, _ ->
            assertTrue(release.await(5, TimeUnit.SECONDS))
            FakeTracker { TrackState.TRACKING to 0 }.also { trackers += it }
        }
        connectReplay()
        assertTrue(controller.start())
        runMain()
        controller.stop()
        release.countDown()

        awaitTrue("the tracker was made") { trackers.isNotEmpty() }
        assertTrue(trackers.single().closed.await(5, TimeUnit.SECONDS))
        assertNull(coordinator.tracking)
        assertEquals(Phase.DONE, controller.state.phase)
    }

    @Test
    fun streamPosesOpenNoTracker() {
        coordinator = newCoordinator(controller, openTracker = scripted { TrackState.TRACKING to 0 })
        coordinator.onConnected()
        val session = coordinator.newSession { _, _, _ -> NoDecoder }
        session.handle(StreamMessage.Config(64, 48, 0))
        session.handle(StreamMessage.CameraIntrinsics(50f, 50f, 32f, 24f, null))
        session.handle(StreamMessage.CameraPose(0, 0f, 0f, 0f, 1f, 0f, 0f, 0f, Tracking.GOOD))
        coordinator.tick()
        assertEquals(PoseSource.STREAM_POSES, coordinator.poseSource)

        assertTrue(controller.start())
        runMain()
        assertNull(coordinator.tracking)
        assertTrue(opened.isEmpty())
        assertNull(controller.state.fusionGate)
    }

    @Test
    fun theTrackersUpReplacesTheSessionsOnceTracking() {
        coordinator = newCoordinator(
            controller,
            imuMode.copy(saveEachModel = true),
            openTracker = scripted { i -> (if (i < 1) TrackState.INITIALISING else TrackState.TRACKING) to 0 },
        )
        connectReplay()
        coordinator.onInfo(InputInfo(StreamMessage.Config(64, 48, 0), null, StreamMessage.SessionInfo(0f, -1f, 0f, "replay")))
        assertEquals(Vec3(0.0, -1.0, 0.0), scene.worldUp)
        startTracking()

        feed(0)
        assertEquals("not before the tracker tracks", Vec3(0.0, -1.0, 0.0), scene.worldUp)
        feed(1)
        assertEquals(Vec3(0.0, 0.0, 1.0), scene.worldUp)
        feed(2)

        controller.stop()
        runMain()
        awaitTrue("the model was saved") { listener.saveStates.lastOrNull() is CaptureCoordinator.SaveState.Saved }
        val saved = listener.saveStates.last() as CaptureCoordinator.SaveState.Saved
        val json = JSONObject(File(File(folder.root, "models"), saved.fileName.replace(".ply", ".json")).readText())
        assertEquals("the saved model's up is the tracker's", 1.0, json.getJSONArray("world_up").getDouble(2), 0.0)
        assertEquals(listOf(20L), fusedXsCm())
    }

    @Test
    fun framesOfAnotherSizeThanTheCalibrationAreNotTracked() {
        coordinator = newCoordinator(controller, openTracker = scripted { TrackState.TRACKING to 0 })
        connectReplay()
        startTracking()

        coordinator.onImu(imuTo(frameMs(0) + 10))
        coordinator.onFrame(DecodedFrame(I420Frame(32, 24, ByteArray(32 * 24), ByteArray(16 * 12), ByteArray(16 * 12)), ptsUs(0)))
        feed(1)
        assertEquals(1, trackers.single().grays.size)
        assertFalse(results.tryAcquire())
    }

    @Test
    fun aFrameTheGateKeptOutGetsNoPoseFromItsNeighbours() {
        coordinator = newCoordinator(controller, openTracker = scripted { i -> (if (i == 3) TrackState.LOST else TrackState.TRACKING) to 0 })
        connectReplay()
        startTracking()
        for (i in 0..2) feed(i)

        // Frame 3 (lost) is still being tracked when frame 4 arrives, so neither has been considered for a
        // keyframe by the time both are tracked; frame 3 lies between two poses 50 ms either side.
        val tracker = trackers.single()
        val release = CountDownLatch(1)
        tracker.hold = release
        tracker.holdIndex = 3
        coordinator.onImu(imuTo(frameMs(3) + 10))
        coordinator.onFrame(DecodedFrame(frameImage(3), ptsUs(3)))
        assertTrue(tracker.held.await(5, TimeUnit.SECONDS))
        coordinator.onImu(imuTo(frameMs(4) + 10))
        coordinator.onFrame(DecodedFrame(frameImage(4), ptsUs(4)))
        release.countDown()
        assertTrue(results.tryAcquire(2, 5, TimeUnit.SECONDS))
        runMain()
        feed(5)

        assertEquals("frame 3 isn't fused at a pose made up from frames 2 and 4", listOf(0L, 20L, 40L, 80L), fusedXsCm())
        // Nor was it a keyframe at all: one submitted just before frame 4's would be replaced while waiting.
        assertEquals(0, coordinator.pipeline!!.skippedCount)
    }

    @Test
    fun aTrackerThatCantOpenSendsTheCaptureBackToReadyWithTheReason() {
        coordinator = newCoordinator(controller) { _, _ -> throw java.io.IOException("The vocabulary asset has 0 bytes") }
        connectReplay()
        assertTrue(controller.start())
        awaitTrue("the capture went back to READY") {
            runMain()
            controller.state.phase == Phase.READY
        }

        val state = controller.state
        assertEquals("The vocabulary asset has 0 bytes", state.trackerError)
        assertNull(state.fusionGate)
        assertNull(coordinator.tracking)
        assertEquals(
            com.example.reconstruction.session.Banner.TRACKER_FAILED,
            com.example.reconstruction.session.StatusText.banner(state.input, 0, false, false, trackerError = state.trackerError),
        )
        assertTrue("Start is offered again", state.canStart)
        assertTrue(controller.start())
        assertNull("Start clears it", controller.state.trackerError)
    }

    @Test
    fun whilePausedTheSameTrackerKeepsTrackingButNothingIsFused() {
        coordinator = newCoordinator(controller, openTracker = scripted { TrackState.TRACKING to 0 })
        connectReplay()
        startTracking()
        for (i in 0..2) feed(i)
        val pipeline = coordinator.tracking
        assertEquals(listOf(0L, 20L), fusedXsCm())

        controller.pause()
        runMain()
        for (i in 3..5) feed(i)
        assertEquals("frames and IMU still reach the tracker", 6, trackers.single().grays.size)
        assertTrue(pipeline === coordinator.tracking)
        assertEquals("nothing is fused while paused", listOf(0L, 20L), fusedXsCm())
        assertEquals("the camera in the view stays put", 0.4, scene.currentPose!!.position.x, 1e-6)

        controller.resume()
        runMain()
        assertTrue("Resume keeps the tracker", pipeline === coordinator.tracking)
        assertEquals(1, opened.size)
        feed(6)
        feed(7)
        // Frame 2 was waiting for its pose when the capture paused; frames 3 to 5 never waited.
        assertEquals(listOf(0L, 20L, 40L, 120L), fusedXsCm())
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
    }

    @Test
    fun autostartWaitsUntilAReplaysFrameRateIsKnown() {
        val auto = SessionController({ 5_000L }, autostart = true) { coordinator.onPhaseChanged(it) }
        coordinator = newCoordinator(auto, autostart = true, openTracker = scripted { TrackState.INITIALISING to 0 })
        connectReplay(c = auto)

        for (i in 0..4) coordinator.onFrame(DecodedFrame(frameImage(i), ptsUs(i)))
        runMain()
        assertEquals("four frame intervals aren't enough to tell the rate", Phase.READY, auto.state.phase)

        coordinator.onFrame(DecodedFrame(frameImage(5), ptsUs(5)))
        runMain()
        assertEquals(Phase.CAPTURING, auto.state.phase)
        awaitTrue("the tracker opened") { coordinator.tracking != null }
        assertEquals(20, opened.single().second)
    }

    @Test
    fun stageEventsLoggedInOrderForOneKeyframe() {
        val files = File(folder.root, "files")
        val logging = CaptureLogging({ files }, System::nanoTime, { OffsetDateTime.of(2026, 10, 30, 20, 15, 0, 0, ZoneOffset.UTC) }, "test")
        coordinator = newCoordinator(
            controller, imuMode.copy(logging = true), logging = logging,
            openTracker = scripted { i -> (if (i < 3) TrackState.INITIALISING else TrackState.TRACKING) to 0 },
        )
        val session = connectReplay()
        startTracking()
        for (i in 0..8) {
            session.handle(StreamMessage.Frame(i == 0, ptsUs(i), ByteArray(10)))
            feed(i)
        }
        controller.stop()
        runMain()
        awaitTrue("the model was saved") { listener.saveStates.lastOrNull() is CaptureCoordinator.SaveState.Saved }
        coordinator.close()

        val dir = File(File(files, RunFiles.RUNS_DIR), logging.lastRunName!!)
        val rows = File(dir, LogKind.PHONE_TIMING.file).readLines().drop(1).map { it.split(",") }
        val byPts = rows.groupBy({ it[0].toLong() }, { it[1] to it[2].toLong() })
        val keyframes = byPts.filterValues { stages -> stages.any { it.first == Stage.KEYFRAME.csv } }
        assertTrue("keyframes were logged: $byPts", keyframes.isNotEmpty())
        assertEquals("one row a model update", keyframes.size, File(dir, LogKind.MODEL.file).readLines().size - 1)
        for ((pts, stages) in keyframes) {
            assertEquals("ptsUs $pts", Stage.values().map { it.csv }, stages.map { it.first })
            assertEquals("ptsUs $pts in time order", stages.map { it.second }.sorted(), stages.map { it.second })
        }
        // Every frame tracked has its pose row, with its frame's pts.
        val poses = File(dir, LogKind.POSES.file).readLines().drop(1).map { it.split(",") }
        assertEquals((0..8).map(::ptsUs), poses.map { it[0].toLong() })
        assertTrue("no scale column value with the IMU", poses.all { it.size == 12 && it[11].isEmpty() })
        assertEquals("TRACKING", poses.last()[1])
        val runJson = JSONObject(File(dir, RunFiles.RUN_JSON).readText())
        assertEquals("the tracker's calibration came in the stream", "stream", runJson.getString("calibration"))
        // What the tracker left out (nothing: every frame was tracked), and when fusion opened (at frame 3).
        val tracker = runJson.getJSONObject("tracker")
        for (key in listOf("framesSkippedBySchedule", "framesDroppedNoImu", "framesDroppedByQueue", "imuReadingsTrimmed", "newMaps", "trackerRestarts")) {
            assertEquals(key, 0, tracker.getInt(key))
        }
        assertTrue(tracker.getDouble("timeToFirstOpenS") > 0.0)
    }

    @Test
    fun aTrackerStartWithNoCalibrationGoesBackToReadyWithTheReasonAndStartsNoGlasses() {
        // The status check found a calibration, but by Start there is none (say it was deleted).
        coordinator = newCoordinator(controller, calibrationAvailable = true, openTracker = scripted { TrackState.TRACKING to 0 })
        coordinator.onConnected()
        val session = coordinator.newSession { _, _, _ -> NoDecoder }
        session.handle(StreamMessage.DeviceInfo("""{"model":"Inmo Air2","deviceId":"glasses-1","imu":true}"""))
        coordinator.tick()
        assertEquals(InputStatus.READY, controller.state.input)

        assertTrue(controller.start())
        runMain()

        assertEquals(Phase.READY, controller.state.phase)
        assertEquals("no calibration for glasses-1 at 640x480", controller.state.trackerError)
        assertNull("the glasses weren't asked to capture", coordinator.glasses.activeRunId)
        assertTrue(opened.isEmpty())
        assertNull(coordinator.pipeline)
    }

    @Test
    fun aReplayWithoutItsOwnCalibrationIsLookedUpAtItsConfigSize() {
        val phone = CalibrationFixtures.calibration().copy(deviceId = "glasses-1", width = 64, height = 48)
        coordinator = newCoordinator(controller, phoneCalibration = phone, openTracker = scripted { TrackState.INITIALISING to 0 })
        coordinator.onConnected()
        val session = coordinator.newSession { _, _, _ -> NoDecoder }
        // A glasses run played back over USB: DeviceInfo, Config and IMU, but no CalibrationInfo.
        session.handle(StreamMessage.DeviceInfo("""{"model":"Inmo Air2","deviceId":"glasses-1","imu":true}"""))
        session.handle(StreamMessage.Config(64, 48, 0))
        session.handle(imuTo(frameMs(0) - 20))
        coordinator.tick()
        assertEquals(InputStatus.READY, controller.state.input)
        startTracking()

        assertEquals("the stream's size, not the configured 640x480", Triple("glasses-1", 64, 48), synchronized(lookedUp) { lookedUp.last() })
        assertEquals(phone, opened.single().first)
    }

    @Test
    fun aJumpBackInTheGlassesClockOpensANewTrackerAndKeepsFusionPausedOnceFused() {
        coordinator = newCoordinator(controller, openTracker = scripted { TrackState.TRACKING to 0 })
        connectReplay()
        startTracking()
        for (i in 40..42) feed(i)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        assertEquals(listOf(800L, 820L), fusedXsCm())

        // The glasses rebooted: their clock starts again, 2 s earlier than the last frame.
        imuSentToMs = 0
        coordinator.onImu(imuTo(frameMs(0) + 10))
        awaitTrue("a new tracker opened") { trackers.size == 2 && coordinator.tracking != null }
        assertTrue("the old one is closed", trackers[0].closed.await(5, TimeUnit.SECONDS))
        runMain()
        assertEquals("the new tracker's world isn't the model's", FusionGate.PAUSED_NEW_MAP, controller.state.fusionGate)
        assertEquals("and fusion can never resume", CaptureBanner.TRACKING_STOPPED, StatusText.captureBanner(controller.state))

        for (i in 1..4) feed(i)
        assertEquals(4, trackers[1].grays.size)
        assertEquals(FusionGate.PAUSED_NEW_MAP, controller.state.fusionGate)
        assertEquals("only frames the old tracker posed (frame 42 waited for its pose till the jump)", listOf(800L, 820L, 840L), fusedXsCm())
        assertEquals(1, coordinator.trackerCounts!!.trackerRestarts)
    }

    @Test
    fun aJumpBackInFramePtsBeforeAnythingWasFusedStartsTrackingAgainFromWaitingInit() {
        coordinator = newCoordinator(controller) { _, _ ->
            val first = trackers.isEmpty()
            FakeTracker { (if (first) TrackState.INITIALISING else TrackState.TRACKING) to 0 }.also { trackers += it }
        }
        connectReplay()
        startTracking()
        for (i in 40..42) feed(i)
        assertEquals(FusionGate.WAITING_INIT, controller.state.fusionGate)

        // A frame from a clock that started again; its IMU comes after it.
        coordinator.onFrame(DecodedFrame(frameImage(0), ptsUs(0)))
        awaitTrue("a new tracker opened") { trackers.size == 2 && coordinator.tracking != null }
        imuSentToMs = 0
        for (i in 1..3) feed(i)

        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        assertEquals("the new tracker's poses are fused", listOf(20L, 40L), fusedXsCm())
    }

    @Test
    fun aTrackerThatCantReopenAfterAClockJumpKeepsTheCaptureWithFusionPaused() {
        coordinator = newCoordinator(controller) { _, _ ->
            if (trackers.isNotEmpty()) throw java.io.IOException("no memory for a second vocabulary")
            FakeTracker { TrackState.TRACKING to 0 }.also { trackers += it }
        }
        connectReplay()
        startTracking()
        for (i in 40..42) feed(i)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)

        imuSentToMs = 0
        coordinator.onImu(imuTo(frameMs(0) + 10))
        assertTrue(trackers[0].closed.await(5, TimeUnit.SECONDS))
        awaitTrue("the reopening was tried") { opened.size == 2 }
        Thread.sleep(50)
        runMain()

        assertEquals("the capture goes on, so its model can be saved", Phase.CAPTURING, controller.state.phase)
        assertEquals(FusionGate.PAUSED_NEW_MAP, controller.state.fusionGate)
        assertNull(controller.state.trackerError)
        assertEquals("the model is kept", listOf(800L, 820L), fusedXsCm())
    }

    @Test
    fun aRunStoppedBeforeItsTrackerStartedOpeningNeverOpensOne() {
        coordinator = newCoordinator(controller, openTracker = scripted { TrackState.TRACKING to 0 })
        connectReplay()
        startTracking()
        val release = CountDownLatch(1)
        trackers.single().closeHold = release
        controller.stop()
        runMain()
        // The tracker thread is busy closing the first tracker while the next capture starts and stops.
        controller.newCapture()
        assertTrue(controller.start())
        runMain()
        controller.stop()
        runMain()
        release.countDown()
        coordinator.close()

        assertEquals("the second capture's tracker was never made", 1, opened.size)
    }

    @Test
    fun autostartStopsAfterTheTrackerFailsToOpen() {
        val auto = SessionController({ 5_000L }, autostart = true) { coordinator.onPhaseChanged(it) }
        coordinator = newCoordinator(auto, autostart = true) { _, _ -> throw java.io.IOException("no vocabulary") }
        connectReplay(c = auto)
        for (i in 0..5) coordinator.onFrame(DecodedFrame(frameImage(i), ptsUs(i)))
        awaitTrue("the failed start went back to READY") {
            runMain()
            auto.state.phase == Phase.READY && auto.state.trackerError != null
        }

        for (i in 6..20) coordinator.onFrame(DecodedFrame(frameImage(i), ptsUs(i)))
        runMain()
        assertEquals(Phase.READY, auto.state.phase)
        assertEquals("no second attempt", 1, opened.size)
    }

    @Test
    fun autostartFallsBackToTheConfiguredRateWhenTheReplaysCantBeMeasured() {
        val auto = SessionController({ 5_000L }, autostart = true) { coordinator.onPhaseChanged(it) }
        coordinator = newCoordinator(auto, autostart = true, openTracker = scripted { TrackState.INITIALISING to 0 })
        connectReplay(c = auto)
        // Frames 1.5 s apart: no interval counts towards the rate.
        val pts = { i: Int -> 1_000_000L + 1_500_000L * i }
        for (i in 0 until 29) coordinator.onFrame(DecodedFrame(frameImage(i), pts(i)))
        runMain()
        assertEquals(Phase.READY, auto.state.phase)

        coordinator.onFrame(DecodedFrame(frameImage(29), pts(29)))
        runMain()
        assertEquals(Phase.CAPTURING, auto.state.phase)
        awaitTrue("the tracker opened") { coordinator.tracking != null }
        assertEquals("the configured rate", 30, opened.single().second)
    }

    /**
     * A replay's camera-only capture whose map is [trueScale] times smaller than the world, as the fake depth
     * sees it, with ORB-SLAM3's [merges] by frame index. With [logging] its run is logged there.
     */
    private fun cameraOnlyCapture(
        trueScale: Double,
        merges: Map<Int, MapMerge> = emptyMap(),
        logging: CaptureLogging? = null,
        depthScale: () -> DepthScale = ::quickDepthScale,
        script: (index: Int) -> Pair<TrackState, Int> = { TrackState.TRACKING to 0 },
    ): StreamSession {
        val settings = ReconSettings(trackingMode = TrackingMode.CAMERA, logging = logging != null)
        val open = { _: Calibration, _: Int -> FakeTracker(script).also { it.points = trackedPoints(trueScale); it.merges = merges; trackers += it } }
        coordinator = if (logging == null) {
            newCoordinator(controller, settings, depthScale = depthScale, openTracker = open)
        } else {
            newCoordinator(controller, settings, logging = logging, depthScale = depthScale, openTracker = open)
        }
        val session = connectReplay()
        startTracking()
        return session
    }

    /** A run log under the test's folder, and the folder of its latest run. */
    private val runLogs by lazy { File(folder.root, "files") }
    private val runLogging by lazy { CaptureLogging({ runLogs }, System::nanoTime, { OffsetDateTime.of(2026, 11, 13, 9, 0, 0, 0, ZoneOffset.UTC) }, "test") }
    private fun lastRunDir() = File(File(runLogs, RunFiles.RUNS_DIR), runLogging.lastRunName!!)

    /** Stops the capture, waits for the model to be saved and the log to end, and returns the run's run.json. */
    private fun stopAndReadRunJson(): JSONObject {
        controller.stop()
        runMain()
        awaitTrue("the model was saved") { listener.saveStates.lastOrNull() is CaptureCoordinator.SaveState.Saved }
        coordinator.close()
        return JSONObject(File(lastRunDir(), RunFiles.RUN_JSON).readText())
    }

    /** The metric depth the fake depth model gives the replay's 64 x 48 frames everywhere. */
    private fun fakeMetricDepth(): Float {
        val k = Calibration.fromJson(replayCalibration()).toIntrinsicsMessage().copy(distortion = null)
        val input = DepthPreprocessor.prepare(frameImage(0), k, DEFAULT_FRAMING)
        return DepthPreprocessor.toMetric(FloatArray(1) { 2f }, input.intrinsics)[0]
    }

    /** 120 tracked points spread over the frame (a reliable sample needs 100), at the map depth that makes the depth scale [trueScale]. */
    private fun trackedPoints(trueScale: Double): FloatArray {
        val z = (fakeMetricDepth() / trueScale).toFloat()
        return FloatArray(120 * 3) { i ->
            when (i % 3) {
                0 -> 2f + (i / 3 % 12) * 5f
                1 -> 2f + (i / 3 / 12) * 4.5f
                else -> z
            }
        }
    }

    @Test
    fun cameraOnlyFusesNothingUntilTheDepthScaleSettlesThenFusesTheKeptKeyframesScaled() {
        cameraOnlyCapture(trueScale = 2.5)
        assertEquals(listOf(TrackingMode.CAMERA), openedModes.toList())

        for (i in 0..4) feed(i)
        assertEquals("nothing fused while the scale settles", emptyList<Long>(), fusedXsCm())
        assertEquals(FusionGate.WAITING_INIT, controller.state.fusionGate)
        assertTrue("the banner says the scale is being measured", controller.state.measuringScale)
        assertEquals(CaptureBanner.MEASURING_SCALE, StatusText.captureBanner(controller.state))

        // Frame 4 is the fifth keyframe: considered when frame 5 arrives, it settles the scale.
        feed(5)
        assertEquals("the kept keyframes, at 0.2 m a frame in map units times 2.5", listOf(0L, 50L, 100L, 150L, 200L), fusedXsCm())
        feed(6)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        assertFalse(controller.state.measuringScale)
        feed(7)
        assertEquals(listOf(0L, 50L, 100L, 150L, 200L, 250L, 300L), fusedXsCm())

        // Results before the scale settled are in map units; after, metric, with the scale.
        val before = resultsSeen.first { it.first == ptsUs(4) }.second
        assertNull(before.scale)
        assertEquals(0.8, before.cameraToWorld!!.position.x, 1e-9)
        val after = resultsSeen.first { it.first == ptsUs(6) }.second
        assertEquals(2.5, after.scale!!, 1e-6)
        assertEquals(3.0, after.cameraToWorld!!.position.x, 1e-5)
        assertEquals("the view follows the metric pose", 3.5, scene.currentPose!!.position.x, 1e-5)
        assertTrue("no scale alignment: the poses' scale comes from the same depth", askedAlignment.isEmpty())
    }

    @Test
    fun cameraOnlyWithTheRealRulesTheScaleSettlesOnTenSamplesTakenHalfAMapUnitFromTheOriginOrMore() {
        cameraOnlyCapture(trueScale = 2.5, depthScale = ::DepthScale)
        // Frame i is 0.2 i map units from the map's origin: keyframes 0 to 2 are under 0.5, 3 to 12 count.
        for (i in 0..12) feed(i)
        assertEquals("nothing fused while the scale settles", emptyList<Long>(), fusedXsCm())
        assertEquals(CaptureBanner.MEASURING_SCALE, StatusText.captureBanner(controller.state))
        feed(13)
        assertEquals("every kept keyframe, at 2.5", (0..12).map { 50L * it }, fusedXsCm())
        feed(14)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
    }

    @Test
    fun cameraOnlyKeyframesThatDisagreeWithTheScaleAreLeftOutAndAnUncertainScaleWaitsAndEverySampleIsLogged() {
        cameraOnlyCapture(trueScale = 2.5, logging = runLogging)
        for (i in 0..6) feed(i)
        assertEquals("settled at 2.5", listOf(0L, 50L, 100L, 150L, 200L, 250L), fusedXsCm())
        // Frames tracked from now on have depth that disagrees with the map's scale: 7.5 against 2.5. Keyframe 6,
        // tracked before, is still fused.
        trackers.last().points = trackedPoints(7.5)
        for (i in 7..10) feed(i)
        assertEquals("keyframes 7 to 9 aren't fused", 7, fusedXsCm().size)
        trackers.last().points = trackedPoints(2.5)
        feed(11)
        assertEquals("three in a row made the scale uncertain", FusionGate.WAITING_INIT, controller.state.fusionGate)
        assertEquals(CaptureBanner.MEASURING_SCALE, StatusText.captureBanner(controller.state))
        feed(12)
        assertEquals("keyframe 11 agrees, but one doesn't restore it", 7, fusedXsCm().size)
        feed(13)
        assertEquals("restored: keyframes 11 and 12, at 2.5", listOf(0L, 50L, 100L, 150L, 200L, 250L, 300L, 550L, 600L), fusedXsCm())
        feed(14)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        assertFalse(controller.state.measuringScale)
        stopAndReadRunJson()

        val samples = File(lastRunDir(), LogKind.SCALE_SAMPLES.file).readLines().drop(1).map { it.split(",") }
        assertEquals(
            List(4) { "measuring" } + listOf("settled", "agreed", "agreed", "disagreed", "disagreed", "uncertain", "disagreed", "agreed", "restored", "agreed"),
            samples.take(14).map { it[7] },
        )
        assertEquals((0..13).map { ptsUs(it).toString() }, samples.take(14).map { it[1] })
        assertEquals(7.5, samples[7][4].toDouble(), 1e-3)
        assertEquals("the map's scale stays at 2.5", 2.5, samples[9][8].toDouble(), 1e-3)
        val events = File(lastRunDir(), LogKind.EVENTS.file).readLines().drop(1).map { it.split(",")[1] }
        assertEquals(listOf(CaptureLogging.SCALE_UNCERTAIN, CaptureLogging.SCALE_RESTORED), events.filter { it == CaptureLogging.SCALE_UNCERTAIN || it == CaptureLogging.SCALE_RESTORED })
    }

    @Test
    fun cameraOnlyWorldUpComesFromTheAccelerometerOnceFusionOpens() {
        cameraOnlyCapture(trueScale = 1.0)
        for (i in 0..6) feed(i)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        // The replay's accelerometer reads +z in the IMU frame; the calibration's camera-IMU rotation turns
        // it into the (unrotated) first camera's frame, the map's world.
        val t = Calibration.fromJson(replayCalibration()).tImuCam
        val expected = Vec3(t[8], t[9], t[10]).normalized()
        assertEquals(expected.x, scene.worldUp.x, 1e-5)
        assertEquals(expected.y, scene.worldUp.y, 1e-5)
        assertEquals(expected.z, scene.worldUp.z, 1e-5)
    }

    @Test
    fun cameraOnlyANewMapBeforeAnythingFusedBecomesTheMap() {
        cameraOnlyCapture(trueScale = 2.0) { i -> TrackState.TRACKING to (if (i < 3) 0 else 1) }
        for (i in 0..9) feed(i)
        // Map 0's keyframes (frames 0 to 2) were dropped; map 1's five from frame 3 on settled the scale.
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        assertEquals((3..8).map { Math.round(0.2 * it * 2.0 * 100) }, fusedXsCm())
    }

    @Test
    fun cameraOnlyAMergeIntoTheModelsMapResumesFusionInItsFrameWithItsScaleAndASecondLossPausesAgain() {
        // Map 0 settles at 2.5 and is fused; lost at frame 8, ORB-SLAM3 goes on in map 1, merges it into map 0
        // over frames 12 and 13 (the merged map keeps id 1), then loses it again at frame 17 for map 2.
        val script = { i: Int ->
            when {
                i < 8 -> TrackState.TRACKING to 0
                i == 8 -> TrackState.LOST to 0
                i == 9 -> TrackState.NEW_MAP to 1
                i == 12 -> TrackState.INITIALISING to 1
                i < 17 -> TrackState.TRACKING to 1
                i == 17 -> TrackState.NEW_MAP to 2
                else -> TrackState.TRACKING to 2
            }
        }
        val session = cameraOnlyCapture(trueScale = 2.5, merges = mapOf(13 to MapMerge(1, 0)), logging = runLogging, script = script)
        fun feedLogged(i: Int) {
            session.handle(StreamMessage.Frame(i == 0, ptsUs(i), ByteArray(10)))
            feed(i)
        }
        for (i in 0..11) feedLogged(i)
        assertEquals("map 0's keyframes, then nothing from map 1", (0..7).map { 50L * it }, fusedXsCm())
        assertEquals(FusionGate.PAUSED_NEW_MAP, controller.state.fusionGate)
        assertEquals(CaptureBanner.TRACKING_NEW_MAP, StatusText.captureBanner(controller.state))

        for (i in 12..16) feedLogged(i)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        // In map 0's frame (the poses are re-anchored there) at map 0's scale, which the merge doesn't change again.
        assertEquals((0..7).map { 50L * it } + (13..15).map { 50L * it }, fusedXsCm())
        val resumed = resultsSeen.first { it.first == ptsUs(13) }.second
        assertEquals(2.5, resumed.scale!!, 1e-6)
        assertEquals(0.2 * 13 * 2.5, resumed.cameraToWorld!!.position.x, 1e-5)
        assertNull("not while merging", resultsSeen.first { it.first == ptsUs(12) }.second.scale)

        for (i in 17..19) feedLogged(i)
        assertEquals(FusionGate.PAUSED_NEW_MAP, controller.state.fusionGate)
        assertEquals("frame 16 was the last fused", (0..7).map { 50L * it } + (13..16).map { 50L * it }, fusedXsCm())

        val runJson = stopAndReadRunJson()
        val tracker = runJson.getJSONObject("tracker")
        assertEquals(1, tracker.getInt("mapMerges"))
        assertEquals(1, tracker.getInt("fusionResumes"))
        assertEquals(2, tracker.getInt("newMaps"))
        val maps = tracker.getJSONArray("finalScalePerMap")
        assertEquals("one map: map 0, merged into as map 1", 1, maps.length())
        assertEquals(1, maps.getJSONObject(0).getInt("mapId"))
        assertEquals(2.5, maps.getJSONObject(0).getDouble("finalScale"), 1e-6)
        // The capture-end accounting: every keyframe chosen was fused.
        val keyframes = runJson.getJSONObject("keyframes")
        assertEquals(12, keyframes.getInt("fused"))
        assertEquals(0, keyframes.getInt("skippedCandidates"))
        val events = File(lastRunDir(), LogKind.EVENTS.file).readLines().drop(1)
        val merged = events.indexOfFirst { it.endsWith(",map_merged,\"1,0\"") }
        val reopened = events.indexOfLast { it.endsWith(",fusion_gate,OPEN") }
        val resumedAt = events.indexOfFirst { it.endsWith(",fusion_resumed,1") }
        assertTrue("the merge, then the gate opening, then the resume: $events", merged in 0 until reopened && reopened < resumedAt)
    }

    @Test
    fun cameraOnlyAMergeIntoAnotherMapLeavesFusionPaused() {
        val script = { i: Int ->
            when {
                i < 7 -> TrackState.TRACKING to 0
                i == 7 -> TrackState.NEW_MAP to 1
                i == 8 -> TrackState.NEW_MAP to 2
                else -> TrackState.TRACKING to 2
            }
        }
        cameraOnlyCapture(trueScale = 2.0, merges = mapOf(10 to MapMerge(2, 1)), script = script)
        for (i in 0..13) feed(i)
        assertEquals(FusionGate.PAUSED_NEW_MAP, controller.state.fusionGate)
        assertEquals("map 0's keyframes only", (0..6).map { Math.round(0.2 * it * 2.0 * 100) }, fusedXsCm())
    }

    @Test
    fun cameraOnlyKeyframesHeldWhenTheCaptureEndsBeforeTheScaleSettlesCountAsSkipped() {
        val session = cameraOnlyCapture(trueScale = 2.0, logging = runLogging)
        for (i in 0..3) {
            session.handle(StreamMessage.Frame(i == 0, ptsUs(i), ByteArray(10)))
            feed(i)
        }
        assertEquals(emptyList<Long>(), fusedXsCm())
        val keyframes = stopAndReadRunJson().getJSONObject("keyframes")
        assertEquals(0, keyframes.getInt("fused"))
        assertEquals("the three held (frames 0 to 2) were never fused", 3, keyframes.getInt("skippedCandidates"))
    }

    /**
     * A camera-only tracker that runs the real [SlamResultInterpreter] on ORB-SLAM3 output scripted by frame
     * index, so the coordinator sees re-anchoring and merges as NativeSlam gives them.
     */
    private inner class InterpretedTracker(private val script: (index: Int) -> SlamFrame) : Tracker {
        private val interpreter = SlamResultInterpreter(TrackingMode.CAMERA)

        override fun track(gray: ByteArray, width: Int, height: Int, tSec: Double, imu: List<ImuMeasurement>): TrackResult =
            interpreter.interpret(script(indexAt(tSec)), 25.0)

        override fun keepFrameOf(mapId: Int) = interpreter.keepFrameOf(mapId.toLong())

        override fun reset() = throw AssertionError("The coordinator must never reset the tracker")

        override val worldUp = Vec3(0.0, -1.0, 0.0)

        override fun close() = Unit
    }

    /** The tracked camera-only frame [i] of map [mapId]: the camera at x = 0.2 m a frame from the map's first keyframe [origin], after [toWorld]. */
    private fun slamFrame(
        i: Int,
        mapId: Long,
        origin: Pose,
        originKf: Long,
        toWorld: (Pose) -> Pose = { it },
        points: FloatArray? = null,
        merge: Triple<Int, Boolean, Pair<Long, Long>>? = null,
        intoOrigin: Pose? = null,
        fromOrigin: Pose? = null,
        mergeScale: Double = 1.0,
    ): SlamFrame {
        val camera = Pose(origin.transform(poseOf(i).position), origin.rotation)
        return SlamFrame(
            SlamFrame.OK, true, toWorld(camera), mapId, false, false, false, originKf, toWorld(origin), points,
            mergeCount = merge?.first ?: 0, mergeFinished = merge?.second ?: false,
            mergeFromId = merge?.third?.first ?: 0L, mergeIntoId = merge?.third?.second ?: 0L,
            mergeIntoOriginToWorld = intoOrigin, mergeScale = mergeScale, mergeFromOriginToWorld = fromOrigin,
        )
    }

    private fun lostFrame(mapId: Long, originKf: Long, origin: Pose) =
        SlamFrame(SlamFrame.LOST, true, null, mapId, false, false, false, originKf, origin)

    @Test
    fun cameraOnlyThroughTheInterpreterANewMapsMergeIntoTheModelsMapResumesWhereItLeftOff() {
        // Map 0's first keyframe is anywhere in ORB-SLAM3's world; map 1 has a world of its own until it is
        // merged into map 0 (MergeLocal: the merged map is map 0's, first keyframe and all, under id 1).
        val o0 = Pose(Vec3(3.0, -1.0, 2.0), Quat.fromAxisAngle(Vec3(0.3, 1.0, 0.2).normalized(), 1.1))
        val o1 = Pose(Vec3(-5.0, 4.0, 0.5), Quat.fromAxisAngle(Vec3(1.0, 0.0, 0.4).normalized(), -0.7))
        val points = trackedPoints(2.5)
        val script = { i: Int ->
            when {
                i < 8 -> slamFrame(i, 0, o0, 0, points = points)
                i == 8 -> lostFrame(0, 0, o0)
                i < 12 -> slamFrame(i, 1, o1, 60, points = points)
                i == 12 -> slamFrame(i, 1, o0, 0, points = points, merge = Triple(1, false, 1L to 0L), intoOrigin = o0, fromOrigin = o1)
                else -> slamFrame(i, 1, o0, 0, points = points, merge = Triple(1, true, 1L to 0L), intoOrigin = o0, fromOrigin = o1)
            }
        }
        coordinator = newCoordinator(
            controller, ReconSettings(trackingMode = TrackingMode.CAMERA),
            openTracker = { _, _ -> InterpretedTracker(script) },
        )
        connectReplay()
        startTracking()
        for (i in 0..11) feed(i)
        assertEquals(FusionGate.PAUSED_NEW_MAP, controller.state.fusionGate)
        assertEquals("a resume is still possible", CaptureBanner.TRACKING_NEW_MAP, StatusText.captureBanner(controller.state))
        for (i in 12..16) feed(i)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        assertEquals((0..7).map { 50L * it } + (13..15).map { 50L * it }, fusedXsCm())
    }

    /**
     * The model's map merged into an older map, as ORB-SLAM3's MergeLocal does it. Map 0 is tracked first but
     * loses before its scale settles; map 1's settles at 2.5, and it is the model's. At frames 11 (started) and
     * 12 (finished) ORB-SLAM3 merges map 1 into map 0: map 0's world, in which map 1's keyframes now sit,
     * turned, moved and at 0.4 times map 1's distances. After the merge the tracked points' depths are
     * [depthError] times what the merge's scale says (1: consistent). With [logging] the run is logged.
     */
    private fun carryOverCapture(depthError: Double = 1.0, logging: CaptureLogging? = null) {
        val o0 = Pose(Vec3(3.0, -1.0, 2.0), Quat.fromAxisAngle(Vec3(0.3, 1.0, 0.2).normalized(), 1.1))
        val o1 = Pose(Vec3(-5.0, 4.0, 0.5), Quat.fromAxisAngle(Vec3(1.0, 0.0, 0.4).normalized(), -0.7))
        val sigma = 0.4
        val turn = Quat.fromAxisAngle(Vec3(0.2, -0.5, 1.0).normalized(), 2.0)
        val shift = Vec3(1.0, 7.0, -3.0)
        val toOlder = { p: Pose -> Pose(turn.rotate(p.position) * sigma + shift, (turn * p.rotation).normalized()) }
        val points = trackedPoints(2.5)
        // The tracked points' depths, in map 0's units once merged.
        val mergedPoints = FloatArray(points.size) { k -> if (k % 3 == 2) (points[k] * sigma * depthError).toFloat() else points[k] }
        // From frame 11 the camera (at x = 0.2 m a frame from map 1's first keyframe) is in map 0's world, and the
        // merged map's first keyframe is map 0's, which didn't move.
        fun merged(i: Int, finished: Boolean): SlamFrame {
            val f = slamFrame(i, 1, o1, 0, toOlder, mergedPoints, Triple(1, finished, 1L to 0L), o0, toOlder(o1), sigma)
            return SlamFrame(
                f.orbState, f.statusValid, f.cameraToWorld, f.mapId, false, false, false, 0L, o0, f.trackedPoints,
                f.mergeCount, f.mergeFinished, f.mergeFromId, f.mergeIntoId, o0, f.mergeScale, f.mergeFromOriginToWorld,
            )
        }
        val scripted = { i: Int ->
            when {
                i < 3 -> slamFrame(i, 0, o0, 0, points = points)
                i < 11 -> slamFrame(i, 1, o1, 60, points = points)
                else -> merged(i, finished = i > 11)
            }
        }
        val settings = ReconSettings(trackingMode = TrackingMode.CAMERA, logging = logging != null)
        val open = { _: Calibration, _: Int -> InterpretedTracker(scripted) }
        coordinator = if (logging == null) newCoordinator(controller, settings, openTracker = open) else newCoordinator(controller, settings, logging = logging, openTracker = open)
        connectReplay()
        startTracking()
        for (i in 0..10) feed(i)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        assertEquals("map 1's keyframes from frame 4 on (frame 3 is its NEW_MAP), at 2.5", (4..9).map { cm(it, 2.5) }, fusedXsCm())
    }

    /** Frame [i]'s position along x in centimetres, at [scale] metres per map unit. */
    private fun cm(i: Int, scale: Double) = Math.round(0.2 * i * scale * 100)

    @Test
    fun cameraOnlyTheModelsMapMergedIntoAnOlderMapIsHeldUntilItsScaleIsCheckedThenCarriedOver() {
        carryOverCapture()
        for (i in 11..14) feed(i)
        // Keyframes 12 and 13 are held: the carried scale waits for a third new sample.
        assertEquals((4..10).map { cm(it, 2.5) }, fusedXsCm())
        assertEquals(FusionGate.WAITING_INIT, controller.state.fusionGate)
        assertEquals(CaptureBanner.MEASURING_SCALE, StatusText.captureBanner(controller.state))
        assertEquals(MapMerge(1, 0, keptFromFrame = true), resultsSeen.first { it.first == ptsUs(12) }.second.merge)
        assertNull("not scaled while checked", resultsSeen.first { it.first == ptsUs(13) }.second.scale)
        // Keyframe 14 is the third: the samples agree, the held keyframes are fused in map 1's frame and scale.
        for (i in 15..16) feed(i)
        assertEquals(FusionGate.OPEN, controller.state.fusionGate)
        assertEquals((4..10).map { cm(it, 2.5) } + (12..15).map { cm(it, 2.5) }, fusedXsCm())
        assertEquals(2.5, resultsSeen.first { it.first == ptsUs(16) }.second.scale!!, 1e-6)
    }

    @Test
    fun cameraOnlyACarryOverWhoseSamplesDisagreeStopsFusionForGood() {
        carryOverCapture(depthError = 2.0, logging = runLogging)
        for (i in 11..17) feed(i)
        assertEquals("nothing after the merge", (4..10).map { cm(it, 2.5) }, fusedXsCm())
        assertEquals(FusionGate.PAUSED_NEW_MAP, controller.state.fusionGate)
        assertEquals(CaptureBanner.TRACKING_STOPPED, StatusText.captureBanner(controller.state))
        val runJson = stopAndReadRunJson()
        assertEquals(1, runJson.getJSONObject("tracker").getInt("carryoversRejected"))
        val keyframes = runJson.getJSONObject("keyframes")
        assertEquals(7, keyframes.getInt("fused"))
        // Map 0's three (given up on when map 1 took over); keyframes 12 and 13, held, and 14, whose sample
        // rejected the carry-over; and 15, chosen while the gate still waited, dropped as its map was given up on.
        assertEquals(3 + 2 + 1 + 1, keyframes.getInt("skippedCandidates"))
        val events = File(lastRunDir(), LogKind.EVENTS.file).readLines().drop(1)
        val rejected = events.single { it.contains(",carryover_rejected,") }
        assertEquals(0.5, rejected.substringAfterLast(',').toDouble(), 1e-6)
        assertTrue(events.any { it.endsWith(",fusion_stopped,") })
    }

    @Test
    fun cameraOnlyACaptureThatEndsWhileACarryOverIsHeldCountsTheHeldKeyframesAsSkipped() {
        carryOverCapture(logging = runLogging)
        for (i in 11..14) feed(i)
        assertEquals(FusionGate.WAITING_INIT, controller.state.fusionGate)
        val runJson = stopAndReadRunJson()
        val keyframes = runJson.getJSONObject("keyframes")
        assertEquals(7, keyframes.getInt("fused"))
        assertEquals("map 0's three, given up on, and keyframes 12 and 13, held", 5, keyframes.getInt("skippedCandidates"))
        assertEquals(0, runJson.getJSONObject("tracker").getInt("carryoversRejected"))
        assertFalse(File(lastRunDir(), LogKind.EVENTS.file).readText().contains("carryover_"))
    }
}
