package com.example.reconstruction.capture

import com.example.reconstruction.depth.DepthInput
import com.example.reconstruction.depth.DepthModel
import com.example.reconstruction.export.ModelSaver
import com.example.reconstruction.fusion.FusionSettings
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.input.InputInfo
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.logging.CaptureLogging
import com.example.reconstruction.logging.LogKind
import com.example.reconstruction.logging.RunFiles
import com.example.reconstruction.pipeline.DepthStage
import com.example.reconstruction.pipeline.FakeDepthModel
import com.example.reconstruction.pipeline.FakeFusion
import com.example.reconstruction.pipeline.Keyframe
import com.example.reconstruction.session.Phase
import com.example.reconstruction.session.SessionController
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.reconstruction.viewer.SceneSnapshot
import com.example.streamcore.CaptureState
import com.example.streamcore.Distortion
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking
import org.json.JSONArray
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.time.LocalDateTime
import java.time.ZoneOffset
import java.util.Collections
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executor
import java.util.concurrent.Semaphore
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.concurrent.thread

class CaptureCoordinatorTest {
    private class FakeListener : CaptureCoordinator.Listener {
        val scenes = mutableListOf<SceneSnapshot>()
        val statuses = mutableListOf<Pair<InputStatus, Long>>()
        @Volatile var stats: Pair<Int, Int>? = null
        val saveStates: MutableList<CaptureCoordinator.SaveState> = Collections.synchronizedList(mutableListOf())
        override fun onScene(scene: SceneSnapshot) {
            scenes += scene
        }
        override fun onInsetFrame(frame: I420Frame) = Unit
        override fun onInputStatus(status: InputStatus, noPosesForMs: Long) {
            statuses += status to noPosesForMs
        }
        override fun onStats(keyframes: Int, points: Int) {
            stats = keyframes to points
        }
        override fun onSaveState(state: CaptureCoordinator.SaveState) {
            saveStates += state
        }
    }

    private object NoDecoder : FrameSink {
        override fun decode(frame: StreamMessage.Frame) = true
        override fun close() = Unit
    }

    private var nowMs = 5_000L
    private val listener = FakeListener()
    private val depth = FakeDepthModel()
    private val fusions = mutableListOf<FakeFusion>()
    private val fusionSettings = mutableListOf<FusionSettings>()
    private val coordinators = mutableListOf<CaptureCoordinator>()

    /** Runs "main thread" work on whichever thread posts it; the test thread stands in for the main thread. */
    private val direct = Executor { it.run() }

    @get:Rule val folder = TemporaryFolder()

    /** Where models are saved; made on the first save. */
    private val models by lazy { File(folder.root, "models") }

    private val startedAt = LocalDateTime.of(2026, 10, 23, 14, 32, 5)

    private fun newCoordinator(
        controller: SessionController,
        autostart: Boolean,
        alignmentFactory: (StreamMessage.CameraIntrinsics) -> DepthStage? = { null },
        settings: ReconSettings = ReconSettings(),
        saveDepth: Boolean = false,
        clock: () -> Long = { nowMs },
        memoryBudgetBytes: Long = ReconSettings.MEMORY_BUDGET_BYTES,
        saverFactory: (File) -> ModelSaver = ::ModelSaver,
        pointBudget: Int = Int.MAX_VALUE,
        logging: CaptureLogging = CaptureLogging({ null }, System::nanoTime, { startedAt.atOffset(ZoneOffset.UTC) }, "test-1.0"),
        depthModel: () -> DepthModel?,
    ) = CaptureCoordinator(
        clock, controller, listener, direct, depthModel, { settings }, autostart,
        fusionFactory = { s -> fusionSettings += s; FakeFusion().also { fusions += it } },
        alignmentFactory = alignmentFactory,
        modelsDir = { models },
        appVersion = "test-1.0",
        saveDepth = saveDepth,
        wallClock = { startedAt },
        memoryBudgetBytes = memoryBudgetBytes,
        saverFactory = saverFactory,
        pointBudget = pointBudget,
        logging = logging,
    ).also { coordinators += it }

    private val controller: SessionController =
        SessionController({ nowMs }, autostart = false) { coordinator.onPhaseChanged(it) }
    private val coordinator: CaptureCoordinator = newCoordinator(controller, autostart = false) { depth }

    private val config = StreamMessage.Config(640, 480, 0)
    private val intrinsics = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)
    private var nextPoseUs = 0L

    private fun pose(x: Float, tracking: Tracking = Tracking.GOOD) =
        StreamMessage.CameraPose(nextPoseUs++ * 33_333, x, 0f, 0f, 1f, 0f, 0f, 0f, tracking)

    private fun startCapture() {
        controller.inputChanged(InputStatus.READY)
        assertTrue(controller.start())
    }

    private val scene: SceneSnapshot get() = listener.scenes.last()

    @After
    fun closeCoordinators() = coordinators.forEach(CaptureCoordinator::close)

    private val frameImage = I420Frame(64, 48, ByteArray(64 * 48) { 100 }, ByteArray(32 * 24) { -128 }, ByteArray(32 * 24) { -128 })

    /** A pose at x = [x] and a frame at the same moment, as the input delivers them. */
    private fun poseAndFrame(target: CaptureCoordinator, x: Float, tracking: Tracking = Tracking.GOOD) {
        val p = pose(x, tracking)
        target.onPose(p)
        target.onFrame(DecodedFrame(frameImage, p.timestampUs))
    }

    /** The x of every pose fused so far, rounded to the centimetre, across every capture. */
    private fun fusedXsCm(): List<Long> = fusions.flatMap { f -> f.poses.map { Math.round(it.position.x * 100) } }

    /** The x of every path point, rounded to the centimetre. */
    private fun pathXsCm(): List<Long> {
        val path = listener.scenes.lastOrNull()?.path ?: FloatArray(0)
        return (path.indices step 3).map { Math.round(path[it] * 100.0) }
    }

    @Test
    fun pathRecordsOnlyWhileCapturing() {
        coordinator.onPose(pose(0f))
        assertEquals(emptyList<Long>(), pathXsCm())

        startCapture()
        coordinator.onPose(pose(0.1f))
        coordinator.onPose(pose(0.2f, Tracking.LIMITED))
        coordinator.onPose(pose(0.3f))
        assertEquals(listOf(10L, 30L), pathXsCm())
        assertEquals(0.3, scene.currentPose!!.position.x, 1e-6)

        controller.pause()
        coordinator.onPose(pose(0.4f))
        assertTrue(scene.dimmed)
        controller.resume()
        assertFalse(scene.dimmed)
        coordinator.onPose(pose(0.5f))
        assertEquals(listOf(10L, 30L, 50L), pathXsCm())

        controller.stop()
        coordinator.onPose(pose(0.6f))
        assertEquals(listOf(10L, 30L, 50L), pathXsCm())
        assertEquals("the camera stays where it was at Stop", 0.5, scene.currentPose!!.position.x, 1e-6)

        controller.newCapture()
        assertEquals(emptyList<Long>(), pathXsCm())
        assertNull("READY shows no camera", scene.currentPose)
    }

    @Test
    fun pathThinsToTwoCentimetres() {
        startCapture()
        for (i in 0..10) coordinator.onPose(pose(i / 100f))
        assertEquals(listOf(0L, 2L, 4L, 6L, 8L, 10L), pathXsCm())
    }

    @Test
    fun newConnectionClearsPosesKeepsPath() {
        startCapture()
        coordinator.onConnected()
        coordinator.onPose(pose(0f))
        coordinator.onPose(pose(1f))
        assertNotNull(coordinator.poses.latestGood())

        coordinator.onDisconnected()
        coordinator.onConnected()
        assertNull(coordinator.poses.latestGood())
        coordinator.onPose(pose(2f))
        assertEquals(listOf(0L, 100L, 200L), pathXsCm())
    }

    @Test
    fun worldUpFromSessionInfo() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        assertEquals(Vec3(0.0, 0.0, 1.0), scene.worldUp)
        assertEquals(640, scene.imageWidth)
        assertEquals(480, scene.imageHeight)
        assertEquals(intrinsics, scene.intrinsics)

        coordinator.onInfo(InputInfo(config, intrinsics, StreamMessage.SessionInfo(0f, -1f, 0f, "TUM test")))
        assertEquals(Vec3(0.0, -1.0, 0.0), scene.worldUp)
    }

    @Test
    fun noPosesStatusReported() {
        coordinator.tick()
        assertEquals(InputStatus.DISCONNECTED to 0L, listener.statuses.last())

        coordinator.onConnected()
        val session = coordinator.newSession { _, _, _ -> NoDecoder }
        session.handle(config)
        nowMs += 2_000
        coordinator.tick()
        assertEquals(InputStatus.NO_POSES to 2_000L, listener.statuses.last())
        assertEquals(InputStatus.NO_POSES, controller.state.input)

        session.handle(intrinsics)
        session.handle(pose(0f))
        coordinator.tick()
        assertEquals(InputStatus.READY to 0L, listener.statuses.last())
        assertTrue(controller.state.canStart)

        session.close()
        coordinator.onDisconnected()
        coordinator.tick()
        assertEquals(InputStatus.DISCONNECTED to 0L, listener.statuses.last())
    }

    @Test
    fun sceneCarriesPathAsXyz() {
        startCapture()
        coordinator.onPose(StreamMessage.CameraPose(0, 1f, 2f, 3f, 1f, 0f, 0f, 0f, Tracking.GOOD))
        assertArrayEquals(floatArrayOf(1f, 2f, 3f), scene.path, 0f)
    }

    @Test
    fun keyframesFromPosedFramesGrowTheCloud() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        startCapture()
        assertEquals(FusionSettings(0.02f, 0.3f, 8f, 1L shl 30), fusionSettings.single())
        assertEquals(0 to 0, listener.stats)

        for (x in listOf(0f, 0.2f, 0.25f, 0.4f)) {
            poseAndFrame(coordinator, x)
            coordinator.pipeline!!.drain()
        }
        assertEquals("0.25 m is too close to the keyframe at 0.2 m", listOf(0L, 20L, 40L), fusedXsCm())
        assertEquals(3, coordinator.pointCloud.pointCount)
        assertEquals(3, scene.points!!.count)
        assertEquals(3 to 3, listener.stats)
    }

    @Test
    fun framesIgnoredUnlessCapturing() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        poseAndFrame(coordinator, 0f)
        assertNull(coordinator.pipeline)

        startCapture()
        controller.pause()
        poseAndFrame(coordinator, 1f)
        controller.resume()
        poseAndFrame(coordinator, 2f)
        coordinator.pipeline!!.drain()
        assertEquals(listOf(200L), fusedXsCm())
    }

    @Test
    fun framesWithoutGoodPoseAreNotKeyframesAndLongLossIsReported() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        startCapture()
        poseAndFrame(coordinator, 0f, Tracking.LIMITED)
        nowMs += 1_000
        coordinator.onFrame(DecodedFrame(frameImage, 60_000_000)) // no pose near it: says nothing about tracking
        nowMs += 999
        poseAndFrame(coordinator, 1f, Tracking.LOST)
        assertFalse(controller.state.trackingLost)
        nowMs += 1
        poseAndFrame(coordinator, 2f, Tracking.LIMITED)
        assertTrue(controller.state.trackingLost)

        poseAndFrame(coordinator, 3f)
        assertFalse("a frame with a good pose clears it", controller.state.trackingLost)
        coordinator.pipeline!!.drain()
        assertEquals("only the frame with a good pose on both sides", listOf(300L), fusedXsCm())
    }

    @Test
    fun budgetReachedMarksModelFull() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        startCapture()
        fusions.single().budgetReached = true
        poseAndFrame(coordinator, 0f)
        coordinator.pipeline!!.drain()
        assertTrue(controller.state.modelFull)
    }

    @Test
    fun runningOutOfMemoryStopsTheModelGrowingAndSaysSo() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        startCapture()
        captureKeyframes(0f)
        depth.outOfMemoryCalls = 1
        captureKeyframes(0.2f)
        assertTrue(controller.state.modelFull)

        captureKeyframes(0.4f)
        assertEquals("the model stops growing", listOf(0L), fusedXsCm())
        controller.stop()
        val ply = File(models, awaitSaved().fileName).readBytes().toString(Charsets.ISO_8859_1)
        assertTrue("and Stop still saves what it has", ply.contains("element vertex 1\n"))
    }

    @Test
    fun reachingThePointBudgetStopsTheModelGrowingAndSaysSo() {
        lateinit var small: CaptureCoordinator
        val smallController = SessionController({ nowMs }, autostart = false) { small.onPhaseChanged(it) }
        small = newCoordinator(smallController, autostart = false, pointBudget = 2) { depth }
        small.onInfo(InputInfo(config, intrinsics, null))
        smallController.inputChanged(InputStatus.READY)
        assertTrue(smallController.start())

        for (x in listOf(0f, 0.2f)) {
            poseAndFrame(small, x)
            small.pipeline!!.drain()
        }
        assertTrue("two points: the budget is reached", smallController.state.modelFull)
        poseAndFrame(small, 0.4f)
        small.pipeline!!.drain()
        assertEquals("the model stops growing", listOf(0L, 20L), fusedXsCm())
        assertEquals(2, small.pointCloud.pointCount)

        smallController.stop()
        val ply = File(models, awaitSaved().fileName).readBytes().toString(Charsets.ISO_8859_1)
        assertTrue("and Stop still saves it", ply.contains("element vertex 2\n"))
    }

    @Test
    fun keyframesFailingThreeTimesInARowAreReportedUntilOneWorks() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        startCapture()
        depth.failingCalls = 2
        captureKeyframes(0f, 0.2f)
        assertFalse("two failures are not yet a pattern", controller.state.keyframesFailing)
        captureKeyframes(0.4f)
        assertFalse("a success starts the count again", controller.state.keyframesFailing)

        depth.failingCalls = 3
        captureKeyframes(0.6f, 0.8f, 1.0f)
        assertTrue(controller.state.keyframesFailing)
        captureKeyframes(1.2f)
        assertFalse("cleared once a keyframe works", controller.state.keyframesFailing)
        assertEquals(listOf(40L, 120L), fusedXsCm())
    }

    @Test
    fun stopKeepsModelAndNewCaptureDiscardsIt() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        startCapture()
        poseAndFrame(coordinator, 0f)
        coordinator.pipeline!!.drain()
        controller.stop()
        assertEquals(1, scene.points!!.count)
        assertFalse(fusions.single().closed)

        controller.newCapture()
        assertNull(scene.points)
        assertEquals(0, coordinator.pointCloud.pointCount)
        assertNull(coordinator.pipeline)

        startCapture()
        assertEquals("each capture fuses into a volume of its own", 2, fusions.size)
        coordinator.close()
        assertTrue("the discarded volume is closed", fusions[0].closed)
        assertTrue("close() closes the current one", fusions[1].closed)
    }

    @Test
    fun closeWaitsForKeyframeInProgress() {
        coordinator.onInfo(InputInfo(config, intrinsics, null))
        startCapture()
        val gate = CountDownLatch(1).also { depth.gate = it }
        poseAndFrame(coordinator, 0f)
        depth.awaitEntered()

        val closed = CountDownLatch(1)
        thread { coordinator.close(); closed.countDown() }
        assertFalse("close() returned while the worker was using the depth model", closed.await(200, TimeUnit.MILLISECONDS))
        gate.countDown()
        assertTrue(closed.await(5, TimeUnit.SECONDS))
        assertTrue(fusions.single().closed)
    }

    @Test
    fun autostartWaitsForDepthModelThenStartsOnFirstPosedFrame() {
        var model: DepthModel? = null
        lateinit var auto: CaptureCoordinator
        val autoController = SessionController({ nowMs }, autostart = true) { auto.onPhaseChanged(it) }
        auto = newCoordinator(autoController, autostart = true) { model }
        auto.onInfo(InputInfo(config, intrinsics, null))
        autoController.inputChanged(InputStatus.READY)

        poseAndFrame(auto, 0f)
        assertEquals("no depth model yet", Phase.READY, autoController.state.phase)

        model = depth
        poseAndFrame(auto, 1f)
        assertEquals(Phase.CAPTURING, autoController.state.phase)

        // Every candidate is queued, and motion is measured from the last one queued, so the keyframes
        // don't depend on how far behind the worker is.
        val gate = CountDownLatch(1).also { depth.gate = it }
        poseAndFrame(auto, 1.01f)
        depth.awaitEntered()
        poseAndFrame(auto, 1.2f)
        poseAndFrame(auto, 1.25f)
        poseAndFrame(auto, 1.4f)
        gate.countDown()
        auto.pipeline!!.drain()
        assertEquals(listOf(101L, 120L, 140L), fusedXsCm())
        assertEquals(0, auto.pipeline!!.skippedCount)
    }

    @Test
    fun autostartDoesNotStartWithoutIntrinsics() {
        lateinit var auto: CaptureCoordinator
        val autoController = SessionController({ nowMs }, autostart = true) { auto.onPhaseChanged(it) }
        auto = newCoordinator(autoController, autostart = true) { depth }
        auto.onInfo(InputInfo(config, null, null))
        autoController.inputChanged(InputStatus.READY)

        poseAndFrame(auto, 0f)
        assertEquals("poses but no intrinsics: nothing to fuse with", Phase.READY, autoController.state.phase)

        auto.onInfo(InputInfo(config, intrinsics, null))
        poseAndFrame(auto, 1f)
        assertEquals(Phase.CAPTURING, autoController.state.phase)
        assertEquals(1, fusions.size)
    }

    /** Scales depth by 1.1 and counts the keyframes it sees. */
    private class CountingStage : DepthStage {
        @Volatile var calls = 0

        override fun beforeFusion(keyframe: Keyframe, input: DepthInput, metricDepth: FloatArray): Pair<Double, Double?> {
            calls++
            return 1.1 to null
        }
    }

    @Test
    fun eachCaptureGetsItsOwnAlignmentStage() {
        val stages = mutableListOf<Pair<StreamMessage.CameraIntrinsics, CountingStage>>()
        lateinit var aligned: CaptureCoordinator
        val alignedController = SessionController({ nowMs }, autostart = false) { aligned.onPhaseChanged(it) }
        aligned = newCoordinator(alignedController, autostart = false, alignmentFactory = { k -> CountingStage().also { stages += k to it } }) { depth }
        aligned.onInfo(InputInfo(config, intrinsics, null))
        alignedController.inputChanged(InputStatus.READY)

        assertTrue(alignedController.start())
        poseAndFrame(aligned, 0f)
        aligned.pipeline!!.drain()
        assertEquals(intrinsics, stages.single().first)
        assertEquals(1, stages.single().second.calls)

        alignedController.stop()
        alignedController.newCapture()
        assertTrue(alignedController.start())
        assertEquals("New capture starts again with a fresh stage", 2, stages.size)
    }

    @Test
    fun alignmentGetsPinholeIntrinsicsForUndistortedKeyframes() {
        val asked = mutableListOf<StreamMessage.CameraIntrinsics>()
        lateinit var aligned: CaptureCoordinator
        val alignedController = SessionController({ nowMs }, autostart = false) { aligned.onPhaseChanged(it) }
        aligned = newCoordinator(alignedController, autostart = false, alignmentFactory = { k -> asked += k; null }) { depth }
        val distorted = intrinsics.copy(distortion = Distortion(-0.2f, 0.05f, 0f, 0f, 0f))
        aligned.onInfo(InputInfo(config, distorted, null))
        alignedController.inputChanged(InputStatus.READY)

        assertTrue(alignedController.start())
        assertEquals(listOf(intrinsics), asked)
    }

    // Saving the model

    private val saving = CaptureCoordinator.SaveState.Saving

    /** Waits for the listener's latest save state to be one that [matches]. */
    private fun awaitSaveState(matches: (CaptureCoordinator.SaveState) -> Boolean): CaptureCoordinator.SaveState {
        val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5)
        while (System.nanoTime() < deadline) {
            listener.saveStates.lastOrNull()?.takeIf(matches)?.let { return it }
            Thread.sleep(5)
        }
        throw AssertionError("No such save state; they were ${listener.saveStates}")
    }

    private fun awaitSaved() = awaitSaveState { it is CaptureCoordinator.SaveState.Saved } as CaptureCoordinator.SaveState.Saved

    /** Captures keyframes at each of [xs] (metres apart enough to all be keyframes), waiting for each to be fused. */
    private fun captureKeyframes(vararg xs: Float) {
        for (x in xs) {
            poseAndFrame(coordinator, x)
            coordinator.pipeline!!.drain()
        }
    }

    private fun startAndCapture(vararg xs: Float) {
        coordinator.onInfo(InputInfo(config, intrinsics, StreamMessage.SessionInfo(0f, 0f, 1f, "TUM test")))
        startCapture()
        captureKeyframes(*xs)
    }

    @Test
    fun stopSavesTheModelAsPlyAndJson() {
        startAndCapture(0f, 0.2f, 0.4f)
        nowMs += 2_500
        controller.stop()

        val saved = awaitSaved()
        assertEquals(CaptureCoordinator.SaveState.Saved("room-2026-10-23-1432.ply"), saved)
        assertEquals("Done shows Saving… first", listOf(saving, saved), listener.saveStates.toList())

        val ply = File(models, "room-2026-10-23-1432.ply").readBytes().toString(Charsets.ISO_8859_1)
        assertTrue(ply.contains("element vertex 3\n"))
        val json = JSONObject(File(models, "room-2026-10-23-1432.json").readText())
        assertEquals("test-1.0", json.getString("app_version"))
        assertEquals("TUM test", json.getString("source"))
        assertEquals("2026-10-23T14:32:05", json.getString("started_at"))
        assertEquals(2.5, json.getDouble("duration_s"), 1e-9)
        assertEquals(3, json.getInt("points"))
        assertEquals(0, json.getInt("skipped_candidates"))
        assertEquals("cpu", json.getString("processor"))
        assertEquals("classroom", json.getJSONObject("settings").getString("room_size"))
        assertEquals(640, json.getJSONObject("intrinsics").getInt("width"))
        assertEquals(1.0, json.getJSONArray("world_up").getDouble(2), 0.0)
        val keyframes = json.getJSONArray("keyframes")
        assertEquals(listOf(0L, 20L, 40L), List(3) { Math.round(keyframes.getJSONObject(it).getJSONArray("position").getDouble(0) * 100) })
        assertTrue(keyframes.getJSONObject(0).isNull("per_keyframe_scale"))
        assertEquals(1.0, keyframes.getJSONObject(0).getDouble("scale_applied"), 0.0)
        assertTrue(keyframes.getJSONObject(0).getJSONObject("timings_ms").has("depth"))
    }

    @Test
    fun savedKeyframesCarryTheScalesApplied() {
        lateinit var aligned: CaptureCoordinator
        val alignedController = SessionController({ nowMs }, autostart = false) { aligned.onPhaseChanged(it) }
        aligned = newCoordinator(alignedController, autostart = false, alignmentFactory = { CountingStage() }) { depth }
        aligned.onInfo(InputInfo(config, intrinsics, null))
        alignedController.inputChanged(InputStatus.READY)
        assertTrue(alignedController.start())
        poseAndFrame(aligned, 0f)
        aligned.pipeline!!.drain()
        alignedController.stop()
        awaitSaved()

        val json = JSONObject(File(models, "room-2026-10-23-1432.json").readText())
        assertEquals("unknown", json.getString("source"))
        assertEquals(1.1, json.getJSONArray("keyframes").getJSONObject(0).getDouble("scale_applied"), 1e-9)
    }

    @Test
    fun aFrameBeingChosenWhenStopIsPressedIsNotFusedAfterwards() {
        // Reading the clock is part of considering a frame, on the decoder's thread: hold it there.
        val inConsider = CountDownLatch(1)
        val release = CountDownLatch(1)
        val hold = AtomicBoolean(false)
        lateinit var c: CaptureCoordinator
        val cController = SessionController({ nowMs }, autostart = false) { c.onPhaseChanged(it) }
        c = newCoordinator(cController, autostart = false, clock = {
            if (hold.get()) {
                inConsider.countDown()
                assertTrue(release.await(5, TimeUnit.SECONDS))
            }
            nowMs
        }) { depth }
        c.onInfo(InputInfo(config, intrinsics, null))
        cController.inputChanged(InputStatus.READY)
        assertTrue(cController.start())
        poseAndFrame(c, 0f)
        c.pipeline!!.drain()

        hold.set(true)
        val late = pose(1f)
        c.onPose(late)
        val decoder = thread { c.onFrame(DecodedFrame(frameImage, late.timestampUs)) }
        assertTrue(inConsider.await(5, TimeUnit.SECONDS))
        cController.stop()
        awaitSaved()
        release.countDown()
        decoder.join(5_000)

        c.pipeline!!.drain()
        assertEquals("nothing is fused once Stop was pressed", listOf(0L), fusedXsCm())
        assertEquals(1, c.pipeline!!.fusedCount)
        val ply = File(models, "room-2026-10-23-1432.ply").readBytes().toString(Charsets.ISO_8859_1)
        assertTrue("and the saved model is the one Stop froze", ply.contains("element vertex 1\n"))
    }

    @Test
    fun withAutoSaveOffTheSaveButtonSaves() {
        lateinit var manual: CaptureCoordinator
        val manualController = SessionController({ nowMs }, autostart = false) { manual.onPhaseChanged(it) }
        manual = newCoordinator(manualController, autostart = false, settings = ReconSettings(saveEachModel = false)) { depth }
        manual.onInfo(InputInfo(config, intrinsics, null))
        manualController.inputChanged(InputStatus.READY)
        assertTrue(manualController.start())
        poseAndFrame(manual, 0f)
        manual.pipeline!!.drain()

        manualController.stop()
        awaitSaveState { it == CaptureCoordinator.SaveState.Unsaved }
        assertFalse("nothing is written until Save is pressed", models.exists())

        manual.saveModel()
        val saved = awaitSaved()
        assertEquals(listOf(CaptureCoordinator.SaveState.Unsaved, saving, saved), listener.saveStates.toList())
        assertTrue(File(models, saved.fileName).exists())

        manual.saveModel()
        Thread.sleep(50)
        assertEquals("Save does nothing once the model is saved", 3, listener.saveStates.size)
    }

    @Test
    fun failedSaveReportsAndRetrySaves() {
        startAndCapture(0f)
        models.writeText("in the way") // a file where the folder should be
        controller.stop()
        val failed = awaitSaveState { it is CaptureCoordinator.SaveState.Failed } as CaptureCoordinator.SaveState.Failed
        assertTrue(failed.message.isNotBlank())

        assertTrue(models.delete())
        coordinator.saveModel()
        val saved = awaitSaved()
        assertEquals(listOf(saving, failed, saving, saved), listener.saveStates.toList())
        assertTrue(File(models, saved.fileName).exists())
    }

    @Test
    fun aModelThatCantBeReadOutIsReportedAndRetried() {
        startAndCapture(0f)
        fusions.single().failingReadOuts = 1
        controller.stop()
        val failed = awaitSaveState { it is CaptureCoordinator.SaveState.Failed }
        assertEquals(CaptureCoordinator.SaveState.Failed("simulated extract failure"), failed)
        assertFalse("nothing is left half-written", models.exists())

        coordinator.saveModel()
        val saved = awaitSaved()
        assertTrue(File(models, saved.fileName).exists())
    }

    @Test
    fun aSaveThatRunsOutOfMemoryIsReportedAndRetried() {
        startAndCapture(0f)
        fusions.single().readOutError = { OutOfMemoryError("Failed to allocate") }
        fusions.single().failingReadOuts = 1
        controller.stop()
        val failed = awaitSaveState { it is CaptureCoordinator.SaveState.Failed }
        assertEquals(CaptureCoordinator.SaveState.Failed(ModelSaver.OUT_OF_MEMORY), failed)
        assertFalse("nothing is left half-written", models.exists())

        coordinator.saveModel()
        val saved = awaitSaved()
        assertTrue(File(models, saved.fileName).exists())
    }

    @Test
    fun theSavedRecordDescribesTheInputAsItWasAtStart() {
        lateinit var manual: CaptureCoordinator
        val manualController = SessionController({ nowMs }, autostart = false) { manual.onPhaseChanged(it) }
        manual = newCoordinator(manualController, autostart = false, settings = ReconSettings(saveEachModel = false)) { depth }
        manual.onInfo(InputInfo(config, intrinsics, StreamMessage.SessionInfo(0f, 0f, 1f, "TUM test")))
        manualController.inputChanged(InputStatus.READY)
        assertTrue(manualController.start())
        poseAndFrame(manual, 0f)
        manual.pipeline!!.drain()
        manualController.stop()
        awaitSaveState { it == CaptureCoordinator.SaveState.Unsaved }

        // A different source connects while Done waits for Save.
        manual.onConnected()
        manual.onInfo(
            InputInfo(
                StreamMessage.Config(320, 240, 90),
                StreamMessage.CameraIntrinsics(267.7f, 269.6f, 160f, 123.8f, null),
                StreamMessage.SessionInfo(0f, -1f, 0f, "Other source"),
            ),
        )
        manual.saveModel()
        val json = JSONObject(File(models, awaitSaved().fileName.replace(".ply", ".json")).readText())
        assertEquals("TUM test", json.getString("source"))
        assertEquals(1.0, json.getJSONArray("world_up").getDouble(2), 0.0)
        assertEquals(640, json.getJSONObject("intrinsics").getInt("width"))
        assertEquals(480, json.getJSONObject("intrinsics").getInt("height"))
        assertEquals(535.4, json.getJSONObject("intrinsics").getDouble("fx"), 1e-3)
    }

    @Test
    fun theMemoryBudgetComesFromTheConstructor() {
        lateinit var small: CaptureCoordinator
        val smallController = SessionController({ nowMs }, autostart = false) { small.onPhaseChanged(it) }
        small = newCoordinator(smallController, autostart = false, memoryBudgetBytes = 50L shl 20) { depth }
        small.onInfo(InputInfo(config, intrinsics, null))
        smallController.inputChanged(InputStatus.READY)
        assertTrue(smallController.start())
        assertEquals(50L shl 20, fusionSettings.single().memoryBudgetBytes)
    }

    @Test
    fun aSaverThatFailsOnceIsReportedAndRetried() {
        // What the fail_save launch extra does: only the first file opened fails.
        val failed = AtomicBoolean(false)
        lateinit var flaky: CaptureCoordinator
        val flakyController = SessionController({ nowMs }, autostart = false) { flaky.onPhaseChanged(it) }
        flaky = newCoordinator(
            flakyController, autostart = false,
            saverFactory = { dir ->
                ModelSaver(dir) { file ->
                    if (failed.compareAndSet(false, true)) throw IOException("Simulated save failure")
                    FileOutputStream(file)
                }
            },
        ) { depth }
        flaky.onInfo(InputInfo(config, intrinsics, null))
        flakyController.inputChanged(InputStatus.READY)
        assertTrue(flakyController.start())
        poseAndFrame(flaky, 0f)
        flaky.pipeline!!.drain()
        flakyController.stop()

        val failure = awaitSaveState { it is CaptureCoordinator.SaveState.Failed }
        assertEquals(CaptureCoordinator.SaveState.Failed("Simulated save failure"), failure)
        flaky.saveModel()
        val saved = awaitSaved()
        assertTrue(File(models, saved.fileName).exists())
    }

    @Test
    fun saveDoesNothingBeforeStopOrAfterNewCapture() {
        startAndCapture(0f)
        coordinator.saveModel()
        assertEquals(emptyList<CaptureCoordinator.SaveState>(), listener.saveStates.toList())
        controller.stop()
        awaitSaved()

        controller.newCapture()
        assertEquals("a discarded capture has no save state", CaptureCoordinator.SaveState.None, listener.saveStates.last())
        coordinator.saveModel()
        assertEquals(CaptureCoordinator.SaveState.None, listener.saveStates.last())
    }

    @Test
    fun aSecondCaptureInTheSameMinuteGetsASuffix() {
        startAndCapture(0f)
        controller.stop()
        assertEquals("room-2026-10-23-1432.ply", awaitSaved().fileName)
        controller.newCapture()

        assertTrue(controller.start())
        captureKeyframes(0f)
        controller.stop()
        awaitSaveState { it == CaptureCoordinator.SaveState.Saved("room-2026-10-23-1432-2.ply") }
        assertTrue(File(models, "room-2026-10-23-1432-2.json").exists())
    }

    @Test
    fun saveDepthDumpsEachKeyframesUnscaledDepth() {
        lateinit var dumping: CaptureCoordinator
        val dumpingController = SessionController({ nowMs }, autostart = false) { dumping.onPhaseChanged(it) }
        dumping = newCoordinator(dumpingController, autostart = false, alignmentFactory = { CountingStage() }, saveDepth = true) { depth }
        dumping.onInfo(InputInfo(config, intrinsics, null))
        dumpingController.inputChanged(InputStatus.READY)
        assertTrue(dumpingController.start())
        val timestamps = listOf(0f, 0.2f).map { x ->
            val p = pose(x)
            dumping.onPose(p)
            dumping.onFrame(DecodedFrame(frameImage, p.timestampUs))
            dumping.pipeline!!.drain()
            p.timestampUs
        }
        dumpingController.stop()
        awaitSaved()

        val dir = File(models, "room-2026-10-23-1432-depth")
        assertEquals(timestamps.map { "$it.f32" }.toSet() + "frames.json", dir.list()!!.toSet())
        // The fake model's canonical depth is 2.0 and the stage scales by 1.1; the dump is before the scale.
        val metric = ByteBuffer.wrap(File(dir, "${timestamps[0]}.f32").readBytes()).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer()
        val expected = 2f * (535.4f * 448f / 64f) * (616f / 448f) / 1000f
        assertEquals(expected, metric.get(224 * 448 + 224), expected * 1e-3f)
        val frames = JSONArray(File(dir, "frames.json").readText())
        assertEquals(timestamps, List(2) { frames.getJSONObject(it).getLong("t_us") })
        assertEquals(1.1, frames.getJSONObject(0).getDouble("scale_applied"), 1e-9)
    }

    @Test
    fun noDepthIsSavedUnlessAsked() {
        startAndCapture(0f)
        controller.stop()
        awaitSaved()
        assertEquals(setOf("room-2026-10-23-1432.ply", "room-2026-10-23-1432.json"), models.list()!!.toSet())
    }

    // Run logs

    /** The app's external files, where run folders go. */
    private val files by lazy { File(folder.root, "files") }

    private val runsDir: File get() = File(files, RunFiles.RUNS_DIR)

    private val sent: MutableList<StreamMessage> = Collections.synchronizedList(mutableListOf())

    private fun loggerThreads() = Thread.getAllStackTraces().keys.filter { it.isAlive && it.name in setOf("run-logger", "run-utilization") }

    /** A controller and coordinator pair with Logging [on] in the settings, whose run logs go to [files]. */
    private fun withLogging(on: Boolean, freeBytes: (File) -> Long = { 10L shl 30 }): Triple<SessionController, CaptureCoordinator, CaptureLogging> {
        lateinit var target: CaptureCoordinator
        val c = SessionController({ nowMs }, autostart = false, logging = { on }) { target.onPhaseChanged(it) }
        val logging = CaptureLogging({ files }, System::nanoTime, { startedAt.atOffset(ZoneOffset.UTC) }, "test-1.0", freeBytes = freeBytes)
        target = newCoordinator(c, autostart = false, settings = ReconSettings(logging = on), logging = logging) { depth }
        return Triple(c, target, logging)
    }

    /** Connects glasses that send motion data, for which the phone has no calibration. */
    private fun connectGlasses(c: SessionController, target: CaptureCoordinator): com.example.reconstruction.input.StreamSession {
        target.onConnected()
        target.onDownlinkOpened { sent += it; true }
        val session = target.newSession { _, _, _ -> NoDecoder }
        session.handle(StreamMessage.DeviceInfo("""{"model":"Inmo Air2","deviceId":"glasses-1","imu":true}"""))
        target.tick()
        assertEquals(InputStatus.NEEDS_CALIBRATION, c.state.input)
        return session
    }

    @Test
    fun loggingOffCreatesNoRunFolder() {
        val (c, target, logging) = withLogging(on = false)
        target.onConnected()
        target.onRawMessage(config, 1)
        target.onInfo(InputInfo(config, intrinsics, null))
        c.inputChanged(InputStatus.READY)
        assertTrue(c.start())
        assertFalse(logging.active)
        assertTrue(loggerThreads().isEmpty())
        poseAndFrame(target, 0f)
        target.pipeline!!.drain()
        c.stop()
        awaitSaveState { it is CaptureCoordinator.SaveState.Saved }
        target.close()

        assertFalse(files.exists())
        assertTrue(loggerThreads().isEmpty())
    }

    @Test
    fun recordOnlyStartsGlassesButNoPipeline() {
        val (c, target, logging) = withLogging(on = true)
        val session = connectGlasses(c, target)
        assertFalse("no calibration: Start can't", c.state.canStart)
        assertTrue(c.canRecordOnly)

        assertTrue(c.startRecordOnly())
        val start = sent.filterIsInstance<StreamMessage.StartCapture>().single()
        assertEquals("the configured stream settings", ReconSettings().stream, start.settings)
        assertEquals(start.runId, target.glasses.activeRunId)
        assertEquals(start.runId, logging.lastRunName)
        assertNull("no pipeline", target.pipeline)
        assertNull("no tracker", target.tracking)
        assertTrue("no fusion", fusions.isEmpty())

        // The glasses' stream is logged, and nothing is made of it.
        session.handle(config)
        session.handle(StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67)))
        session.handle(StreamMessage.Frame(true, 1_000, ByteArray(10)))
        target.onFrame(DecodedFrame(frameImage, 1_000))
        assertNull(target.pipeline)

        c.stop()
        assertEquals(Phase.DONE, c.state.phase)
        assertTrue(c.state.recordOnly)
        assertEquals(StreamMessage.StopCapture(start.runId), sent.last { it !is StreamMessage.ClockPing })
        assertEquals("no model to save", CaptureCoordinator.SaveState.None, listener.saveStates.lastOrNull() ?: CaptureCoordinator.SaveState.None)
        target.close()

        val dir = File(runsDir, start.runId)
        val json = JSONObject(File(dir, RunFiles.RUN_JSON).readText())
        assertEquals(start.runId, json.getString("runId"))
        assertTrue(json.getBoolean("recordOnly"))
        assertEquals("glasses-1", json.getJSONObject("deviceInfo").getString("deviceId"))
        for (kind in LogKind.values()) assertEquals(kind.header, File(dir, kind.file).readLines().first())
        // DeviceInfo came before Start; the rest after.
        assertEquals(listOf("7", "1", "2", "3"), File(dir, RunFiles.STREAM_INDEX).readLines().drop(1).map { it.split(",")[1] })
        assertEquals(listOf("received", "decoded"), File(dir, LogKind.PHONE_TIMING.file).readLines().drop(1).map { it.split(",")[1] })
    }

    @Test
    fun recordOnlyUnavailableWhenLoggingOff() {
        val (c, target, _) = withLogging(on = false)
        connectGlasses(c, target)

        assertFalse(c.canRecordOnly)
        assertFalse(c.startRecordOnly())
        assertEquals(Phase.READY, c.state.phase)
        assertTrue(sent.none { it is StreamMessage.StartCapture })
        target.close()
        assertFalse(files.exists())
    }

    @Test
    fun lowStorageStopsTheLogAndTheCaptureCarriesOn() {
        val (c, target, logging) = withLogging(on = true, freeBytes = { 1L shl 20 })
        target.onConnected()
        val session = target.newSession { _, _, _ -> NoDecoder }
        session.handle(config)
        session.handle(intrinsics)
        session.handle(pose(5f))
        target.tick()
        assertTrue(c.start())
        val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5)
        while (!logging.stoppedForStorage) {
            assertTrue("logging stopped", System.nanoTime() < deadline)
            Thread.sleep(2)
        }
        target.tick()
        assertTrue("the banner says so", c.state.loggingStopped)

        poseAndFrame(target, 0f)
        target.pipeline!!.drain()
        assertEquals(Phase.CAPTURING, c.state.phase)
        assertEquals("the model still grows", listOf(0L), fusedXsCm())
        c.stop()
        awaitSaveState { it is CaptureCoordinator.SaveState.Saved }
        target.close()
        val json = JSONObject(File(File(runsDir, logging.lastRunName!!), RunFiles.RUN_JSON).readText())
        assertTrue(json.getBoolean("stoppedForStorage"))
    }

    @Test
    fun theLogEndsOnceTheLastKeyframeIsFused() {
        val (c, target, logging) = withLogging(on = true)
        target.onConnected()
        val session = target.newSession { _, _, _ -> NoDecoder }
        session.handle(config)
        session.handle(intrinsics)
        session.handle(pose(5f))
        target.tick()
        assertTrue(c.start())
        val gate = CountDownLatch(1).also { depth.gate = it }
        poseAndFrame(target, 0f)
        depth.awaitEntered()

        c.stop()
        assertTrue("the log waits for the keyframe in progress", logging.active)
        gate.countDown()
        awaitSaveState { it is CaptureCoordinator.SaveState.Saved }
        assertFalse(logging.active)
        target.close()

        val dir = File(runsDir, logging.lastRunName!!)
        val stages = File(dir, LogKind.PHONE_TIMING.file).readLines().drop(1).map { it.split(",")[1] }
        assertEquals(listOf("decoded", "keyframe", "depth_done", "aligned", "fused", "shown"), stages)
        assertEquals("its model update is in the log", 2, File(dir, LogKind.MODEL.file).readLines().size)
    }

    @Test
    fun theLogOpensBeforeStartCaptureGoesOut() {
        val (c, target, logging) = withLogging(on = true)
        lateinit var session: com.example.reconstruction.input.StreamSession
        var sentNs = 0L
        target.onConnected()
        target.onDownlinkOpened { m ->
            sent += m
            if (m is StreamMessage.StartCapture) {
                sentNs = System.nanoTime()
                // The glasses answer at once, before the phone has finished starting.
                session.handle(StreamMessage.CaptureStatus(CaptureState.STARTING, m.runId, ""))
            }
            true
        }
        session = target.newSession { _, _, _ -> NoDecoder }
        session.handle(StreamMessage.DeviceInfo("""{"model":"Inmo Air2","deviceId":"glasses-1","imu":true}"""))
        target.tick()
        val beforeNs = System.nanoTime()
        assertTrue(c.startRecordOnly())
        c.stop()
        target.close()

        val dir = File(runsDir, logging.lastRunName!!)
        assertEquals(
            "the glasses' first answer is in stream.bin, after the set-up",
            listOf("7", "12"), File(dir, RunFiles.STREAM_INDEX).readLines().drop(1).map { it.split(",")[1] },
        )
        val events = File(dir, LogKind.EVENTS.file).readLines().drop(1).map { it.split(",") }
        assertEquals(listOf("phase", "CAPTURING"), events[0].drop(1))
        assertEquals("capture_status", events[1][1])
        assertTrue("the phase is logged as StartCapture goes out", events[0][0].toLong() in beforeNs..sentNs)
        val startNs = JSONObject(File(dir, RunFiles.RUN_JSON).readText()).getJSONObject("start").getLong("phoneNs")
        assertTrue("run.json's start is no later than StartCapture", startNs in beforeNs..sentNs)
    }

    @Test
    fun anUnloggedCapturesLateFinishLeavesTheNextRunsLogAlone() {
        var logOn = false
        val folderWanted = CountDownLatch(1)
        val saves = Semaphore(0)
        lateinit var target: CaptureCoordinator
        val c = SessionController({ nowMs }, autostart = false, logging = { logOn }) { target.onPhaseChanged(it) }
        val logging = CaptureLogging({ files }, System::nanoTime, { startedAt.atOffset(ZoneOffset.UTC) }, "test-1.0")
        target = CaptureCoordinator(
            { nowMs }, c, listener, direct, { depth }, { ReconSettings(logging = logOn) }, autostart = false,
            fusionFactory = { FakeFusion().also { fusions += it } },
            // A capture's finish asks for the models folder for its depth index, after the pipeline is idle
            // and before it ends its log: holding it there keeps that capture finishing.
            modelsDir = {
                assertTrue(folderWanted.await(5, TimeUnit.SECONDS))
                models
            },
            saveDepth = true,
            wallClock = { startedAt },
            saverFactory = { dir -> ModelSaver(dir).also { saves.release() } },
            logging = logging,
        ).also { coordinators += it }
        target.onConnected()
        val session = target.newSession { _, _, _ -> NoDecoder }
        session.handle(config)
        session.handle(intrinsics)
        session.handle(pose(5f))
        target.tick()

        assertTrue(c.start()) // not logged
        assertNull(logging.lastRunName)
        c.stop() // its finish waits for the folder
        c.newCapture()
        logOn = true
        assertTrue(c.start()) // logged
        val logged = logging.lastRunName!!

        folderWanted.countDown()
        assertTrue("the first capture finished", saves.tryAcquire(5, TimeUnit.SECONDS))
        assertTrue("the newer run is still logged", logging.active)
        assertEquals(logged, logging.lastRunName)
    }
}
