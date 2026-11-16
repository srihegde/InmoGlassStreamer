package com.example.reconstruction.glassesview

import com.example.reconstruction.capture.CaptureCoordinator
import com.example.reconstruction.fusion.BlockPoints
import com.example.reconstruction.fusion.Fusion
import com.example.reconstruction.fusion.IntegrateOutcome
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.depth.ModelIntrinsics
import com.example.reconstruction.input.Downlink
import com.example.reconstruction.input.InputInfo
import com.example.reconstruction.input.InputKind
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.input.StreamSession
import com.example.reconstruction.link.ClockSample
import com.example.reconstruction.logging.CaptureLogging
import com.example.reconstruction.pipeline.FakeDepthModel
import com.example.reconstruction.session.SessionController
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.video.FrameSink
import com.example.reconstruction.viewer.SceneSnapshot
import com.example.streamcore.I420Frame
import com.example.streamcore.ModelState
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.time.LocalDateTime
import java.time.ZoneOffset
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executor
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit

/**
 * Done's Send to glasses, Close on glasses and the glasses' answers, through [CaptureCoordinator]. Work the
 * coordinator posts to the main thread is queued and run on the test's thread, which stands in for it, so
 * every call to the model sender is made there, as in the app.
 */
class SendFlowTest {
    private class FakeListener : CaptureCoordinator.Listener {
        val saveStates: MutableList<CaptureCoordinator.SaveState> = CopyOnWriteArrayList()
        val sendStates: MutableList<SendState> = CopyOnWriteArrayList()
        override fun onScene(scene: SceneSnapshot) = Unit
        override fun onInsetFrame(frame: I420Frame) = Unit
        override fun onInputStatus(status: InputStatus, noPosesForMs: Long) = Unit
        override fun onStats(keyframes: Int, points: Int) = Unit
        override fun onSaveState(state: CaptureCoordinator.SaveState) {
            saveStates += state
        }
        override fun onSendState(state: SendState) {
            sendStates += state
        }
    }

    /**
     * A volume holding [points] distinct points on a 1 cm grid, [BLOCK_POINTS] to a block. While [gate] is
     * set, reading a block waits for it to open, once [entered] has been counted down.
     */
    private class ManyPointsFusion(private val points: Int) : Fusion {
        @Volatile var gate: CountDownLatch? = null
        val entered = CountDownLatch(1)

        override fun filterDepth(depth: FloatArray, width: Int, height: Int) = Unit
        override fun integrate(depth: FloatArray, rgb: ByteArray, k: ModelIntrinsics, cameraToWorld: Pose) = IntegrateOutcome(0, false)
        override fun takeChangedBlocks() = LongArray(0)
        override fun blockKeys() = LongArray(blockCount) { it.toLong() }
        override val blockCount: Int get() = (points + BLOCK_POINTS - 1) / BLOCK_POINTS
        override fun clear() = Unit
        override fun close() = Unit

        override fun extractBlock(key: Long): BlockPoints {
            gate?.let {
                entered.countDown()
                assertTrue("the test never opened the gate", it.await(20, TimeUnit.SECONDS))
            }
            val first = key.toInt() * BLOCK_POINTS
            val n = minOf(BLOCK_POINTS, points - first)
            val positions = FloatArray(3 * n)
            for (j in 0 until n) {
                val i = first + j
                positions[3 * j] = (i % 100) * 0.01f
                positions[3 * j + 1] = (i / 100 % 100) * 0.01f
                positions[3 * j + 2] = (i / 10_000) * 0.01f
            }
            return BlockPoints(key, positions, FloatArray(3 * n), ByteArray(3 * n) { 100 })
        }
    }

    private object NoDecoder : FrameSink {
        override fun decode(frame: StreamMessage.Frame) = true
        override fun close() = Unit
    }

    @get:Rule val folder = TemporaryFolder()

    private val listener = FakeListener()
    /** What went down to the glasses; the link's timer adds its pings from its own thread. */
    private val sent: MutableList<StreamMessage> = CopyOnWriteArrayList()

    /** The "main thread": what the coordinator posts waits here until the test runs it. */
    private val mainQueue = LinkedBlockingQueue<Runnable>()
    private val mainThread = Executor { mainQueue.add(it) }
    private val fusions: MutableList<ManyPointsFusion> = CopyOnWriteArrayList()
    private val startedAt = LocalDateTime.of(2026, 11, 15, 10, 0, 0)
    @Volatile private var nowNs = 1_000_000_000L
    private val coordinators = mutableListOf<CaptureCoordinator>()

    private val config = StreamMessage.Config(640, 480, 0)
    private val intrinsics = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)

    @After
    fun closeCoordinators() = coordinators.forEach(CaptureCoordinator::close)

    /** A controller and coordinator pair whose captures hold [points] points. */
    private fun newPair(
        points: Int = 1_000,
        settings: ReconSettings = ReconSettings(input = InputKind.GLASSES),
        settingsNow: (() -> ReconSettings)? = null,
    ): Pair<SessionController, CaptureCoordinator> {
        lateinit var target: CaptureCoordinator
        val c = SessionController({ 5_000L }, autostart = false, logging = { settings.logging }) { target.onPhaseChanged(it) }
        val logging = CaptureLogging({ File(folder.root, "files") }, { nowNs }, { startedAt.atOffset(ZoneOffset.UTC) }, "test-1.0")
        target = CaptureCoordinator(
            { 5_000L }, c, listener, mainThread, { FakeDepthModel() }, { settingsNow?.invoke() ?: settings }, autostart = false,
            fusionFactory = { ManyPointsFusion(points).also { fusions += it } },
            modelsDir = { File(folder.root, "models") },
            appVersion = "test-1.0",
            wallClock = { startedAt },
            pointBudget = Int.MAX_VALUE,
            nanoClock = { nowNs },
            logging = logging,
        ).also { coordinators += it }
        return c to target
    }

    /** The downlink [connect] opened last. */
    private var lastDownlink: Downlink? = null

    private fun connect(target: CaptureCoordinator): StreamSession {
        target.onConnected()
        val downlink = Downlink { sent += it; true }
        lastDownlink = downlink
        target.onDownlinkOpened(downlink)
        runPosted()
        return target.newSession { _, _, _ -> NoDecoder }
    }

    /** Start, Stop and wait for the model to be saved; returns its file name. */
    private fun captureAndSave(c: SessionController, target: CaptureCoordinator): String {
        target.onInfo(InputInfo(config, intrinsics, StreamMessage.SessionInfo(0f, 0f, 1f, "test")))
        c.inputChanged(InputStatus.READY)
        assertTrue(c.start())
        c.stop()
        return (await("saved") { listener.saveStates.lastOrNull() as? CaptureCoordinator.SaveState.Saved }).fileName
    }

    private fun <T : Any> await(what: String, get: () -> T?): T {
        val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(20)
        while (System.nanoTime() < deadline) {
            get()?.let { return it }
            Thread.sleep(5)
        }
        throw AssertionError("Timed out waiting for $what; sent ${sent.map { it.javaClass.simpleName }}, states ${listener.sendStates}")
    }

    /** Runs what has been posted to the "main thread", here. */
    private fun runPosted() {
        while (true) (mainQueue.poll() ?: return).run()
    }

    /** Waits for something to be posted to the "main thread", then runs it and whatever else has been posted. */
    private fun awaitPosted() {
        val first = mainQueue.poll(20, TimeUnit.SECONDS) ?: throw AssertionError("Nothing was posted to the main thread")
        first.run()
        runPosted()
    }

    /** Send to glasses, waiting for the model to be prepared and sent; returns the header that went down. */
    private fun send(target: CaptureCoordinator): StreamMessage.ModelHeader {
        val headers = sent.count { it is StreamMessage.ModelHeader }
        target.sendModelToGlasses()
        awaitPosted()
        val all = sent.filterIsInstance<StreamMessage.ModelHeader>()
        assertEquals("one more header", headers + 1, all.size)
        return all.last()
    }

    /** A message from the glasses, and what the coordinator posts for it. */
    private fun StreamSession.receive(m: StreamMessage) {
        handle(m)
        runPosted()
    }

    private fun chunks() = sent.filterIsInstance<StreamMessage.ModelChunk>()

    @Test
    fun sendThinsToSettingAndStartsTransfer() {
        val (c, target) = newPair(points = 150_000, settings = ReconSettings(input = InputKind.GLASSES, pointsToGlasses = 100_000))
        connect(target)
        val fileName = captureAndSave(c, target)
        assertTrue(target.canSendToGlasses)

        target.sendModelToGlasses()
        assertEquals("the line shows 0% while the model is thinned", listOf(SendState.Sending(0, null)), listener.sendStates.toList())
        assertFalse("Send is disabled while the model is thinned", target.canSendToGlasses)
        awaitPosted()
        val header = sent.filterIsInstance<StreamMessage.ModelHeader>().single()
        assertTrue("${header.pointCount} points", header.pointCount in 1..100_000)
        assertEquals(header.pointCount * 9, header.payloadBytes)
        assertEquals(fileName, header.sourceName)
        assertEquals(listOf(0f, 0f, 1f), header.up.toList())
        assertEquals(StreamProtocol.MODEL_WINDOW_CHUNKS, chunks().size)
        assertTrue(chunks().all { it.transferId == header.transferId })
        assertEquals(SendState.Sending(0, null), listener.sendStates.last())
        assertFalse("Send is disabled while sending", target.canSendToGlasses)
    }

    @Test
    fun frontFallsBackToWorldXWithoutKeyframes() {
        val (c, target) = newPair()
        connect(target)
        captureAndSave(c, target)
        val header = send(target)
        assertEquals("up is z, so world x is already flat", listOf(1f, 0f, 0f), header.front.toList())
    }

    /** Sends, and while the model is being thinned does [cancel]; then lets the thinning finish. */
    private fun cancelWhileThinning(cancel: (SessionController, CaptureCoordinator) -> Unit) {
        val (c, target) = newPair()
        connect(target)
        captureAndSave(c, target)
        val fusion = fusions.single()
        val gate = CountDownLatch(1)
        fusion.gate = gate
        target.sendModelToGlasses()
        assertTrue(fusion.entered.await(20, TimeUnit.SECONDS))

        cancel(c, target)
        gate.countDown()
        Thread.getAllStackTraces().keys.filter { it.name == "model-prepare" }.forEach { it.join(20_000) }
        assertTrue("the cancelled send posts nothing", mainQueue.isEmpty())
        assertTrue(sent.none { it is StreamMessage.ModelHeader })
    }

    @Test
    fun newCaptureWhileThinningSendsNothing() {
        cancelWhileThinning { c, _ -> c.newCapture() }
        assertEquals(listOf(SendState.Sending(0, null), SendState.Idle), listener.sendStates.toList())
    }

    @Test
    fun closingWhileThinningPostsNothing() {
        // close() waits for the capture's teardown, not for the thinning.
        cancelWhileThinning { _, target -> target.close() }
    }

    @Test
    fun transferIdsAreNewForEachSend() {
        val (c, target) = newPair()
        val session = connect(target)
        captureAndSave(c, target)
        val first = send(target)
        session.receive(StreamMessage.ModelStatus(first.transferId, ModelState.RECEIVED, 0, 1L, ""))
        assertTrue("Send again once the model is on the glasses", target.canSendToGlasses)

        val second = send(target)
        assertTrue(first.transferId != second.transferId)
    }

    @Test
    fun sendDisabledWithoutGlasses() {
        val (c, target) = newPair()
        captureAndSave(c, target)
        assertFalse(target.glassesConnected)
        assertFalse(target.canSendToGlasses)
        target.sendModelToGlasses()
        assertTrue(listener.sendStates.isEmpty())

        // A Mac replay has a downlink too, but it isn't the glasses.
        val (macController, mac) = newPair(settings = ReconSettings(input = InputKind.MAC))
        connect(mac)
        captureAndSave(macController, mac)
        assertFalse(mac.glassesConnected)
        assertFalse(mac.canSendToGlasses)
        mac.sendModelToGlasses()
        assertTrue(sent.none { it is StreamMessage.ModelHeader })
        assertTrue(listener.sendStates.isEmpty())
    }

    @Test
    fun sendUnavailableForRecordOnly() {
        val (c, target) = newPair(settings = ReconSettings(input = InputKind.GLASSES, logging = true))
        connect(target)
        c.inputChanged(InputStatus.READY)
        assertTrue(c.startRecordOnly())
        c.stop()
        assertTrue(target.glassesConnected)
        assertFalse(target.canSendToGlasses)
        target.sendModelToGlasses()
        assertTrue(sent.none { it is StreamMessage.ModelHeader })
        assertTrue(listener.sendStates.isEmpty())
    }

    @Test
    fun sendWaitsForTheModelToBeFinal() {
        val (c, target) = newPair()
        connect(target)
        target.onInfo(InputInfo(config, intrinsics, null))
        c.inputChanged(InputStatus.READY)
        assertTrue(c.start())
        assertFalse("not while capturing", target.canSendToGlasses)
    }

    @Test
    fun newCaptureClosesViewer() {
        val (c, target) = newPair()
        connect(target)
        captureAndSave(c, target)
        val header = send(target)

        c.newCapture()
        val close = sent.indexOf(StreamMessage.CloseViewer(header.transferId))
        assertTrue("CloseViewer is sent", close > sent.indexOf(header))
        assertEquals(SendState.Idle, listener.sendStates.last())

        // The next Start goes out after it.
        target.onInfo(InputInfo(config, intrinsics, null))
        c.inputChanged(InputStatus.READY)
        assertTrue(c.start())
        assertTrue(sent.indexOfLast { it is StreamMessage.StartCapture } > close)
    }

    @Test
    fun closeOnGlassesSendsCloseViewer() {
        val (c, target) = newPair()
        val session = connect(target)
        captureAndSave(c, target)
        val header = send(target)
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.RECEIVED, 0, 1L, ""))

        target.closeOnGlasses()
        assertEquals(StreamMessage.CloseViewer(header.transferId), sent.last { it !is StreamMessage.ClockPing })
        assertEquals(SendState.Idle, listener.sendStates.last())
        assertTrue(target.canSendToGlasses)
    }

    @Test
    fun uplinkStatusReachesSender() {
        // More chunks than the window holds.
        val (c, target) = newPair(points = 20_000)
        val session = connect(target)
        captureAndSave(c, target)
        val header = send(target)
        assertEquals(StreamProtocol.MODEL_WINDOW_CHUNKS, chunks().size)

        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.RECEIVING, StreamProtocol.MODEL_CHUNK_BYTES, 1L, ""))
        assertEquals("an acknowledgement lets another chunk go", StreamProtocol.MODEL_WINDOW_CHUNKS + 1, chunks().size)
        assertEquals(SendState.Sending(StreamProtocol.MODEL_CHUNK_BYTES * 100 / header.payloadBytes, null), listener.sendStates.last())

        nowNs += 2_500_000_000L
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.RECEIVED, header.payloadBytes, 2L, ""))
        val onGlasses = listener.sendStates.last() as SendState.OnGlasses
        assertEquals(header.pointCount, onGlasses.points)
        assertEquals(2_500L, onGlasses.transferMs)

        session.receive(StreamMessage.ViewerStats(header.transferId, 3L, 60f, header.pointCount))
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.PLACING, 0, 4L, ""))
        assertEquals(SendState.Placing, listener.sendStates.last())
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.PLACED, 0, 5L, ""))
        assertEquals(SendState.Placed, listener.sendStates.last())
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.TRACKING_LOST, 0, 6L, ""))
        assertEquals(SendState.TrackingLost, listener.sendStates.last())
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.FAILED, 0, 7L, "CRC mismatch"))
        assertEquals(SendState.Failed("CRC mismatch"), listener.sendStates.last())
        assertTrue("Send again after a failure", target.canSendToGlasses)
    }

    @Test
    fun silentGlassesFailTheSendWithinTenSeconds() {
        val (c, target) = newPair()
        connect(target)
        captureAndSave(c, target)
        val header = send(target)

        nowNs += 9_500_000_000L
        target.tick()
        assertTrue(listener.sendStates.last() is SendState.Sending)
        nowNs += 500_000_000L
        target.tick()
        assertEquals(SendState.Failed("Glasses stopped answering"), listener.sendStates.last())
        assertEquals("the glasses drop the stalled transfer", StreamMessage.CloseViewer(header.transferId), sent.last { it !is StreamMessage.ClockPing })
    }

    @Test
    fun droppedLinkFailsTheSend() {
        val (c, target) = newPair()
        target.onConnected()
        val downlink = com.example.reconstruction.input.Downlink { sent += it; true }
        target.onDownlinkOpened(downlink)
        runPosted()
        captureAndSave(c, target)
        send(target)

        target.onDownlinkClosed(downlink)
        runPosted()
        assertEquals(SendState.Failed("Glasses disconnected"), listener.sendStates.last())
        assertFalse(target.glassesConnected)
        assertFalse(target.canSendToGlasses)
    }

    @Test
    fun reconnectClearsTheDisconnectFailure() {
        val (c, target) = newPair()
        val session = connect(target)
        captureAndSave(c, target)
        val header = send(target)
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.RECEIVED, header.payloadBytes, 1L, ""))
        val oldDownlink = sent.size
        target.onDownlinkClosed(lastDownlink!!)
        runPosted()
        assertEquals(SendState.Failed("Glasses disconnected"), listener.sendStates.last())

        val again = CopyOnWriteArrayList<StreamMessage>()
        target.onDownlinkOpened { again += it; true }
        runPosted()

        assertEquals(SendState.Idle, listener.sendStates.last())
        assertEquals(StreamMessage.CloseViewer(header.transferId), again.single { it is StreamMessage.CloseViewer })
        assertEquals("nothing more on the old connection", oldDownlink, sent.size)
        assertTrue(target.canSendToGlasses)
    }

    @Test
    fun reconnectLeavesOtherFailuresAlone() {
        val (c, target) = newPair()
        val session = connect(target)
        captureAndSave(c, target)
        val header = send(target)
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.FAILED, 0, 1L, "CRC mismatch"))

        val again = CopyOnWriteArrayList<StreamMessage>()
        target.onDownlinkOpened { again += it; true }
        runPosted()

        assertEquals(SendState.Failed("CRC mismatch"), listener.sendStates.last())
        assertTrue(again.none { it is StreamMessage.CloseViewer })
    }

    // Logging of each send (views/<transferId>/).

    private val viewsDir: File get() = File(folder.root, "files/views")

    private fun viewDir(transferId: String) = File(viewsDir, transferId)

    private fun viewLoggerThreads() = Thread.getAllStackTraces().keys.filter { it.name == "view-logger" && it.isAlive }

    /** Waits for the logger to have written [transferId]'s view.json, which comes last. */
    private fun awaitViewJson(transferId: String): JSONObject {
        val file = File(viewDir(transferId), "view.json")
        await("view.json of $transferId") { file.takeIf { it.isFile } }
        return JSONObject(file.readText())
    }

    private fun events(transferId: String) = File(viewDir(transferId), "events.csv").readLines().drop(1).map { it.split(",").take(2) }

    private val loggingOn = ReconSettings(input = InputKind.GLASSES, logging = true, pointsToGlasses = 50_000)

    @Test
    fun nothingCreatedWhenLoggingOff() {
        val (c, target) = newPair()
        val session = connect(target)
        captureAndSave(c, target)
        val header = send(target)
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.RECEIVED, header.payloadBytes, 1L, ""))
        session.receive(StreamMessage.ViewerStats(header.transferId, 2L, 30f, header.pointCount))
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.PLACED, 0, 3L, ""))
        target.onClockSample(ClockSample(0, 1, 2, 3, 4))
        target.closeOnGlasses()
        target.close()

        assertFalse("no folder, no files", File(folder.root, "files").exists())
        assertTrue("no thread", viewLoggerThreads().isEmpty())
    }

    @Test
    fun aLoggedSendWritesItsFolder() {
        val (c, target) = newPair(points = 2_000, settings = loggingOn)
        val session = connect(target)
        val fileName = captureAndSave(c, target)
        nowNs = 10_000_000_000L
        // The model is thinned and encoded on its own thread, while the clock stands still, so the tap and the
        // sender's start are the same moment unless the clock moves between them.
        val gate = CountDownLatch(1)
        fusions.single().gate = gate
        target.sendModelToGlasses()
        assertTrue(fusions.single().entered.await(20, TimeUnit.SECONDS))
        nowNs += 700_000_000L
        gate.countDown()
        awaitPosted()
        val header = sent.filterIsInstance<StreamMessage.ModelHeader>().last()
        val id = header.transferId
        assertEquals("the folder is named for the transfer", File(viewsDir, id), viewDir(id))

        session.receive(StreamMessage.ModelStatus(id, ModelState.RECEIVING, 16, 4_000_000_000L, ""))
        nowNs += 2_500_000_000L
        session.receive(StreamMessage.ModelStatus(id, ModelState.RECEIVED, header.payloadBytes, 6_500_000_000L, ""))
        nowNs += 1_000_000_000L
        session.receive(StreamMessage.ViewerStats(id, 7L, 33.5f, header.pointCount))
        target.onClockSample(ClockSample(0, 11, 5_022, 5_023, 40))
        session.receive(StreamMessage.ModelStatus(id, ModelState.PLACED, 0, 3L, ""))
        nowNs += 1_000_000_000L
        session.receive(StreamMessage.ViewerStats(id, 8L, 29.5f, header.pointCount))
        target.closeOnGlasses()

        val json = awaitViewJson(id)
        assertEquals(id, json.getString("transferId"))
        assertEquals(fileName, json.getString("sourceModel"))
        assertEquals(2_000, json.getInt("sourcePoints"))
        assertEquals(header.pointCount, json.getInt("pointsSent"))
        assertEquals(header.payloadBytes, json.getInt("payloadBytes"))
        assertEquals("the thinning and encoding, from the tap", 700L, json.getLong("prepareMs"))
        assertEquals("the tap to RECEIVED", 3_200L, json.getLong("transferMs"))
        assertEquals("the glasses' RECEIVED less their first RECEIVING", 2_500.0, json.getDouble("glassesReceiveMs"), 0.0)
        assertEquals("placed", json.getString("outcome"))
        assertEquals(50_000, json.getJSONObject("settings").getInt("pointsToGlasses"))
        assertTrue(json.getJSONObject("settings").getBoolean("logging"))
        assertEquals("the link part only", header.payloadBytes * 8.0 / 2_500, json.getDouble("throughputKbps"), 1e-9)
        assertTrue(json.getDouble("phoneSendMs") >= 0.0)
        val fps = json.getJSONObject("renderFps")
        assertEquals(29.5, fps.getDouble("min"), 0.0)
        assertEquals(31.5, fps.getDouble("median"), 0.0)
        assertEquals("the sample that arrived during the send", 1, json.getJSONArray("clockSamples").length())
        assertEquals(11L, json.getJSONArray("clockSamples").getJSONObject(0).getLong("phoneSendNs"))

        assertEquals(
            listOf("send_started", "first_chunk", "last_chunk", "glasses_received", "placed", "viewer_closed"),
            events(id).map { it[1] },
        )
        assertEquals(
            "transferMs=2500 glassesNs=6500000000 firstReceivingGlassesNs=4000000000",
            File(viewDir(id), "events.csv").readLines().first { ",glasses_received," in it }.substringAfter("glasses_received,"),
        )
        val rows = File(viewDir(id), "render_fps.csv").readLines()
        assertEquals(
            listOf("phoneNs,glassesNs,renderFps,pointsDrawn", "14200000000,7,33.5,${header.pointCount}", "15200000000,8,29.5,${header.pointCount}"),
            rows,
        )
    }

    @Test
    fun aSendThatFailsIsLoggedAsFailed() {
        val (c, target) = newPair(points = 500, settings = loggingOn)
        val session = connect(target)
        captureAndSave(c, target)
        val header = send(target)
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.FAILED, 0, 1L, "CRC mismatch"))

        val json = awaitViewJson(header.transferId)
        assertEquals("failed", json.getString("outcome"))
        assertTrue(json.isNull("transferMs"))
        assertTrue(json.isNull("renderFps"))
        assertEquals(listOf("send_started", "first_chunk", "last_chunk", "failed"), events(header.transferId).map { it[1] })
    }

    @Test
    fun aLostLinkIsLoggedAsDisconnected() {
        val (c, target) = newPair(settings = loggingOn)
        target.onConnected()
        val downlink = com.example.reconstruction.input.Downlink { sent += it; true }
        target.onDownlinkOpened(downlink)
        runPosted()
        captureAndSave(c, target)
        val header = send(target)
        target.onDownlinkClosed(downlink)
        runPosted()
        assertEquals("disconnected", awaitViewJson(header.transferId).getString("outcome"))
    }

    @Test
    fun closingTheAppFinishesTheSendUnderWay() {
        val (c, target) = newPair(settings = loggingOn)
        connect(target)
        captureAndSave(c, target)
        val header = send(target)
        target.close()

        // close() waits for the writer, so view.json is there at once.
        val json = JSONObject(File(viewDir(header.transferId), "view.json").readText())
        assertEquals("closed", json.getString("outcome"))
        assertTrue(viewLoggerThreads().isEmpty())
    }

    @Test
    fun aNewSendFinishesTheEarlierOnesLog() {
        val (c, target) = newPair(settings = loggingOn)
        val session = connect(target)
        captureAndSave(c, target)
        val first = send(target)
        session.receive(StreamMessage.ModelStatus(first.transferId, ModelState.RECEIVED, first.payloadBytes, 1L, ""))
        val second = send(target)

        assertEquals("closed", awaitViewJson(first.transferId).getString("outcome"))
        session.receive(StreamMessage.ModelStatus(second.transferId, ModelState.PLACED, 0, 2L, ""))
        target.closeOnGlasses()
        assertEquals("placed", awaitViewJson(second.transferId).getString("outcome"))
        assertEquals(listOf("send_started", "first_chunk", "last_chunk", "placed", "viewer_closed"), events(second.transferId).map { it[1] })
        assertEquals("the first one has only its own events", "send_started", events(first.transferId).first()[1])
    }

    @Test
    fun theSettingIsReadOnceAtTheSendsStart() {
        var settings = loggingOn
        val (c, target) = newPair(settingsNow = { settings })
        val session = connect(target)
        captureAndSave(c, target)
        val header = send(target)

        settings = settings.copy(logging = false)
        session.receive(StreamMessage.ViewerStats(header.transferId, 1L, 30f, header.pointCount))
        session.receive(StreamMessage.ModelStatus(header.transferId, ModelState.PLACED, 0, 2L, ""))
        target.closeOnGlasses()
        val json = awaitViewJson(header.transferId)
        assertEquals("placed", json.getString("outcome"))
        assertEquals("the stats after the switch are in the log", 30.0, json.getJSONObject("renderFps").getDouble("median"), 0.0)

        // And the next send, made with Logging off, leaves nothing.
        val second = send(target)
        target.closeOnGlasses()
        target.close()
        assertFalse(viewDir(second.transferId).exists())
        assertTrue(viewLoggerThreads().isEmpty())
    }

    @Test
    fun anUnavailableStorageLogsNothingAndTheSendGoesOn() {
        val settings = loggingOn
        lateinit var target: CaptureCoordinator
        val c = SessionController({ 5_000L }, autostart = false, logging = { settings.logging }) { target.onPhaseChanged(it) }
        target = CaptureCoordinator(
            { 5_000L }, c, listener, mainThread, { FakeDepthModel() }, { settings }, autostart = false,
            fusionFactory = { ManyPointsFusion(500) },
            modelsDir = { File(folder.root, "models") },
            wallClock = { startedAt },
            pointBudget = Int.MAX_VALUE,
            nanoClock = { nowNs },
            logging = CaptureLogging({ null }, { nowNs }, { startedAt.atOffset(ZoneOffset.UTC) }, "test-1.0"),
        ).also { coordinators += it }
        connect(target)
        captureAndSave(c, target)
        send(target)
        assertTrue(viewLoggerThreads().isEmpty())
    }

    private companion object {
        const val BLOCK_POINTS = 4_096
    }
}
