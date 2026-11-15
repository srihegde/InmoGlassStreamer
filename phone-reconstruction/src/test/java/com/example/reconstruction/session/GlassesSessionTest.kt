package com.example.reconstruction.session

import com.example.reconstruction.capture.CaptureCoordinator
import com.example.reconstruction.input.Downlink
import com.example.reconstruction.input.InputInfo
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.pipeline.FakeDepthModel
import com.example.reconstruction.pipeline.FakeFusion
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.viewer.SceneSnapshot
import com.example.streamcore.CaptureState
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import java.time.LocalDateTime
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.Executor
import kotlin.random.Random
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class GlassesSessionTest {
    /** A downlink that keeps what it is given, or refuses everything once [connected] is false. */
    private class FakeDownlink : Downlink {
        val sent = CopyOnWriteArrayList<StreamMessage>()
        @Volatile var connected = true
        override fun send(message: StreamMessage): Boolean {
            if (!connected) return false
            sent += message
            return true
        }
        /** What was sent apart from clock pings. */
        val commands: List<StreamMessage> get() = sent.filter { it !is StreamMessage.ClockPing }
        val pings: List<StreamMessage.ClockPing> get() = sent.filterIsInstance<StreamMessage.ClockPing>()
    }

    private var nowNs = 50_000_000_000L
    private val session = GlassesSession({ nowNs })
    private val settings = StreamSettings(width = 1280, height = 720, fps = 24)

    @Test
    fun startSendsStartCapture() {
        val link = FakeDownlink()
        session.onConnected(link)
        assertNull(session.activeRunId)
        session.start("20261030-191500-a3f9", settings)
        assertEquals("20261030-191500-a3f9", session.activeRunId)
        session.pause()
        session.resume()
        session.stop()
        assertNull(session.activeRunId)
        val id = "20261030-191500-a3f9"
        assertEquals(
            listOf(
                StreamMessage.StartCapture(id, settings), StreamMessage.PauseCapture(id),
                StreamMessage.ResumeCapture(id), StreamMessage.StopCapture(id),
            ),
            link.commands,
        )
    }

    @Test
    fun commandsOutsideARunSendNothing() {
        val link = FakeDownlink()
        session.onConnected(link)
        session.pause()
        session.resume()
        session.stop()
        assertTrue(link.commands.isEmpty())
    }

    @Test
    fun startWhileDisconnectedIsSentOnConnecting() {
        session.start("run-1", settings)
        val link = FakeDownlink()
        session.onConnected(link)
        assertEquals(listOf(StreamMessage.StartCapture("run-1", settings)), link.commands)
    }

    @Test
    fun reconnectDuringCaptureResendsStart() {
        val first = FakeDownlink()
        session.onConnected(first)
        session.start("run-1", settings)
        first.connected = false
        session.onDisconnected()
        val second = FakeDownlink()
        session.onConnected(second)
        assertEquals(listOf(StreamMessage.StartCapture("run-1", settings)), second.commands)
        assertEquals("run-1", session.activeRunId)
    }

    @Test
    fun reconnectWhilePausedResendsStartThenPause() {
        val first = FakeDownlink()
        session.onConnected(first)
        session.start("run-1", settings)
        session.pause()
        session.onDisconnected()
        val second = FakeDownlink()
        session.onConnected(second)
        assertEquals(listOf(StreamMessage.StartCapture("run-1", settings), StreamMessage.PauseCapture("run-1")), second.commands)
    }

    @Test
    fun reconnectAfterStopSendsNothing() {
        session.onConnected(FakeDownlink())
        session.start("run-1", settings)
        session.stop()
        session.onDisconnected()
        val second = FakeDownlink()
        session.onConnected(second)
        assertTrue(second.commands.isEmpty())
    }

    @Test
    fun pingScheduleFastThenSlow() {
        val link = FakeDownlink()
        val connectedAt = nowNs
        session.onConnected(link)
        // Tick every 10 ms for 4 s.
        repeat(400) {
            session.tick()
            nowNs += 10_000_000L
        }
        val sentAtMs = link.pings.map { (it.phoneSendNs - connectedAt) / 1_000_000 }
        assertEquals((0L..900L step 100).toList() + listOf(1_900L, 2_900L, 3_900L), sentAtMs)
        assertEquals("ping ids count up", link.pings.indices.toList(), link.pings.map { it.pingId })
    }

    @Test
    fun pingsRestartFastOnReconnectAndStopWhileDisconnected() {
        val small = GlassesSession({ nowNs }, pingIntervalMs = 500, fastPings = 2)
        val first = FakeDownlink()
        small.onConnected(first)
        repeat(100) { small.tick(); nowNs += 10_000_000L } // 1 s: pings at 0, 100, 600 ms
        assertEquals(3, first.pings.size)
        small.onDisconnected()
        repeat(100) { small.tick(); nowNs += 10_000_000L }
        assertEquals("no pings while disconnected", 3, first.pings.size)
        val second = FakeDownlink()
        val reconnectedAt = nowNs
        small.onConnected(second)
        repeat(30) { small.tick(); nowNs += 10_000_000L }
        assertEquals(listOf(0L, 100L), second.pings.map { (it.phoneSendNs - reconnectedAt) / 1_000_000 })
        assertEquals("ids keep counting across connections", listOf(3, 4), second.pings.map { it.pingId })
    }

    @Test
    fun pongBecomesClockSample() {
        val link = FakeDownlink()
        session.onConnected(link)
        session.tick()
        val ping = link.pings.single()
        val pong = StreamMessage.ClockPong(ping.pingId, ping.phoneSendNs, 120_000_000_000L, 120_000_200_000L)
        val s = session.onPong(pong, ping.phoneSendNs + 10_200_000L)
        assertNotNull(s)
        s!!
        assertEquals(ping.pingId, s.pingId)
        assertEquals(ping.phoneSendNs, s.phoneSendNs)
        assertEquals(120_000_000_000L, s.glassesRecvNs)
        assertEquals(120_000_200_000L, s.glassesSendNs)
        assertEquals(10_000_000L, s.rttNs)
        assertNull("each ping is answered once", session.onPong(pong, ping.phoneSendNs + 20_000_000L))
    }

    @Test
    fun aPongThatAnswersNoPingOfThisConnectionIsIgnored() {
        val link = FakeDownlink()
        session.onConnected(link)
        session.tick()
        val ping = link.pings.single()
        // A recording's pongs, replayed: ids and times from another session.
        assertNull(session.onPong(StreamMessage.ClockPong(77, 1_000L, 2_000L, 3_000L), nowNs))
        assertNull(session.onPong(StreamMessage.ClockPong(ping.pingId, ping.phoneSendNs - 1, 2_000L, 3_000L), nowNs))
        session.onDisconnected()
        session.onConnected(FakeDownlink())
        assertNull(
            "a pong for the previous connection's ping",
            session.onPong(StreamMessage.ClockPong(ping.pingId, ping.phoneSendNs, 2_000L, 3_000L), nowNs),
        )
    }

    private fun status(state: CaptureState, runId: String = "run-1", message: String = "") =
        StreamMessage.CaptureStatus(state, runId, message)

    @Test
    fun anErrorBeforeTheFirstCapturingIsAFailedStart() {
        session.onConnected(FakeDownlink())
        session.start("run-1", settings)
        assertEquals(GlassesSession.CameraFailure.NONE, session.onCaptureStatus(status(CaptureState.STARTING)))
        assertEquals("another run's error", GlassesSession.CameraFailure.NONE, session.onCaptureStatus(status(CaptureState.ERROR, "run-0", "x")))
        assertEquals(
            GlassesSession.CameraFailure.BEFORE_CAPTURING,
            session.onCaptureStatus(status(CaptureState.ERROR, message = "Camera 0 is in use")),
        )
    }

    @Test
    fun anErrorAfterCapturingMeansTheCameraStopped() {
        session.onConnected(FakeDownlink())
        session.start("run-1", settings)
        session.onCaptureStatus(status(CaptureState.CAPTURING))
        assertEquals(
            GlassesSession.CameraFailure.AFTER_CAPTURING,
            session.onCaptureStatus(status(CaptureState.ERROR, message = "Camera 0 failed")),
        )
    }

    @Test
    fun anErrorWhileRestartingAfterAReconnectStillCountsAsAfterCapturing() {
        session.onConnected(FakeDownlink())
        session.start("run-1", settings)
        session.onCaptureStatus(status(CaptureState.CAPTURING))
        session.onDisconnected()
        session.onConnected(FakeDownlink())
        session.onCaptureStatus(status(CaptureState.STARTING))
        assertEquals(GlassesSession.CameraFailure.AFTER_CAPTURING, session.onCaptureStatus(status(CaptureState.ERROR, message = "x")))
    }

    @Test
    fun resumeAfterTheCameraStoppedStartsTheSameRunAgain() {
        val link = FakeDownlink()
        session.onConnected(link)
        session.start("run-1", settings)
        session.onCaptureStatus(status(CaptureState.CAPTURING))
        session.onCaptureStatus(status(CaptureState.ERROR, message = "Camera 0 failed"))
        session.pause() // the controller pauses; the glasses have nothing to pause
        session.resume()
        session.pause()
        session.resume()
        assertEquals(
            listOf(
                StreamMessage.StartCapture("run-1", settings), StreamMessage.StartCapture("run-1", settings),
                StreamMessage.PauseCapture("run-1"), StreamMessage.ResumeCapture("run-1"),
            ),
            link.commands,
        )
    }

    @Test
    fun aReconnectAfterTheCameraStoppedRestartsItAndResumeIsNormalAgain() {
        session.onConnected(FakeDownlink())
        session.start("run-1", settings)
        session.onCaptureStatus(status(CaptureState.CAPTURING))
        session.onCaptureStatus(status(CaptureState.ERROR, message = "x"))
        session.pause()
        session.onDisconnected()
        val second = FakeDownlink()
        session.onConnected(second)
        session.resume()
        assertEquals(
            listOf(StreamMessage.StartCapture("run-1", settings), StreamMessage.PauseCapture("run-1"), StreamMessage.ResumeCapture("run-1")),
            second.commands,
        )
    }

    @Test
    fun pauseWhileDisconnectedIsSentAfterStartOnReconnecting() {
        session.onConnected(FakeDownlink())
        session.start("run-1", settings)
        session.onDisconnected()
        session.pause()
        val second = FakeDownlink()
        session.onConnected(second)
        assertEquals(listOf(StreamMessage.StartCapture("run-1", settings), StreamMessage.PauseCapture("run-1")), second.commands)
    }

    /** A downlink whose writer runs only when told, as a busy writer would. */
    private class DeferredDownlink : Downlink {
        val waiting = ArrayDeque<() -> StreamMessage>()
        val written = mutableListOf<StreamMessage>()
        override fun send(message: StreamMessage): Boolean = sendStamped { message }
        override fun sendStamped(make: () -> StreamMessage): Boolean {
            waiting.addLast(make)
            return true
        }
        fun write() {
            written += waiting.removeFirst()()
        }
    }

    @Test
    fun aPingIsStampedWhenItIsWritten() {
        val link = DeferredDownlink()
        session.onConnected(link)
        val queuedAt = nowNs
        session.tick()
        nowNs += 5_000_000L // queued behind other writes for 5 ms
        link.write()
        val ping = link.written.single() as StreamMessage.ClockPing
        assertEquals(queuedAt + 5_000_000L, ping.phoneSendNs)
        assertNull("not the time it was queued", session.onPong(StreamMessage.ClockPong(ping.pingId, queuedAt, 1, 2), nowNs))
        assertNotNull(session.onPong(StreamMessage.ClockPong(ping.pingId, ping.phoneSendNs, 1, 2), nowNs))
    }

    @Test
    fun aPingWrittenAfterItsConnectionWasReplacedIsNotAwaited() {
        val first = DeferredDownlink()
        session.onConnected(first)
        session.tick()
        session.onDisconnected()
        session.onConnected(DeferredDownlink())
        first.write() // the old connection's writer, late
        val ping = first.written.single() as StreamMessage.ClockPing
        assertNull(session.onPong(StreamMessage.ClockPong(ping.pingId, ping.phoneSendNs, 1, 2), nowNs))
    }

    @Test
    fun theNextPingIsDueOnlyWhileConnected() {
        assertNull(session.nextPingDueNs)
        session.onConnected(FakeDownlink())
        assertEquals(nowNs, session.nextPingDueNs)
        session.tick()
        assertEquals(nowNs + 100_000_000L, session.nextPingDueNs)
        session.onDisconnected()
        assertNull(session.nextPingDueNs)
    }

    @Test
    fun runIdsAreTimeThenFourHexDigits() {
        val at = LocalDateTime.of(2026, 10, 30, 19, 5, 7)
        val id = GlassesSession.newRunId(at, Random(1))
        assertTrue(id, Regex("20261030-190507-[0-9a-f]{4}").matches(id))
        val ids = (0 until 50).map { GlassesSession.newRunId(at) }.toSet()
        assertTrue("random suffixes", ids.size > 1)
    }

    // The camera failing to start, through CaptureCoordinator and SessionController.

    private val coordinators = mutableListOf<CaptureCoordinator>()

    @After
    fun closeCoordinators() = coordinators.forEach(CaptureCoordinator::close)

    private object QuietListener : CaptureCoordinator.Listener {
        override fun onScene(scene: SceneSnapshot) = Unit
        override fun onInsetFrame(frame: I420Frame) = Unit
        override fun onInputStatus(status: InputStatus, noPosesForMs: Long) = Unit
        override fun onStats(keyframes: Int, points: Int) = Unit
        override fun onSaveState(state: CaptureCoordinator.SaveState) = Unit
    }

    @Test
    fun captureErrorShowsBannerAndStaysReady() {
        val direct = Executor { it.run() }
        val depth = FakeDepthModel()
        lateinit var coordinator: CaptureCoordinator
        val controller = SessionController({ 1_000L }, autostart = false) { coordinator.onPhaseChanged(it) }
        coordinator = CaptureCoordinator(
            { 1_000L }, controller, QuietListener, direct, { depth }, { ReconSettings(stream = settings) }, autostart = false,
            fusionFactory = { FakeFusion() },
        ).also { coordinators += it }
        val link = FakeDownlink()
        coordinator.onDownlinkOpened(link)
        controller.inputChanged(InputStatus.READY)

        assertTrue(controller.start())
        val runId = coordinator.glasses.activeRunId!!
        assertEquals(StreamMessage.StartCapture(runId, settings), link.commands.single())
        coordinator.onCaptureStatus(StreamMessage.CaptureStatus(CaptureState.STARTING, runId, ""))
        assertEquals(Phase.CAPTURING, controller.state.phase)
        coordinator.onCaptureStatus(StreamMessage.CaptureStatus(CaptureState.ERROR, runId, "Camera 0 doesn't offer 1280x720"))

        val state = controller.state
        assertEquals(Phase.READY, state.phase)
        assertEquals("Camera 0 doesn't offer 1280x720", state.cameraError)
        assertTrue("Start is offered again", state.canStart)
        assertEquals(
            Banner.CAMERA_FAILED,
            StatusText.banner(state.input, 0, depthOpening = false, depthUnavailable = false, cameraError = state.cameraError),
        )
        assertEquals("the glasses are told the run is over", StreamMessage.StopCapture(runId), link.commands.last())
        assertNull(coordinator.glasses.activeRunId)

        // The next Start clears the banner and starts a new run.
        assertTrue(controller.start())
        assertNull(controller.state.cameraError)
        val next = link.commands.last() as StreamMessage.StartCapture
        assertTrue("a new run id", next.runId != runId)
    }

    @Test
    fun pauseResumeAndStopReachTheGlassesThroughTheCoordinator() {
        val direct = Executor { it.run() }
        val depth = FakeDepthModel()
        lateinit var coordinator: CaptureCoordinator
        val controller = SessionController({ 1_000L }, autostart = false) { coordinator.onPhaseChanged(it) }
        coordinator = CaptureCoordinator(
            { 1_000L }, controller, QuietListener, direct, { depth }, { ReconSettings(stream = settings) }, autostart = false,
            fusionFactory = { FakeFusion() },
            wallClock = { LocalDateTime.of(2026, 10, 30, 19, 15, 0) },
        ).also { coordinators += it }
        val link = FakeDownlink()
        coordinator.onDownlinkOpened(link)
        controller.inputChanged(InputStatus.READY)
        controller.start()
        val runId = coordinator.glasses.activeRunId!!
        assertTrue(runId, runId.startsWith("20261030-191500-"))
        controller.pause()
        controller.resume()
        controller.stop()
        assertEquals(
            listOf(
                StreamMessage.StartCapture(runId, settings), StreamMessage.PauseCapture(runId),
                StreamMessage.ResumeCapture(runId), StreamMessage.StopCapture(runId),
            ),
            link.commands,
        )
        coordinator.onDownlinkClosed(link)
        controller.newCapture()
        controller.start()
        assertEquals("a closed connection gets nothing more", 4, link.commands.size)
        val next = FakeDownlink()
        coordinator.onDownlinkOpened(next)
        assertEquals(
            "the new run goes to the next connection",
            StreamMessage.StartCapture(coordinator.glasses.activeRunId!!, settings),
            next.commands.single(),
        )
    }

    @Test
    fun aCameraStoppingMidRunPausesKeepingTheModelAndResumeStartsTheSameRunAgain() {
        val direct = Executor { it.run() }
        val depth = FakeDepthModel()
        lateinit var coordinator: CaptureCoordinator
        val controller = SessionController({ 1_000L }, autostart = false) { coordinator.onPhaseChanged(it) }
        coordinator = CaptureCoordinator(
            { 1_000L }, controller, QuietListener, direct, { depth }, { ReconSettings(stream = settings) }, autostart = false,
            fusionFactory = { FakeFusion() },
        ).also { coordinators += it }
        val link = FakeDownlink()
        coordinator.onDownlinkOpened(link)
        coordinator.onInfo(InputInfo(StreamMessage.Config(1280, 720, 0), StreamMessage.CameraIntrinsics(900f, 900f, 640f, 360f, null), null))
        controller.inputChanged(InputStatus.READY)
        controller.start()
        val runId = coordinator.glasses.activeRunId!!
        coordinator.onCaptureStatus(StreamMessage.CaptureStatus(CaptureState.CAPTURING, runId, ""))
        val pipeline = coordinator.pipeline
        assertNotNull("a capture with a model", pipeline)

        coordinator.onCaptureStatus(StreamMessage.CaptureStatus(CaptureState.ERROR, runId, "Camera 0 was disconnected"))
        val state = controller.state
        assertEquals(Phase.PAUSED, state.phase)
        assertEquals("Camera 0 was disconnected", state.cameraError)
        assertTrue("the model is kept", coordinator.pipeline === pipeline)
        assertEquals(
            Banner.CAMERA_FAILED,
            StatusText.banner(state.input, 0, depthOpening = false, depthUnavailable = false, cameraError = state.cameraError),
        )
        assertEquals("nothing to pause on the glasses", listOf(StreamMessage.StartCapture(runId, settings)), link.commands)

        controller.resume()
        assertEquals(Phase.CAPTURING, controller.state.phase)
        assertNull(controller.state.cameraError)
        assertEquals(listOf(StreamMessage.StartCapture(runId, settings), StreamMessage.StartCapture(runId, settings)), link.commands)
        controller.pause()
        assertEquals("then the normal flow", StreamMessage.PauseCapture(runId), link.commands.last())
    }
}
