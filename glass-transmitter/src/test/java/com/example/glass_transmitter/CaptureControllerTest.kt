package com.example.glass_transmitter

import com.example.streamcore.CaptureState
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.StreamSettings
import com.example.streamcore.StreamWriter
import org.json.JSONObject
import java.io.ByteArrayOutputStream
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class CaptureControllerTest {

    private var now = 0L
    private var clockStep = 0L
    private val sent = mutableListOf<StreamMessage>()
    private val camera = FakeCamera()
    private val imu = FakeImu()
    private val controller = CaptureController(
        clock = { now.also { now += clockStep } },
        camera = camera,
        imu = imu,
        send = { sent += it },
        identity = GlassesIdentity(model = "Air2", deviceId = "device-1", appVersion = "1.0", cameraId = "0"),
    )

    private val settings = StreamSettings()
    private val config = StreamMessage.Config(640, 480, 0)
    private val codecConfig = StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1))

    @Test
    fun startStartsCameraAndImuAndReportsCapturing() {
        controller.onDownlink(StreamMessage.StartCapture("run-1", settings))

        assertEquals(settings, camera.startedWith)
        assertEquals(400, imu.rateHz)
        assertTrue(imu.running)
        assertEquals(CaptureState.STARTING, controller.state)
        assertEquals("run-1", controller.runId)
        assertEquals(listOf(status(CaptureState.STARTING)), sent)

        val batch = imuBatch(1_000_000L)
        imu.emit(batch)
        camera.emit(config)
        camera.emit(codecConfig)
        assertEquals("config alone is not an encoded frame", CaptureState.STARTING, controller.state)
        camera.emit(keyframe(1))

        assertEquals(CaptureState.CAPTURING, controller.state)
        assertEquals(
            listOf(status(CaptureState.STARTING), batch, config, codecConfig, status(CaptureState.CAPTURING), keyframe(1)),
            sent,
        )
    }

    @Test
    fun unsupportedSettingsReportError() {
        camera.failOnStart = "1000×1000 isn't offered by camera 0"

        controller.onDownlink(StreamMessage.StartCapture("run-1", settings.copy(width = 1000, height = 1000)))

        assertEquals(CaptureState.ERROR, controller.state)
        assertEquals(status(CaptureState.ERROR, "1000×1000 isn't offered by camera 0"), sent.last())
        assertFalse(camera.running)
        assertFalse("the IMU must not be left running", imu.running)

        camera.emit(keyframe(1))
        imu.emit(imuBatch(1_000_000L))
        assertEquals(listOf(status(CaptureState.STARTING), status(CaptureState.ERROR, "1000×1000 isn't offered by camera 0")), sent)
    }

    @Test
    fun aLongReasonIsCutToTheWireLimitWithoutSplittingACharacter() {
        startCapturing()
        sent.clear()
        // 1000 characters, with two- and four-byte ones around the 256-byte limit.
        val reason = "Camera error: " + "é".repeat(100) + "😀".repeat(20) + "x".repeat(846)

        camera.fail(reason)

        val message = (sent.single() as StreamMessage.CaptureStatus).message
        val bytes = message.toByteArray(Charsets.UTF_8)
        assertTrue("${bytes.size} bytes", bytes.size <= StreamProtocol.MAX_STATUS_MESSAGE_BYTES)
        assertTrue("as much as fits", bytes.size > StreamProtocol.MAX_STATUS_MESSAGE_BYTES - 4)
        assertTrue(reason.startsWith(message))
        assertFalse("no half surrogate pair", Character.isHighSurrogate(message.last()))
        // The phone can read it: the writer takes it.
        StreamWriter(ByteArrayOutputStream()).write(sent.single())
        assertEquals(CaptureState.ERROR, controller.state)
    }

    @Test
    fun cameraFailureWhileCapturingReportsError() {
        startCapturing()
        sent.clear()

        camera.fail("Camera 0 was taken by another app")

        assertEquals(listOf(status(CaptureState.ERROR, "Camera 0 was taken by another app")), sent)
        assertFalse(camera.running)
        assertFalse(imu.running)

        controller.onDownlink(StreamMessage.StartCapture("run-2", settings))
        assertEquals("a new capture can start after an error", CaptureState.STARTING, controller.state)
        camera.errorCallbacks.first()("late error from the old run")
        assertEquals(CaptureState.STARTING, controller.state)
    }

    @Test
    fun pauseKeepsTheStreamGoing() {
        startCapturing()
        sent.clear()

        controller.onDownlink(StreamMessage.PauseCapture("run-1"))

        assertEquals(CaptureState.PAUSED, controller.state)
        assertEquals(listOf(status(CaptureState.PAUSED)), sent)
        assertTrue(camera.running)
        assertTrue(imu.running)

        val batch = imuBatch(2_000_000L)
        camera.emit(frame(2))
        imu.emit(batch)
        assertEquals("the phone's tracker must see no gap", listOf(status(CaptureState.PAUSED), frame(2), batch), sent)
    }

    @Test
    fun resumeOnlyChangesTheState() {
        startCapturing()
        controller.onDownlink(StreamMessage.PauseCapture("run-1"))
        sent.clear()

        controller.onDownlink(StreamMessage.ResumeCapture("run-1"))

        assertEquals(CaptureState.CAPTURING, controller.state)
        assertEquals(listOf(status(CaptureState.CAPTURING)), sent)
        assertEquals("the camera is neither restarted nor asked for anything", 1, camera.starts)

        camera.emit(frame(3))
        assertEquals("frames flow on with no wait for a keyframe", listOf(status(CaptureState.CAPTURING), frame(3)), sent)
    }

    @Test
    fun pauseWhileStartingStaysPausedWhenTheFirstFrameArrives() {
        now = 1_000_000_000L
        controller.onDownlink(StreamMessage.StartCapture("run-1", settings))
        controller.onDownlink(StreamMessage.PauseCapture("run-1"))
        assertEquals(CaptureState.PAUSED, controller.state)

        val batch = imuBatch(1_000_000L)
        camera.emit(config)
        camera.emit(keyframe(1))
        imu.emit(batch)
        assertEquals(CaptureState.PAUSED, controller.state)
        now += 1_000_000_000L
        assertEquals("the clock doesn't run while paused", 0L, controller.elapsedMs)

        controller.onDownlink(StreamMessage.ResumeCapture("run-1"))
        assertEquals(CaptureState.CAPTURING, controller.state)
        now += 2_000_000_000L
        assertEquals("the clock starts at the resume", 2_000L, controller.elapsedMs)

        assertEquals(
            listOf(
                status(CaptureState.STARTING), status(CaptureState.PAUSED), config, keyframe(1), batch,
                status(CaptureState.CAPTURING),
            ),
            sent,
        )
    }

    @Test
    fun resumeBeforeAnyFrameWaitsForTheFirstOne() {
        controller.onDownlink(StreamMessage.StartCapture("run-1", settings))
        controller.onDownlink(StreamMessage.PauseCapture("run-1"))

        controller.onDownlink(StreamMessage.ResumeCapture("run-1"))
        assertEquals("CAPTURING still means a frame is out", CaptureState.STARTING, controller.state)
        camera.emit(keyframe(1))

        assertEquals(CaptureState.CAPTURING, controller.state)
        assertEquals(
            listOf(
                status(CaptureState.STARTING), status(CaptureState.PAUSED), status(CaptureState.STARTING),
                status(CaptureState.CAPTURING), keyframe(1),
            ),
            sent,
        )
    }

    @Test
    fun stopReturnsToIdle() {
        startCapturing()
        sent.clear()

        controller.onDownlink(StreamMessage.StopCapture("run-1"))

        assertFalse(camera.running)
        assertFalse(imu.running)
        assertEquals(CaptureState.IDLE, controller.state)
        assertNull(controller.runId)
        assertEquals(listOf(status(CaptureState.IDLE)), sent)

        camera.emit(frame(9))
        imu.emit(imuBatch(9_000_000L))
        assertEquals(listOf(status(CaptureState.IDLE)), sent)
    }

    @Test
    fun previousRunOutputIsDroppedAfterStopAndStart() {
        startCapturing()
        controller.onDownlink(StreamMessage.StopCapture("run-1"))
        controller.onDownlink(StreamMessage.StartCapture("run-2", settings.copy(width = 1280, height = 720)))
        sent.clear()

        camera.outputs.first()(frame(10))
        camera.outputs.first()(keyframe(11))
        imu.outputs.first()(imuBatch(11_000_000L))

        assertEquals("nothing from run-1 reaches run-2", emptyList<StreamMessage>(), sent)
        assertEquals(CaptureState.STARTING, controller.state)
        assertEquals(0L, controller.elapsedMs)

        camera.emit(StreamMessage.Config(1280, 720, 0))
        camera.emit(keyframe(12))
        assertEquals(
            listOf(StreamMessage.Config(1280, 720, 0), status(CaptureState.CAPTURING, runId = "run-2"), keyframe(12)),
            sent,
        )
    }

    @Test
    fun previousRunOutputIsDroppedWhenAStartReplacesIt() {
        startCapturing()

        controller.onDownlink(StreamMessage.StartCapture("run-2", settings))
        sent.clear()

        assertEquals(2, camera.starts)
        camera.outputs.first()(frame(10))
        imu.outputs.first()(imuBatch(11_000_000L))

        assertEquals(emptyList<StreamMessage>(), sent)
        assertEquals(CaptureState.STARTING, controller.state)
        assertEquals("run-2", controller.runId)
    }

    @Test
    fun disconnectStopsCameraAndImu() {
        startCapturing()
        controller.onDownlink(StreamMessage.PauseCapture("run-1"))

        controller.onDisconnected()

        assertFalse(camera.running)
        assertFalse(imu.running)
        assertEquals(CaptureState.IDLE, controller.state)
        assertNull(controller.runId)
    }

    @Test
    fun pingAnsweredInAnyState() {
        clockStep = 7
        assertPingAnswered(1)
        startCapturing()
        assertPingAnswered(2)
        controller.onDownlink(StreamMessage.PauseCapture("run-1"))
        assertPingAnswered(3)
        camera.fail("broken")
        assertEquals(CaptureState.ERROR, controller.state)
        assertPingAnswered(4)
    }

    @Test
    fun deviceInfoOnConnectionAndOnceAfterStart() {
        controller.onConnected()

        val onConnect = JSONObject((sent.single() as StreamMessage.DeviceInfo).json)
        assertEquals("Air2", onConnect.getString("model"))
        assertEquals("device-1", onConnect.getString("deviceId"))
        assertEquals("1.0", onConnect.getString("appVersion"))
        assertEquals("0", onConnect.getString("cameraId"))
        assertTrue(onConnect.getBoolean("imu"))
        assertFalse("no capture yet", onConnect.has("width"))

        sent.clear()
        startCapturing()
        // 400 gyro and 400 accel samples a second, for just over one second.
        for (batch in 0 until 41) {
            imu.emit(imuBatch(firstNs = batch * 25_000_000L, count = 10))
        }
        val infos = sent.filterIsInstance<StreamMessage.DeviceInfo>()
        assertEquals("sent once the IMU rate is measured", 1, infos.size)
        val afterStart = JSONObject(infos.single().json)
        assertEquals("device-1", afterStart.getString("deviceId"))
        assertTrue(afterStart.getBoolean("imu"))
        assertEquals("run-1", afterStart.getString("runId"))
        assertEquals(640, afterStart.getInt("width"))
        assertEquals(480, afterStart.getInt("height"))
        assertEquals(30, afterStart.getInt("fps"))
        assertEquals(400, afterStart.getInt("imuRequestedHz"))
        assertEquals(400.0, afterStart.getDouble("gyroHz"), 1.0)
        assertEquals(400.0, afterStart.getDouble("accelHz"), 1.0)
    }

    @Test
    fun imuThatWontStartIsReportedAndTheCameraKeepsRunning() {
        imu.startSucceeds = false

        startCapturing()

        assertEquals(CaptureState.CAPTURING, controller.state)
        assertTrue(camera.running)
        val info = JSONObject(sent.filterIsInstance<StreamMessage.DeviceInfo>().single().json)
        assertFalse("this capture has no motion data", info.getBoolean("imu"))
        assertTrue(info.isNull("gyroHz"))
        assertTrue(info.isNull("accelHz"))
        assertEquals(640, info.getInt("width"))
    }

    @Test
    fun elapsedCountsCapturingTimeButNotPauses() {
        now = 1_000_000_000L
        controller.onDownlink(StreamMessage.StartCapture("run-1", settings))
        now += 500_000_000L
        assertEquals("the clock starts with the first frame", 0L, controller.elapsedMs)
        camera.emit(keyframe(1))
        now += 2_000_000_000L
        assertEquals(2_000L, controller.elapsedMs)

        controller.onDownlink(StreamMessage.PauseCapture("run-1"))
        now += 10_000_000_000L
        assertEquals(2_000L, controller.elapsedMs)

        controller.onDownlink(StreamMessage.ResumeCapture("run-1"))
        now += 1_000_000_000L
        assertEquals(3_000L, controller.elapsedMs)
    }

    @Test
    fun commandsForAnotherRunAreIgnored() {
        startCapturing()
        sent.clear()

        controller.onDownlink(StreamMessage.PauseCapture("run-0"))
        controller.onDownlink(StreamMessage.StopCapture("run-0"))

        assertEquals(CaptureState.CAPTURING, controller.state)
        assertTrue(camera.running)
        assertEquals(emptyList<StreamMessage>(), sent)
    }

    private fun startCapturing() {
        controller.onDownlink(StreamMessage.StartCapture("run-1", settings))
        camera.emit(config)
        camera.emit(codecConfig)
        camera.emit(keyframe(0))
    }

    private fun assertPingAnswered(id: Int) {
        sent.clear()
        val before = now
        controller.onDownlink(StreamMessage.ClockPing(id, phoneSendNs = 55L * id))
        val pong = sent.single() as StreamMessage.ClockPong
        assertEquals(id, pong.pingId)
        assertEquals(55L * id, pong.phoneSendNs)
        assertTrue("received at or after the ping was handed over", pong.glassesRecvNs >= before)
        assertTrue("sent after it was received", pong.glassesSendNs > pong.glassesRecvNs)
    }

    private fun status(state: CaptureState, message: String = "", runId: String = "run-1") =
        StreamMessage.CaptureStatus(state, runId, message)

    private fun keyframe(pts: Long) = StreamMessage.Frame(true, pts, byteArrayOf(1, pts.toByte()))

    private fun frame(pts: Long) = StreamMessage.Frame(false, pts, byteArrayOf(2, pts.toByte()))

    /** [count] gyro and [count] accel samples 2.5 ms apart from [firstNs]. */
    private fun imuBatch(firstNs: Long, count: Int = 1) = StreamMessage.ImuBatch(
        (0 until count).flatMap {
            val t = firstNs + it * 2_500_000L
            listOf(ImuSample(ImuKind.GYRO, t, 0.1f, 0f, 0f), ImuSample(ImuKind.ACCEL, t, 0f, 9.8f, 0f))
        }
    )

    /** Remembers the callbacks of every start, so a test can play a late message from an earlier run. */
    private class FakeCamera : CameraPort {
        var startedWith: StreamSettings? = null
        var starts = 0
        var running = false
        var failOnStart: String? = null
        val outputs = mutableListOf<(StreamMessage) -> Unit>()
        val errorCallbacks = mutableListOf<(String) -> Unit>()

        override fun start(settings: StreamSettings, output: (StreamMessage) -> Unit, onError: (String) -> Unit) {
            startedWith = settings
            starts++
            running = true
            outputs += output
            errorCallbacks += onError
            failOnStart?.let(onError)
        }

        override fun stop() {
            running = false
        }

        /** Output from the current run. */
        fun emit(message: StreamMessage) = outputs.last()(message)

        fun fail(reason: String) = errorCallbacks.last()(reason)
    }

    private class FakeImu : ImuPort {
        override val available = true
        var startSucceeds = true
        var rateHz = 0
        var running = false
        val outputs = mutableListOf<(StreamMessage.ImuBatch) -> Unit>()

        override fun start(rateHz: Int, output: (StreamMessage.ImuBatch) -> Unit): Boolean {
            this.rateHz = rateHz
            outputs += output
            running = startSucceeds
            return startSucceeds
        }

        override fun stop() {
            running = false
        }

        /** A batch from the current run. */
        fun emit(batch: StreamMessage.ImuBatch) = outputs.last()(batch)
    }
}
