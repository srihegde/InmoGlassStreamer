package com.example.reconstruction.input

import com.example.reconstruction.calibration.CalibrationFixtures
import com.example.reconstruction.link.ClockSample
import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.streamcore.CaptureState
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

/** Project 2's additions to [StreamSession]: the new messages, where poses come from, and the calibration rule. */
class StreamSessionP2Test {
    private object NoFrames : FrameSink {
        override fun decode(frame: StreamMessage.Frame) = true
        override fun close() = Unit
    }

    /** Records every call as a name and the object it carried. */
    private class Listener : InputListener {
        val calls = mutableListOf<Pair<String, Any?>>()
        val raw = mutableListOf<Pair<StreamMessage, Long>>()
        override fun onConnected(connection: String) = Unit
        override fun onDisconnected(reason: String) = Unit
        override fun onInfo(info: InputInfo) = Unit
        override fun onPose(pose: StreamMessage.CameraPose) {
            calls += "pose" to pose
        }
        override fun onFrame(frame: DecodedFrame) = Unit
        override fun onImu(batch: StreamMessage.ImuBatch) {
            calls += "imu" to batch
        }
        override fun onDeviceInfo(info: StreamMessage.DeviceInfo) {
            calls += "deviceInfo" to info
        }
        override fun onFrameTiming(t: StreamMessage.FrameTiming) {
            calls += "frameTiming" to t
        }
        override fun onGlassesStats(s: StreamMessage.GlassesStats) {
            calls += "glassesStats" to s
        }
        override fun onClockSample(s: ClockSample) {
            calls += "clockSample" to s
        }
        override fun onCaptureStatus(s: StreamMessage.CaptureStatus) {
            calls += "captureStatus" to s
        }
        override fun onCalibrationInfo(c: StreamMessage.CalibrationInfo) {
            calls += "calibrationInfo" to c
        }
        override fun onRawMessage(m: StreamMessage, phoneRecvNs: Long) {
            raw += m to phoneRecvNs
        }
    }

    private var nowMs = 10_000L
    private var nowNs = 7_000_000_000L
    private val listener = Listener()

    /** The device ids the session asked about, and whether the phone has a calibration for them. */
    private val asked = mutableListOf<String>()
    private val askedSizes = mutableListOf<Pair<Int, Int>?>()
    private var calibrated = false

    private val session = StreamSession(
        listener, { _, _, _ -> NoFrames }, { nowMs },
        nanoClock = { nowNs },
        calibrationAvailable = { id, size -> asked += id; askedSizes += size; calibrated },
    )

    private val config = StreamMessage.Config(640, 480, 0)
    private val codecConfig = StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67))
    private val intrinsics = StreamMessage.CameraIntrinsics(500f, 500f, 320f, 240f, null)
    private val pose = StreamMessage.CameraPose(0L, 0f, 0f, 0f, 1f, 0f, 0f, 0f, Tracking.GOOD)
    private val imu = StreamMessage.ImuBatch(listOf(ImuSample(ImuKind.GYRO, 1_000L, 0.1f, 0.2f, 0.3f)))
    private fun deviceInfo(imu: Boolean?, deviceId: String? = "glasses-1"): StreamMessage.DeviceInfo {
        val fields = listOfNotNull(
            "\"model\":\"Air2\"",
            deviceId?.let { "\"deviceId\":\"$it\"" },
            imu?.let { "\"imu\":$it" },
        )
        return StreamMessage.DeviceInfo(fields.joinToString(",", "{", "}"))
    }
    private fun frame(ptsUs: Long) = StreamMessage.Frame(true, ptsUs, byteArrayOf(0, 0, 1, 0x65))

    @Test
    fun imuWithoutPosesSelectsTracker() {
        assertEquals(PoseSource.NONE, session.poseSource)
        session.handle(config)
        session.handle(imu)
        assertEquals(PoseSource.TRACKER, session.poseSource)
    }

    @Test
    fun glassesAnnouncingImuSelectTrackerBeforeAnyImuArrives() {
        // The glasses send IMU only once a capture has started, so the DeviceInfo at connect decides.
        session.handle(deviceInfo(imu = true))
        assertEquals(PoseSource.TRACKER, session.poseSource)
    }

    @Test
    fun posesSelectStreamPoses() {
        session.handle(config)
        session.handle(imu)
        session.handle(intrinsics)
        session.handle(pose)
        assertEquals(PoseSource.STREAM_POSES, session.poseSource)
        assertEquals("project 1's rule: intrinsics and poses", InputStatus.READY, session.status)
        assertTrue("stream poses need no calibration", asked.isEmpty())
    }

    @Test
    fun theCalibrationIsAskedForAtTheStreamsConfigSizeOnceItHasCome() {
        session.handle(deviceInfo(imu = true))
        assertEquals(InputStatus.NEEDS_CALIBRATION, session.status)
        assertEquals(null, askedSizes.last())
        session.handle(StreamMessage.Config(752, 480, 0))
        assertEquals(InputStatus.NEEDS_CALIBRATION, session.status)
        assertEquals(752 to 480, askedSizes.last())
    }

    @Test
    fun needsCalibrationWithoutCalibration() {
        session.handle(deviceInfo(imu = true))
        assertEquals(InputStatus.NEEDS_CALIBRATION, session.status)
        assertEquals(listOf("glasses-1"), asked.distinct())
        assertEquals(0L, session.noPosesForMs)
    }

    @Test
    fun readyWithImuAndCalibration() {
        calibrated = true
        session.handle(deviceInfo(imu = true))
        assertEquals(InputStatus.READY, session.status)
        assertEquals("glasses-1", session.deviceId)
    }

    @Test
    fun aCalibrationInstalledWhileConnectedIsNoticed() {
        session.handle(deviceInfo(imu = true))
        assertEquals(InputStatus.NEEDS_CALIBRATION, session.status)
        calibrated = true
        assertEquals(InputStatus.READY, session.status)
    }

    @Test
    fun theStreamsCalibrationTakesPrecedence() {
        // A replay: IMU and a CalibrationInfo, and a device the phone has no calibration for.
        session.handle(deviceInfo(imu = null, deviceId = "euroc-cam0"))
        session.handle(config)
        session.handle(StreamMessage.CalibrationInfo(CalibrationFixtures.json()))
        assertEquals(InputStatus.NO_POSES, session.status)
        session.handle(imu)
        assertEquals(InputStatus.READY, session.status)
        assertTrue("the store isn't asked when the stream brings a calibration", asked.isEmpty())
        assertEquals("glasses-1", session.streamCalibration!!.deviceId)
    }

    @Test
    fun anUnreadableStreamCalibrationDoesntCount() {
        session.handle(config)
        session.handle(StreamMessage.CalibrationInfo("{\"schema\":1}"))
        session.handle(imu)
        assertNull(session.streamCalibration)
        assertEquals(InputStatus.NEEDS_CALIBRATION, session.status)
        assertTrue("no device id, so nothing to look up", asked.isEmpty())
    }

    @Test
    fun oldGlassesBuildStaysNoPoses() {
        session.handle(config)
        session.handle(codecConfig)
        session.handle(frame(0))
        session.handle(frame(33_333))
        assertEquals(InputStatus.NO_POSES, session.status)
        assertEquals(PoseSource.NONE, session.poseSource)
        nowMs += 2_000
        assertEquals(2_000L, session.noPosesForMs)
    }

    @Test
    fun glassesWithoutMotionSensorsStayNoPosesAndTheNoticeCountsFromConnecting() {
        // No Config arrives before a capture starts, and Start stays disabled, so the count starts at the connection.
        session.handle(deviceInfo(imu = false))
        assertEquals(InputStatus.NO_POSES, session.status)
        assertEquals(PoseSource.NONE, session.poseSource)
        nowMs += 2_500
        assertEquals(2_500L, session.noPosesForMs)
    }

    @Test
    fun aLaterDeviceInfoWithoutImuWins() {
        // The glasses say "imu": false once a capture's IMU failed to start.
        session.handle(deviceInfo(imu = true))
        session.handle(deviceInfo(imu = false))
        assertEquals(InputStatus.NO_POSES, session.status)
    }

    @Test
    fun unreadableDeviceInfoCountsAsNoMotionData() {
        session.handle(StreamMessage.DeviceInfo("not json"))
        assertEquals(InputStatus.NO_POSES, session.status)
        assertNull(session.deviceId)
        assertEquals(listOf("deviceInfo"), listener.calls.map { it.first })
    }

    @Test
    fun everyNewMessageReachesItsListenerMethod() {
        val info = deviceInfo(imu = true)
        val timing = StreamMessage.FrameTiming(33_333, 1, 2, 3, 4, 5, 6, 7, 900, true)
        val stats = StreamMessage.GlassesStats("{\"cpuTotal\":12.5}")
        val status = StreamMessage.CaptureStatus(CaptureState.CAPTURING, "run-1", "")
        val calibration = StreamMessage.CalibrationInfo(CalibrationFixtures.json())
        for (m in listOf(info, imu, timing, stats, status, calibration)) session.handle(m)
        assertEquals(
            listOf("deviceInfo" to info, "imu" to imu, "frameTiming" to timing, "glassesStats" to stats,
                "captureStatus" to status, "calibrationInfo" to calibration),
            listener.calls,
        )
    }

    @Test
    fun aPongBecomesAClockSampleStampedOnArrival() {
        nowNs = 9_000_000_000L
        session.handle(StreamMessage.ClockPong(4, 8_000_000_000L, 108_000_000_000L, 108_000_100_000L))
        val (name, value) = listener.calls.single()
        assertEquals("clockSample", name)
        val s = value as ClockSample
        assertEquals(4, s.pingId)
        assertEquals(8_000_000_000L, s.phoneSendNs)
        assertEquals(108_000_000_000L, s.glassesRecvNs)
        assertEquals(108_000_100_000L, s.glassesSendNs)
        assertEquals(9_000_000_000L, s.phoneRecvNs)
    }

    @Test
    fun aPongTheSampleMakerRefusesIsNotPassedOn() {
        val strict = StreamSession(listener, { _, _, _ -> NoFrames }, { nowMs }, clockSample = { _, _ -> null })
        strict.handle(StreamMessage.ClockPong(1, 0, 0, 0))
        assertTrue(listener.calls.isEmpty())
        assertEquals(1, listener.raw.size)
    }

    @Test
    fun everyMessageGoesToOnRawMessageWithThePhoneTimeItArrived() {
        val messages = listOf(
            deviceInfo(imu = true), config, codecConfig, frame(0), intrinsics, imu, pose,
            StreamMessage.SessionInfo(0f, -1f, 0f, "test"),
            StreamMessage.FrameTiming(0, 1, 2, 3, 4, 5, 6, 7, 900, true),
            StreamMessage.GlassesStats("{}"),
            StreamMessage.ClockPong(1, 2, 3, 4),
            StreamMessage.CaptureStatus(CaptureState.IDLE, "run-1", ""),
            StreamMessage.CalibrationInfo(CalibrationFixtures.json()),
        )
        for (m in messages) {
            nowNs += 1_000
            session.handle(m)
        }
        assertEquals(messages, listener.raw.map { it.first })
        assertEquals(messages.indices.map { 7_000_000_000L + (it + 1) * 1_000L }, listener.raw.map { it.second })
        listener.raw.zip(messages).forEach { (got, sent) -> assertSame(sent, got.first) }
    }

    @Test
    fun downlinkMessagesOnTheUplinkAreIgnoredButRecorded() {
        session.handle(StreamMessage.ClockPing(1, 2))
        session.handle(StreamMessage.PauseCapture("run-1"))
        assertTrue(listener.calls.isEmpty())
        assertEquals(2, listener.raw.size)
    }
}
