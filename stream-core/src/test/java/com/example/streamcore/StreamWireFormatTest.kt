package com.example.streamcore

import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.io.DataOutputStream
import java.io.File
import java.io.InputStream
import java.net.ProtocolException
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

class StreamWireFormatTest {

    @Test
    fun roundTripsEveryMessageType() {
        val sent = listOf(
            StreamMessage.Config(width = 320, height = 240, rotationDegrees = 90),
            StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67, 1, 2, 0, 0, 0, 1, 0x68, 3)),
            StreamMessage.Frame(isKeyframe = true, presentationTimeUs = 1_234_567L, data = byteArrayOf(9, 8, 7)),
            StreamMessage.Frame(isKeyframe = false, presentationTimeUs = Long.MAX_VALUE, data = ByteArray(0)),
            StreamMessage.CameraIntrinsics(fx = 535.4f, fy = 539.2f, cx = 320.1f, cy = 247.6f, distortion = null),
            StreamMessage.CameraIntrinsics(
                fx = 500f, fy = 500f, cx = 320f, cy = 240f,
                distortion = Distortion(k1 = 0.1f, k2 = -0.05f, p1 = 0.001f, p2 = -0.002f, k3 = 0.01f),
            ),
            StreamMessage.CameraPose(
                timestampUs = 1_234_567L, px = 1.5f, py = -0.25f, pz = 2f,
                qw = 1f, qx = 0f, qy = 0f, qz = 0f, tracking = Tracking.GOOD,
            ),
            StreamMessage.SessionInfo(upX = 0f, upY = 0f, upZ = 1f, description = "TUM fr3/long_office_household"),
            StreamMessage.SessionInfo(upX = 0f, upY = 1f, upZ = 0f, description = ""),
        )

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun roundTripsEveryTrackingState() {
        val sent = Tracking.values().map {
            StreamMessage.CameraPose(7L, 0f, 0f, 0f, 1f, 0f, 0f, 0f, it)
        }

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun roundTripsDescriptionOfMaximumLength() {
        // 'é' is two bytes in UTF-8, so this is exactly 256 bytes in 128 characters.
        val sent = StreamMessage.SessionInfo(0f, 0f, 1f, "é".repeat(StreamMessage.MAX_DESCRIPTION_BYTES / 2))

        assertEquals(listOf<StreamMessage>(sent), readAll(ByteArrayInputStream(encode(listOf(sent)))))
    }

    @Test
    fun reassemblesMessagesDeliveredInSmallFragments() {
        val sent = listOf(
            StreamMessage.Config(width = 640, height = 480, rotationDegrees = 0),
            StreamMessage.Frame(isKeyframe = true, presentationTimeUs = 42L, data = ByteArray(5000) { it.toByte() }),
        )

        assertEquals(sent, readAll(TrickleInputStream(encode(sent))))
    }

    @Test
    fun returnsNullWhenStreamEndsBetweenMessages() {
        assertNull(StreamReader(ByteArrayInputStream(ByteArray(0))).read())
    }

    @Test
    fun skipsUnknownMessageType() {
        val config = StreamMessage.Config(width = 640, height = 480, rotationDegrees = 0)
        val bytes = rawMessage(type = 99, payload = byteArrayOf(1, 2, 3)) + encode(listOf(config))

        val reader = StreamReader(ByteArrayInputStream(bytes))

        assertEquals(config, reader.read())
        assertNull(reader.read())
    }

    @Test(expected = ProtocolException::class)
    fun rejectsPayloadLongerThanLimit() {
        val header = bytesOf { writeByte(3); writeInt(StreamProtocol.MAX_PAYLOAD_BYTES + 1) }
        StreamReader(ByteArrayInputStream(header)).read()
    }

    @Test(expected = ProtocolException::class)
    fun rejectsStreamEndingInsideHeader() {
        StreamReader(ByteArrayInputStream(byteArrayOf(3, 0, 0))).read()
    }

    @Test(expected = ProtocolException::class)
    fun rejectsStreamEndingInsidePayload() {
        val whole = encode(listOf(StreamMessage.Frame(isKeyframe = false, presentationTimeUs = 1L, data = ByteArray(10))))
        StreamReader(ByteArrayInputStream(whole.copyOf(whole.size - 4))).read()
    }

    @Test
    fun rejectsConfigFromDifferentProtocolVersion() {
        val payload = bytesOf { writeByte(StreamProtocol.VERSION + 1); writeInt(320); writeInt(240); writeInt(0) }

        val error = runCatching {
            StreamReader(ByteArrayInputStream(rawMessage(type = 1, payload = payload))).read()
        }.exceptionOrNull()

        assertTrue("expected ProtocolException, got $error", error is ProtocolException)
        assertTrue(error!!.message!!.contains("version"))
    }

    @Test(expected = IllegalArgumentException::class)
    fun writerRefusesPayloadsTheReaderWouldReject() {
        StreamWriter(ByteArrayOutputStream())
            .write(StreamMessage.CodecConfig(ByteArray(StreamProtocol.MAX_PAYLOAD_BYTES + 1)))
    }

    @Test
    fun acceptsTheHandBuiltPayloadsTheRejectionTestsStartFrom() {
        // Guards the rejection tests below: each changes one field of a payload that is otherwise valid.
        val bytes = rawMessage(type = 4, payload = intrinsicsPayload()) +
            rawMessage(type = 4, payload = intrinsicsPayload(model = 1)) +
            rawMessage(type = 5, payload = posePayload()) +
            rawMessage(type = 6, payload = sessionPayload())

        assertEquals(4, readAll(ByteArrayInputStream(bytes)).size)
    }

    @Test
    fun rejectsIntrinsicsWithWrongSize() {
        assertRejected(rawMessage(type = 4, payload = ByteArray(36)))
        assertRejected(rawMessage(type = 4, payload = ByteArray(38)))
    }

    @Test
    fun rejectsNonPositiveFocalLength() {
        assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(fx = 0f)))
        assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(fy = 0f)))
        assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(fx = -500f)))
        assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(fy = -500f)))
    }

    @Test
    fun rejectsNonFiniteIntrinsics() {
        for (bad in listOf(Float.NaN, Float.POSITIVE_INFINITY, Float.NEGATIVE_INFINITY)) {
            assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(fx = bad)))
            assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(fy = bad)))
            assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(cx = bad)))
            assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(cy = bad)))
            assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(model = 1, k1 = bad)))
            assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(model = 1, k3 = bad)))
        }
    }

    @Test
    fun rejectsUnknownDistortionModel() {
        assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(model = 2)))
        assertRejected(rawMessage(type = 4, payload = intrinsicsPayload(model = 255)))
    }

    @Test
    fun rejectsUnnormalisedQuaternion() {
        assertRejected(rawMessage(type = 5, payload = posePayload(qw = 1.1f)))
        assertRejected(rawMessage(type = 5, payload = posePayload(qw = 0f)))
    }

    @Test
    fun rejectsNonFinitePose() {
        for (bad in listOf(Float.NaN, Float.POSITIVE_INFINITY, Float.NEGATIVE_INFINITY)) {
            assertRejected(rawMessage(type = 5, payload = posePayload(px = bad)))
            assertRejected(rawMessage(type = 5, payload = posePayload(qx = bad)))
        }
    }

    @Test
    fun rejectsPoseWithWrongSize() {
        assertRejected(rawMessage(type = 5, payload = ByteArray(36)))
        assertRejected(rawMessage(type = 5, payload = ByteArray(38)))
    }

    @Test
    fun rejectsUnknownTracking() {
        assertRejected(rawMessage(type = 5, payload = posePayload(tracking = 3)))
        assertRejected(rawMessage(type = 5, payload = posePayload(tracking = 255)))
    }

    @Test
    fun rejectsUnnormalisedUpVector() {
        assertRejected(rawMessage(type = 6, payload = sessionPayload(upZ = 1.1f)))
        assertRejected(rawMessage(type = 6, payload = sessionPayload(upZ = 0f)))
    }

    @Test
    fun rejectsNonFiniteUpVector() {
        assertRejected(rawMessage(type = 6, payload = sessionPayload(upX = Float.NaN)))
        assertRejected(rawMessage(type = 6, payload = sessionPayload(upY = Float.POSITIVE_INFINITY)))
    }

    @Test
    fun rejectsSessionInfoWithWrongSize() {
        assertRejected(rawMessage(type = 6, payload = ByteArray(11)))
        assertRejected(rawMessage(type = 6, payload = sessionPayload(description = ByteArray(257))))
    }

    @Test
    fun rejectsInvalidUtf8Description() {
        val notUtf8 = byteArrayOf(0x61, 0xC3.toByte(), 0x28)
        assertRejected(rawMessage(type = 6, payload = sessionPayload(description = notUtf8)))
    }

    @Test(expected = IllegalArgumentException::class)
    fun writerRefusesLongDescription() {
        StreamWriter(ByteArrayOutputStream())
            .write(StreamMessage.SessionInfo(0f, 0f, 1f, "a".repeat(StreamMessage.MAX_DESCRIPTION_BYTES + 1)))
    }

    @Test
    fun writerWritesNothingForLongDescription() {
        val bytes = ByteArrayOutputStream()

        runCatching {
            StreamWriter(bytes)
                .write(StreamMessage.SessionInfo(0f, 0f, 1f, "a".repeat(StreamMessage.MAX_DESCRIPTION_BYTES + 1)))
        }

        assertEquals(0, bytes.size())
    }

    @Test
    fun matchesGoldenBytes() {
        val golden = listOf(
            StreamMessage.Config(640, 480, 0),
            StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null),
            StreamMessage.CameraIntrinsics(500f, 500f, 320f, 240f, Distortion(0.1f, -0.05f, 0.001f, -0.002f, 0.01f)),
            StreamMessage.SessionInfo(0f, 0f, 1f, "TUM fr3/long_office_household"),
            StreamMessage.CodecConfig(hex("000000016742001e0000000168ce3c80")),
            StreamMessage.CameraPose(0L, 1.5f, -0.25f, 2.0f, 1f, 0f, 0f, 0f, Tracking.GOOD),
            StreamMessage.Frame(true, 0L, hex("0000000165888400")),
            StreamMessage.CameraPose(33_333L, 1.51f, -0.25f, 2.0f, 0.9998477f, 0f, 0.0174524f, 0f, Tracking.LIMITED),
            StreamMessage.Frame(false, 33_333L, hex("00000001419a0200")),
            StreamMessage.CameraPose(66_666L, 0f, 0f, 0f, 1f, 0f, 0f, 0f, Tracking.LOST),
        )
        val encoded = encode(golden)
        // Gradle runs unit tests from the module directory.
        val file = File("src/test/resources/wire-golden.bin")

        if (!file.exists()) {
            file.parentFile?.mkdirs()
            file.writeBytes(encoded)
            fail("Golden file created; review it and re-run")
        }

        assertArrayEquals(file.readBytes(), encoded)
        assertEquals(golden, file.inputStream().use { readAll(it) })
    }

    @Test
    fun roundTripsEveryNewMessageType() {
        val sent = listOf(
            StreamMessage.DeviceInfo("""{"model":"Air2","deviceId":"test-device"}"""),
            StreamMessage.DeviceInfo(""),
            StreamMessage.ImuBatch(listOf(ImuSample(ImuKind.GYRO, 1_000L, 0.1f, -0.2f, 0.3f))),
            StreamMessage.ImuBatch(listOf(ImuSample(ImuKind.ACCEL, Long.MAX_VALUE, 0f, 9.81f, -0f))),
            StreamMessage.FrameTiming(1L, 2L, 3L, 4L, 5L, 6L, 7L, 8L, sizeBytes = 9, keyframe = false),
            StreamMessage.FrameTiming(-1L, Long.MIN_VALUE, Long.MAX_VALUE, 4L, 5L, 6L, 7L, 8L, Int.MAX_VALUE, true),
            StreamMessage.GlassesStats("""{"cpuApp":0.42}"""),
            StreamMessage.ClockPong(pingId = -1, phoneSendNs = 1L, glassesRecvNs = 2L, glassesSendNs = 3L),
            StreamMessage.CalibrationInfo("""{"fx":500.0}"""),
            StreamMessage.StartCapture("run-1", StreamSettings()),
            StreamMessage.StartCapture("", StreamSettings(65_535, 65_535, 255, Int.MAX_VALUE, Int.MAX_VALUE, 65_535)),
            StreamMessage.PauseCapture("run-1"),
            StreamMessage.ResumeCapture(""),
            StreamMessage.StopCapture("é"),
            StreamMessage.ClockPing(pingId = 7, phoneSendNs = -5L),
        ) + CaptureState.values().map { StreamMessage.CaptureStatus(it, "run-1", "state is $it") }

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun roundTripsEveryImuKind() {
        val sent = ImuKind.values().map {
            StreamMessage.ImuBatch(listOf(ImuSample(it, 5L, 1f, 2f, 3f)))
        }

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun roundTripsNewMessagesAtTheirLimits() {
        val sent = listOf(
            StreamMessage.ImuBatch(List(StreamMessage.MAX_IMU_SAMPLES) { ImuSample(ImuKind.ACCEL, it.toLong(), 1f, 2f, 3f) }),
            // 'é' is two bytes in UTF-8.
            StreamMessage.DeviceInfo("a".repeat(StreamMessage.MAX_JSON_BYTES)),
            StreamMessage.GlassesStats("é".repeat(StreamMessage.MAX_JSON_BYTES / 2)),
            StreamMessage.CalibrationInfo("a".repeat(StreamMessage.MAX_CALIBRATION_JSON_BYTES)),
            StreamMessage.CaptureStatus(
                CaptureState.ERROR,
                "é".repeat(StreamMessage.MAX_RUN_ID_BYTES / 2),
                "é".repeat(StreamMessage.MAX_STATUS_MESSAGE_BYTES / 2),
            ),
            StreamMessage.StartCapture("é".repeat(StreamMessage.MAX_RUN_ID_BYTES / 2), StreamSettings()),
        )

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun imuSampleEqualityIsByValue() {
        val sample = ImuSample(ImuKind.GYRO, 10L, 1f, 2f, 3f)

        assertEquals(sample, ImuSample(ImuKind.GYRO, 10L, 1f, 2f, 3f))
        assertEquals(sample.hashCode(), ImuSample(ImuKind.GYRO, 10L, 1f, 2f, 3f).hashCode())
        assertNotEquals(sample, ImuSample(ImuKind.ACCEL, 10L, 1f, 2f, 3f))
        assertNotEquals(sample, ImuSample(ImuKind.GYRO, 11L, 1f, 2f, 3f))
        assertNotEquals(sample, ImuSample(ImuKind.GYRO, 10L, 0f, 2f, 3f))
        assertNotEquals(sample, ImuSample(ImuKind.GYRO, 10L, 1f, 0f, 3f))
        assertNotEquals(sample, ImuSample(ImuKind.GYRO, 10L, 1f, 2f, 0f))
    }

    @Test
    fun acceptsTheHandBuiltNewPayloadsTheRejectionTestsStartFrom() {
        // Guards the rejection tests below: each changes one field of a payload that is otherwise valid.
        val bytes = rawMessage(type = 7, payload = "{}".toByteArray()) +
            rawMessage(type = 8, payload = imuPayload(count = 1)) +
            rawMessage(type = 9, payload = timingPayload()) +
            rawMessage(type = 10, payload = "{}".toByteArray()) +
            rawMessage(type = 11, payload = pongPayload()) +
            rawMessage(type = 12, payload = statusPayload()) +
            rawMessage(type = 13, payload = "{}".toByteArray()) +
            rawMessage(type = 20, payload = startPayload()) +
            rawMessage(type = 21, payload = stringPayload("run-1")) +
            rawMessage(type = 22, payload = stringPayload("run-1")) +
            rawMessage(type = 23, payload = stringPayload("run-1")) +
            rawMessage(type = 24, payload = pingPayload())

        assertEquals(12, readAll(ByteArrayInputStream(bytes)).size)
    }

    @Test
    fun rejectsNewMessagesWithWrongFixedSize() {
        assertRejected(rawMessage(type = 9, payload = ByteArray(68)))
        assertRejected(rawMessage(type = 9, payload = ByteArray(70)))
        assertRejected(rawMessage(type = 11, payload = ByteArray(27)))
        assertRejected(rawMessage(type = 11, payload = ByteArray(29)))
        assertRejected(rawMessage(type = 24, payload = ByteArray(11)))
        assertRejected(rawMessage(type = 24, payload = ByteArray(13)))
    }

    @Test
    fun rejectsImuBatchWithBadCount() {
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 0)))
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 513)))
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 65_535, samples = 1)))
        assertRejected(rawMessage(type = 8, payload = ByteArray(0)))
        assertRejected(rawMessage(type = 8, payload = ByteArray(1)))
    }

    @Test
    fun rejectsImuBatchWhoseSizeDisagreesWithItsCount() {
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 2, samples = 1)))
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1, samples = 2)))
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1) + ByteArray(1)))
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1).let { it.copyOf(it.size - 1) }))
    }

    @Test
    fun rejectsUnknownImuKind() {
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1, kind = 0)))
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1, kind = 3)))
        assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1, kind = 255)))
    }

    @Test
    fun rejectsNonFiniteImuValues() {
        for (bad in listOf(Float.NaN, Float.POSITIVE_INFINITY, Float.NEGATIVE_INFINITY)) {
            assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1, x = bad)))
            assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1, y = bad)))
            assertRejected(rawMessage(type = 8, payload = imuPayload(count = 1, z = bad)))
        }
    }

    @Test
    fun rejectsFrameTimingWithNegativeSize() {
        assertRejected(rawMessage(type = 9, payload = timingPayload(sizeBytes = -1)))
        assertRejected(rawMessage(type = 9, payload = timingPayload(sizeBytes = Int.MIN_VALUE)))
    }

    @Test
    fun rejectsJsonOverItsLimit() {
        assertRejected(rawMessage(type = 7, payload = ByteArray(StreamMessage.MAX_JSON_BYTES + 1) { 'a'.code.toByte() }))
        assertRejected(rawMessage(type = 10, payload = ByteArray(StreamMessage.MAX_JSON_BYTES + 1) { 'a'.code.toByte() }))
        assertRejected(
            rawMessage(type = 13, payload = ByteArray(StreamMessage.MAX_CALIBRATION_JSON_BYTES + 1) { 'a'.code.toByte() })
        )
    }

    @Test
    fun rejectsInvalidUtf8Json() {
        val notUtf8 = byteArrayOf(0x61, 0xC3.toByte(), 0x28)
        assertRejected(rawMessage(type = 7, payload = notUtf8))
        assertRejected(rawMessage(type = 10, payload = notUtf8))
        assertRejected(rawMessage(type = 13, payload = notUtf8))
    }

    @Test
    fun rejectsUnknownCaptureState() {
        assertRejected(rawMessage(type = 12, payload = statusPayload(state = 5)))
        assertRejected(rawMessage(type = 12, payload = statusPayload(state = 255)))
    }

    @Test
    fun rejectsCaptureStatusStringsOverTheirLimits() {
        assertRejected(rawMessage(type = 12, payload = statusPayload(runId = "a".repeat(65))))
        assertRejected(rawMessage(type = 12, payload = statusPayload(message = "a".repeat(257))))
    }

    @Test
    fun rejectsMalformedStringFields() {
        val notUtf8 = byteArrayOf(0x61, 0xC3.toByte(), 0x28)
        // A length that reaches past the end of the payload.
        assertRejected(rawMessage(type = 21, payload = bytesOf { writeShort(5); write("abc".toByteArray()) }))
        // A missing length, a half length, and bytes left over after the string.
        assertRejected(rawMessage(type = 21, payload = ByteArray(0)))
        assertRejected(rawMessage(type = 21, payload = ByteArray(1)))
        assertRejected(rawMessage(type = 21, payload = stringPayload("run-1") + ByteArray(1)))
        assertRejected(rawMessage(type = 12, payload = statusPayload() + ByteArray(1)))
        assertRejected(rawMessage(type = 12, payload = statusPayload().copyOf(4)))
        assertRejected(rawMessage(type = 12, payload = byteArrayOf(2)))
        assertRejected(rawMessage(type = 20, payload = startPayload() + ByteArray(1)))
        assertRejected(rawMessage(type = 20, payload = startPayload().copyOf(startPayload().size - 1)))
        // Invalid UTF-8.
        assertRejected(rawMessage(type = 12, payload = statusPayload(runIdBytes = notUtf8)))
        assertRejected(rawMessage(type = 12, payload = statusPayload(messageBytes = notUtf8)))
        assertRejected(rawMessage(type = 20, payload = startPayload(runIdBytes = notUtf8)))
        for (type in 21..23) assertRejected(rawMessage(type = type, payload = stringPayload(notUtf8)))
    }

    @Test
    fun rejectsRunIdOverItsLimitInCommands() {
        val tooLong = "a".repeat(StreamMessage.MAX_RUN_ID_BYTES + 1)
        for (type in 21..23) assertRejected(rawMessage(type = type, payload = stringPayload(tooLong)))
        assertRejected(rawMessage(type = 20, payload = startPayload(runIdBytes = tooLong.toByteArray())))
    }

    @Test
    fun rejectsNonPositiveStartCaptureSettings() {
        assertRejected(rawMessage(type = 20, payload = startPayload(width = 0)))
        assertRejected(rawMessage(type = 20, payload = startPayload(height = 0)))
        assertRejected(rawMessage(type = 20, payload = startPayload(fps = 0)))
        assertRejected(rawMessage(type = 20, payload = startPayload(bitrateBps = 0)))
        assertRejected(rawMessage(type = 20, payload = startPayload(bitrateBps = -1)))
        assertRejected(rawMessage(type = 20, payload = startPayload(keyframeIntervalMs = 0)))
        assertRejected(rawMessage(type = 20, payload = startPayload(keyframeIntervalMs = -1)))
        assertRejected(rawMessage(type = 20, payload = startPayload(imuRateHz = 0)))
    }

    @Test(expected = IllegalArgumentException::class)
    fun writerRefusesFpsOverOneByte() {
        StreamWriter(ByteArrayOutputStream())
            .write(StreamMessage.StartCapture("run-1", StreamSettings(fps = 256)))
    }

    @Test
    fun writerRefusesNewMessagesThatDoNotFitTheirFields() {
        val tooLongRunId = "a".repeat(StreamMessage.MAX_RUN_ID_BYTES + 1)
        val refused = listOf<StreamMessage>(
            StreamMessage.StartCapture("run-1", StreamSettings(fps = 256)),
            StreamMessage.StartCapture("run-1", StreamSettings(fps = 0)),
            StreamMessage.StartCapture("run-1", StreamSettings(width = 65_536)),
            StreamMessage.StartCapture("run-1", StreamSettings(height = 65_536)),
            StreamMessage.StartCapture("run-1", StreamSettings(imuRateHz = 65_536)),
            StreamMessage.StartCapture("run-1", StreamSettings(bitrateBps = 0)),
            StreamMessage.StartCapture("run-1", StreamSettings(keyframeIntervalMs = -1)),
            StreamMessage.StartCapture(tooLongRunId, StreamSettings()),
            StreamMessage.PauseCapture(tooLongRunId),
            StreamMessage.ResumeCapture(tooLongRunId),
            StreamMessage.StopCapture(tooLongRunId),
            StreamMessage.CaptureStatus(CaptureState.IDLE, tooLongRunId, ""),
            StreamMessage.CaptureStatus(CaptureState.IDLE, "", "a".repeat(StreamMessage.MAX_STATUS_MESSAGE_BYTES + 1)),
            StreamMessage.DeviceInfo("a".repeat(StreamMessage.MAX_JSON_BYTES + 1)),
            StreamMessage.GlassesStats("a".repeat(StreamMessage.MAX_JSON_BYTES + 1)),
            StreamMessage.CalibrationInfo("a".repeat(StreamMessage.MAX_CALIBRATION_JSON_BYTES + 1)),
            StreamMessage.ImuBatch(emptyList()),
            StreamMessage.ImuBatch(List(StreamMessage.MAX_IMU_SAMPLES + 1) { ImuSample(ImuKind.ACCEL, 0L, 0f, 0f, 0f) }),
            StreamMessage.FrameTiming(0L, 0L, 0L, 0L, 0L, 0L, 0L, 0L, sizeBytes = -1, keyframe = false),
        )

        for (message in refused) {
            val bytes = ByteArrayOutputStream()
            val error = runCatching { StreamWriter(bytes).write(message) }.exceptionOrNull()

            assertTrue("expected IllegalArgumentException for $message, got $error", error is IllegalArgumentException)
            assertEquals("wrote bytes for $message", 0, bytes.size())
        }
    }

    @Test
    fun encoderDefaultSettingsMatchProtocolConstants() {
        assertEquals(StreamSettings(320, 240, 30, 400_000, 1000), H264Encoder.DEFAULT_SETTINGS)
        assertEquals(StreamProtocol.TARGET_WIDTH, H264Encoder.DEFAULT_SETTINGS.width)
        assertEquals(StreamProtocol.TARGET_HEIGHT, H264Encoder.DEFAULT_SETTINGS.height)
        assertEquals(StreamProtocol.FRAME_RATE, H264Encoder.DEFAULT_SETTINGS.fps)
        assertEquals(StreamProtocol.BIT_RATE, H264Encoder.DEFAULT_SETTINGS.bitrateBps)
        assertEquals(StreamProtocol.KEYFRAME_INTERVAL_SECONDS * 1000, H264Encoder.DEFAULT_SETTINGS.keyframeIntervalMs)
    }

    @Test
    fun keyframeIntervalIsFractionalSeconds() {
        assertEquals(0.5f, H264Encoder.keyframeIntervalSeconds(500))
        assertEquals(1f, H264Encoder.keyframeIntervalSeconds(1000))
        assertEquals(2f, H264Encoder.keyframeIntervalSeconds(2000))
        assertEquals(1.001f, H264Encoder.keyframeIntervalSeconds(1001))
        assertEquals(0.001f, H264Encoder.keyframeIntervalSeconds(1))
    }

    @Test
    fun matchesGoldenBytesP2() {
        val goldenP2 = listOf(
            StreamMessage.DeviceInfo("""{"model":"Air2","deviceId":"test-device","appVersion":"2.0"}"""),
            StreamMessage.ImuBatch(listOf(ImuSample(ImuKind.GYRO, 1_000_000L, 0.1f, -0.2f, 0.3f), ImuSample(ImuKind.ACCEL, 1_002_500L, 0f, 9.81f, 0f))),
            StreamMessage.FrameTiming(33_333L, 33_333_000L, 58_000_000L, 59_000_000L, 71_000_000L, 72_000_000L, 73_000_000L, 80_000_000L, 12_345, true),
            StreamMessage.GlassesStats("""{"cpuApp":0.42,"battery":87}"""),
            StreamMessage.ClockPong(7, 1_000L, 2_000L, 2_500L),
            StreamMessage.CaptureStatus(CaptureState.ERROR, "run-1", "camera busy"),
            StreamMessage.CalibrationInfo("""{"fx":500.0}"""),
            // Pinned to 1.5 Mbps: the golden bytes were made before the default moved to 1 Mbps.
            StreamMessage.StartCapture("run-1", StreamSettings(bitrateBps = 1_500_000)),
            StreamMessage.PauseCapture("run-1"), StreamMessage.ResumeCapture("run-1"), StreamMessage.StopCapture("run-1"),
            StreamMessage.ClockPing(7, 1_000L),
        )
        val encoded = encode(goldenP2)
        // Gradle runs unit tests from the module directory.
        val file = File("src/test/resources/wire-golden-p2.bin")

        if (!file.exists()) {
            file.parentFile?.mkdirs()
            file.writeBytes(encoded)
            fail("Golden file created; review it and re-run")
        }

        assertArrayEquals(file.readBytes(), encoded)
        assertEquals(goldenP2, file.inputStream().use { readAll(it) })
    }

    // ---- Model transfer and viewer status (types 25-28 downlink, 14-15 uplink) ----

    private fun modelHeader(
        transferId: String = "20261115-101500-ab12",
        pointCount: Int = 100_000,
        payloadBytes: Int = pointCount * 9,
        boxMin: FloatArray = floatArrayOf(-1.5f, 0f, -2f),
        boxMax: FloatArray = floatArrayOf(1.5f, 2.5f, 2f),
        up: FloatArray = floatArrayOf(0f, 1f, 0f),
        front: FloatArray = floatArrayOf(0f, 0f, 1f),
        encoding: Int = 1,
        sourceName: String = "office.ply",
    ) = StreamMessage.ModelHeader(transferId, pointCount, payloadBytes, boxMin, boxMax, up, front, encoding, sourceName)

    private fun assertHeaderEquals(expected: StreamMessage.ModelHeader, actual: StreamMessage?) {
        assertTrue("expected a ModelHeader, got $actual", actual is StreamMessage.ModelHeader)
        actual as StreamMessage.ModelHeader
        assertEquals(expected.transferId, actual.transferId)
        assertEquals(expected.pointCount, actual.pointCount)
        assertEquals(expected.payloadBytes, actual.payloadBytes)
        assertTrue(expected.boxMin.contentEquals(actual.boxMin))
        assertTrue(expected.boxMax.contentEquals(actual.boxMax))
        assertTrue(expected.up.contentEquals(actual.up))
        assertTrue(expected.front.contentEquals(actual.front))
        assertEquals(expected.encoding, actual.encoding)
        assertEquals(expected.sourceName, actual.sourceName)
    }

    private fun headerPayload(
        id: String = "xfer-1",
        pointCount: Int = 10, payloadBytes: Int = 90,
        box: List<Float> = listOf(-1f, -1f, -1f, 1f, 1f, 1f),
        up: List<Float> = listOf(0f, 1f, 0f), front: List<Float> = listOf(0f, 0f, 1f),
        encoding: Int = 1, sourceName: ByteArray = "m.ply".toByteArray(),
    ): ByteArray = bytesOf {
        write(stringPayload(id))
        writeInt(pointCount)
        writeInt(payloadBytes)
        (box + up + front).forEach(::writeFloat)
        writeByte(encoding)
        write(stringPayload(sourceName))
    }

    private fun chunkPayload(id: String = "xfer-1", offset: Int = 0, data: ByteArray = byteArrayOf(1, 2, 3)): ByteArray =
        bytesOf { write(stringPayload(id)); writeInt(offset); write(data) }

    private fun endPayload(id: String = "xfer-1", crc: Int = 0x1234_5678): ByteArray =
        bytesOf { write(stringPayload(id)); writeInt(crc) }

    private fun modelStatusPayload(
        state: Int = 1, id: String = "xfer-1", bytes: Int = 16384, ns: Long = 5L,
        reason: ByteArray = ByteArray(0),
    ): ByteArray = bytesOf {
        writeByte(state)
        write(stringPayload(id))
        writeInt(bytes)
        writeLong(ns)
        write(stringPayload(reason))
    }

    private fun statsPayload(id: String = "xfer-1", ns: Long = 5L, fps: Float = 30f, drawn: Int = 100_000): ByteArray =
        bytesOf { write(stringPayload(id)); writeLong(ns); writeFloat(fps); writeInt(drawn) }

    @Test
    fun roundTripModelHeader() {
        val headers = listOf(
            modelHeader(),
            modelHeader(
                transferId = "", pointCount = 1, payloadBytes = 9, sourceName = "",
                boxMin = floatArrayOf(0f, 0f, 0f), boxMax = floatArrayOf(0f, 0f, 0f),
                up = floatArrayOf(0f, 0f, -1f), front = floatArrayOf(1f, 0f, 0f),
            ),
            modelHeader(
                transferId = "a".repeat(StreamMessage.MAX_RUN_ID_BYTES),
                pointCount = StreamProtocol.MAX_MODEL_POINTS,
                // 'é' is two bytes in UTF-8, so this is exactly 256 bytes.
                sourceName = "é".repeat(StreamMessage.MAX_DESCRIPTION_BYTES / 2),
            ),
        )

        val read = readAll(ByteArrayInputStream(encode(headers)))

        assertEquals(headers.size, read.size)
        headers.zip(read).forEach { (sent, got) -> assertHeaderEquals(sent, got) }
    }

    @Test
    fun roundTripModelChunk() {
        val sent = listOf(
            StreamMessage.ModelChunk("xfer-1", 0, ByteArray(0)),
            StreamMessage.ModelChunk("xfer-1", 16384, ByteArray(StreamProtocol.MODEL_CHUNK_BYTES) { it.toByte() }),
            StreamMessage.ModelChunk("é", Int.MAX_VALUE, byteArrayOf(-1, 0, 7)),
        )

        val read = readAll(ByteArrayInputStream(encode(sent)))

        assertEquals(sent, read)
        assertEquals(StreamProtocol.MODEL_CHUNK_BYTES, (read[1] as StreamMessage.ModelChunk).data.size)
    }

    @Test
    fun roundTripModelEnd() {
        val sent = listOf(
            StreamMessage.ModelEnd("xfer-1", 0L),
            StreamMessage.ModelEnd("xfer-1", 0x8000_0000L),
            StreamMessage.ModelEnd("xfer-1", 0xFFFF_FFFFL),
        )

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun modelEndWritesTheCrcAsUnsigned32Bits() {
        val bytes = encode(listOf(StreamMessage.ModelEnd("x", 0xFFFF_FFFFL)))

        assertArrayEquals(rawMessage(type = 27, payload = endPayload(id = "x", crc = -1)), bytes)
    }

    @Test
    fun roundTripCloseViewer() {
        val sent = listOf(StreamMessage.CloseViewer("xfer-1"), StreamMessage.CloseViewer(""))

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun roundTripModelStatus() {
        val sent = ModelState.values().map {
            StreamMessage.ModelStatus("xfer-1", it, bytes = 32_768, glassesNs = Long.MAX_VALUE, reason = "state is $it")
        } + listOf(
            StreamMessage.ModelStatus("", ModelState.FAILED, 0, -1L, ""),
            StreamMessage.ModelStatus(
                "a".repeat(StreamMessage.MAX_RUN_ID_BYTES), ModelState.FAILED, Int.MAX_VALUE, 0L,
                "é".repeat(StreamMessage.MAX_STATUS_MESSAGE_BYTES / 2),
            ),
        )

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun roundTripViewerStats() {
        val sent = listOf(
            StreamMessage.ViewerStats("xfer-1", 123_456_789L, 29.5f, 100_000),
            StreamMessage.ViewerStats("", 0L, 0f, 0),
        )

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
    }

    @Test
    fun acceptsTheHandBuiltModelPayloadsTheRejectionTestsStartFrom() {
        val bytes = rawMessage(25, headerPayload()) +
            rawMessage(26, chunkPayload()) +
            rawMessage(27, endPayload()) +
            rawMessage(28, stringPayload("xfer-1")) +
            rawMessage(14, modelStatusPayload()) +
            rawMessage(15, statsPayload())

        val read = readAll(ByteArrayInputStream(bytes))

        assertEquals(6, read.size)
        assertEquals(StreamMessage.ModelChunk("xfer-1", 0, byteArrayOf(1, 2, 3)), read[1])
        assertEquals(StreamMessage.ModelEnd("xfer-1", 0x1234_5678L), read[2])
        assertEquals(StreamMessage.CloseViewer("xfer-1"), read[3])
        assertEquals(StreamMessage.ModelStatus("xfer-1", ModelState.RECEIVING, 16384, 5L, ""), read[4])
        assertEquals(StreamMessage.ViewerStats("xfer-1", 5L, 30f, 100_000), read[5])
    }

    @Test
    fun modelChunkOverMaxIsRejected() {
        val data = ByteArray(StreamProtocol.MODEL_CHUNK_BYTES + 1)
        val bytes = ByteArrayOutputStream()

        val error = runCatching { StreamWriter(bytes).write(StreamMessage.ModelChunk("xfer-1", 0, data)) }.exceptionOrNull()

        assertTrue("expected IllegalArgumentException, got $error", error is IllegalArgumentException)
        assertEquals(0, bytes.size())
        assertRejected(rawMessage(type = 26, payload = chunkPayload(data = data)))
    }

    @Test
    fun modelHeaderNonUnitUpIsRejected() {
        val badUp = floatArrayOf(0f, 2f, 0f)
        val bytes = ByteArrayOutputStream()

        val error = runCatching { StreamWriter(bytes).write(modelHeader(up = badUp)) }.exceptionOrNull()

        assertTrue("expected IllegalArgumentException, got $error", error is IllegalArgumentException)
        assertEquals(0, bytes.size())
        assertRejected(rawMessage(type = 25, payload = headerPayload(up = listOf(0f, 2f, 0f))))
        assertRejected(rawMessage(type = 25, payload = headerPayload(front = listOf(0f, 0f, 0f))))
    }

    @Test
    fun modelStatusUnknownStateIsRejected() {
        assertRejected(rawMessage(type = 14, payload = modelStatusPayload(state = 0)))
        assertRejected(rawMessage(type = 14, payload = modelStatusPayload(state = 8)))
        assertEquals(null, ModelState.fromWire(99))
    }

    @Test
    fun pointCountOverMaxIsRejected() {
        val over = StreamProtocol.MAX_MODEL_POINTS + 1
        val bytes = ByteArrayOutputStream()

        val error = runCatching {
            StreamWriter(bytes).write(modelHeader(pointCount = over, payloadBytes = over * 9))
        }.exceptionOrNull()

        assertTrue("expected IllegalArgumentException, got $error", error is IllegalArgumentException)
        assertEquals(0, bytes.size())
        assertRejected(rawMessage(type = 25, payload = headerPayload(pointCount = over, payloadBytes = over * 9)))
    }

    @Test
    fun oldReaderSkipsNewTypes() {
        // The current reader can't have type 26 removed, so this shows the mechanism an older reader
        // relies on: a frame of a type it doesn't know (99 here), laid out as a ModelChunk, is skipped
        // whole and the Config behind it is returned.
        val config = StreamMessage.Config(width = 640, height = 480, rotationDegrees = 0)
        val chunk = encode(listOf(StreamMessage.ModelChunk("xfer-1", 0, ByteArray(1000) { it.toByte() })))
        assertEquals(26, chunk[0].toInt())
        val unknownTypeChunk = chunk.copyOf().also { it[0] = 99 }
        val reader = StreamReader(ByteArrayInputStream(unknownTypeChunk + encode(listOf(config))))

        assertEquals(config, reader.read())
        assertNull(reader.read())
    }

    @Test
    fun rejectsMalformedModelMessages() {
        // Header: wrong encoding, non-positive or over-max counts, non-finite or inverted box, trailing bytes.
        assertRejected(rawMessage(25, headerPayload(encoding = 2)))
        assertRejected(rawMessage(25, headerPayload(pointCount = 0, payloadBytes = 0)))
        assertRejected(rawMessage(25, headerPayload(pointCount = -1)))
        assertRejected(rawMessage(25, headerPayload(payloadBytes = 0)))
        assertRejected(rawMessage(25, headerPayload(box = listOf(Float.NaN, 0f, 0f, 1f, 1f, 1f))))
        assertRejected(rawMessage(25, headerPayload(box = listOf(2f, 0f, 0f, 1f, 1f, 1f))))
        assertRejected(rawMessage(25, headerPayload(up = listOf(Float.NaN, 1f, 0f))))
        assertRejected(rawMessage(25, headerPayload(id = "a".repeat(StreamMessage.MAX_RUN_ID_BYTES + 1))))
        assertRejected(rawMessage(25, headerPayload(sourceName = ByteArray(StreamMessage.MAX_DESCRIPTION_BYTES + 1))))
        assertRejected(rawMessage(25, headerPayload() + byteArrayOf(0)))
        assertRejected(rawMessage(25, headerPayload().copyOf(20)))
        // Chunk: negative offset, no offset.
        assertRejected(rawMessage(26, chunkPayload(offset = -1)))
        assertRejected(rawMessage(26, stringPayload("xfer-1")))
        // End: wrong size.
        assertRejected(rawMessage(27, endPayload() + byteArrayOf(0)))
        assertRejected(rawMessage(27, stringPayload("xfer-1")))
        // Close: trailing bytes, over-long id.
        assertRejected(rawMessage(28, stringPayload("x") + byteArrayOf(0)))
        assertRejected(rawMessage(28, stringPayload("a".repeat(StreamMessage.MAX_RUN_ID_BYTES + 1))))
        // Status: negative bytes, over-long reason, trailing bytes.
        assertRejected(rawMessage(14, modelStatusPayload(bytes = -1)))
        assertRejected(rawMessage(14, modelStatusPayload(reason = ByteArray(StreamMessage.MAX_STATUS_MESSAGE_BYTES + 1))))
        assertRejected(rawMessage(14, modelStatusPayload() + byteArrayOf(0)))
        // Stats: non-finite or negative fps, negative points, wrong size.
        assertRejected(rawMessage(15, statsPayload(fps = Float.NaN)))
        assertRejected(rawMessage(15, statsPayload(fps = -1f)))
        assertRejected(rawMessage(15, statsPayload(drawn = -1)))
        assertRejected(rawMessage(15, statsPayload() + byteArrayOf(0)))
    }

    @Test
    fun writerRefusesModelMessagesTheReaderWouldReject() {
        val tooLongId = "a".repeat(StreamMessage.MAX_RUN_ID_BYTES + 1)
        val refused = listOf<StreamMessage>(
            modelHeader(encoding = 2),
            modelHeader(pointCount = 0, payloadBytes = 0),
            modelHeader(payloadBytes = 0),
            modelHeader(transferId = tooLongId),
            modelHeader(sourceName = "a".repeat(StreamMessage.MAX_DESCRIPTION_BYTES + 1)),
            modelHeader(boxMin = floatArrayOf(Float.NaN, 0f, 0f)),
            modelHeader(boxMin = floatArrayOf(2f, 0f, 0f), boxMax = floatArrayOf(1f, 1f, 1f)),
            modelHeader(front = floatArrayOf(0f, 0f, 0.5f)),
            StreamMessage.ModelChunk(tooLongId, 0, ByteArray(1)),
            StreamMessage.ModelChunk("xfer-1", -1, ByteArray(1)),
            StreamMessage.ModelEnd(tooLongId, 0L),
            StreamMessage.ModelEnd("xfer-1", -1L),
            StreamMessage.ModelEnd("xfer-1", 0x1_0000_0000L),
            StreamMessage.CloseViewer(tooLongId),
            StreamMessage.ModelStatus(tooLongId, ModelState.RECEIVING, 0, 0L, ""),
            StreamMessage.ModelStatus("xfer-1", ModelState.RECEIVING, -1, 0L, ""),
            StreamMessage.ModelStatus("xfer-1", ModelState.FAILED, 0, 0L, "a".repeat(StreamMessage.MAX_STATUS_MESSAGE_BYTES + 1)),
            StreamMessage.ViewerStats(tooLongId, 0L, 30f, 0),
            StreamMessage.ViewerStats("xfer-1", 0L, Float.NaN, 0),
            StreamMessage.ViewerStats("xfer-1", 0L, -1f, 0),
            StreamMessage.ViewerStats("xfer-1", 0L, 30f, -1),
        )

        for (message in refused) {
            val bytes = ByteArrayOutputStream()
            val error = runCatching { StreamWriter(bytes).write(message) }.exceptionOrNull()

            assertTrue("expected IllegalArgumentException for $message, got $error", error is IllegalArgumentException)
            assertEquals("wrote bytes for $message", 0, bytes.size())
        }
    }

    @Test(expected = IllegalArgumentException::class)
    fun modelHeaderVectorsMustHaveThreeComponents() {
        modelHeader(up = floatArrayOf(0f, 1f))
    }

    private fun encode(messages: List<StreamMessage>): ByteArray {
        val bytes = ByteArrayOutputStream()
        val writer = StreamWriter(bytes)
        messages.forEach(writer::write)
        return bytes.toByteArray()
    }

    private fun readAll(input: InputStream): List<StreamMessage> {
        val reader = StreamReader(input)
        return generateSequence { reader.read() }.toList()
    }

    private fun rawMessage(type: Int, payload: ByteArray): ByteArray =
        bytesOf { writeByte(type); writeInt(payload.size); write(payload) }

    private fun assertRejected(bytes: ByteArray) {
        val error = runCatching { StreamReader(ByteArrayInputStream(bytes)).read() }.exceptionOrNull()
        assertTrue("expected ProtocolException, got $error", error is ProtocolException)
    }

    private fun intrinsicsPayload(
        fx: Float = 500f, fy: Float = 500f, cx: Float = 320f, cy: Float = 240f,
        model: Int = 0,
        k1: Float = 0f, k2: Float = 0f, p1: Float = 0f, p2: Float = 0f, k3: Float = 0f,
    ): ByteArray = bytesOf {
        listOf(fx, fy, cx, cy).forEach(::writeFloat)
        writeByte(model)
        listOf(k1, k2, p1, p2, k3).forEach(::writeFloat)
    }

    private fun posePayload(
        px: Float = 0f, py: Float = 0f, pz: Float = 0f,
        qw: Float = 1f, qx: Float = 0f, qy: Float = 0f, qz: Float = 0f,
        tracking: Int = 2,
    ): ByteArray = bytesOf {
        writeLong(0L)
        listOf(px, py, pz, qw, qx, qy, qz).forEach(::writeFloat)
        writeByte(tracking)
    }

    private fun sessionPayload(
        upX: Float = 0f, upY: Float = 0f, upZ: Float = 1f,
        description: ByteArray = ByteArray(0),
    ): ByteArray = bytesOf {
        listOf(upX, upY, upZ).forEach(::writeFloat)
        write(description)
    }

    /** [count] is what the header claims; [samples] is how many samples follow. */
    private fun imuPayload(
        count: Int, samples: Int = count, kind: Int = 1, x: Float = 0f, y: Float = 9.81f, z: Float = 0f,
    ): ByteArray = bytesOf {
        writeShort(count)
        repeat(samples) {
            writeByte(kind)
            writeLong(1_000L)
            listOf(x, y, z).forEach(::writeFloat)
        }
    }

    private fun timingPayload(sizeBytes: Int = 100, flags: Int = 1): ByteArray = bytesOf {
        repeat(8) { writeLong(it.toLong()) }
        writeInt(sizeBytes)
        writeByte(flags)
    }

    private fun pongPayload(): ByteArray = bytesOf { writeInt(7); writeLong(1L); writeLong(2L); writeLong(3L) }

    private fun pingPayload(): ByteArray = bytesOf { writeInt(7); writeLong(1L) }

    private fun stringPayload(text: String): ByteArray = stringPayload(text.toByteArray())

    private fun stringPayload(bytes: ByteArray): ByteArray = bytesOf { writeShort(bytes.size); write(bytes) }

    private fun statusPayload(
        state: Int = 2,
        runId: String = "run-1", runIdBytes: ByteArray = runId.toByteArray(),
        message: String = "ok", messageBytes: ByteArray = message.toByteArray(),
    ): ByteArray = bytesOf {
        writeByte(state)
        write(stringPayload(runIdBytes))
        write(stringPayload(messageBytes))
    }

    private fun startPayload(
        runIdBytes: ByteArray = "run-1".toByteArray(),
        width: Int = 640, height: Int = 480, fps: Int = 30,
        bitrateBps: Int = 1_500_000, keyframeIntervalMs: Int = 1000, imuRateHz: Int = 400,
    ): ByteArray = bytesOf {
        write(stringPayload(runIdBytes))
        writeShort(width)
        writeShort(height)
        writeByte(fps)
        writeInt(bitrateBps)
        writeInt(keyframeIntervalMs)
        writeShort(imuRateHz)
    }

    private fun hex(text: String): ByteArray {
        require(text.length % 2 == 0) { "Odd number of hex digits" }
        return ByteArray(text.length / 2) { text.substring(2 * it, 2 * it + 2).toInt(16).toByte() }
    }

    private fun bytesOf(write: DataOutputStream.() -> Unit): ByteArray =
        ByteArrayOutputStream().also { DataOutputStream(it).write() }.toByteArray()

    /** Hands out one to three bytes per read, the way a socket can. */
    private class TrickleInputStream(bytes: ByteArray) : InputStream() {
        private val source = ByteArrayInputStream(bytes)
        private var chunk = 1

        override fun read(): Int = source.read()

        override fun read(b: ByteArray, off: Int, len: Int): Int {
            val count = minOf(len, chunk)
            chunk = chunk % 3 + 1
            return source.read(b, off, count)
        }
    }
}
