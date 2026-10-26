package com.example.streamcore

import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.io.DataOutputStream
import java.io.File
import java.io.InputStream
import java.net.ProtocolException
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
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
