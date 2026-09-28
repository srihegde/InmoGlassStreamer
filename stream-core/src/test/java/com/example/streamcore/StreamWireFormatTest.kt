package com.example.streamcore

import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.io.DataOutputStream
import java.io.InputStream
import java.net.ProtocolException
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class StreamWireFormatTest {

    @Test
    fun roundTripsEveryMessageType() {
        val sent = listOf(
            StreamMessage.Config(width = 320, height = 240, rotationDegrees = 90),
            StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67, 1, 2, 0, 0, 0, 1, 0x68, 3)),
            StreamMessage.Frame(isKeyframe = true, presentationTimeUs = 1_234_567L, data = byteArrayOf(9, 8, 7)),
            StreamMessage.Frame(isKeyframe = false, presentationTimeUs = Long.MAX_VALUE, data = ByteArray(0)),
        )

        assertEquals(sent, readAll(ByteArrayInputStream(encode(sent))))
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

    @Test(expected = ProtocolException::class)
    fun rejectsUnknownMessageType() {
        StreamReader(ByteArrayInputStream(rawMessage(type = 99, payload = ByteArray(0)))).read()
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
