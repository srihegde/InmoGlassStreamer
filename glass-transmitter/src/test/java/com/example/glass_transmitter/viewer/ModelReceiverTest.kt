package com.example.glass_transmitter.viewer

import com.example.streamcore.ModelState
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.model.PointCloudCodec
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ModelReceiverTest {

    private val sent = mutableListOf<StreamMessage>()
    private val progress = mutableListOf<Pair<String, Int>>()
    private val models = mutableListOf<ReceivedModel>()
    private val failures = mutableListOf<Pair<String, String>>()
    private var now = 1_000L

    private val receiver = ModelReceiver(
        clock = { now++ },
        send = { sent += it },
        listener = object : ModelReceiver.Listener {
            override fun onProgress(transferId: String, percent: Int) { progress += transferId to percent }
            override fun onModel(m: ReceivedModel) { models += m }
            override fun onFailed(transferId: String, reason: String) { failures += transferId to reason }
        },
    )

    private val positions = floatArrayOf(0f, 0f, 0f, 1f, 2f, 3f, 0.5f, 1f, 1.5f, 1f, 0f, 3f)
    private val colors = ByteArray(12) { it.toByte() }
    private val encoded = PointCloudCodec.encode(positions, colors, 4)

    private fun header(
        id: String = "t1",
        points: Int = encoded.pointCount,
        bytes: Int = encoded.payload.size,
        encoding: Int = StreamProtocol.MODEL_ENCODING_QUANTIZED,
    ) = StreamMessage.ModelHeader(
        id, points, bytes, encoded.boxMin, encoded.boxMax,
        floatArrayOf(0f, 1f, 0f), floatArrayOf(0f, 0f, -1f), encoding, "chair.ply",
    )

    private fun chunk(id: String, offset: Int, length: Int) =
        StreamMessage.ModelChunk(id, offset, encoded.payload.copyOfRange(offset, offset + length))

    private fun statuses() = sent.filterIsInstance<StreamMessage.ModelStatus>()

    @Test
    fun assemblesAndAcksEachChunk() {
        assertTrue(receiver.onDownlink(header()))
        assertTrue(receiver.onDownlink(chunk("t1", 0, 20)))
        assertTrue(receiver.onDownlink(chunk("t1", 20, 16)))
        assertTrue(receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32)))

        val s = statuses()
        assertEquals(
            listOf(ModelState.RECEIVING, ModelState.RECEIVING, ModelState.RECEIVING, ModelState.RECEIVED),
            s.map { it.state },
        )
        assertEquals(listOf(0, 20, 36, 36), s.map { it.bytes })
        assertTrue(s.all { it.transferId == "t1" && it.reason == "" })
        assertEquals(listOf(1_000L, 1_001L, 1_002L, 1_003L), s.map { it.glassesNs })
        assertEquals(listOf("t1" to 0, "t1" to 55, "t1" to 100), progress)
        assertTrue(failures.isEmpty())

        val m = models.single()
        assertEquals("t1", m.transferId)
        assertEquals("chair.ply", m.sourceName)
        assertEquals(4, m.model.pointCount)
        assertArrayEquals(colors, m.model.colors)
        assertArrayEquals(floatArrayOf(0f, 1f, 0f), m.up, 0f)
        assertArrayEquals(floatArrayOf(0f, 0f, -1f), m.front, 0f)
        assertArrayEquals(encoded.boxMax, m.boxMax, 0f)
        for (i in positions.indices) assertEquals(positions[i], m.model.positions[i], 1e-3f)
    }

    @Test
    fun crcMismatchFails() {
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 36))
        sent.clear()
        receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32 xor 1))

        val s = statuses().single()
        assertEquals(ModelState.FAILED, s.state)
        assertEquals("Model transfer failed. Send again from the phone.", s.reason)
        assertEquals(listOf("t1" to "Model transfer failed. Send again from the phone."), failures)
        assertTrue(models.isEmpty())
    }

    @Test
    fun endBeforeAllBytesFails() {
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 20))
        receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32))
        assertEquals(ModelState.FAILED, statuses().last().state)
        assertEquals(1, failures.size)
        assertTrue(models.isEmpty())
    }

    @Test
    fun newHeaderReplacesTransferInProgress() {
        receiver.onDownlink(header(id = "old"))
        receiver.onDownlink(chunk("old", 0, 18))
        receiver.onDownlink(header(id = "new"))
        sent.clear()

        receiver.onDownlink(chunk("old", 18, 18))
        receiver.onDownlink(StreamMessage.ModelEnd("old", encoded.crc32))
        assertTrue(sent.isEmpty())
        assertTrue(models.isEmpty() && failures.isEmpty())

        receiver.onDownlink(chunk("new", 0, 36))
        receiver.onDownlink(StreamMessage.ModelEnd("new", encoded.crc32))
        assertEquals("new", models.single().transferId)
        assertEquals(listOf(36, 36), statuses().map { it.bytes })
    }

    @Test
    fun outOfOrderChunkIgnored() {
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 10))
        sent.clear()
        progress.clear()

        // A gap, then a duplicate: neither is copied, each is re-acked with the in-order count.
        assertTrue(receiver.onDownlink(chunk("t1", 20, 16)))
        assertTrue(receiver.onDownlink(chunk("t1", 0, 10)))
        assertEquals(listOf(10, 10), statuses().map { it.bytes })
        assertTrue(statuses().all { it.state == ModelState.RECEIVING })
        assertTrue(progress.isEmpty())

        receiver.onDownlink(chunk("t1", 10, 26))
        receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32))
        assertEquals(1, models.size)
    }

    @Test
    fun chunkForUnknownTransferIgnored() {
        assertTrue(receiver.onDownlink(chunk("ghost", 0, 10)))
        assertTrue(receiver.onDownlink(StreamMessage.ModelEnd("ghost", 0)))
        assertTrue(sent.isEmpty() && failures.isEmpty() && models.isEmpty())
    }

    @Test
    fun chunkPastThePayloadFails() {
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 30))
        sent.clear()
        receiver.onDownlink(StreamMessage.ModelChunk("t1", 30, ByteArray(16)))
        assertEquals(ModelState.FAILED, statuses().single().state)
        assertEquals(30, statuses().single().bytes)
        assertEquals(1, failures.size)
    }

    @Test
    fun badPayloadSizeRejected() {
        receiver.onDownlink(header(bytes = encoded.payload.size - 1))
        val s = statuses().single()
        assertEquals(ModelState.FAILED, s.state)
        assertTrue(s.reason.isNotEmpty())
        assertEquals(1, failures.size)
        // A rejected header never reports progress, so the viewer doesn't open for it.
        assertTrue(progress.isEmpty())

        // Nothing was allocated: chunks for it go nowhere.
        sent.clear()
        receiver.onDownlink(chunk("t1", 0, 10))
        assertTrue(sent.isEmpty())
    }

    @Test
    fun badPointCountOrEncodingRejected() {
        receiver.onDownlink(header(points = 0, bytes = 0))
        receiver.onDownlink(
            header(points = StreamProtocol.MAX_MODEL_POINTS + 1, bytes = 9 * (StreamProtocol.MAX_MODEL_POINTS + 1)),
        )
        receiver.onDownlink(header(encoding = 2))
        assertEquals(3, failures.size)
        assertTrue(statuses().all { it.state == ModelState.FAILED })
        assertTrue(models.isEmpty())
    }

    @Test
    fun discardDropsTheTransferAndSendsClosed() {
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 20))
        sent.clear()
        progress.clear()

        assertEquals("t1", receiver.discard())
        val closed = statuses().single()
        assertEquals(ModelState.CLOSED, closed.state)
        assertEquals("t1", closed.transferId)
        assertEquals(20, closed.bytes)

        // Whatever still arrives for it is ignored: no acks, progress, model or failure.
        sent.clear()
        receiver.onDownlink(chunk("t1", 20, 16))
        receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32))
        assertTrue(sent.isEmpty())
        assertTrue(progress.isEmpty())
        assertTrue(models.isEmpty())
        assertTrue(failures.isEmpty())
    }

    @Test
    fun discardWithNothingInFlightDoesNothing() {
        assertNull(receiver.discard())
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 36))
        receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32))
        sent.clear()
        // The model is whole: nothing to discard.
        assertNull(receiver.discard())
        assertTrue(sent.isEmpty())
    }

    @Test
    fun disconnectDropsTheTransferSilently() {
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 20))
        sent.clear()
        progress.clear()

        assertEquals("t1", receiver.onDisconnected())
        // The link is gone: nothing is sent, and the caller shows the failure.
        assertTrue(sent.isEmpty())
        receiver.onDownlink(chunk("t1", 20, 16))
        receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32))
        assertTrue(sent.isEmpty())
        assertTrue(progress.isEmpty())
        assertTrue(models.isEmpty())
        assertNull(receiver.onDisconnected())
    }

    private val stallNs = 15_000_000_000L

    @Test
    fun stalledTransferFailsAfterFifteenSeconds() {
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 20))
        sent.clear()

        now += stallNs - 10
        assertNull("still within the limit", receiver.checkStall())
        assertTrue(sent.isEmpty())

        now += 10
        assertEquals("t1", receiver.checkStall())
        val failed = statuses().single()
        assertEquals(ModelState.FAILED, failed.state)
        assertEquals("t1", failed.transferId)
        assertEquals(20, failed.bytes)
        assertEquals("Model transfer failed. Send again from the phone.", failed.reason)
        assertEquals(listOf("t1" to "Model transfer failed. Send again from the phone."), failures)

        // It is gone: the rest is ignored and it can't fail twice.
        sent.clear()
        receiver.onDownlink(chunk("t1", 20, 16))
        receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32))
        assertTrue(sent.isEmpty())
        assertTrue(models.isEmpty())
        now += stallNs
        assertNull(receiver.checkStall())
    }

    @Test
    fun eachChunkRestartsTheStallTimer() {
        receiver.onDownlink(header())
        now += stallNs - 1_000
        receiver.onDownlink(chunk("t1", 0, 20))
        now += stallNs - 1_000
        // A duplicate still shows the phone is sending.
        receiver.onDownlink(chunk("t1", 0, 20))
        now += stallNs - 1_000

        assertNull(receiver.checkStall())
        assertTrue(failures.isEmpty())
    }

    @Test
    fun noStallWithNothingInFlight() {
        now += stallNs
        assertNull(receiver.checkStall())
        receiver.onDownlink(header())
        receiver.onDownlink(chunk("t1", 0, 36))
        receiver.onDownlink(StreamMessage.ModelEnd("t1", encoded.crc32))
        now += stallNs
        assertNull(receiver.checkStall())
        assertTrue(failures.isEmpty())
    }

    @Test
    fun nonModelMessagesNotConsumed() {
        assertFalse(receiver.onDownlink(StreamMessage.CloseViewer("t1")))
        assertFalse(receiver.onDownlink(StreamMessage.ModelStatus("t1", ModelState.RECEIVED, 0, 0, "")))
        assertTrue(sent.isEmpty())
        assertNull(models.firstOrNull())
    }
}
