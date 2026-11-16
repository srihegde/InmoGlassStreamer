package com.example.reconstruction.glassesview

import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.input.Downlink
import com.example.streamcore.ModelState
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.model.EncodedModel
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class ModelSenderTest {
    private val chunk = StreamProtocol.MODEL_CHUNK_BYTES
    private val sentMessages = ArrayList<StreamMessage>()
    private var accept = true
    private val downlink = Downlink { sentMessages.add(it); accept }

    private var nowNs = 1_000L
    private val states = ArrayList<SendState>()
    private val events = ArrayList<Pair<String, String>>()
    private val stats = ArrayList<StreamMessage.ViewerStats>()
    private val sender = ModelSender(
        { nowNs },
        object : ModelSender.Listener {
            override fun onState(s: SendState) { states.add(s) }
            override fun onEvent(name: String, detail: String) { events.add(name to detail) }
            override fun onViewerStats(s: StreamMessage.ViewerStats) { stats.add(s) }
        },
    )

    @Before
    fun setUp() {
        accept = true
    }

    private fun model(bytes: Int) = EncodedModel(
        pointCount = bytes / 9,
        boxMin = floatArrayOf(0f, 0f, 0f),
        boxMax = floatArrayOf(1f, 2f, 3f),
        payload = ByteArray(bytes) { (it * 7).toByte() },
        crc32 = 0xDEADBEEFL,
    )

    private fun start(bytes: Int = 200 * 1024, id: String = "t1") =
        sender.start(id, model(bytes), Vec3(0.0, -2.0, 0.0), Vec3(0.0, 0.0, 3.0), "bunny.ply", downlink)

    private fun ack(bytes: Int, id: String = "t1", state: ModelState = ModelState.RECEIVING, reason: String = "", glassesNs: Long = 5L) =
        sender.onStatus(StreamMessage.ModelStatus(id, state, bytes, glassesNs, reason))

    private fun chunks() = sentMessages.filterIsInstance<StreamMessage.ModelChunk>()
    private fun eventNames() = events.map { it.first }
    private fun ms(n: Int) = n * 1_000_000L

    @Test
    fun sendsHeaderThenWindowOfEight() {
        start()

        val header = sentMessages[0] as StreamMessage.ModelHeader
        assertEquals("t1", header.transferId)
        assertEquals(200 * 1024, header.payloadBytes)
        assertEquals(200 * 1024 / 9, header.pointCount)
        assertEquals(StreamProtocol.MODEL_ENCODING_QUANTIZED, header.encoding)
        assertEquals("bunny.ply", header.sourceName)
        assertArrayEquals(floatArrayOf(0f, 0f, 0f), header.boxMin, 0f)
        assertArrayEquals(floatArrayOf(1f, 2f, 3f), header.boxMax, 0f)
        assertArrayEquals(floatArrayOf(0f, -1f, 0f), header.up, 1e-6f)
        assertArrayEquals(floatArrayOf(0f, 0f, 1f), header.front, 1e-6f)
        assertEquals(1 + StreamProtocol.MODEL_WINDOW_CHUNKS, sentMessages.size)
        assertEquals((0 until 8).map { it * chunk }, chunks().map { it.offset })
        assertTrue(chunks().all { it.data.size == chunk })
        assertEquals("t1", sender.transferId)
    }

    @Test
    fun ackRefillsWindow() {
        start()
        ack(chunk)
        assertEquals(9, chunks().size)
        assertEquals(8 * chunk, chunks().last().offset)

        ack(3 * chunk)
        assertEquals(11, chunks().size)

        // An acknowledgement that does not advance sends nothing.
        ack(3 * chunk)
        assertEquals(11, chunks().size)
    }

    @Test
    fun chunkDataIsThePayloadSlice() {
        val m = model(chunk + 100)
        sender.start("t1", m, Vec3(0.0, 1.0, 0.0), Vec3(1.0, 0.0, 0.0), "a.ply", downlink)

        val c = chunks()
        assertArrayEquals(m.payload.copyOfRange(0, chunk), c[0].data)
        assertArrayEquals(m.payload.copyOfRange(chunk, chunk + 100), c[1].data)
    }

    @Test
    fun endFollowsLastChunkWithCrc() {
        start(bytes = 3 * chunk + 10)

        assertEquals(4, chunks().size)
        val end = sentMessages.last() as StreamMessage.ModelEnd
        assertEquals(StreamMessage.ModelEnd("t1", 0xDEADBEEFL), end)
        assertEquals(1, sentMessages.count { it is StreamMessage.ModelEnd })
        assertEquals(10, chunks().last().data.size)
    }

    @Test
    fun endIsSentOnceAfterLastChunkOfALargeModel() {
        start()
        assertTrue(sentMessages.none { it is StreamMessage.ModelEnd })
        ack(chunk)
        assertTrue(sentMessages.none { it is StreamMessage.ModelEnd })
        // The window now reaches the end of the payload, so the end goes with the last chunk.
        ack(5 * chunk)
        assertTrue(sentMessages.last() is StreamMessage.ModelEnd)
        ack(200 * 1024)
        assertEquals(1, sentMessages.count { it is StreamMessage.ModelEnd })
        assertEquals(13, chunks().size)
        assertEquals(200 * 1024 - 12 * chunk, chunks().last().data.size)
    }

    @Test
    fun progressAndEta() {
        start(bytes = 10 * chunk)
        assertEquals(SendState.Sending(0, null), states.last())

        nowNs += ms(1000)
        ack(2 * chunk)
        assertEquals(SendState.Sending(20, null), states.last())

        // 2 more chunks in 1 s: 6 chunks left at 2 chunks/s.
        nowNs += ms(1000)
        ack(4 * chunk)
        assertEquals(SendState.Sending(40, 3), states.last())

        nowNs += ms(1000)
        ack(10 * chunk)
        assertEquals(SendState.Sending(100, 0), states.last())
    }

    @Test
    fun receivedGivesOnGlassesWithTransferMs() {
        start(bytes = 9 * 1000)
        nowNs += ms(9400)
        ack(0, state = ModelState.RECEIVED)

        assertEquals(SendState.OnGlasses(1000, 9400), states.last())
        assertEquals("glasses_received", events.last().first)
        assertEquals("no RECEIVING status came first", "transferMs=9400 glassesNs=5", events.last().second)
    }

    @Test
    fun receivedEventCarriesTheGlassesTimes() {
        start(bytes = 9 * 1000)
        nowNs += ms(100)
        ack(16, glassesNs = 6_000_000_000L)
        nowNs += ms(100)
        ack(32, glassesNs = 6_100_000_000L)
        nowNs += ms(900)
        ack(0, state = ModelState.RECEIVED, glassesNs = 9_000_000_000L)

        assertEquals("transferMs=1100 glassesNs=9000000000 firstReceivingGlassesNs=6000000000", events.last().second)
    }

    @Test
    fun theFirstReceivingTimeIsPerTransfer() {
        start(bytes = 9 * 1000)
        ack(16, glassesNs = 1_000L)
        start(bytes = 9 * 1000, id = "t2")
        ack(0, id = "t2", state = ModelState.RECEIVED, glassesNs = 7_000L)
        assertEquals("transferMs=0 glassesNs=7000", events.last().second)
    }

    @Test
    fun staleTransferIgnored() {
        start()
        val before = states.size
        ack(chunk, id = "old")
        ack(0, id = "old", state = ModelState.FAILED, reason = "x")
        ack(0, id = "old", state = ModelState.PLACED)
        sender.onViewerStats(StreamMessage.ViewerStats("old", 1L, 30f, 100))

        assertEquals(before, states.size)
        assertEquals(8, chunks().size)
        assertTrue(stats.isEmpty())
    }

    @Test
    fun noAckFor10sFails() {
        start()
        nowNs += ms(9999)
        sender.tick()
        assertEquals(SendState.Sending(0, null), states.last())

        nowNs += ms(1)
        sender.tick()
        assertEquals(SendState.Failed("Glasses stopped answering"), states.last())
        assertEquals("failed", events.last().first)
    }

    @Test
    fun noAckTimeoutTellsTheGlassesToCloseTheViewer() {
        start()
        nowNs += ms(10_000)
        sender.tick()

        assertEquals(StreamMessage.CloseViewer("t1"), sentMessages.last())
    }

    @Test
    fun disconnectSendsNoCloseViewer() {
        start()
        sender.onDisconnected()

        assertTrue(sentMessages.none { it is StreamMessage.CloseViewer })
    }

    @Test
    fun glassesFailureSendsNoCloseViewer() {
        // The glasses show their own failure screen; closing it at once would hide it.
        start()
        ack(0, state = ModelState.FAILED, reason = "Model transfer failed. Send again from the phone.")

        assertTrue(sentMessages.none { it is StreamMessage.CloseViewer })
    }

    @Test
    fun ackRestartsTheTimeout() {
        start()
        nowNs += ms(9000)
        ack(chunk)
        nowNs += ms(9000)
        sender.tick()

        assertTrue(states.last() is SendState.Sending)
    }

    @Test
    fun tickAfterReceivedDoesNotFail() {
        start(bytes = 1000)
        ack(0, state = ModelState.RECEIVED)
        nowNs += ms(60_000)
        sender.tick()

        assertTrue(states.last() is SendState.OnGlasses)
    }

    @Test
    fun disconnectMidTransferFails() {
        start()
        sender.onDisconnected()

        assertEquals(SendState.Failed("Glasses disconnected"), states.last())
    }

    @Test
    fun disconnectWhenIdleDoesNothing() {
        sender.onDisconnected()

        assertTrue(states.isEmpty())
    }

    @Test
    fun downlinkRefusalFails() {
        accept = false
        start()

        assertEquals(SendState.Failed("Glasses disconnected"), states.last())
        assertEquals(1, sentMessages.size)
    }

    @Test
    fun downlinkRefusalOnLaterChunkFails() {
        start()
        accept = false
        ack(chunk)

        assertEquals(SendState.Failed("Glasses disconnected"), states.last())
        // Late acknowledgements of a failed transfer change nothing.
        accept = true
        val sent = sentMessages.size
        ack(2 * chunk)
        assertEquals(sent, sentMessages.size)
        assertTrue(states.last() is SendState.Failed)
    }

    @Test
    fun restartAfterFailureWorks() {
        start()
        sender.onDisconnected()
        sentMessages.clear()

        start(id = "t2")

        assertEquals("t2", sender.transferId)
        assertEquals(SendState.Sending(0, null), states.last())
        assertEquals("t2", (sentMessages[0] as StreamMessage.ModelHeader).transferId)
        assertEquals(8, chunks().size)
        // The first transfer's statuses are stale now.
        ack(chunk, id = "t1")
        assertEquals(8, chunks().size)
        ack(chunk, id = "t2")
        assertEquals(9, chunks().size)
    }

    @Test
    fun closeSendsCloseViewer() {
        start()
        sender.close(downlink)

        assertEquals(StreamMessage.CloseViewer("t1"), sentMessages.last())
        assertEquals(SendState.Idle, states.last())
        assertNull(sender.transferId)
        assertEquals("viewer_closed", events.last().first)
    }

    @Test
    fun closeWithoutTransferSendsNothing() {
        sender.close(downlink)

        assertTrue(sentMessages.isEmpty())
        assertTrue(events.isEmpty())
    }

    @Test
    fun closedStatusGivesIdle() {
        start(bytes = 1000)
        ack(0, state = ModelState.PLACED)
        ack(0, state = ModelState.CLOSED)

        assertEquals(SendState.Idle, states.last())
        assertNull(sender.transferId)
        assertEquals("viewer_closed", events.last().first)
    }

    @Test
    fun glassesFailureGivesFailedWithReason() {
        start()
        ack(0, state = ModelState.FAILED, reason = "Bad data")

        assertEquals(SendState.Failed("Bad data"), states.last())
    }

    @Test
    fun placingPlacedTrackingLostMapped() {
        start(bytes = 1000)
        ack(0, state = ModelState.RECEIVED)
        ack(0, state = ModelState.PLACING)
        assertEquals(SendState.Placing, states.last())
        ack(0, state = ModelState.PLACED)
        assertEquals(SendState.Placed, states.last())
        ack(0, state = ModelState.TRACKING_LOST)
        assertEquals(SendState.TrackingLost, states.last())
        ack(0, state = ModelState.PLACED)
        assertEquals(SendState.Placed, states.last())
    }

    @Test
    fun placedAgainAfterLockedAdjustIsAdjustDone() {
        // Locked → double tap → Adjust sends nothing, so the next lock is PLACED straight after PLACED.
        start(bytes = 1000)
        ack(0, state = ModelState.RECEIVED)
        ack(0, state = ModelState.PLACING)
        ack(0, state = ModelState.PLACED)
        ack(0, state = ModelState.PLACED)

        assertEquals(listOf("placed", "adjust_done"), eventNames().filter { it == "placed" || it == "adjust_done" })
    }

    @Test
    fun placedOnTrackingRecoveryIsNotAdjustDone() {
        start(bytes = 1000)
        ack(0, state = ModelState.RECEIVED)
        ack(0, state = ModelState.PLACED)
        ack(0, state = ModelState.TRACKING_LOST)
        ack(0, state = ModelState.PLACED)

        assertEquals(listOf("placed"), eventNames().filter { it == "placed" || it == "adjust_done" })
    }

    @Test
    fun viewerStatsForwardedForCurrentTransfer() {
        start()
        val s = StreamMessage.ViewerStats("t1", 9L, 31.5f, 100_000)
        sender.onViewerStats(s)

        assertEquals(listOf(s), stats)
    }

    @Test
    fun eventsInOrder() {
        start(bytes = 2 * chunk)
        ack(chunk)
        ack(2 * chunk)
        ack(0, state = ModelState.RECEIVED)
        ack(0, state = ModelState.PLACING)
        ack(0, state = ModelState.PLACED)
        ack(0, state = ModelState.PLACING)
        ack(0, state = ModelState.PLACED)
        ack(0, state = ModelState.TRACKING_LOST)
        sender.close(downlink)

        assertEquals(
            listOf(
                "send_started", "first_chunk", "last_chunk", "glasses_received", "placed",
                "adjust_done", "tracking_lost", "viewer_closed",
            ),
            eventNames(),
        )
    }

    @Test
    fun chunkEventsCarryPhoneNanoseconds() {
        start(bytes = 20 * chunk)
        assertEquals("first_chunk" to "1000", events[1])
        nowNs = 5_000_000_000L
        ack(12 * chunk)
        ack(20 * chunk)

        assertEquals("last_chunk" to "5000000000", events.single { it.first == "last_chunk" })
    }

    @Test
    fun failedEventCarriesReason() {
        start()
        sender.onDisconnected()

        assertEquals("failed" to "Glasses disconnected", events.last())
    }
}
