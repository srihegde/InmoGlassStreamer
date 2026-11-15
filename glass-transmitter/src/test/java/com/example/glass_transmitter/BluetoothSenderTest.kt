package com.example.glass_transmitter

import com.example.streamcore.CaptureState
import com.example.streamcore.FrameQueuePolicy
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamReader
import com.example.streamcore.StreamSettings
import com.example.streamcore.StreamWriter
import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.net.ProtocolException
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicLong
import kotlin.concurrent.thread
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/** The sender's socket paths, run over in-memory streams instead of a Bluetooth socket. */
class BluetoothSenderTest {

    @Test
    fun downlinkBytesDriveTheController() {
        val sent = mutableListOf<StreamMessage>()
        val camera = RecordingCamera()
        val imu = RecordingImu()
        val controller = CaptureController(
            clock = { 1_000L },
            camera = camera,
            imu = imu,
            send = { sent += it },
            identity = GlassesIdentity("Air2", "device-1", "1.0", "0"),
        )
        val settings = StreamSettings(width = 1280, height = 720, keyframeIntervalMs = 500)
        val phone = ByteArrayOutputStream()
        StreamWriter(phone).apply {
            write(StreamMessage.ClockPing(1, 500L))
            write(StreamMessage.StartCapture("run-1", settings))
            write(StreamMessage.ClockPing(2, 600L))
            write(StreamMessage.StopCapture("run-1"))
        }

        readDownlink(ByteArrayInputStream(phone.toByteArray()), controller::onDownlink)

        assertEquals(listOf("start $settings", "stop"), camera.calls)
        assertEquals(listOf("start 400", "stop"), imu.calls)
        assertEquals(CaptureState.IDLE, controller.state)
        assertEquals(
            listOf(
                StreamMessage.ClockPong(1, 500L, 1_000L, 1_000L),
                StreamMessage.CaptureStatus(CaptureState.STARTING, "run-1", ""),
                StreamMessage.ClockPong(2, 600L, 1_000L, 1_000L),
                StreamMessage.CaptureStatus(CaptureState.IDLE, "run-1", ""),
            ),
            sent,
        )
    }

    @Test(expected = ProtocolException::class)
    fun malformedDownlinkEndsTheSession() {
        // A ClockPing whose payload is one byte short.
        val bytes = byteArrayOf(24, 0, 0, 0, 11) + ByteArray(11)

        readDownlink(ByteArrayInputStream(bytes)) {}
    }

    @Test
    fun framesAreQueuedButClockPongsAreWrittenAtOnce() {
        val timing = FrameTimingTracker()
        val socket = ByteArrayOutputStream()
        val uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), timing, clock = { 77L })
        val frame = StreamMessage.Frame(true, 33_333L, byteArrayOf(1, 2, 3))

        uplink.send(frame)
        uplink.send(StreamMessage.GlassesStats("{}"))
        assertEquals("queued messages wait for the writer", 0, socket.size())

        uplink.send(StreamMessage.ClockPong(5, 500L, 60L, 70L))
        assertEquals(listOf(StreamMessage.ClockPong(5, 500L, 60L, 77L)), readAll(socket))
        assertEquals(socket.size().toLong(), uplink.bytesSent)

        assertEquals(frame, uplink.policy.poll())
        assertEquals(StreamMessage.GlassesStats("{}"), uplink.policy.poll())
        assertNull(uplink.policy.poll())
        timing.onSensor(33_333L, 1L, 2L)
        timing.onEncodeIn(33_333L, 3L)
        timing.onEncodeOut(33_333L, 4L, 3, true)
        assertEquals("the enqueue time was taken when the frame was queued", 77L, timing.onWrite(33_333L, 80L, 90L)?.enqueueNs)
    }

    @Test
    fun clockPongSendTimeIsTakenOnceTheWriterIsFree() {
        val socket = ByteArrayOutputStream()
        val uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), FrameTimingTracker(), clock = System::nanoTime)
        val writing = CountDownLatch(1)
        val writerFreedNs = AtomicLong()
        // Stands in for a frame write in progress on the writer thread.
        val frameWrite = thread {
            synchronized(uplink.writer) {
                writing.countDown()
                Thread.sleep(200)
                writerFreedNs.set(System.nanoTime())
            }
        }
        assertTrue(writing.await(2, TimeUnit.SECONDS))

        uplink.send(StreamMessage.ClockPong(1, 500L, 10L, 20L))
        frameWrite.join()

        val pong = readAll(socket).single() as StreamMessage.ClockPong
        assertTrue("the wait for the writer counts as glasses time", pong.glassesSendNs >= writerFreedNs.get())
    }

    @Test
    fun eachWrittenFrameIsFollowedByItsTiming() {
        val timing = FrameTimingTracker()
        val socket = ByteArrayOutputStream()
        var now = 100L
        val uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), timing, clock = { synchronized(this) { now++ } })
        val writer = thread { uplink.writeQueued() }

        val frame = StreamMessage.Frame(true, 33_333L, byteArrayOf(1, 2, 3))
        timing.onSensor(33_333L, 33_333_000L, 40L)
        timing.onEncodeIn(33_333L, 50L)
        timing.onEncodeOut(33_333L, 60L, size = 3, key = true)
        uplink.send(StreamMessage.Config(640, 480, 0))
        uplink.send(frame)

        assertEquals(2, awaitMessages(socket, count = 2).size)
        // The frame's timing waits for the next batch rather than going out in a flush of its own.
        Thread.sleep(50)
        assertEquals(2, readAll(socket).size)
        uplink.send(StreamMessage.GlassesStats("{}"))
        val written = awaitMessages(socket, count = 4)
        uplink.policy.close()
        writer.join(2_000)
        assertFalse(writer.isAlive)

        assertEquals(StreamMessage.Config(640, 480, 0), written[0])
        assertEquals(frame, written[1])
        assertEquals("ahead of the next batch's messages", StreamMessage.GlassesStats("{}"), written[3])
        val frameTiming = written[2] as StreamMessage.FrameTiming
        assertEquals(
            StreamMessage.FrameTiming(33_333L, 33_333_000L, 40L, 50L, 60L, frameTiming.enqueueNs, frameTiming.writeStartNs, frameTiming.writeEndNs, 3, true),
            frameTiming,
        )
        assertTrue("enqueued, then written", frameTiming.enqueueNs < frameTiming.writeStartNs && frameTiming.writeStartNs < frameTiming.writeEndNs)
    }

    @Test
    fun queuedMessagesGoOutTogetherWithOneFlush() {
        val socket = FlushCountingStream()
        val uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), FrameTimingTracker(), clock = System::nanoTime)
        val queued = listOf(
            StreamMessage.Config(640, 480, 0),
            StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1)),
            imuBatch(1_000_000L),
            StreamMessage.Frame(true, 33_333L, ByteArray(20_000) { it.toByte() }),
            imuBatch(3_500_000L),
            StreamMessage.GlassesStats("{}"),
        )
        queued.forEach(uplink::send)

        val writer = thread { uplink.writeQueued() }
        val written = awaitMessages(socket, count = queued.size)
        uplink.policy.close()
        writer.join(2_000)

        assertEquals("in the order they were queued", queued, written)
        assertEquals("one flush for the whole batch", 1, socket.flushes)
        assertEquals("written in one go, even past the writer's own buffer", 1, socket.writes)
    }

    @Test
    fun framesInABatchEndWhenTheBatchIsFlushed() {
        val timing = FrameTimingTracker()
        val socket = FlushCountingStream()
        val ticks = AtomicLong(1_000L)
        val uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), timing, clock = { ticks.getAndAdd(10) })
        val first = StreamMessage.Frame(true, 1L, byteArrayOf(1))
        val second = StreamMessage.Frame(false, 2L, byteArrayOf(2))
        for (frame in listOf(first, second)) {
            timing.onSensor(frame.presentationTimeUs, 1L, 2L)
            timing.onEncodeIn(frame.presentationTimeUs, 3L)
            timing.onEncodeOut(frame.presentationTimeUs, 4L, 1, frame.isKeyframe)
            uplink.send(frame)
        }

        val writer = thread { uplink.writeQueued() }
        assertEquals(2, awaitMessages(socket, count = 2).size)
        uplink.send(imuBatch(5_000_000L))
        val written = awaitMessages(socket, count = 5)
        uplink.policy.close()
        writer.join(2_000)

        assertEquals(listOf(first, second), written.take(2))
        val timings = written.subList(2, 4).map { it as StreamMessage.FrameTiming }
        assertEquals(listOf(1L, 2L), timings.map { it.ptsUs })
        assertEquals("both end at the batch's flush", timings[0].writeEndNs, timings[1].writeEndNs)
        assertTrue("each starts when its own bytes began", timings[0].writeStartNs < timings[1].writeStartNs)
        assertTrue(timings[1].writeStartNs < timings[1].writeEndNs)
        assertEquals(imuBatch(5_000_000L), written[4])
        assertEquals("the frames' batch, then the timings with the next one", 2, socket.flushes)
    }

    @Test
    fun aMessageTheWriterRefusesIsSkippedAndTheNextOneStillGoes() {
        val socket = ByteArrayOutputStream()
        val uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), FrameTimingTracker(), clock = System::nanoTime)
        // Over the status message's 256-byte limit: StreamWriter refuses it before writing a byte.
        uplink.send(StreamMessage.CaptureStatus(CaptureState.ERROR, "run-1", "x".repeat(1_000)))
        uplink.send(StreamMessage.GlassesStats("{}"))

        val writer = thread { uplink.writeQueued() }
        val written = awaitMessages(socket, count = 1)
        uplink.send(StreamMessage.GlassesStats("{\"later\":1}"))
        val later = awaitMessages(socket, count = 2)
        uplink.policy.close()
        writer.join(2_000)

        assertEquals(listOf(StreamMessage.GlassesStats("{}")), written)
        assertEquals("the writer is still running", StreamMessage.GlassesStats("{\"later\":1}"), later[1])
        assertFalse(writer.isAlive)
    }

    @Test
    fun aBatchIsCappedSoAFullQueueStillFlushesInSteps() {
        val socket = FlushCountingStream()
        val uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), FrameTimingTracker(), clock = System::nanoTime)
        // Three 40 kB keyframes: two fill a batch past its 64 kB.
        val frames = (1..3).map { StreamMessage.Frame(true, it.toLong(), ByteArray(40_000) { b -> b.toByte() }) }
        frames.forEach(uplink::send)

        val writer = thread { uplink.writeQueued() }
        val written = awaitMessages(socket, count = 3)
        uplink.policy.close()
        writer.join(2_000)

        assertEquals(frames, written)
        assertEquals(2, socket.flushes)
    }

    @Test
    fun aPongArrivingMidBatchGoesOutBetweenWholeMessages() {
        val socket = FlushCountingStream()
        val frames = (1..3).map { StreamMessage.Frame(it == 1, it.toLong(), ByteArray(100) { b -> b.toByte() }) }
        val pongSent = CountDownLatch(1)
        lateinit var uplink: Uplink
        var writerClockCalls = 0
        uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), FrameTimingTracker(), clock = {
            // The writer asks the time as each frame starts; as the second does, the phone's ping is answered.
            if (Thread.currentThread().name == "uplink-writer" && ++writerClockCalls == 2) {
                thread { uplink.send(StreamMessage.ClockPong(9, 500L, 2L, 3L)); pongSent.countDown() }
                assertTrue(pongSent.await(2, TimeUnit.SECONDS))
            }
            42L
        })
        frames.forEach(uplink::send)

        val writer = thread(name = "uplink-writer") { uplink.writeQueued() }
        val written = awaitMessages(socket, count = 4)
        uplink.policy.close()
        writer.join(2_000)

        // The half-written batch (the first frame) was flushed ahead of the pong; nothing was split.
        assertEquals(listOf(frames[0], StreamMessage.ClockPong(9, 500L, 2L, 42L), frames[1], frames[2]), written)
    }

    @Test
    fun clockPongIsFlushedOnItsOwn() {
        val socket = FlushCountingStream()
        val uplink = Uplink(socket, FrameQueuePolicy(requestKeyframe = {}), FrameTimingTracker(), clock = { 5L })
        uplink.send(imuBatch(1_000_000L))

        uplink.send(StreamMessage.ClockPong(1, 500L, 2L, 3L))

        assertEquals(listOf(StreamMessage.ClockPong(1, 500L, 2L, 5L)), readAll(socket))
        assertTrue("written and flushed at once, ahead of the queue", socket.flushes >= 1)
        assertEquals(imuBatch(1_000_000L), uplink.policy.poll())
    }

    /** Records flushes and the writes that reach the "socket". */
    private class FlushCountingStream : ByteArrayOutputStream() {
        @Volatile var flushes = 0
        @Volatile var writes = 0

        @Synchronized
        override fun write(b: ByteArray, off: Int, len: Int) {
            writes++
            super.write(b, off, len)
        }

        override fun flush() {
            flushes++
        }
    }

    private fun imuBatch(t: Long) =
        StreamMessage.ImuBatch(listOf(ImuSample(ImuKind.GYRO, t, 0.1f, 0f, 0f), ImuSample(ImuKind.ACCEL, t, 0f, 9.8f, 0f)))

    private fun readAll(socket: ByteArrayOutputStream): List<StreamMessage> {
        val reader = StreamReader(ByteArrayInputStream(socket.toByteArray()))
        return generateSequence { reader.read() }.toList()
    }

    private fun awaitMessages(socket: ByteArrayOutputStream, count: Int): List<StreamMessage> {
        val deadline = System.currentTimeMillis() + 2_000
        while (true) {
            val reader = StreamReader(ByteArrayInputStream(socket.toByteArray()))
            val messages = generateSequence { runCatching { reader.read() }.getOrNull() }.toList()
            if (messages.size >= count || System.currentTimeMillis() > deadline) return messages
            Thread.sleep(10)
        }
    }

    private class RecordingCamera : CameraPort {
        val calls = mutableListOf<String>()
        override fun start(settings: StreamSettings, output: (StreamMessage) -> Unit, onError: (String) -> Unit) {
            calls += "start $settings"
        }
        override fun stop() { calls += "stop" }
    }

    private class RecordingImu : ImuPort {
        val calls = mutableListOf<String>()
        override val available = true
        override fun start(rateHz: Int, output: (StreamMessage.ImuBatch) -> Unit): Boolean {
            calls += "start $rateHz"
            return true
        }
        override fun stop() { calls += "stop" }
    }
}
