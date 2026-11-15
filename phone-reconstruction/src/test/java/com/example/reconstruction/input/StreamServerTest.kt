package com.example.reconstruction.input

import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamReader
import com.example.streamcore.StreamSettings
import com.example.streamcore.StreamWriter
import com.example.streamcore.Tracking
import java.io.IOException
import java.io.InputStream
import java.io.OutputStream
import java.io.PipedInputStream
import java.io.PipedOutputStream
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executors
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

class StreamServerTest {
    /** Keeps the events, and the downlinks it is handed, in order. */
    private class Listener : InputListener {
        val events = CopyOnWriteArrayList<String>()
        val downlinks = CopyOnWriteArrayList<Downlink>()

        /** What each connection was, why each ended, and the decoder failures. */
        val connections = CopyOnWriteArrayList<String>()
        val reasons = CopyOnWriteArrayList<String>()
        val decoderErrors = CopyOnWriteArrayList<String>()
        override fun onConnected(connection: String) {
            connections += connection
            events += "connected"
        }
        override fun onDisconnected(reason: String) {
            reasons += reason
            events += "disconnected"
        }
        override fun onDecoderError(reason: String) {
            decoderErrors += reason
        }
        override fun onInfo(info: InputInfo) {
            events += "info"
        }
        override fun onPose(pose: StreamMessage.CameraPose) = Unit
        override fun onFrame(frame: DecodedFrame) = Unit
        override fun onDownlinkOpened(downlink: Downlink) {
            events += "downlink"
            downlinks += downlink
        }
        override fun onDownlinkClosed(downlink: Downlink) {
            events += "downlink gone"
            closed += downlink
        }
        val closed = CopyOnWriteArrayList<Downlink>()
    }

    private object NoFrames : FrameSink {
        override fun decode(frame: StreamMessage.Frame) = false
        override fun close() = Unit
    }

    private val listener = Listener()
    private val inputs = mutableListOf<StreamInput>()

    @After
    fun stopInputs() = inputs.forEach(StreamInput::stop)

    private fun session(l: InputListener) = StreamSession(l, { _, _, _ -> NoFrames }, { 0L })

    private fun awaitUntil(what: String, condition: () -> Boolean) {
        val deadline = System.currentTimeMillis() + TIMEOUT_MS
        while (!condition()) {
            if (System.currentTimeMillis() > deadline) fail("timed out waiting for $what; events ${listener.events}")
            Thread.sleep(10)
        }
    }

    /** The next message on [input], failing rather than waiting for ever. */
    private fun readWithin(input: InputStream): StreamMessage? {
        val reading = Executors.newSingleThreadExecutor()
        try {
            return reading.submit<StreamMessage?> { StreamReader(input).read() }.get(TIMEOUT_MS, TimeUnit.MILLISECONDS)
        } finally {
            reading.shutdownNow()
        }
    }

    private fun connectTcp(port: Int): Socket {
        val deadline = System.currentTimeMillis() + TIMEOUT_MS
        while (true) {
            try {
                return Socket(InetAddress.getByAddress(byteArrayOf(127, 0, 0, 1)), port)
            } catch (e: IOException) {
                if (System.currentTimeMillis() > deadline) throw e
                Thread.sleep(20)
            }
        }
    }

    @Test
    fun writesDownlinkOnTheSameSocket() {
        val port = ServerSocket(0).use { it.localPort }
        val input = TcpStreamInput(listener, port) { l -> session(l) }.also { inputs += it }
        input.start()
        connectTcp(port).use { socket ->
            awaitUntil("the downlink") { listener.downlinks.isNotEmpty() }
            val downlink = listener.downlinks.single()
            val start = StreamMessage.StartCapture("20261030-191500-a3f9", StreamSettings())
            assertTrue(downlink.send(StreamMessage.ClockPing(1, 123L)))
            assertTrue(downlink.send(start))
            socket.soTimeout = TIMEOUT_MS.toInt()
            val reader = StreamReader(socket.getInputStream())
            assertEquals(StreamMessage.ClockPing(1, 123L), reader.read())
            assertEquals(start, reader.read())
            // The uplink on the same socket still works.
            StreamWriter(socket.getOutputStream()).write(StreamMessage.Config(640, 480, 0))
            awaitUntil("the info") { "info" in listener.events }
        }
        awaitUntil("the disconnect") { "disconnected" in listener.events }
        assertEquals(listOf("connected", "downlink", "info", "downlink gone", "disconnected"), listener.events)
        assertTrue("the same downlink is closed", listener.closed.single() === listener.downlinks.single())
        assertFalse("nothing is sent once the connection has ended", listener.downlinks.single().send(StreamMessage.ClockPing(2, 0L)))
    }

    @Test
    fun serveLoopSharedByTcpInput() {
        // The TCP input is the shared server: every connection gets a downlink, withdrawn when it ends,
        // and a fresh one on reconnecting.
        val port = ServerSocket(0).use { it.localPort }
        val input: StreamInput = TcpStreamInput(listener, port) { l -> session(l) }.also { inputs += it }
        input.start()
        connectTcp(port).use { awaitUntil("the first downlink") { listener.downlinks.size == 1 } }
        awaitUntil("the first disconnect") { "disconnected" in listener.events }
        connectTcp(port).use { awaitUntil("the second downlink") { listener.downlinks.size == 2 } }
        awaitUntil("the second disconnect") { listener.events.count { it == "disconnected" } == 2 }
        assertTrue("a new downlink per connection", listener.downlinks[1] !== listener.downlinks[0])
        assertEquals("each connection closes its own downlink", listener.downlinks.toList(), listener.closed.toList())
    }

    /** Connections made by hand, for a server that isn't on a socket. */
    private class PipeAcceptor : StreamAcceptor {
        class Ends(val toServer: PipedOutputStream, val fromServer: PipedInputStream, val connection: StreamConnection)

        private val waiting = LinkedBlockingQueue<StreamConnection>()
        @Volatile var closed = false
        @Volatile var opened = 0

        /** A connection whose output goes to [Ends.fromServer], or to [output] if given. Closing it ends its input. */
        fun connect(output: OutputStream? = null): Ends {
            val toServer = PipedOutputStream()
            val serverIn = PipedInputStream(toServer, 1 shl 16)
            val fromServer = PipedInputStream(1 shl 16)
            val serverOut = PipedOutputStream(fromServer)
            val connection = object : StreamConnection {
                override val input: InputStream = serverIn
                override val output: OutputStream = output ?: serverOut
                override fun close() {
                    // A piped read only ends when the writing end closes.
                    toServer.close()
                    serverOut.close()
                }
            }
            waiting.put(connection)
            return Ends(toServer, fromServer, connection)
        }

        override fun accept(): StreamConnection {
            while (!closed) {
                waiting.poll(10, TimeUnit.MILLISECONDS)?.let { return it }
            }
            throw IOException("closed")
        }

        override fun close() {
            closed = true
        }
    }

    @Test
    fun aServerThatStopsListeningWhileServingListensAgainAfterwards() {
        val acceptors = CopyOnWriteArrayList<PipeAcceptor>()
        val pending = PipeAcceptor()
        val server = StreamServer("test-input", listener, ::session, retryDelayMs = 10, listenWhileServing = false) {
            // Each listen makes a new acceptor; the first one gets the connection made below.
            (if (acceptors.isEmpty()) pending else PipeAcceptor()).also { acceptors += it }
        }.also { inputs += it }
        val ends = pending.connect()
        server.start()
        awaitUntil("the connection") { "downlink" in listener.events }
        assertTrue("stops listening while serving", acceptors.single().closed)
        assertTrue(listener.downlinks.single().send(StreamMessage.ClockPing(9, 1L)))
        assertEquals(StreamMessage.ClockPing(9, 1L), readWithin(ends.fromServer))
        ends.toServer.close()
        awaitUntil("the disconnect") { "disconnected" in listener.events }
        awaitUntil("listening again") { acceptors.size == 2 }
    }

    @Test
    fun anAcceptorThatCantOpenYetIsRetried() {
        val attempts = AtomicInteger()
        val server = StreamServer("test-input", listener, ::session, retryDelayMs = 10, listenWhileServing = true) {
            if (attempts.incrementAndGet() < 3) throw IOException("Bluetooth is off")
            PipeAcceptor()
        }.also { inputs += it }
        server.start()
        awaitUntil("the third attempt") { attempts.get() >= 3 }
    }

    @Test
    fun aFailedDownlinkWriteClosesTheConnection() {
        val acceptor = PipeAcceptor()
        val server = StreamServer("test-input", listener, ::session, retryDelayMs = 10, listenWhileServing = true) { acceptor }
            .also { inputs += it }
        val broken = object : OutputStream() {
            override fun write(b: Int) = throw IOException("Broken pipe")
            override fun write(b: ByteArray, off: Int, len: Int) = throw IOException("Broken pipe")
        }
        acceptor.connect(output = broken)
        server.start()
        awaitUntil("the connection") { "downlink" in listener.events }
        // Writing fails, so the connection is closed and the read waiting on it ends too.
        listener.downlinks.single().send(StreamMessage.ClockPing(1, 1L))
        awaitUntil("the disconnect") { "disconnected" in listener.events }
        assertEquals("the write's failure, not the read it ended", "downlink write failed: IOException: Broken pipe", listener.reasons.single())
    }

    @Test
    fun anExceptionWithoutAMessageIsStillDescribed() {
        // Bluetooth's socket streams throw a bare IOException: the reason says where, or what caused it.
        val acceptor = PipeAcceptor()
        val server = StreamServer("test-input", listener, ::session, retryDelayMs = 10, listenWhileServing = true) { acceptor }
            .also { inputs += it }
        val bare = object : OutputStream() {
            override fun write(b: Int) = throw IOException()
            override fun write(b: ByteArray, off: Int, len: Int) = throw IOException()
        }
        val caused = object : OutputStream() {
            override fun write(b: Int) = throw IOException(null as String?, java.net.SocketException("Connection reset"))
            override fun write(b: ByteArray, off: Int, len: Int) = throw IOException(null as String?, java.net.SocketException("Connection reset"))
        }
        server.start()
        for ((i, output) in listOf(bare, caused).withIndex()) {
            acceptor.connect(output = output)
            awaitUntil("connection $i") { listener.downlinks.size == i + 1 }
            listener.downlinks[i].send(StreamMessage.ClockPing(1, 1L))
            awaitUntil("disconnect $i") { listener.reasons.size == i + 1 }
        }
        val (where, why) = listener.reasons
        assertTrue(where, where.startsWith("downlink write failed: IOException (no message) at ") && where.endsWith(".write"))
        assertEquals("downlink write failed: IOException, caused by SocketException: Connection reset", why)
    }

    @Test
    fun theReasonAConnectionEndedIsPassedOn() {
        val acceptor = PipeAcceptor()
        val server = StreamServer("test-input", listener, ::session, retryDelayMs = 10, listenWhileServing = true) { acceptor }
            .also { inputs += it }
        server.start()
        val first = acceptor.connect()
        awaitUntil("the first connection") { "downlink" in listener.events }
        first.toServer.close()
        awaitUntil("the first disconnect") { listener.reasons.size == 1 }
        assertEquals("the sender closed the stream", listener.reasons[0])

        // A header with a negative payload length: a malformed stream.
        val second = acceptor.connect()
        second.toServer.write(byteArrayOf(1, -1, -1, -1, -1))
        second.toServer.flush()
        awaitUntil("the second disconnect") { listener.reasons.size == 2 }
        assertTrue(listener.reasons[1], listener.reasons[1].startsWith("ProtocolException: "))
        assertEquals("what connected, by its name", 2, listener.connections.size)
        assertTrue(listener.connections.all { it.isNotEmpty() })
    }

    @Test
    fun aDecoderFailureIsReportedAndEndsTheConnectionWithItsReason() {
        val acceptor = PipeAcceptor()
        val failing = object : FrameSink {
            override fun decode(frame: StreamMessage.Frame): Boolean = throw IllegalStateException("codec died")
            override fun close() = Unit
        }
        val server = StreamServer(
            "test-input", listener, { l -> StreamSession(l, { _, _, _ -> failing }, { 0L }) }, retryDelayMs = 10, listenWhileServing = true,
        ) { acceptor }.also { inputs += it }
        server.start()
        val ends = acceptor.connect()
        awaitUntil("the connection") { "downlink" in listener.events }
        val writer = StreamWriter(ends.toServer)
        writer.write(StreamMessage.Config(64, 48, 0))
        writer.write(StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67)))
        writer.write(StreamMessage.Frame(true, 0L, ByteArray(10)))
        awaitUntil("the disconnect") { "disconnected" in listener.events }

        assertEquals(listOf("IllegalStateException: codec died"), listener.decoderErrors.toList())
        assertEquals("decoder failed: IllegalStateException: codec died", listener.reasons.single())
    }

    @Test
    fun aListenerFailureIsNotBlamedOnTheDecoder() {
        val acceptor = PipeAcceptor()
        val server = StreamServer(
            "test-input", listener,
            { l ->
                val failing = object : InputListener by l {
                    override fun onPose(pose: StreamMessage.CameraPose) = throw IllegalStateException("bad pose state")
                }
                StreamSession(failing, { _, _, _ -> throw AssertionError("no decoder is needed") }, { 0L })
            },
            retryDelayMs = 10, listenWhileServing = true,
        ) { acceptor }.also { inputs += it }
        server.start()
        val ends = acceptor.connect()
        awaitUntil("the connection") { "downlink" in listener.events }
        StreamWriter(ends.toServer).write(StreamMessage.CameraPose(0L, 0f, 0f, 0f, 1f, 0f, 0f, 0f, Tracking.GOOD))
        awaitUntil("the disconnect") { "disconnected" in listener.events }

        assertTrue("not a decoder error", listener.decoderErrors.isEmpty())
        assertEquals("stream handling failed: IllegalStateException: bad pose state", listener.reasons.single())
    }

    @Test
    fun aStampedMessageIsMadeOnTheWriterJustBeforeItIsWritten() {
        val acceptor = PipeAcceptor()
        val server = StreamServer("test-input", listener, ::session, retryDelayMs = 10, listenWhileServing = true) { acceptor }
            .also { inputs += it }
        val ends = acceptor.connect()
        server.start()
        awaitUntil("the connection") { "downlink" in listener.events }
        val madeOn = LinkedBlockingQueue<String>()
        assertTrue(listener.downlinks.single().sendStamped { madeOn.put(Thread.currentThread().name); StreamMessage.ClockPing(5, 42L) })
        assertEquals(StreamMessage.ClockPing(5, 42L), readWithin(ends.fromServer))
        assertEquals("test-input-downlink", madeOn.poll(TIMEOUT_MS, TimeUnit.MILLISECONDS))
    }

    @Test
    fun stopClosesTheAcceptorAndEndsTheAcceptThread() {
        val acceptor = PipeAcceptor()
        val accepting = CountDownLatch(1)
        val server = StreamServer("test-input-stopping", listener, ::session, retryDelayMs = 10, listenWhileServing = true) {
            accepting.countDown()
            acceptor
        }
        server.start()
        assertTrue("listening", accepting.await(TIMEOUT_MS, TimeUnit.MILLISECONDS))
        server.stop()
        // At once, or by the accept thread if stop() came before it stored the acceptor.
        awaitUntil("the acceptor to close") { acceptor.closed }
        awaitUntil("the accept thread to end") {
            Thread.getAllStackTraces().keys.none { it.name == "test-input-stopping" && it.isAlive }
        }
        assertTrue("nothing connected", listener.events.isEmpty())
    }

    private companion object {
        const val TIMEOUT_MS = 5_000L
    }
}
