package com.example.reconstruction.input

import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamWriter
import com.example.streamcore.Tracking
import java.io.IOException
import java.net.Inet4Address
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.NetworkInterface
import java.net.ServerSocket
import java.net.Socket
import java.nio.BufferOverflowException
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.atomic.AtomicInteger
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Assume.assumeTrue
import org.junit.Test

class TcpStreamInputTest {
    private class RecordingListener : InputListener {
        val events = CopyOnWriteArrayList<String>()
        override fun onConnected(connection: String) {
            events += "connected"
        }
        override fun onDisconnected(reason: String) {
            events += "disconnected"
        }
        override fun onInfo(info: InputInfo) {
            events += "info"
        }
        override fun onPose(pose: StreamMessage.CameraPose) {
            events += "pose"
        }
        override fun onFrame(frame: DecodedFrame) {
            events += "frame"
        }
        fun count(event: String) = events.count { it == event }
    }

    private object NoFrames : FrameSink {
        override fun decode(frame: StreamMessage.Frame) = false
        override fun close() = Unit
    }

    private val port = ServerSocket(0).use { it.localPort }
    private val ipv4Loopback = InetAddress.getByAddress(byteArrayOf(127, 0, 0, 1))
    private val listener = RecordingListener()
    private val sessionsCreated = AtomicInteger()
    private val input = TcpStreamInput(listener, port) { l ->
        sessionsCreated.incrementAndGet()
        StreamSession(l, { _, _, _ -> NoFrames }, { 0L })
    }

    /** Inputs made by a test with a listener or session factory of its own; each test starts at most one input. */
    private val otherInputs = mutableListOf<TcpStreamInput>()

    private fun otherInput(listener: InputListener, sessionFactory: (InputListener) -> StreamSession) =
        TcpStreamInput(listener, port, sessionFactory).also { otherInputs += it }

    @After
    fun stopInput() {
        input.stop()
        otherInputs.forEach(TcpStreamInput::stop)
    }

    /** Connects to the input on 127.0.0.1, retrying while it is not yet (or not again) listening. */
    private fun connect(): Socket {
        val deadline = System.currentTimeMillis() + TIMEOUT_MS
        while (true) {
            try {
                return Socket(ipv4Loopback, port)
            } catch (e: IOException) {
                if (System.currentTimeMillis() > deadline) throw e
                Thread.sleep(20)
            }
        }
    }

    private fun awaitUntil(what: String, condition: () -> Boolean) {
        val deadline = System.currentTimeMillis() + TIMEOUT_MS
        while (!condition()) {
            if (System.currentTimeMillis() > deadline) fail("timed out waiting for $what; events ${listener.events}")
            Thread.sleep(10)
        }
    }

    private val config = StreamMessage.Config(640, 480, 0)

    private fun assertRefused(address: InetAddress) {
        try {
            Socket().use { it.connect(InetSocketAddress(address, port), TIMEOUT_MS.toInt()) }
            fail("the input accepted a connection on $address")
        } catch (e: IOException) {
            // Refused: nothing listens on that address.
        }
    }

    @Test
    fun bindsLoopbackOnly() {
        // Exactly the IPv4 loopback, not just a loopback: Android's getLoopbackAddress() is ::1.
        val bound = TcpStreamInput.LOOPBACK_IPV4
        assertTrue("$bound is not IPv4", bound is Inet4Address)
        assertEquals("127.0.0.1", bound.hostAddress)
        input.start()
        connect().close()
        assertRefused(InetAddress.getByName("::1"))
        val external = NetworkInterface.getNetworkInterfaces().asSequence()
            .filter { it.isUp && !it.isLoopback }
            .flatMap { it.inetAddresses.asSequence() }
            .firstOrNull { it is Inet4Address }
        assumeTrue("this machine has no non-loopback IPv4 address to try", external != null)
        assertRefused(external!!)
    }

    @Test
    fun deliversInfoAndPoses() {
        input.start()
        connect().use { socket ->
            val writer = StreamWriter(socket.getOutputStream())
            writer.write(config)
            writer.write(StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null))
            writer.write(StreamMessage.CameraPose(0L, 0f, 0f, 0f, 1f, 0f, 0f, 0f, Tracking.GOOD))
            awaitUntil("the pose") { listener.count("pose") == 1 }
        }
        assertEquals(2, listener.count("info"))
        assertEquals(1, listener.count("pose"))
    }

    @Test
    fun reconnectingStartsFreshSession() {
        input.start()
        connect().use { StreamWriter(it.getOutputStream()).write(config) }
        awaitUntil("the first disconnect") { listener.count("disconnected") == 1 }
        connect().use { _ ->
            awaitUntil("the second connect") { listener.count("connected") == 2 }
            assertEquals(listOf("connected", "disconnected", "connected"), listener.events.filter { it != "info" })
            assertEquals(2, sessionsCreated.get())
        }
    }

    @Test
    fun malformedStreamDisconnectsAndKeepsListening() {
        input.start()
        connect().use { socket ->
            // A Config header announcing 4 payload bytes where the format has 13.
            socket.getOutputStream().apply {
                write(byteArrayOf(1, 0, 0, 0, 4, 1, 2, 3, 4))
                flush()
            }
            awaitUntil("the disconnect") { listener.count("disconnected") == 1 }
        }
        connect().use { socket ->
            StreamWriter(socket.getOutputStream()).write(config)
            awaitUntil("info from the next connection") { listener.count("info") == 1 }
        }
        assertEquals(listOf("connected", "disconnected", "connected", "info"), listener.events.take(4))
    }

    /** Sends what makes a session decode a frame: Config, CodecConfig and a keyframe. */
    private fun sendOneFrame(socket: Socket) {
        val writer = StreamWriter(socket.getOutputStream())
        writer.write(config)
        writer.write(StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67)))
        writer.write(StreamMessage.Frame(true, 0L, ByteArray(16)))
    }

    @Test
    fun aConnectionThatFailsUnexpectedlyIsClosedAndTheInputKeepsListening() {
        // What MediaCodec's input buffer does with a frame larger than it is.
        val overflowing = object : FrameSink {
            override fun decode(frame: StreamMessage.Frame): Boolean = throw BufferOverflowException()
            override fun close() = Unit
        }
        val failing = otherInput(listener) { l -> StreamSession(l, { _, _, _ -> overflowing }, { 0L }) }
        failing.start()
        connect().use { socket ->
            sendOneFrame(socket)
            awaitUntil("the failed connection to close") { listener.count("disconnected") == 1 }
        }
        connect().use { socket ->
            StreamWriter(socket.getOutputStream()).write(config)
            awaitUntil("info from the next connection") { listener.count("info") == 2 }
        }
        assertEquals(listOf("connected", "info", "disconnected", "connected", "info"), listener.events.take(5))
    }

    @Test
    fun aListenerThatFailsOnConnectClosesOnlyThatConnection() {
        val failOnce = AtomicInteger(1)
        val throwing = object : InputListener by listener {
            override fun onConnected(connection: String) {
                if (failOnce.getAndDecrement() > 0) throw IllegalStateException("simulated listener failure")
                listener.onConnected(connection)
            }
        }
        val failing = otherInput(throwing) { l -> StreamSession(l, { _, _, _ -> NoFrames }, { 0L }) }
        failing.start()
        connect().use { awaitUntil("the failed connection to close") { listener.count("disconnected") == 1 } }
        connect().use { socket ->
            StreamWriter(socket.getOutputStream()).write(config)
            awaitUntil("info from the next connection") { listener.count("info") == 1 }
        }
        assertEquals(listOf("disconnected", "connected", "info"), listener.events.take(3))
    }

    @Test
    fun aSessionThatCantBeMadeClosesOnlyThatConnection() {
        val failOnce = AtomicInteger(1)
        val failing = otherInput(listener) { l ->
            if (failOnce.getAndDecrement() > 0) throw IllegalArgumentException("simulated session failure")
            StreamSession(l, { _, _, _ -> NoFrames }, { 0L })
        }
        failing.start()
        connect().use { awaitUntil("the failed connection to close") { listener.count("disconnected") == 1 } }
        connect().use { socket ->
            StreamWriter(socket.getOutputStream()).write(config)
            awaitUntil("info from the next connection") { listener.count("info") == 1 }
        }
        assertEquals(listOf("connected", "disconnected", "connected", "info"), listener.events.take(4))
    }

    private companion object {
        const val TIMEOUT_MS = 5_000L
    }
}
