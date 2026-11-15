package com.example.reconstruction.input

import java.io.InputStream
import java.io.OutputStream
import java.net.InetAddress
import java.net.ServerSocket

/** A source of streams that delivers to an [InputListener]. */
interface StreamInput {
    fun start()

    fun stop()
}

/** Which input the phone listens on: the Mac's replay over USB (TCP), or the glasses over Bluetooth. */
enum class InputKind { MAC, GLASSES }

/**
 * Listens on 127.0.0.1:[port] for the Mac's replay tool, which reaches it through `adb forward`, and
 * serves it with a [StreamServer]: one connection at a time (a second one waits), each with a fresh
 * [StreamSession] from [sessionFactory], retrying every second while the port is taken. The replay
 * gets the downlink like the glasses do, and reads and drops it.
 */
class TcpStreamInput(
    listener: InputListener,
    port: Int = DEFAULT_PORT,
    sessionFactory: (InputListener) -> StreamSession,
) : StreamInput by StreamServer(
    "tcp-stream-input", listener, sessionFactory, RETRY_DELAY_MS, listenWhileServing = true, listen = { TcpAcceptor(port) },
) {

    /** The listening socket; throws while the port is taken. */
    private class TcpAcceptor(private val port: Int) : StreamAcceptor {
        private val server = ServerSocket(port, 1, LOOPBACK_IPV4)

        override fun accept(): StreamConnection {
            val socket = server.accept()
            return object : StreamConnection {
                override val input: InputStream = socket.getInputStream()
                override val output: OutputStream = socket.getOutputStream()
                override fun close() = socket.close()
                override fun toString() = "the Mac's replay"
            }
        }

        override fun close() = server.close()

        override fun toString() = "${LOOPBACK_IPV4.hostAddress}:$port"
    }

    companion object {
        const val DEFAULT_PORT = 8765

        /**
         * The address the input listens on: 127.0.0.1, spelled out, because on Android
         * InetAddress.getLoopbackAddress() is the IPv6 loopback ::1.
         */
        internal val LOOPBACK_IPV4: InetAddress = InetAddress.getByAddress(byteArrayOf(127, 0, 0, 1))

        private const val RETRY_DELAY_MS = 1_000L
    }
}
