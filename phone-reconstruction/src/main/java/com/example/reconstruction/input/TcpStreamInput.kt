package com.example.reconstruction.input

import android.util.Log
import com.example.streamcore.StreamReader
import java.io.Closeable
import java.io.IOException
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket

/** A source of streams that delivers to an [InputListener]. */
interface StreamInput {
    fun start()

    fun stop()
}

/**
 * Listens on 127.0.0.1:[port] for the Mac's replay tool, which reaches it through `adb forward`, and
 * serves one connection at a time, each with a fresh [StreamSession] from [sessionFactory]. When a
 * connection ends, normally or with a malformed stream, a decoder failure or any other unexpected
 * exception, it goes back to accepting. [listener] hears [InputListener.onConnected] and
 * [InputListener.onDisconnected] around each connection.
 */
class TcpStreamInput(
    private val listener: InputListener,
    private val port: Int = DEFAULT_PORT,
    private val sessionFactory: (InputListener) -> StreamSession,
) : StreamInput {

    /** One start-to-stop run, so a run that is still winding down never acts after a new start(). */
    private class Run {
        @Volatile var active = true
        @Volatile var server: ServerSocket? = null
        @Volatile var client: Socket? = null
    }

    private var run: Run? = null

    @Synchronized
    override fun start() {
        if (run != null) return
        val newRun = Run()
        run = newRun
        Thread({ acceptLoop(newRun) }, "tcp-stream-input").start()
    }

    @Synchronized
    override fun stop() {
        val oldRun = run ?: return
        run = null
        oldRun.active = false
        // Unblocks accept() and read().
        closeQuietly(oldRun.server)
        closeQuietly(oldRun.client)
    }

    private fun acceptLoop(run: Run) {
        val server = bind(run) ?: return
        try {
            while (run.active) {
                Log.i(TAG, "Waiting for a stream on ${LOOPBACK_IPV4.hostAddress}:$port")
                val socket = try {
                    server.accept()
                } catch (e: IOException) {
                    if (run.active) Log.w(TAG, "Stopped accepting (${e.message})")
                    break
                }
                run.client = socket
                // stop() may have run between accept() and storing the socket.
                if (run.active) serve(run, socket) else closeQuietly(socket)
                run.client = null
            }
        } finally {
            closeQuietly(server)
        }
    }

    /** The listening socket, retrying while the port is taken; null once the run is stopped. */
    private fun bind(run: Run): ServerSocket? {
        while (run.active) {
            try {
                val server = ServerSocket(port, 1, LOOPBACK_IPV4)
                run.server = server
                // stop() may have run before the socket was stored.
                if (run.active) return server
                closeQuietly(server)
            } catch (e: IOException) {
                Log.w(TAG, "Cannot listen on port $port yet (${e.message})")
                try {
                    Thread.sleep(RETRY_DELAY_MS)
                } catch (interrupted: InterruptedException) {
                    return null
                }
            }
        }
        return null
    }

    /** Whatever goes wrong with one connection ends only that connection: an exception escaping this thread would end the app. */
    private fun serve(run: Run, socket: Socket) {
        Log.i(TAG, "Stream connected")
        var session: StreamSession? = null
        try {
            listener.onConnected()
            val current = sessionFactory(listener)
            session = current
            val reader = StreamReader(socket.getInputStream())
            while (run.active) {
                current.handle(reader.read() ?: break)
            }
        } catch (e: IOException) {
            // Includes ProtocolException for a malformed or mismatched stream.
            if (run.active) Log.w(TAG, "Stream ended (${e.message})")
        } catch (e: IllegalStateException) {
            // Includes MediaCodec.CodecException.
            Log.e(TAG, "Decoding failed; closing the connection", e)
        } catch (e: IllegalArgumentException) {
            Log.e(TAG, "Decoder rejected the stream's format; closing the connection", e)
        } catch (e: RuntimeException) {
            Log.e(TAG, "The connection failed; closing it", e)
        } finally {
            try {
                session?.close()
            } catch (e: RuntimeException) {
                Log.w(TAG, "Couldn't close the stream's decoder", e)
            }
            closeQuietly(socket)
            try {
                listener.onDisconnected()
            } catch (e: RuntimeException) {
                Log.e(TAG, "The listener failed on disconnect", e)
            }
            Log.i(TAG, "Stream disconnected")
        }
    }

    private fun closeQuietly(closeable: Closeable?) {
        try {
            closeable?.close()
        } catch (e: IOException) {
            Log.d(TAG, "Ignoring error while closing a socket", e)
        }
    }

    companion object {
        const val DEFAULT_PORT = 8765

        /**
         * The address the input listens on: 127.0.0.1, spelled out, because on Android
         * InetAddress.getLoopbackAddress() is the IPv6 loopback ::1.
         */
        internal val LOOPBACK_IPV4: InetAddress = InetAddress.getByAddress(byteArrayOf(127, 0, 0, 1))

        private const val TAG = "TcpStreamInput"
        private const val RETRY_DELAY_MS = 1_000L
    }
}
