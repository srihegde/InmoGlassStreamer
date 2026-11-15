package com.example.reconstruction.input

import android.util.Log
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamReader
import com.example.streamcore.StreamWriter
import java.io.Closeable
import java.io.IOException
import java.io.InputStream
import java.io.OutputStream
import java.util.concurrent.LinkedBlockingQueue

/** One connection from whatever sends the stream: a TCP or a Bluetooth socket. Closing it unblocks a read; toString names the sender. */
interface StreamConnection : Closeable {
    val input: InputStream
    val output: OutputStream
}

/** A listening socket. [accept] waits for the next connection and throws [IOException] once closed. */
interface StreamAcceptor : Closeable {
    fun accept(): StreamConnection
}

/**
 * The accept and serve loop shared by the TCP and Bluetooth inputs. It listens with an acceptor from
 * [listen], which throws [IOException] while it can't listen yet (the port is taken, Bluetooth is off)
 * and is retried every [retryDelayMs], and serves one connection at a time, each with a fresh
 * [StreamSession] from [sessionFactory]. With [listenWhileServing] false the acceptor is closed while
 * a connection is served and a new one opened afterwards, so nothing else can connect meanwhile (a
 * Bluetooth service stops being advertised); otherwise it stays open and a second connection waits.
 * A failed accept is retried with a new acceptor.
 *
 * [listener] hears [InputListener.onConnected] (with the connection's name) and
 * [InputListener.onDisconnected] (with why it ended) around each connection and, in between,
 * [InputListener.onDownlinkOpened] with a [Downlink] that writes on the same connection from a thread of
 * its own, then [InputListener.onDownlinkClosed] with that same downlink once the connection ends. When a
 * connection ends, normally or with a malformed stream, a decoder failure ([DecoderFailure], also told to
 * [InputListener.onDecoderError]), a listener's IllegalStateException or IllegalArgumentException, a failed
 * downlink write or any other unexpected exception, the server goes back to accepting. [name] names the threads and the log lines.
 */
class StreamServer(
    private val name: String,
    private val listener: InputListener,
    private val sessionFactory: (InputListener) -> StreamSession,
    private val retryDelayMs: Long,
    private val listenWhileServing: Boolean,
    private val listen: () -> StreamAcceptor,
) : StreamInput {

    /** One start-to-stop run, so a run that is still winding down never acts after a new start(). */
    private class Run {
        @Volatile var active = true
        @Volatile var acceptor: StreamAcceptor? = null
        @Volatile var connection: StreamConnection? = null
    }

    private var run: Run? = null

    @Synchronized
    override fun start() {
        if (run != null) return
        val newRun = Run()
        run = newRun
        Thread({ acceptLoop(newRun) }, name).start()
    }

    @Synchronized
    override fun stop() {
        val oldRun = run ?: return
        run = null
        oldRun.active = false
        // Unblocks accept() and read().
        closeQuietly(oldRun.acceptor)
        closeQuietly(oldRun.connection)
    }

    private fun acceptLoop(run: Run) {
        try {
            while (run.active) {
                val acceptor = run.acceptor ?: open(run) ?: break
                Log.i(TAG, "$name: waiting for a stream on $acceptor")
                val connection = try {
                    acceptor.accept()
                } catch (e: IOException) {
                    if (!run.active) break
                    Log.w(TAG, "$name: stopped accepting (${describe(e)}); listening again")
                    closeAcceptor(run)
                    pause()
                    continue
                }
                if (!listenWhileServing) closeAcceptor(run)
                run.connection = connection
                // stop() may have run between accept() and storing the connection.
                if (run.active) serve(run, connection) else closeQuietly(connection)
                run.connection = null
            }
        } finally {
            closeAcceptor(run)
        }
    }

    /** A new acceptor, retrying while it can't listen yet; null once the run is stopped. */
    private fun open(run: Run): StreamAcceptor? {
        while (run.active) {
            try {
                val acceptor = listen()
                run.acceptor = acceptor
                // stop() may have run before the acceptor was stored.
                if (run.active) return acceptor
                closeQuietly(acceptor)
            } catch (e: IOException) {
                Log.w(TAG, "$name: can't listen yet (${describe(e)})")
                if (!pause()) return null
            }
        }
        return null
    }

    /** Whatever goes wrong with one connection ends only that connection: an exception escaping this thread would end the app. */
    private fun serve(run: Run, connection: StreamConnection) {
        Log.i(TAG, "$name: $connection connected")
        var session: StreamSession? = null
        val downlink = ConnectionDownlink(connection.output, "$name-downlink") { closeQuietly(connection) }
        var downlinkGiven = false
        var reason = STOPPED
        try {
            listener.onConnected(connection.toString())
            val current = sessionFactory(listener)
            session = current
            downlink.start()
            downlinkGiven = true
            listener.onDownlinkOpened(downlink)
            val reader = StreamReader(connection.input)
            while (run.active) {
                val message = reader.read()
                if (message == null) {
                    reason = SENDER_CLOSED
                    break
                }
                current.handle(message)
            }
        } catch (e: IOException) {
            // Includes ProtocolException for a malformed or mismatched stream.
            reason = describe(e)
            if (run.active) Log.w(TAG, "$name: stream ended ($reason)")
        } catch (e: DecoderFailure) {
            // Includes MediaCodec.CodecException, and a decoder that rejected the stream's format.
            Log.e(TAG, "$name: decoding failed; closing the connection", e.cause)
            reason = decoderFailed(e.cause)
        } catch (e: IllegalStateException) {
            // From the listener (the coordinator's IMU, logging, link and tracker paths), not the decoder.
            Log.e(TAG, "$name: handling the stream failed; closing the connection", e)
            reason = "stream handling failed: ${describe(e)}"
        } catch (e: IllegalArgumentException) {
            Log.e(TAG, "$name: handling the stream failed; closing the connection", e)
            reason = "stream handling failed: ${describe(e)}"
        } catch (e: RuntimeException) {
            Log.e(TAG, "$name: the connection failed; closing it", e)
            reason = describe(e)
        } finally {
            // A failed write closes the connection, which ends the read: the write's failure is the reason.
            downlink.failure?.let { reason = "downlink write failed: $it" }
            downlink.close()
            if (downlinkGiven) {
                try {
                    listener.onDownlinkClosed(downlink)
                } catch (e: RuntimeException) {
                    Log.e(TAG, "$name: the listener failed as the downlink closed", e)
                }
            }
            try {
                session?.close()
            } catch (e: RuntimeException) {
                Log.w(TAG, "$name: couldn't close the stream's decoder", e)
            }
            closeQuietly(connection)
            try {
                listener.onDisconnected(reason)
            } catch (e: RuntimeException) {
                Log.e(TAG, "$name: the listener failed on disconnect", e)
            }
            Log.i(TAG, "$name: $connection disconnected ($reason)")
        }
    }

    /** Tells the listener the decoder failed with [e]; the reason the connection ends. */
    private fun decoderFailed(e: RuntimeException): String {
        val what = describe(e)
        try {
            listener.onDecoderError(what)
        } catch (failure: RuntimeException) {
            Log.e(TAG, "$name: the listener failed on a decoder error", failure)
        }
        return "decoder failed: $what"
    }

    private fun closeAcceptor(run: Run) {
        closeQuietly(run.acceptor)
        run.acceptor = null
    }

    /** Waits [retryDelayMs]; false if interrupted. */
    private fun pause(): Boolean =
        try {
            Thread.sleep(retryDelayMs)
            true
        } catch (e: InterruptedException) {
            false
        }

    private fun closeQuietly(closeable: Closeable?) {
        try {
            closeable?.close()
        } catch (e: IOException) {
            Log.d(TAG, "Ignoring error while closing a socket", e)
        }
    }

    /**
     * Writes one connection's downlink on a thread of its own, so a sender never blocks on the socket
     * (nor touches the network on the main thread). A stamped message is made just before it is
     * written. A write that fails calls [onFailure], which closes the connection so its read ends too.
     */
    private class ConnectionDownlink(
        private val output: OutputStream,
        threadName: String,
        private val onFailure: () -> Unit,
    ) : Downlink {
        private val queue = LinkedBlockingQueue<() -> StreamMessage>(QUEUE_CAPACITY)
        private val thread = Thread(::writeLoop, threadName)
        @Volatile private var open = true

        /** Why a write failed, if one did (it closed the connection). */
        @Volatile var failure: String? = null
            private set

        fun start() = thread.start()

        override fun send(message: StreamMessage): Boolean = enqueue(message.toString()) { message }

        override fun sendStamped(make: () -> StreamMessage): Boolean = enqueue("a stamped message", make)

        private fun enqueue(what: String, make: () -> StreamMessage): Boolean {
            if (!open) return false
            if (!queue.offer(make)) {
                Log.w(TAG, "The downlink queue is full; dropping $what")
                return false
            }
            return true
        }

        fun close() {
            open = false
            thread.interrupt()
        }

        private fun writeLoop() {
            val writer = StreamWriter(output)
            try {
                while (open) {
                    val message = queue.take()()
                    try {
                        writer.write(message)
                    } catch (e: IllegalArgumentException) {
                        // Refused before anything was written, so the stream is still good.
                        Log.e(TAG, "Not sending $message: ${e.message}")
                    }
                }
            } catch (e: InterruptedException) {
                // Closed.
            } catch (e: IOException) {
                if (open) {
                    failure = describe(e)
                    Log.w(TAG, "Writing to the sender failed ($failure); closing the connection")
                    open = false
                    onFailure()
                }
            }
        }

        private companion object {
            /** Far more than the downlink ever holds: a few commands and about ten pings a second. */
            const val QUEUE_CAPACITY = 64
        }
    }

    private companion object {
        const val TAG = "StreamServer"

        /** Why a connection ended, when nothing went wrong. */
        const val SENDER_CLOSED = "the sender closed the stream"
        const val STOPPED = "the input stopped"

        /**
         * [e] for the run log: its class and message. Without a message (Bluetooth's socket streams throw
         * a bare IOException, which read "IOException: null"), its cause's description if it has one,
         * otherwise where it was thrown.
         */
        fun describe(e: Throwable): String {
            val name = e.javaClass.simpleName
            e.message?.let { return "$name: $it" }
            e.cause?.takeIf { it !== e }?.let { return "$name, caused by ${describe(it)}" }
            val at = e.stackTrace.firstOrNull() ?: return "$name (no message)"
            return "$name (no message) at ${at.className.substringAfterLast('.')}.${at.methodName}"
        }
    }
}
