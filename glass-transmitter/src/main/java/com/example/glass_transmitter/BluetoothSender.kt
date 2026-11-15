package com.example.glass_transmitter

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.Context
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.util.Log
import com.example.streamcore.DeviceOrder
import com.example.streamcore.FrameQueuePolicy
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.StreamReader
import com.example.streamcore.StreamWriter
import java.io.Closeable
import java.io.FilterOutputStream
import java.io.IOException
import java.io.InputStream
import java.io.OutputStream
import java.net.ProtocolException
import java.util.concurrent.atomic.AtomicLong

/**
 * Connects to the paired phone that is running the receiver, sends it the stream and reads what the
 * phone sends back on the same socket.
 *
 * Paired devices are tried last-good-first ([DeviceOrder]), retrying every [RETRY_DELAY_MS] until
 * one accepts. The last good device is remembered in memory only: the glasses write nothing to
 * storage. Each connection's sending side is an [Uplink]: messages pass through a
 * [FrameQueuePolicy], so a slow link drops frames rather than falling behind, while a
 * [StreamMessage.ClockPong] skips the queue so that waiting frames don't skew the phone's clock
 * estimate. Each frame's enqueue and write times go to [timing], and its
 * [StreamMessage.FrameTiming] is queued once it has been written.
 */
// MainActivity only calls start() once the Bluetooth permissions are granted.
@SuppressLint("MissingPermission")
class BluetoothSender(
    context: Context,
    private val listener: Listener,
    private val timing: FrameTimingTracker,
    private val onKeyframeNeeded: () -> Unit,
    private val clock: () -> Long = SystemClock::elapsedRealtimeNanos,
) {

    sealed class Status {
        object LookingForPhone : Status()
        object NoReceiverFound : Status()
        object NoPairedDevices : Status()
        object BluetoothOff : Status()
        data class Connected(val phoneName: String) : Status()
    }

    interface Listener {
        /** On the main thread. */
        fun onStatus(status: Status)

        /** A phone is connected, before any of its messages are read. On the connection thread. */
        fun onConnected()

        /** A message from the phone. On the connection thread. */
        fun onDownlink(message: StreamMessage)

        /** The phone went away, or [stop] ended the connection. On the connection thread. */
        fun onDisconnected()
    }

    /** The current connection's sending figures. */
    data class LinkStats(val queueDepth: Int, val queueDrops: Long, val bytesSent: Long)

    private val mainHandler = Handler(Looper.getMainLooper())
    private val adapter: BluetoothAdapter? = context.getSystemService(BluetoothManager::class.java)?.adapter

    @Volatile private var running = false
    @Volatile private var socket: BluetoothSocket? = null
    @Volatile private var connection: Uplink? = null

    /** Set once the connection's DeviceInfo has been queued, so stats never go ahead of it. */
    @Volatile private var announced = false
    @Volatile private var lastGoodAddress: String? = null
    private var thread: Thread? = null

    /** Last status reported. Connect thread only. */
    private var lastStatus: Status? = null

    fun start() {
        if (running) return
        running = true
        lastStatus = null
        thread = Thread({ connectLoop() }, "bluetooth-sender").apply { start() }
    }

    /**
     * Ends the connection and waits, at most [JOIN_TIMEOUT_MS], for the connect thread to finish, so a
     * quick [start] after it can't run two connect loops at once.
     */
    fun stop() {
        if (!running) return
        running = false
        closeQuietly(socket)
        val connecting = thread ?: return
        thread = null
        connecting.interrupt()
        try {
            connecting.join(JOIN_TIMEOUT_MS)
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
        if (connecting.isAlive) Log.w(TAG, "The connect thread is still finishing")
    }

    /**
     * Sends [message] to the phone: queued, except a [StreamMessage.ClockPong], which is written
     * at once on the calling thread. Dropped when no phone is connected. Any thread.
     */
    fun send(message: StreamMessage) {
        val current = connection ?: return
        try {
            current.send(message)
        } catch (e: IOException) {
            Log.d(TAG, "Could not send $message (${e.message})")
            closeQuietly(socket)
        }
    }

    /**
     * The figures for the current connection, or null when no phone is connected or the phone
     * hasn't yet been sent the connection's DeviceInfo.
     */
    fun linkStats(): LinkStats? {
        val current = connection?.takeIf { announced } ?: return null
        return LinkStats(current.policy.queuedFrameCount, current.policy.droppedFrameCount, current.bytesSent)
    }

    private fun connectLoop() {
        report(Status.LookingForPhone)
        while (running) {
            val bluetooth = adapter
            if (bluetooth == null || !bluetooth.isEnabled) {
                report(Status.BluetoothOff)
                pause()
                continue
            }
            val paired = bluetooth.bondedDevices.orEmpty().toList()
            if (paired.isEmpty()) {
                report(Status.NoPairedDevices)
                pause()
                continue
            }
            if (lastStatus == Status.BluetoothOff || lastStatus == Status.NoPairedDevices) {
                report(Status.LookingForPhone)
            }

            val hadSession = tryPairedDevices(paired)
            if (!running) break
            if (hadSession) {
                report(Status.LookingForPhone)
            } else {
                // Stays on screen while retries continue, rather than flickering back each pass.
                report(Status.NoReceiverFound)
                pause()
            }
        }
    }

    /** Tries each paired device once and runs a session with the first that accepts. */
    private fun tryPairedDevices(paired: List<BluetoothDevice>): Boolean {
        for (device in DeviceOrder.order(paired, lastGoodAddress) { it.address }) {
            if (!running) return false
            val name = device.name ?: device.address
            val candidate = try {
                device.createRfcommSocketToServiceRecord(StreamProtocol.SERVICE_UUID)
            } catch (e: IOException) {
                Log.d(TAG, "Could not create a socket for $name (${e.message})")
                continue
            }
            socket = candidate
            try {
                candidate.connect()
            } catch (e: IOException) {
                Log.d(TAG, "$name is not running the receiver (${e.message})")
                closeQuietly(candidate)
                socket = null
                continue
            }
            lastGoodAddress = device.address
            runSession(candidate, name)
            return true
        }
        return false
    }

    private fun runSession(connected: BluetoothSocket, phoneName: String) {
        Log.i(TAG, "Connected to $phoneName")
        val current = Uplink(connected.outputStream, FrameQueuePolicy(requestKeyframe = onKeyframeNeeded), timing, clock)
        val writer = Thread({ writeMessages(connected, current) }, "bluetooth-writer").apply { start() }
        connection = current
        report(Status.Connected(phoneName))
        listener.onConnected()
        announced = true

        try {
            readDownlink(connected.inputStream, listener::onDownlink)
            Log.d(TAG, "$phoneName closed the connection")
        } catch (e: ProtocolException) {
            Log.w(TAG, "$phoneName sent something unreadable; reconnecting (${e.message})")
        } catch (e: IOException) {
            Log.d(TAG, "Connection to $phoneName closed (${e.message})")
        }

        announced = false
        connection = null
        current.policy.close()
        closeQuietly(connected)
        socket = null
        try {
            writer.join(JOIN_TIMEOUT_MS)
        } catch (e: InterruptedException) {
            Log.d(TAG, "Stopped while waiting for the writer")
        }
        Log.i(TAG, "Disconnected from $phoneName")
        listener.onDisconnected()
    }

    private fun writeMessages(connected: BluetoothSocket, current: Uplink) {
        try {
            current.writeQueued()
        } catch (e: IOException) {
            Log.d(TAG, "Sending stopped (${e.message})")
        } catch (e: InterruptedException) {
            Log.d(TAG, "Sending interrupted")
        } finally {
            // If writing failed first, closing unblocks the read in runSession.
            closeQuietly(connected)
        }
    }

    /** Reports [status] to the listener if it changed. Connect thread only. */
    private fun report(status: Status) {
        if (status == lastStatus) return
        lastStatus = status
        mainHandler.post { if (running) listener.onStatus(status) }
    }

    private fun pause() {
        try {
            Thread.sleep(RETRY_DELAY_MS)
        } catch (e: InterruptedException) {
            Log.d(TAG, "Retry wait interrupted")
        }
    }

    private fun closeQuietly(closeable: Closeable?) {
        try {
            closeable?.close()
        } catch (e: IOException) {
            Log.d(TAG, "Ignoring error while closing the socket", e)
        }
    }

    private companion object {
        const val TAG = "BluetoothSender"
        const val RETRY_DELAY_MS = 3_000L
        const val JOIN_TIMEOUT_MS = 1_000L
    }
}

/**
 * Hands each message the phone sends to [onMessage] until [input] ends cleanly. Throws
 * [IOException] when the connection breaks, and [ProtocolException] for bytes that aren't the
 * wire format.
 */
internal fun readDownlink(input: InputStream, onMessage: (StreamMessage) -> Unit) {
    val reader = StreamReader(input)
    while (true) {
        onMessage(reader.read() ?: return)
    }
}

/**
 * One connection's sending side: its queue, its writer and the bytes written through them.
 *
 * The Bluetooth link is limited by the number of socket writes far more than by bytes (about 90
 * writes a second at roughly 10 ms each), so queued messages go out in batches: what is waiting is
 * written, then flushed once, which reaches the socket as one write of up to [BATCH_BUFFER_BYTES]. A
 * batch stops taking more once it holds [BATCH_BUFFER_BYTES] of frames or [MAX_BATCH_MESSAGES] messages,
 * so a queue that keeps filling still flushes, and its frames' write ends stay close to their bytes.
 */
internal class Uplink(
    output: OutputStream,
    val policy: FrameQueuePolicy,
    private val timing: FrameTimingTracker,
    private val clock: () -> Long,
) {

    private val counter = CountingOutputStream(output)
    val writer = StreamWriter(counter, BATCH_BUFFER_BYTES)

    val bytesSent: Long get() = counter.count.get()

    /**
     * Queues [message], noting a frame's enqueue time. A [StreamMessage.ClockPong] is written and
     * flushed at once on the calling thread instead. Its send time is taken once the writer is free
     * and any half-written batch has been flushed, so waiting for either counts as glasses time
     * rather than link time. Throws [IOException] if that write fails.
     */
    fun send(message: StreamMessage) {
        when (message) {
            // StreamWriter locks the writer too; holding it here first makes the flush, the stamp
            // and the write one step.
            is StreamMessage.ClockPong -> synchronized(writer) {
                writer.flush()
                writer.write(message.copy(glassesSendNs = clock()))
            }
            is StreamMessage.Frame -> {
                timing.onEnqueue(message.presentationTimeUs, clock())
                policy.offer(message)
            }
            else -> policy.offer(message)
        }
    }

    /**
     * Writes the queued messages until the queue is closed: it waits for one, takes what else is
     * already waiting (up to the batch's cap), writes them all, then flushes once. A frame's write
     * starts when its own bytes begin and ends when its batch's flush returns. Its
     * [StreamMessage.FrameTiming], if [timing] has every stage, goes out at the start of the next batch,
     * rather than in a flush of its own. A message the writer refuses (a field over its wire limit) is
     * logged and skipped: the writer refuses before writing anything, so the stream stays whole.
     */
    fun writeQueued() {
        val frameStarts = ArrayList<Pair<StreamMessage.Frame, Long>>()
        val timings = ArrayList<StreamMessage.FrameTiming>()
        while (true) {
            var message: StreamMessage? = policy.take() ?: return
            for (t in timings) write(t)
            timings.clear()
            var count = 0
            var frameBytes = 0
            while (message != null) {
                if (message is StreamMessage.Frame) {
                    frameStarts += message to clock()
                    frameBytes += message.data.size
                }
                write(message)
                message = if (++count < MAX_BATCH_MESSAGES && frameBytes < BATCH_BUFFER_BYTES) policy.poll() else null
            }
            writer.flush()
            val endNs = clock()
            for ((frame, startNs) in frameStarts) {
                timing.onWrite(frame.presentationTimeUs, startNs, endNs)?.let(timings::add)
            }
            frameStarts.clear()
        }
    }

    /** Writes [message] into the batch, unflushed; one the writer refuses is skipped. */
    private fun write(message: StreamMessage) {
        try {
            writer.write(message, flush = false)
        } catch (e: IllegalArgumentException) {
            Log.e(TAG, "Not sending $message: ${e.message}")
        }
    }

    /** Counts the bytes written through it. */
    private class CountingOutputStream(output: OutputStream) : FilterOutputStream(output) {
        val count = AtomicLong()

        override fun write(b: Int) {
            out.write(b)
            count.incrementAndGet()
        }

        override fun write(b: ByteArray, off: Int, len: Int) {
            out.write(b, off, len)
            count.addAndGet(len.toLong())
        }
    }

    private companion object {
        const val TAG = "Uplink"

        /** Big enough for a batch with a 1280×720 keyframe at the highest bitrate. */
        const val BATCH_BUFFER_BYTES = 64 * 1024

        /** The most messages one batch takes (a frame, its IMU and the odd stats are a handful). */
        const val MAX_BATCH_MESSAGES = 64
    }
}
