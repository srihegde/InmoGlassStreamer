package com.example.glass_transmitter

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.Context
import android.os.Handler
import android.os.Looper
import android.util.Log
import androidx.core.content.edit
import com.example.streamcore.DeviceOrder
import com.example.streamcore.FrameQueuePolicy
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.StreamWriter
import java.io.Closeable
import java.io.IOException

/**
 * Connects to the paired phone that is running the receiver and sends it the stream.
 *
 * Paired devices are tried last-good-first ([DeviceOrder]), retrying every [RETRY_DELAY_MS] until
 * one accepts. Messages pass through a [FrameQueuePolicy], so a slow link drops frames rather than
 * falling behind.
 */
// MainActivity only calls start() once the Bluetooth permissions are granted.
@SuppressLint("MissingPermission")
class BluetoothSender(
    context: Context,
    private val listener: Listener,
    private val onKeyframeNeeded: () -> Unit,
) {

    sealed class Status {
        object LookingForPhone : Status()
        object NoReceiverFound : Status()
        object NoPairedDevices : Status()
        object BluetoothOff : Status()
        data class Connected(val phoneName: String) : Status()
    }

    /** Callbacks arrive on the main thread. */
    interface Listener {
        fun onStatus(status: Status)

        /** A phone is connected: start producing the stream. */
        fun onConnected()

        /** The phone went away: stop producing the stream. */
        fun onDisconnected()
    }

    private val mainHandler = Handler(Looper.getMainLooper())
    private val adapter: BluetoothAdapter? = context.getSystemService(BluetoothManager::class.java)?.adapter
    private val preferences = context.getSharedPreferences(PREFERENCES, Context.MODE_PRIVATE)

    @Volatile private var running = false
    @Volatile private var socket: BluetoothSocket? = null
    @Volatile private var queue: FrameQueuePolicy? = null
    private var thread: Thread? = null

    /** Last status reported. Connect thread only. */
    private var lastStatus: Status? = null

    fun start() {
        if (running) return
        running = true
        lastStatus = null
        thread = Thread({ connectLoop() }, "bluetooth-sender").apply { start() }
    }

    fun stop() {
        if (!running) return
        running = false
        closeQuietly(socket)
        thread?.interrupt()
        thread = null
    }

    /** Queues [message] for the phone; dropped when no phone is connected. Any thread. */
    fun send(message: StreamMessage) {
        queue?.offer(message)
    }

    /** Ends the current connection. The sender reconnects, which starts a fresh session. */
    fun dropConnection() {
        closeQuietly(socket)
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
        val lastGood = preferences.getString(KEY_LAST_DEVICE, null)
        for (device in DeviceOrder.order(paired, lastGood) { it.address }) {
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
            preferences.edit { putString(KEY_LAST_DEVICE, device.address) }
            runSession(candidate, name)
            return true
        }
        return false
    }

    private fun runSession(connected: BluetoothSocket, phoneName: String) {
        Log.i(TAG, "Connected to $phoneName")
        val policy = FrameQueuePolicy(requestKeyframe = onKeyframeNeeded)
        queue = policy
        val writer = Thread({ writeMessages(connected, policy) }, "bluetooth-writer").apply { start() }
        report(Status.Connected(phoneName))
        mainHandler.post { if (running) listener.onConnected() }

        try {
            // The phone never sends anything, so this returns only once the connection closes.
            val input = connected.inputStream
            while (input.read() != -1) {
                continue
            }
        } catch (e: IOException) {
            Log.d(TAG, "Connection to $phoneName closed (${e.message})")
        }

        queue = null
        policy.close()
        closeQuietly(connected)
        socket = null
        try {
            writer.join(JOIN_TIMEOUT_MS)
        } catch (e: InterruptedException) {
            Log.d(TAG, "Stopped while waiting for the writer")
        }
        Log.i(TAG, "Disconnected from $phoneName")
        mainHandler.post { listener.onDisconnected() }
    }

    private fun writeMessages(connected: BluetoothSocket, policy: FrameQueuePolicy) {
        try {
            val writer = StreamWriter(connected.outputStream)
            while (true) {
                val message = policy.take() ?: break
                writer.write(message)
            }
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
        const val PREFERENCES = "bluetooth_sender"
        const val KEY_LAST_DEVICE = "last_device_address"
        const val RETRY_DELAY_MS = 3_000L
        const val JOIN_TIMEOUT_MS = 1_000L
    }
}
