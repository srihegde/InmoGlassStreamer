package com.example.glass_transmitter

import android.util.Log
import java.io.BufferedWriter
import java.io.IOException
import java.net.InetSocketAddress
import java.net.Socket
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Dials the receiver and exchanges newline-delimited JSON signals with it.
 *
 * The glasses dial out because the phone is the side that can be reached: an emulator
 * standing in for the glasses sits behind its own NAT. If the receiver is not up yet,
 * or the connection drops, this keeps retrying until [close].
 */
class SignalingClient(
    private val host: String,
    private val port: Int,
    private val listener: Listener,
) {

    /** Callbacks arrive on this client's thread, never on the main thread. */
    interface Listener {
        fun onConnected()
        fun onSignal(signal: Signal)
        fun onDisconnected()
    }

    private val running = AtomicBoolean(false)
    private var socket: Socket? = null
    private var writer: BufferedWriter? = null

    fun connect() {
        if (!running.compareAndSet(false, true)) return
        Thread({ connectLoop() }, "signaling-client").start()
    }

    fun send(message: String) {
        val out = synchronized(this) { writer }
        if (out == null) {
            Log.w(TAG, "Not connected to the receiver; dropping a signal")
            return
        }
        try {
            synchronized(out) {
                out.write(message)
                out.write("\n")
                out.flush()
            }
        } catch (e: IOException) {
            Log.w(TAG, "Could not send a signal", e)
        }
    }

    fun close() {
        running.set(false)
        closeSocket()
    }

    private fun connectLoop() {
        while (running.get()) {
            var connected = false
            try {
                val newSocket = Socket()
                newSocket.connect(InetSocketAddress(host, port), CONNECT_TIMEOUT_MS)
                newSocket.tcpNoDelay = true
                val reader = newSocket.getInputStream().bufferedReader()
                synchronized(this) {
                    socket = newSocket
                    writer = newSocket.getOutputStream().bufferedWriter()
                }
                connected = true
                Log.i(TAG, "Connected to the receiver at $host:$port")
                listener.onConnected()
                while (running.get()) {
                    val line = reader.readLine() ?: break
                    if (line.isNotBlank()) {
                        SignalingMessages.parse(line)?.let(listener::onSignal)
                    }
                }
            } catch (e: IOException) {
                Log.d(TAG, "No receiver at $host:$port yet (${e.message})")
            } finally {
                closeSocket()
                if (connected) {
                    Log.i(TAG, "Disconnected from the receiver")
                    listener.onDisconnected()
                }
            }
            if (running.get()) {
                try {
                    Thread.sleep(RETRY_DELAY_MS)
                } catch (e: InterruptedException) {
                    Log.d(TAG, "Retry wait interrupted", e)
                    return
                }
            }
        }
    }

    private fun closeSocket() {
        val old: Socket?
        val out: BufferedWriter?
        synchronized(this) {
            old = socket
            out = writer
            socket = null
            writer = null
        }
        try {
            out?.close()
            old?.close()
        } catch (e: IOException) {
            Log.d(TAG, "Ignoring error while closing the socket", e)
        }
    }

    private companion object {
        const val TAG = "SignalingClient"
        const val CONNECT_TIMEOUT_MS = 3_000
        const val RETRY_DELAY_MS = 2_000L
    }
}
