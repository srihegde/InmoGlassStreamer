package com.example.inmoglassstreamer

import android.util.Log
import java.io.BufferedReader
import java.io.BufferedWriter
import java.io.IOException
import java.net.Inet4Address
import java.net.NetworkInterface
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Listens for one transmitter at a time and exchanges newline-delimited JSON signals
 * with it.
 *
 * The phone listens rather than dials because an emulator standing in for the glasses
 * sits behind its own NAT and cannot be reached from outside; it can always dial out.
 * After a transmitter disconnects the server goes back to waiting, so restarting the
 * transmitter reconnects on its own.
 */
class SignalingServer(private val port: Int, private val listener: Listener) {

    /** Callbacks arrive on this server's thread, never on the main thread. */
    interface Listener {
        fun onSignal(signal: Signal)
        fun onPeerDisconnected()
    }

    private val running = AtomicBoolean(false)
    private var serverSocket: ServerSocket? = null
    private var clientSocket: Socket? = null
    private var writer: BufferedWriter? = null

    fun start() {
        if (!running.compareAndSet(false, true)) return
        Thread({ acceptLoop() }, "signaling-server").start()
    }

    fun send(message: String) {
        val out = synchronized(this) { writer }
        if (out == null) {
            Log.w(TAG, "No transmitter connected; dropping a signal")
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

    fun stop() {
        running.set(false)
        closeClient()
        closeQuietly { serverSocket?.close() }
        serverSocket = null
    }

    private fun acceptLoop() {
        val socket = try {
            ServerSocket(port)
        } catch (e: IOException) {
            Log.e(TAG, "Could not listen on port $port", e)
            return
        }
        serverSocket = socket
        Log.i(TAG, "Waiting for a transmitter on port $port; this phone is at ${localAddresses()}")
        while (running.get()) {
            val client = try {
                socket.accept()
            } catch (e: IOException) {
                if (running.get()) Log.w(TAG, "Could not accept a connection", e)
                break
            }
            serveClient(client)
        }
    }

    private fun serveClient(client: Socket) {
        val reader: BufferedReader
        try {
            client.tcpNoDelay = true
            reader = client.getInputStream().bufferedReader()
            synchronized(this) {
                clientSocket = client
                writer = client.getOutputStream().bufferedWriter()
            }
        } catch (e: IOException) {
            Log.w(TAG, "Could not open the transmitter's streams", e)
            return
        }
        Log.i(TAG, "Transmitter connected from ${client.inetAddress?.hostAddress}")
        try {
            while (running.get()) {
                val line = reader.readLine() ?: break
                if (line.isNotBlank()) {
                    SignalingMessages.parse(line)?.let(listener::onSignal)
                }
            }
        } catch (e: IOException) {
            if (running.get()) Log.w(TAG, "Signalling connection dropped", e)
        } finally {
            closeClient()
            Log.i(TAG, "Transmitter disconnected")
            listener.onPeerDisconnected()
        }
    }

    private fun closeClient() {
        val socket: Socket?
        val out: BufferedWriter?
        synchronized(this) {
            socket = clientSocket
            out = writer
            clientSocket = null
            writer = null
        }
        closeQuietly { out?.close() }
        closeQuietly { socket?.close() }
    }

    private inline fun closeQuietly(close: () -> Unit) {
        try {
            close()
        } catch (e: IOException) {
            Log.d(TAG, "Ignoring error while closing a socket", e)
        }
    }

    /** Logged at startup so the address to point the glasses at is easy to find. */
    private fun localAddresses(): String = try {
        NetworkInterface.getNetworkInterfaces().asSequence()
            .filter { it.isUp && !it.isLoopback }
            .flatMap { it.inetAddresses.asSequence() }
            .filter { it is Inet4Address && !it.isLinkLocalAddress }
            .mapNotNull { it.hostAddress }
            .joinToString(", ")
            .ifEmpty { "no address" }
    } catch (e: IOException) {
        "unknown"
    }

    private companion object {
        const val TAG = "SignalingServer"
    }
}
