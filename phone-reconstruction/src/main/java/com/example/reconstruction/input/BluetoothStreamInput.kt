package com.example.reconstruction.input

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothServerSocket
import android.bluetooth.BluetoothSocket
import com.example.streamcore.StreamProtocol
import java.io.IOException
import java.io.InputStream
import java.io.OutputStream

/**
 * Listens for the glasses over Bluetooth, as phone-receiver's BluetoothReceiver does: the phone
 * advertises the [StreamProtocol] service and the glasses connect to it. Served by a [StreamServer],
 * one pair of glasses at a time: the service isn't advertised while a connection is served. While
 * Bluetooth is off, or the app may not use it, listening is retried every few seconds.
 */
// MainActivity only starts it once BLUETOOTH_CONNECT is granted; a revoked permission is retried like Bluetooth being off.
@SuppressLint("MissingPermission")
class BluetoothStreamInput(
    adapter: BluetoothAdapter,
    listener: InputListener,
    sessionFactory: (InputListener) -> StreamSession,
) : StreamInput by StreamServer(
    "bluetooth-stream-input", listener, sessionFactory, RETRY_DELAY_MS, listenWhileServing = false,
    listen = { BluetoothAcceptor(listenOn(adapter)) },
) {

    private class BluetoothAcceptor(private val server: BluetoothServerSocket) : StreamAcceptor {
        override fun accept(): StreamConnection {
            val socket: BluetoothSocket = server.accept()
            val glasses = try {
                socket.remoteDevice?.let { it.name ?: it.address }
            } catch (e: SecurityException) {
                null
            }
            return object : StreamConnection {
                override val input: InputStream = socket.inputStream
                override val output: OutputStream = socket.outputStream
                override fun close() = socket.close()
                override fun toString() = glasses ?: "glasses"
            }
        }

        override fun close() = server.close()

        override fun toString() = "Bluetooth service ${StreamProtocol.SERVICE_NAME}"
    }

    private companion object {
        const val RETRY_DELAY_MS = 3_000L

        /** The service's listening socket; throws [IOException] while Bluetooth is off or may not be used. */
        fun listenOn(adapter: BluetoothAdapter): BluetoothServerSocket =
            try {
                adapter.listenUsingRfcommWithServiceRecord(StreamProtocol.SERVICE_NAME, StreamProtocol.SERVICE_UUID)
            } catch (e: SecurityException) {
                throw IOException("Bluetooth permission missing", e)
            }
    }
}
