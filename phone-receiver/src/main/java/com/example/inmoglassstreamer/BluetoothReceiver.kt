package com.example.inmoglassstreamer

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothServerSocket
import android.bluetooth.BluetoothSocket
import android.util.Log
import android.view.Surface
import com.example.streamcore.H264Decoder
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.StreamReader
import java.io.Closeable
import java.io.IOException

/** Where the receiver shows video. Methods may be called from any thread. */
interface VideoDisplay {

    /** The surface to decode onto, or null while there is none. */
    val surface: Surface?

    /** Video of this displayed size is arriving: show the video area at that aspect ratio. */
    fun showVideo(width: Int, height: Int)

    /** The stream ended: clear the picture. */
    fun clearVideo()
}

/**
 * Listens for the glasses over Bluetooth and plays their stream onto [display]. Serves one glasses
 * connection at a time and goes back to listening when it ends.
 *
 * Any error in a session (a malformed message, a decoder failure) closes the connection, so the
 * glasses reconnect and start a fresh session with new codec config and a keyframe.
 */
// MainActivity only calls start() once BLUETOOTH_CONNECT is granted.
@SuppressLint("MissingPermission")
class BluetoothReceiver(
    private val adapter: BluetoothAdapter,
    private val display: VideoDisplay,
) {

    @Volatile private var running = false
    @Volatile private var serverSocket: BluetoothServerSocket? = null
    @Volatile private var clientSocket: BluetoothSocket? = null
    private var thread: Thread? = null

    fun start() {
        if (running) return
        running = true
        thread = Thread({ listenLoop() }, "bluetooth-receiver").apply { start() }
    }

    fun stop() {
        if (!running) return
        running = false
        closeQuietly(serverSocket)
        closeQuietly(clientSocket)
        thread?.interrupt()
        thread = null
    }

    private fun listenLoop() {
        while (running) {
            val server = try {
                adapter.listenUsingRfcommWithServiceRecord(StreamProtocol.SERVICE_NAME, StreamProtocol.SERVICE_UUID)
            } catch (e: IOException) {
                Log.w(TAG, "Cannot listen yet; is Bluetooth on? (${e.message})")
                pause()
                continue
            }
            serverSocket = server
            Log.i(TAG, "Waiting for the glasses")
            val socket = try {
                server.accept()
            } catch (e: IOException) {
                if (running) Log.w(TAG, "Stopped listening (${e.message})")
                null
            } finally {
                // One connection at a time: stop advertising while serving.
                closeQuietly(server)
                serverSocket = null
            }
            if (socket == null) {
                if (running) pause()
                continue
            }
            clientSocket = socket
            serve(socket)
            clientSocket = null
        }
    }

    private fun serve(socket: BluetoothSocket) {
        val glassesName = socket.remoteDevice?.let { it.name ?: it.address } ?: "glasses"
        Log.i(TAG, "Glasses connected: $glassesName")
        var config: StreamMessage.Config? = null
        var codecConfig: StreamMessage.CodecConfig? = null
        var decoder: H264Decoder? = null
        var decoderSurface: Surface? = null
        try {
            val reader = StreamReader(socket.inputStream)
            while (running) {
                when (val message = reader.read() ?: break) {
                    is StreamMessage.Config -> {
                        Log.i(TAG, "Stream is ${message.width}x${message.height}, rotated ${message.rotationDegrees} degrees")
                        config = message
                        decoder?.release()
                        decoder = null
                        display.showVideo(message.displayWidth, message.displayHeight)
                    }
                    is StreamMessage.CodecConfig -> {
                        codecConfig = message
                        decoder?.release()
                        decoder = null
                    }
                    is StreamMessage.Frame -> {
                        val surface = display.surface
                        if (surface == null || !surface.isValid) {
                            // Nothing to draw on yet. Frames are discarded; decoding restarts from the
                            // next keyframe once the surface exists.
                            decoder?.release()
                            decoder = null
                            decoderSurface = null
                            continue
                        }
                        val active = decoder?.takeIf { decoderSurface === surface } ?: run {
                            val sessionConfig = config ?: continue
                            val sessionCodecConfig = codecConfig ?: continue
                            decoder?.release()
                            H264Decoder(sessionConfig, sessionCodecConfig, surface).also {
                                decoder = it
                                decoderSurface = surface
                            }
                        }
                        active.decode(message)
                    }
                    // Poses, intrinsics and session info are for the reconstruction app; this app only shows video.
                    is StreamMessage.CameraIntrinsics,
                    is StreamMessage.CameraPose,
                    is StreamMessage.SessionInfo -> Unit
                    // Capture messages (types 7 and up) are for the reconstruction app too.
                    else -> Unit
                }
            }
        } catch (e: IOException) {
            // Includes ProtocolException for a malformed or mismatched stream.
            Log.w(TAG, "Stream from $glassesName ended (${e.message})")
        } catch (e: IllegalStateException) {
            // Includes MediaCodec.CodecException.
            Log.e(TAG, "Decoding failed; closing so the glasses start a fresh session", e)
        } catch (e: IllegalArgumentException) {
            Log.e(TAG, "Decoder rejected the stream's format; closing the connection", e)
        } finally {
            decoder?.release()
            closeQuietly(socket)
            display.clearVideo()
            Log.i(TAG, "Glasses disconnected: $glassesName")
        }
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
            Log.d(TAG, "Ignoring error while closing a socket", e)
        }
    }

    private companion object {
        const val TAG = "BluetoothReceiver"
        const val RETRY_DELAY_MS = 3_000L
    }
}

/** Width as displayed, after the decoder applies the rotation. */
private val StreamMessage.Config.displayWidth: Int
    get() = if (rotationDegrees % 180 == 0) width else height

/** Height as displayed, after the decoder applies the rotation. */
private val StreamMessage.Config.displayHeight: Int
    get() = if (rotationDegrees % 180 == 0) height else width
