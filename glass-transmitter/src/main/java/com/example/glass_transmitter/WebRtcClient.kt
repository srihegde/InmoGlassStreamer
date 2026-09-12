package com.example.glass_transmitter

import android.content.Context
import android.os.Handler
import android.os.Looper
import android.util.Log
import androidx.camera.core.ImageProxy
import org.webrtc.DataChannel
import org.webrtc.DefaultVideoDecoderFactory
import org.webrtc.DefaultVideoEncoderFactory
import org.webrtc.EglBase
import org.webrtc.IceCandidate
import org.webrtc.Logging
import org.webrtc.MediaConstraints
import org.webrtc.MediaStream
import org.webrtc.NV21Buffer
import org.webrtc.PeerConnection
import org.webrtc.PeerConnectionFactory
import org.webrtc.SdpObserver
import org.webrtc.SessionDescription
import org.webrtc.VideoFrame
import org.webrtc.VideoSource
import org.webrtc.VideoTrack

/**
 * The sending half of the call: a video source fed by CameraX frames, the video track
 * built from it, and a PeerConnection that offers that track to the receiver.
 *
 * Signalling runs over a plain socket to the phone, which is the side that listens.
 * Signals arrive on the signalling thread and are posted to the main thread, so the
 * PeerConnection is always driven from one place.
 */
class WebRtcClient(context: Context) {

    private val mainHandler = Handler(Looper.getMainLooper())
    private val eglBase: EglBase = EglBase.create()
    private val factory: PeerConnectionFactory
    private val videoSource: VideoSource
    private val videoTrack: VideoTrack
    private val peerConnection: PeerConnection?

    /** NV21 buffers handed to WebRTC, reused once WebRTC releases them. */
    private val bufferPool = ArrayDeque<ByteArray>()
    private val pendingCandidates = ArrayDeque<IceCandidate>()

    private var signaling: SignalingClient? = null
    private var remoteDescriptionSet = false
    private var hasOffered = false
    private var capturerStarted = false
    private var frameCount = 0L

    private val localDescriptionObserver = object : SdpObserver {
        override fun onSetSuccess() {
            Log.i(TAG, "Offer applied locally")
        }

        override fun onSetFailure(error: String?) {
            Log.e(TAG, "Applying the offer locally failed: $error")
        }

        override fun onCreateSuccess(description: SessionDescription?) = Unit
        override fun onCreateFailure(error: String?) = Unit
    }

    private val peerConnectionObserver = object : PeerConnection.Observer {
        override fun onIceCandidate(candidate: IceCandidate?) {
            candidate ?: return
            Log.d(TAG, "Sending local ICE candidate: ${candidate.sdp}")
            signaling?.send(SignalingMessages.encode(candidate))
        }

        override fun onIceConnectionChange(state: PeerConnection.IceConnectionState?) {
            Log.i(TAG, "ICE connection state: $state")
        }

        override fun onConnectionChange(state: PeerConnection.PeerConnectionState?) {
            Log.i(TAG, "Connection state: $state")
        }

        override fun onSignalingChange(state: PeerConnection.SignalingState?) = Unit
        override fun onIceGatheringChange(state: PeerConnection.IceGatheringState?) = Unit
        override fun onIceCandidatesRemoved(candidates: Array<out IceCandidate>?) = Unit
        override fun onIceConnectionReceivingChange(receiving: Boolean) = Unit
        override fun onAddStream(stream: MediaStream?) = Unit
        override fun onRemoveStream(stream: MediaStream?) = Unit
        override fun onDataChannel(channel: DataChannel?) = Unit
        override fun onRenegotiationNeeded() = Unit
    }

    private val signalingListener = object : SignalingClient.Listener {
        override fun onConnected() {
            mainHandler.post { sendOffer() }
        }

        override fun onSignal(signal: Signal) {
            mainHandler.post {
                when (signal) {
                    is Signal.Description -> onRemoteDescription(signal.description)
                    is Signal.Candidate -> onRemoteCandidate(signal.candidate)
                }
            }
        }

        override fun onDisconnected() {
            mainHandler.post {
                remoteDescriptionSet = false
                pendingCandidates.clear()
            }
        }
    }

    init {
        PeerConnectionFactory.initialize(
            PeerConnectionFactory.InitializationOptions.builder(context.applicationContext)
                .createInitializationOptions()
        )
        // Native ICE and media logs land in logcat under org.webrtc.Logging.
        Logging.enableLogToDebugOutput(Logging.Severity.LS_INFO)
        factory = PeerConnectionFactory.builder()
            .setVideoEncoderFactory(DefaultVideoEncoderFactory(eglBase.eglBaseContext, true, true))
            .setVideoDecoderFactory(DefaultVideoDecoderFactory(eglBase.eglBaseContext))
            .createPeerConnectionFactory()

        // false: camera content, not a screen share.
        videoSource = factory.createVideoSource(false)
        videoTrack = factory.createVideoTrack(VIDEO_TRACK_ID, videoSource)

        // No ICE servers: both devices are on the same network, so host candidates are
        // enough. STUN/TURN would only matter across the internet.
        peerConnection = factory.createPeerConnection(
            PeerConnection.RTCConfiguration(emptyList()),
            peerConnectionObserver,
        )
        if (peerConnection == null) {
            Log.e(TAG, "Could not create the PeerConnection")
        } else {
            peerConnection.addTrack(videoTrack, listOf(STREAM_ID))
            Log.i(TAG, "PeerConnection created, video track '$VIDEO_TRACK_ID' added")
        }
    }

    /**
     * Starts signalling with the receiver at [host]:[port]. Retries until the receiver
     * app is running, then offers the camera track.
     */
    fun connect(host: String, port: Int) {
        if (signaling != null) return
        Log.i(TAG, "Looking for the receiver at $host:$port")
        signaling = SignalingClient(host, port, signalingListener).also { it.connect() }
    }

    /**
     * Converts one CameraX frame and hands it to WebRTC. The caller keeps ownership of
     * [image] and must close it.
     */
    fun onCameraFrame(image: ImageProxy) {
        val planes = image.planes
        if (planes.size < 3) {
            Log.w(TAG, "Expected 3 image planes, got ${planes.size}; dropping frame")
            return
        }

        val observer = videoSource.capturerObserver
        if (!capturerStarted) {
            observer.onCapturerStarted(true)
            capturerStarted = true
        }

        val width = image.width
        val height = image.height
        val nv21 = obtainBuffer(Nv21Converter.byteCount(width, height))
        Nv21Converter.fromYuv420(
            y = planes[0].buffer,
            yRowStride = planes[0].rowStride,
            u = planes[1].buffer,
            v = planes[2].buffer,
            uvRowStride = planes[2].rowStride,
            uvPixelStride = planes[2].pixelStride,
            width = width,
            height = height,
            out = nv21,
        )

        // WebRTC holds the array until the frame is released, hence the pool rather
        // than one shared buffer. System.nanoTime() is the monotonic clock WebRTC wants.
        val frame = VideoFrame(
            NV21Buffer(nv21, width, height) { recycleBuffer(nv21) },
            image.imageInfo.rotationDegrees,
            System.nanoTime(),
        )
        try {
            observer.onFrameCaptured(frame)
        } finally {
            frame.release()
        }

        frameCount++
        if (frameCount % LOG_EVERY_FRAMES == 0L) {
            Log.i(
                TAG,
                "Sent $frameCount frames to WebRTC " +
                    "(${width}x$height, rotation ${image.imageInfo.rotationDegrees} degrees)",
            )
        }
    }

    fun dispose() {
        signaling?.close()
        signaling = null
        if (capturerStarted) {
            videoSource.capturerObserver.onCapturerStopped()
            capturerStarted = false
        }
        peerConnection?.dispose()
        videoTrack.dispose()
        videoSource.dispose()
        factory.dispose()
        eglBase.release()
    }

    private fun sendOffer() {
        val connection = peerConnection ?: return
        val constraints = MediaConstraints().apply {
            // A second offer means the receiver restarted, so ICE has to start over.
            if (hasOffered) {
                mandatory.add(MediaConstraints.KeyValuePair("IceRestart", "true"))
            }
        }
        hasOffered = true
        connection.createOffer(
            object : SdpObserver {
                override fun onCreateSuccess(description: SessionDescription) {
                    connection.setLocalDescription(localDescriptionObserver, description)
                    signaling?.send(SignalingMessages.encode(description))
                    Log.i(TAG, "Offer sent to the receiver")
                }

                override fun onCreateFailure(error: String?) {
                    Log.e(TAG, "Creating the offer failed: $error")
                }

                override fun onSetSuccess() = Unit
                override fun onSetFailure(error: String?) = Unit
            },
            constraints,
        )
    }

    private fun onRemoteDescription(description: SessionDescription) {
        if (description.type != SessionDescription.Type.ANSWER) {
            Log.w(TAG, "Ignoring a ${description.type}: this side only sends offers")
            return
        }
        val connection = peerConnection ?: return
        connection.setRemoteDescription(
            object : SdpObserver {
                override fun onSetSuccess() {
                    mainHandler.post {
                        Log.i(TAG, "Answer applied; video should start flowing")
                        remoteDescriptionSet = true
                        drainPendingCandidates(connection)
                    }
                }

                override fun onSetFailure(error: String?) {
                    Log.e(TAG, "Applying the answer failed: $error")
                }

                override fun onCreateSuccess(description: SessionDescription?) = Unit
                override fun onCreateFailure(error: String?) = Unit
            },
            description,
        )
    }

    private fun onRemoteCandidate(candidate: IceCandidate) {
        val connection = peerConnection
        if (connection == null || !remoteDescriptionSet) {
            // Candidates can arrive before the answer has been applied; hold them.
            Log.d(TAG, "Holding a remote ICE candidate until the answer is applied")
            pendingCandidates.addLast(candidate)
            return
        }
        Log.d(TAG, "Adding remote ICE candidate: ${candidate.sdp}")
        connection.addIceCandidate(candidate)
    }

    private fun drainPendingCandidates(connection: PeerConnection) {
        while (true) {
            val candidate = pendingCandidates.removeFirstOrNull() ?: return
            connection.addIceCandidate(candidate)
        }
    }

    private fun obtainBuffer(size: Int): ByteArray {
        synchronized(bufferPool) {
            while (true) {
                val pooled = bufferPool.removeFirstOrNull() ?: break
                if (pooled.size == size) return pooled
            }
        }
        return ByteArray(size)
    }

    private fun recycleBuffer(buffer: ByteArray) {
        synchronized(bufferPool) {
            if (bufferPool.size < MAX_POOLED_BUFFERS) {
                bufferPool.addLast(buffer)
            }
        }
    }

    private companion object {
        const val TAG = "WebRtcClient"
        const val VIDEO_TRACK_ID = "glass-video"
        const val STREAM_ID = "glass-stream"
        const val LOG_EVERY_FRAMES = 60L
        const val MAX_POOLED_BUFFERS = 3
    }
}
