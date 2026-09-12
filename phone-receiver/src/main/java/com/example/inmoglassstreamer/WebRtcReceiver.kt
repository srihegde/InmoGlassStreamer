package com.example.inmoglassstreamer

import android.content.Context
import android.os.Handler
import android.os.Looper
import android.util.Log
import org.webrtc.DataChannel
import org.webrtc.DefaultVideoDecoderFactory
import org.webrtc.DefaultVideoEncoderFactory
import org.webrtc.EglBase
import org.webrtc.IceCandidate
import org.webrtc.Logging
import org.webrtc.MediaConstraints
import org.webrtc.MediaStream
import org.webrtc.MediaStreamTrack
import org.webrtc.PeerConnection
import org.webrtc.PeerConnectionFactory
import org.webrtc.RendererCommon
import org.webrtc.RtpReceiver
import org.webrtc.RtpTransceiver
import org.webrtc.SdpObserver
import org.webrtc.SessionDescription
import org.webrtc.SurfaceViewRenderer
import org.webrtc.VideoTrack

/**
 * The receiving half of the call: answers the transmitter's offer and renders the
 * incoming video track on [renderer].
 *
 * Signals arrive on the signalling server's thread, so everything that touches the
 * PeerConnection or the renderer is posted to the main thread. That keeps the order of
 * operations predictable without a lock on every field.
 */
class WebRtcReceiver(
    context: Context,
    private val renderer: SurfaceViewRenderer,
    private val sendSignal: (String) -> Unit,
) {

    private val mainHandler = Handler(Looper.getMainLooper())
    private val eglBase: EglBase = EglBase.create()
    private val factory: PeerConnectionFactory
    private val pendingCandidates = ArrayDeque<IceCandidate>()

    private var peerConnection: PeerConnection? = null
    private var remoteTrack: VideoTrack? = null
    private var remoteDescriptionSet = false

    private val rendererEvents = object : RendererCommon.RendererEvents {
        override fun onFirstFrameRendered() {
            Log.i(TAG, "First frame rendered")
        }

        override fun onFrameResolutionChanged(width: Int, height: Int, rotation: Int) {
            Log.i(TAG, "Incoming video is ${width}x$height, rotated $rotation degrees")
        }
    }

    private val peerConnectionObserver = object : PeerConnection.Observer {
        override fun onIceCandidate(candidate: IceCandidate?) {
            candidate ?: return
            Log.d(TAG, "Sending local ICE candidate: ${candidate.sdp}")
            sendSignal(SignalingMessages.encode(candidate))
        }

        override fun onTrack(transceiver: RtpTransceiver?) {
            val track = transceiver?.receiver?.track() ?: return
            if (track.kind() != MediaStreamTrack.VIDEO_TRACK_KIND) return
            mainHandler.post { attachRemoteVideo(track as VideoTrack) }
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
        override fun onAddTrack(receiver: RtpReceiver?, streams: Array<out MediaStream>?) = Unit
    }

    init {
        renderer.init(eglBase.eglBaseContext, rendererEvents)
        renderer.setEnableHardwareScaler(true)
        // Fit rather than fill, so the whole camera view stays visible.
        renderer.setScalingType(RendererCommon.ScalingType.SCALE_ASPECT_FIT)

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
    }

    /** Called from the signalling thread for each signal the transmitter sends. */
    fun handle(signal: Signal) {
        mainHandler.post {
            when (signal) {
                is Signal.Description -> onRemoteDescription(signal.description)
                is Signal.Candidate -> onRemoteCandidate(signal.candidate)
            }
        }
    }

    fun onPeerDisconnected() {
        mainHandler.post { closeConnection() }
    }

    /** Call from the main thread, once, when the screen goes away for good. */
    fun release() {
        closeConnection()
        factory.dispose()
        renderer.release()
        eglBase.release()
    }

    private fun onRemoteDescription(description: SessionDescription) {
        if (description.type != SessionDescription.Type.OFFER) {
            Log.w(TAG, "Ignoring a ${description.type}: this side only answers offers")
            return
        }
        val connection = peerConnection ?: createPeerConnection() ?: return
        remoteDescriptionSet = false
        connection.setRemoteDescription(
            object : SdpObserver {
                override fun onSetSuccess() {
                    mainHandler.post {
                        Log.i(TAG, "Offer applied; sending an answer")
                        remoteDescriptionSet = true
                        drainPendingCandidates(connection)
                        createAnswer(connection)
                    }
                }

                override fun onSetFailure(error: String?) {
                    Log.e(TAG, "Applying the offer failed: $error")
                }

                override fun onCreateSuccess(description: SessionDescription?) = Unit
                override fun onCreateFailure(error: String?) = Unit
            },
            description,
        )
    }

    private fun createAnswer(connection: PeerConnection) {
        connection.createAnswer(
            object : SdpObserver {
                override fun onCreateSuccess(description: SessionDescription) {
                    connection.setLocalDescription(localDescriptionObserver, description)
                    sendSignal(SignalingMessages.encode(description))
                    Log.i(TAG, "Answer sent")
                }

                override fun onCreateFailure(error: String?) {
                    Log.e(TAG, "Creating the answer failed: $error")
                }

                override fun onSetSuccess() = Unit
                override fun onSetFailure(error: String?) = Unit
            },
            MediaConstraints(),
        )
    }

    private val localDescriptionObserver = object : SdpObserver {
        override fun onSetSuccess() {
            Log.i(TAG, "Answer applied locally; waiting for video")
        }

        override fun onSetFailure(error: String?) {
            Log.e(TAG, "Applying the answer locally failed: $error")
        }

        override fun onCreateSuccess(description: SessionDescription?) = Unit
        override fun onCreateFailure(error: String?) = Unit
    }

    private fun createPeerConnection(): PeerConnection? {
        // No ICE servers: both devices are on the same network, so host candidates are
        // enough. STUN/TURN would only matter across the internet.
        val connection = factory.createPeerConnection(
            PeerConnection.RTCConfiguration(emptyList()),
            peerConnectionObserver,
        )
        if (connection == null) {
            Log.e(TAG, "Could not create the PeerConnection")
        }
        peerConnection = connection
        return connection
    }

    private fun onRemoteCandidate(candidate: IceCandidate) {
        val connection = peerConnection
        if (connection == null || !remoteDescriptionSet) {
            // Candidates can arrive before the offer has been applied; hold them.
            Log.d(TAG, "Holding a remote ICE candidate until the offer is applied")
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

    private fun attachRemoteVideo(track: VideoTrack) {
        remoteTrack?.removeSink(renderer)
        remoteTrack = track
        track.addSink(renderer)
        Log.i(TAG, "Remote video track '${track.id()}' is now rendering")
    }

    private fun closeConnection() {
        remoteTrack?.removeSink(renderer)
        remoteTrack = null
        remoteDescriptionSet = false
        pendingCandidates.clear()
        peerConnection?.dispose()
        peerConnection = null
        renderer.clearImage()
    }

    private companion object {
        const val TAG = "WebRtcReceiver"
    }
}
