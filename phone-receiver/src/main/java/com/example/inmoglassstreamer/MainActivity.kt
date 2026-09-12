package com.example.inmoglassstreamer

import android.os.Bundle
import androidx.activity.enableEdgeToEdge
import androidx.appcompat.app.AppCompatActivity
import org.webrtc.SurfaceViewRenderer

/**
 * Shows the stream coming from the glasses and nothing else: the video fills the
 * screen, with no controls. The signalling port and the incoming connection are
 * reported in logcat under the SignalingServer and WebRtcReceiver tags.
 */
class MainActivity : AppCompatActivity(), SignalingServer.Listener {

    private lateinit var renderer: SurfaceViewRenderer
    private lateinit var receiver: WebRtcReceiver
    private lateinit var signalingServer: SignalingServer

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContentView(R.layout.activity_main)
        // No inset padding: the video is the whole UI, edge to edge.
        renderer = findViewById(R.id.video)

        signalingServer = SignalingServer(SIGNALING_PORT, this)
        receiver = WebRtcReceiver(applicationContext, renderer) { signalingServer.send(it) }
        signalingServer.start()
    }

    override fun onDestroy() {
        super.onDestroy()
        signalingServer.stop()
        receiver.release()
    }

    // Both callbacks arrive on the signalling server's thread.
    override fun onSignal(signal: Signal) {
        receiver.handle(signal)
    }

    override fun onPeerDisconnected() {
        receiver.onPeerDisconnected()
    }

    private companion object {
        const val SIGNALING_PORT = 8080
    }
}
