package com.example.glass_transmitter

import com.example.streamcore.H264Encoder
import com.example.streamcore.StreamMessage

/** Produces the H.264 stream: the camera, or the bundled test images. */
interface StreamSource {

    /**
     * Starts producing messages into [sink]: a [StreamMessage.Config] first, then codec config and
     * frames. [onError] reports a failure that should end the session. Call on the main thread.
     */
    fun start(sink: (StreamMessage) -> Unit, onError: (Exception) -> Unit)

    /** Stops producing and releases the encoder. Safe to call when not started. Main thread. */
    fun stop()

    /** Asks for the next frame to be a keyframe. Any thread. */
    fun requestKeyframe()
}

/** Forwards encoder output into a stream [sink] as protocol messages. */
internal fun encoderListener(
    sink: (StreamMessage) -> Unit,
    reportError: (Exception) -> Unit,
) = object : H264Encoder.Listener {
    override fun onCodecConfig(data: ByteArray) = sink(StreamMessage.CodecConfig(data))

    override fun onFrame(isKeyframe: Boolean, presentationTimeUs: Long, data: ByteArray) =
        sink(StreamMessage.Frame(isKeyframe, presentationTimeUs, data))

    override fun onError(error: Exception) = reportError(error)
}
