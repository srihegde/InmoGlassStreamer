package com.example.glass_transmitter

import com.example.streamcore.H264Encoder
import com.example.streamcore.StreamMessage

/**
 * Produces a capture's H.264 stream, at the settings [start] is given, into the output it is given
 * with them: a [StreamMessage.Config] first, then codec config and frames. Camera 0
 * ([Camera2Source]) or the bundled test images ([TestFrameSource]).
 */
interface StreamSource : CameraPort {

    /** Asks for the next frame to be a keyframe, e.g. after the send queue dropped frames. Any thread. */
    fun requestKeyframe()

    /**
     * Whether camera 0 is really closed: no device of ours is opening, open or still closing. It turns
     * true some time after [stop]; head tracking must not start before. Any thread.
     */
    val isCameraClosed: Boolean

    /** Frees what the source keeps between captures. Call once, when it is no longer needed. */
    fun release()
}

/**
 * Forwards encoder output into a stream [sink] as protocol messages, noting in [timing] when each
 * frame entered and left the encoder.
 */
internal fun encoderListener(
    sink: (StreamMessage) -> Unit,
    timing: FrameTimingTracker,
    clock: () -> Long,
    reportError: (Exception) -> Unit,
) = object : H264Encoder.Listener {
    override fun onCodecConfig(data: ByteArray) = sink(StreamMessage.CodecConfig(data))

    override fun onFrameQueued(presentationTimeUs: Long) = timing.onEncodeIn(presentationTimeUs, clock())

    override fun onFrame(isKeyframe: Boolean, presentationTimeUs: Long, data: ByteArray) {
        timing.onEncodeOut(presentationTimeUs, clock(), data.size, isKeyframe)
        sink(StreamMessage.Frame(isKeyframe, presentationTimeUs, data))
    }

    override fun onError(error: Exception) = reportError(error)
}
