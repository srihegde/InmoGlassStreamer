package com.example.reconstruction.input

import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.streamcore.StreamMessage
import java.io.Closeable

/** What the input can offer: nothing, video without camera poses, or everything a reconstruction needs. */
enum class InputStatus { DISCONNECTED, NO_POSES, READY }

/** The latest stream set-up: the video's size and rotation, and what is known of the camera and capture. */
data class InputInfo(
    val config: StreamMessage.Config,
    val intrinsics: StreamMessage.CameraIntrinsics?,
    val session: StreamMessage.SessionInfo?,
)

/**
 * Hears what arrives on an input. Frames are delivered on the decoder's thread and everything else
 * on the input's reading thread, so implementations must be thread-safe.
 */
interface InputListener {
    fun onConnected()

    fun onDisconnected()

    /** Called after every Config, CameraIntrinsics or SessionInfo, once a Config has arrived. */
    fun onInfo(info: InputInfo)

    fun onPose(pose: StreamMessage.CameraPose)

    fun onFrame(frame: DecodedFrame)
}

/**
 * One connection's stream: passes the stream's messages on to [listener] and decodes its frames with
 * a decoder from [decoderFactory]. The decoder is made at the first frame after both Config and
 * CodecConfig have arrived, and made afresh after either changes; frames before that are dropped.
 * [clock] is in milliseconds.
 *
 * [handle] and [close] must be called from one thread; [status] and [noPosesForMs] may be read from any.
 */
class StreamSession(
    private val listener: InputListener,
    private val decoderFactory: (StreamMessage.Config, StreamMessage.CodecConfig, (DecodedFrame) -> Unit) -> FrameSink,
    private val clock: () -> Long,
) : Closeable {

    @Volatile private var config: StreamMessage.Config? = null
    @Volatile private var intrinsics: StreamMessage.CameraIntrinsics? = null
    @Volatile private var hasPose = false
    @Volatile private var closed = false
    @Volatile private var firstConfigAtMs = 0L
    private var codecConfig: StreamMessage.CodecConfig? = null
    private var sessionInfo: StreamMessage.SessionInfo? = null
    private var decoder: FrameSink? = null

    /** READY once intrinsics and at least one pose have arrived; NO_POSES until then; DISCONNECTED once closed. */
    val status: InputStatus
        get() = when {
            closed -> InputStatus.DISCONNECTED
            intrinsics != null && hasPose -> InputStatus.READY
            else -> InputStatus.NO_POSES
        }

    /** How long since the connection's first Config while the status is NO_POSES; otherwise 0. */
    val noPosesForMs: Long
        get() = if (config != null && status == InputStatus.NO_POSES) clock() - firstConfigAtMs else 0L

    fun handle(message: StreamMessage) {
        when (message) {
            is StreamMessage.Config -> {
                if (config == null) firstConfigAtMs = clock()
                config = message
                closeDecoder()
                reportInfo()
            }
            is StreamMessage.CodecConfig -> {
                codecConfig = message
                closeDecoder()
            }
            is StreamMessage.Frame -> decoderOrNull()?.decode(message)
            is StreamMessage.CameraIntrinsics -> {
                intrinsics = message
                reportInfo()
            }
            is StreamMessage.CameraPose -> {
                hasPose = true
                listener.onPose(message)
            }
            is StreamMessage.SessionInfo -> {
                sessionInfo = message
                reportInfo()
            }
        }
    }

    override fun close() {
        closed = true
        closeDecoder()
    }

    /** The decoder, created if need be; null while Config or CodecConfig is still missing. */
    private fun decoderOrNull(): FrameSink? {
        decoder?.let { return it }
        val sessionConfig = config ?: return null
        val sessionCodecConfig = codecConfig ?: return null
        return decoderFactory(sessionConfig, sessionCodecConfig, listener::onFrame).also { decoder = it }
    }

    private fun closeDecoder() {
        decoder?.close()
        decoder = null
    }

    private fun reportInfo() {
        val sessionConfig = config ?: return
        listener.onInfo(InputInfo(sessionConfig, intrinsics, sessionInfo))
    }
}
