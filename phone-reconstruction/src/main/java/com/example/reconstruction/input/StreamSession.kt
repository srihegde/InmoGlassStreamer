package com.example.reconstruction.input

import android.util.Log
import com.example.reconstruction.calibration.Calibration
import com.example.reconstruction.link.ClockSample
import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.streamcore.StreamMessage
import java.io.Closeable
import org.json.JSONException
import org.json.JSONObject

/**
 * What the input can offer: nothing; video with no way to know the camera's poses; video and motion
 * data for the phone's tracker, which still needs a calibration of the camera; or everything a
 * reconstruction needs.
 */
enum class InputStatus { DISCONNECTED, NO_POSES, NEEDS_CALIBRATION, READY }

/** Where a connection's camera poses come from: nowhere (yet), the stream itself, or the phone's tracker, from the stream's IMU. */
enum class PoseSource { NONE, STREAM_POSES, TRACKER }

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
    /** A connection from [connection] (the sender, by name) is made. */
    fun onConnected(connection: String = "")

    /** The connection has ended, for [reason]: the sender closed it, or what went wrong. */
    fun onDisconnected(reason: String = "")

    /** The stream's video couldn't be decoded, for [reason]; the connection ends too. */
    fun onDecoderError(reason: String) {}

    /** Called after every Config, CameraIntrinsics or SessionInfo, once a Config has arrived. */
    fun onInfo(info: InputInfo)

    fun onPose(pose: StreamMessage.CameraPose)

    fun onFrame(frame: DecodedFrame)

    fun onImu(batch: StreamMessage.ImuBatch) {}

    fun onDeviceInfo(info: StreamMessage.DeviceInfo) {}

    fun onFrameTiming(t: StreamMessage.FrameTiming) {}

    fun onGlassesStats(s: StreamMessage.GlassesStats) {}

    /** A [StreamMessage.ClockPong] that answers one of this connection's pings, as a round trip. */
    fun onClockSample(s: ClockSample) {}

    fun onCaptureStatus(s: StreamMessage.CaptureStatus) {}

    fun onCalibrationInfo(c: StreamMessage.CalibrationInfo) {}

    /** How a model sent to the glasses is doing there. */
    fun onModelStatus(s: StreamMessage.ModelStatus) {}

    /** The glasses' render stats while they show a model. */
    fun onViewerStats(s: StreamMessage.ViewerStats) {}

    /** Every message, before anything else is done with it, with the phone time ([nanoClock][StreamSession]) it arrived. */
    fun onRawMessage(m: StreamMessage, phoneRecvNs: Long) {}

    /** A connection's way back to the sender, once the connection is made. */
    fun onDownlinkOpened(downlink: Downlink) {}

    /**
     * [downlink]'s connection has ended and it sends nothing more. Another connection's downlink may
     * already have opened (an input switched while its last connection was still closing).
     */
    fun onDownlinkClosed(downlink: Downlink) {}
}

/**
 * One connection's stream: passes the stream's messages on to [listener] and decodes its frames with
 * a decoder from [decoderFactory]. The decoder is made at the first frame after both Config and
 * CodecConfig have arrived, and made afresh after either changes; frames before that are dropped.
 * [clock] is in milliseconds; [nanoClock] stamps each message's arrival for [InputListener.onRawMessage]
 * and the clock samples.
 *
 * Poses come from the stream once a CameraPose arrives (project 1). Without one, the phone's tracker
 * can make them when the stream has motion data: the glasses say so in their DeviceInfo (`"imu": true`),
 * since they send IMU only once a capture has started, and replays simply send it. The tracker needs a
 * calibration: the stream's CalibrationInfo (replays) if it can be read, otherwise one the phone has
 * for the glasses' `deviceId`, which [calibrationAvailable] answers, given the stream's Config size if one
 * has come (a replay is tracked at its own size). Each ClockPong goes through
 * [clockSample], which may refuse it, on its way to [InputListener.onClockSample].
 *
 * [handle] and [close] must be called from one thread; the other members may be read from any.
 */
class StreamSession(
    private val listener: InputListener,
    private val decoderFactory: (StreamMessage.Config, StreamMessage.CodecConfig, (DecodedFrame) -> Unit) -> FrameSink,
    private val clock: () -> Long,
    private val nanoClock: () -> Long = { clock() * NS_PER_MS },
    private val calibrationAvailable: (deviceId: String, streamSize: Pair<Int, Int>?) -> Boolean = { _, _ -> false },
    private val clockSample: (StreamMessage.ClockPong, phoneRecvNs: Long) -> ClockSample? = { p, recvNs ->
        ClockSample(p.pingId, p.phoneSendNs, p.glassesRecvNs, p.glassesSendNs, recvNs)
    },
) : Closeable {

    @Volatile private var config: StreamMessage.Config? = null
    @Volatile private var intrinsics: StreamMessage.CameraIntrinsics? = null
    @Volatile private var hasPose = false
    @Volatile private var imuSeen = false
    @Volatile private var imuAnnounced = false
    @Volatile private var closed = false
    private val connectedAtMs = clock()
    private var codecConfig: StreamMessage.CodecConfig? = null
    private var sessionInfo: StreamMessage.SessionInfo? = null
    private var decoder: FrameSink? = null

    /** The glasses' `deviceId` from their latest DeviceInfo, if it had one. */
    @Volatile var deviceId: String? = null
        private set

    /** The stream's latest Config, if one has come. */
    val streamConfig: StreamMessage.Config? get() = config

    /** The stream's own calibration, from its latest CalibrationInfo, if that could be read. */
    @Volatile var streamCalibration: Calibration? = null
        private set

    /** Whether the phone's tracker could make poses for this stream. */
    private val trackerCapable: Boolean get() = imuSeen || imuAnnounced

    val poseSource: PoseSource
        get() = when {
            hasPose -> PoseSource.STREAM_POSES
            trackerCapable -> PoseSource.TRACKER
            else -> PoseSource.NONE
        }

    /**
     * DISCONNECTED once closed. With stream poses, READY once the intrinsics have arrived too (project 1).
     * Otherwise, with motion data, READY when a calibration is available and NEEDS_CALIBRATION until then;
     * without either, NO_POSES.
     */
    val status: InputStatus
        get() = when {
            closed -> InputStatus.DISCONNECTED
            hasPose -> if (intrinsics != null) InputStatus.READY else InputStatus.NO_POSES
            trackerCapable -> if (hasCalibration()) InputStatus.READY else InputStatus.NEEDS_CALIBRATION
            else -> InputStatus.NO_POSES
        }

    /**
     * How long since the connection was made while the status is NO_POSES; otherwise 0. Glasses with no
     * motion data send nothing else until a capture starts, so the count can't wait for a Config.
     */
    val noPosesForMs: Long
        get() = if (status == InputStatus.NO_POSES) clock() - connectedAtMs else 0L

    fun handle(message: StreamMessage) {
        val phoneRecvNs = nanoClock()
        listener.onRawMessage(message, phoneRecvNs)
        when (message) {
            is StreamMessage.Config -> {
                config = message
                closeDecoder()
                reportInfo()
            }
            is StreamMessage.CodecConfig -> {
                codecConfig = message
                closeDecoder()
            }
            is StreamMessage.Frame -> decode(message)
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
            is StreamMessage.DeviceInfo -> {
                readDeviceInfo(message.json)
                listener.onDeviceInfo(message)
            }
            is StreamMessage.ImuBatch -> {
                imuSeen = true
                listener.onImu(message)
            }
            is StreamMessage.FrameTiming -> listener.onFrameTiming(message)
            is StreamMessage.GlassesStats -> listener.onGlassesStats(message)
            is StreamMessage.ClockPong -> clockSample(message, phoneRecvNs)?.let(listener::onClockSample)
            is StreamMessage.CaptureStatus -> listener.onCaptureStatus(message)
            is StreamMessage.CalibrationInfo -> {
                streamCalibration = try {
                    Calibration.fromJson(message.json)
                } catch (e: IllegalArgumentException) {
                    Log.w(TAG, "Ignoring the stream's calibration: ${e.message}")
                    null
                }
                listener.onCalibrationInfo(message)
            }
            is StreamMessage.ModelStatus -> listener.onModelStatus(message)
            is StreamMessage.ViewerStats -> listener.onViewerStats(message)
            // Messages for the glasses (Start, Pause, Resume, Stop, ClockPing, the model and CloseViewer)
            // have no business here.
            is StreamMessage.StartCapture, is StreamMessage.PauseCapture, is StreamMessage.ResumeCapture,
            is StreamMessage.StopCapture, is StreamMessage.ClockPing,
            is StreamMessage.ModelHeader, is StreamMessage.ModelChunk, is StreamMessage.ModelEnd,
            is StreamMessage.CloseViewer -> Unit
        }
    }

    override fun close() {
        closed = true
        closeDecoder()
    }

    /** The latest DeviceInfo decides: an unreadable one counts as glasses without motion data or an id. */
    private fun readDeviceInfo(json: String) {
        val info = try {
            JSONObject(json)
        } catch (e: JSONException) {
            Log.w(TAG, "Unreadable DeviceInfo: ${e.message}")
            null
        }
        deviceId = info?.optString(DEVICE_ID)?.takeIf { it.isNotEmpty() }
        imuAnnounced = info?.optBoolean(IMU, false) == true
    }

    private fun hasCalibration(): Boolean {
        if (streamCalibration != null) return true
        val id = deviceId ?: return false
        return calibrationAvailable(id, config?.let { it.width to it.height })
    }

    /** Decodes [frame]; the decoder's failures (making it included) come out as [DecoderFailure]. */
    private fun decode(frame: StreamMessage.Frame) {
        try {
            decoderOrNull()?.decode(frame)
        } catch (e: IllegalStateException) { // includes MediaCodec.CodecException
            throw DecoderFailure(e)
        } catch (e: IllegalArgumentException) { // the decoder rejected the stream's format
            throw DecoderFailure(e)
        }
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

    private companion object {
        const val TAG = "StreamSession"
        const val NS_PER_MS = 1_000_000L
        const val DEVICE_ID = "deviceId"
        const val IMU = "imu"
    }
}

/** The video decoder failed with [cause] (made or fed a frame): [StreamSession.handle] throws it, [StreamServer] ends the connection. */
class DecoderFailure(override val cause: RuntimeException) : RuntimeException(cause.message, cause)
