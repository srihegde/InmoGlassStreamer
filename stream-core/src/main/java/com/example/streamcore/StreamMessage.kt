package com.example.streamcore

/** A message on the Bluetooth socket. The byte layout is described in the design spec. */
sealed class StreamMessage {

    /** Starts a session: the video's size and how far to rotate it for display. */
    data class Config(val width: Int, val height: Int, val rotationDegrees: Int) : StreamMessage()

    /** H.264 parameter sets (SPS and PPS) the decoder needs before any frame. */
    class CodecConfig(val data: ByteArray) : StreamMessage() {
        override fun equals(other: Any?) = other is CodecConfig && data.contentEquals(other.data)
        override fun hashCode() = data.contentHashCode()
        override fun toString() = "CodecConfig(${data.size} bytes)"
    }

    /** One encoded H.264 frame. */
    class Frame(
        val isKeyframe: Boolean,
        val presentationTimeUs: Long,
        val data: ByteArray,
    ) : StreamMessage() {
        override fun equals(other: Any?) =
            other is Frame &&
                isKeyframe == other.isKeyframe &&
                presentationTimeUs == other.presentationTimeUs &&
                data.contentEquals(other.data)

        override fun hashCode() =
            31 * (31 * isKeyframe.hashCode() + presentationTimeUs.hashCode()) + data.contentHashCode()

        override fun toString() =
            "Frame(keyframe=$isKeyframe, pts=$presentationTimeUs, ${data.size} bytes)"
    }

    /**
     * The camera's pinhole model for the encoded image, in pixels, before display rotation.
     * [distortion] is null when the image is already undistorted.
     */
    data class CameraIntrinsics(
        val fx: Float,
        val fy: Float,
        val cx: Float,
        val cy: Float,
        val distortion: Distortion?,
    ) : StreamMessage()

    /**
     * Where the camera was when it took the frame with the same [timestampUs]: camera-to-world, in
     * metres, with OpenCV camera axes (x right, y down, z forward). The rotation is the unit
     * quaternion (qw, qx, qy, qz). The timestamp is on the same clock as [Frame.presentationTimeUs].
     */
    data class CameraPose(
        val timestampUs: Long,
        val px: Float,
        val py: Float,
        val pz: Float,
        val qw: Float,
        val qx: Float,
        val qy: Float,
        val qz: Float,
        val tracking: Tracking,
    ) : StreamMessage()

    /** Facts about the whole capture: the world's up direction (a unit vector) and a label. */
    data class SessionInfo(
        val upX: Float,
        val upY: Float,
        val upZ: Float,
        val description: String,
    ) : StreamMessage()

    /** What the glasses are, as UTF-8 JSON (at most [MAX_JSON_BYTES] bytes). The reader doesn't parse it. */
    data class DeviceInfo(val json: String) : StreamMessage()

    /** Between 1 and [MAX_IMU_SAMPLES] motion-sensor readings, oldest first. */
    class ImuBatch(val samples: List<ImuSample>) : StreamMessage() {
        override fun equals(other: Any?) = other is ImuBatch && samples == other.samples
        override fun hashCode() = samples.hashCode()
        override fun toString() = "ImuBatch(${samples.size} samples)"
    }

    /**
     * When one frame passed each stage on the glasses, all in nanoseconds on the glasses'
     * elapsed-realtime clock except [ptsUs]. [sizeBytes] is the encoded frame's size. The glasses
     * send queued messages in batches: [writeStartNs] is when this frame's bytes began to be
     * written, and [writeEndNs] is when the flush of its batch returned.
     */
    data class FrameTiming(
        val ptsUs: Long,
        val sensorNs: Long,
        val arrivalNs: Long,
        val encodeInNs: Long,
        val encodeOutNs: Long,
        val enqueueNs: Long,
        val writeStartNs: Long,
        val writeEndNs: Long,
        val sizeBytes: Int,
        val keyframe: Boolean,
    ) : StreamMessage()

    /** The glasses' own load figures, as UTF-8 JSON (at most [MAX_JSON_BYTES] bytes). */
    data class GlassesStats(val json: String) : StreamMessage()

    /** The glasses' answer to a [ClockPing], with when it arrived and when the answer left. */
    data class ClockPong(
        val pingId: Int,
        val phoneSendNs: Long,
        val glassesRecvNs: Long,
        val glassesSendNs: Long,
    ) : StreamMessage()

    /** What the glasses are doing for capture run [runId], with a human-readable [message]. */
    data class CaptureStatus(
        val state: CaptureState,
        val runId: String,
        val message: String,
    ) : StreamMessage()

    /** The glasses' camera calibration, as UTF-8 JSON (at most [MAX_CALIBRATION_JSON_BYTES] bytes). Replays only. */
    data class CalibrationInfo(val json: String) : StreamMessage()

    /** Phone to glasses: start capture run [runId] with [settings]. */
    data class StartCapture(val runId: String, val settings: StreamSettings) : StreamMessage()

    /** Phone to glasses: pause capture run [runId]. */
    data class PauseCapture(val runId: String) : StreamMessage()

    /** Phone to glasses: resume capture run [runId]. */
    data class ResumeCapture(val runId: String) : StreamMessage()

    /** Phone to glasses: stop capture run [runId]. */
    data class StopCapture(val runId: String) : StreamMessage()

    /** Phone to glasses: answer with a [ClockPong] carrying the same [pingId] and [phoneSendNs]. */
    data class ClockPing(val pingId: Int, val phoneSendNs: Long) : StreamMessage()

    /**
     * Phone to glasses: a point-cloud model [transferId] is coming, of [pointCount] points in
     * [payloadBytes] bytes, laid out as [encoding] says. Positions lie inside the box from [boxMin] to
     * [boxMax] (x, y, z); [up] and [front] are unit vectors giving the model's own up and the direction
     * its front faces. [sourceName] is the model's file name. Each vector has exactly three components.
     */
    class ModelHeader(
        val transferId: String,
        val pointCount: Int,
        val payloadBytes: Int,
        val boxMin: FloatArray,
        val boxMax: FloatArray,
        val up: FloatArray,
        val front: FloatArray,
        val encoding: Int,
        val sourceName: String,
    ) : StreamMessage() {
        init {
            require(boxMin.size == 3) { "boxMin has ${boxMin.size} components, expected 3" }
            require(boxMax.size == 3) { "boxMax has ${boxMax.size} components, expected 3" }
            require(up.size == 3) { "up has ${up.size} components, expected 3" }
            require(front.size == 3) { "front has ${front.size} components, expected 3" }
        }

        override fun equals(other: Any?) =
            other is ModelHeader &&
                transferId == other.transferId &&
                pointCount == other.pointCount &&
                payloadBytes == other.payloadBytes &&
                boxMin.contentEquals(other.boxMin) &&
                boxMax.contentEquals(other.boxMax) &&
                up.contentEquals(other.up) &&
                front.contentEquals(other.front) &&
                encoding == other.encoding &&
                sourceName == other.sourceName

        override fun hashCode(): Int {
            var result = transferId.hashCode()
            result = 31 * result + pointCount
            result = 31 * result + payloadBytes
            result = 31 * result + boxMin.contentHashCode()
            result = 31 * result + boxMax.contentHashCode()
            result = 31 * result + up.contentHashCode()
            result = 31 * result + front.contentHashCode()
            result = 31 * result + encoding
            result = 31 * result + sourceName.hashCode()
            return result
        }

        override fun toString() =
            "ModelHeader($transferId, $pointCount points, $payloadBytes bytes, encoding=$encoding, $sourceName)"
    }

    /** Phone to glasses: the bytes of model [transferId] from payload offset [offset], at most [StreamProtocol.MODEL_CHUNK_BYTES]. */
    class ModelChunk(val transferId: String, val offset: Int, val data: ByteArray) : StreamMessage() {
        override fun equals(other: Any?) =
            other is ModelChunk &&
                transferId == other.transferId &&
                offset == other.offset &&
                data.contentEquals(other.data)

        override fun hashCode() = 31 * (31 * transferId.hashCode() + offset) + data.contentHashCode()
        override fun toString() = "ModelChunk($transferId, offset=$offset, ${data.size} bytes)"
    }

    /** Phone to glasses: model [transferId] is fully sent; [crc32] is the unsigned CRC-32 of its whole payload. */
    data class ModelEnd(val transferId: String, val crc32: Long) : StreamMessage()

    /** Phone to glasses: close the viewer showing model [transferId]. */
    data class CloseViewer(val transferId: String) : StreamMessage()

    /**
     * Glasses to phone: how model [transferId] is doing, at [glassesNs] on the glasses' elapsed-realtime
     * clock. [bytes] is the payload bytes received so far (acknowledging chunks while RECEIVING), and
     * [reason] says why for FAILED and is otherwise usually empty.
     */
    data class ModelStatus(
        val transferId: String,
        val state: ModelState,
        val bytes: Int,
        val glassesNs: Long,
        val reason: String,
    ) : StreamMessage()

    /** Glasses to phone: once a second while model [transferId] is shown, the render rate and points drawn. */
    data class ViewerStats(
        val transferId: String,
        val glassesNs: Long,
        val renderFps: Float,
        val pointsDrawn: Int,
    ) : StreamMessage()

    internal companion object {
        const val TYPE_CONFIG = 1
        const val TYPE_CODEC_CONFIG = 2
        const val TYPE_FRAME = 3
        const val TYPE_CAMERA_INTRINSICS = 4
        const val TYPE_CAMERA_POSE = 5
        const val TYPE_SESSION_INFO = 6
        const val TYPE_DEVICE_INFO = 7
        const val TYPE_IMU_BATCH = 8
        const val TYPE_FRAME_TIMING = 9
        const val TYPE_GLASSES_STATS = 10
        const val TYPE_CLOCK_PONG = 11
        const val TYPE_CAPTURE_STATUS = 12
        const val TYPE_CALIBRATION_INFO = 13
        const val TYPE_MODEL_STATUS = 14
        const val TYPE_VIEWER_STATS = 15
        const val TYPE_START_CAPTURE = 20
        const val TYPE_PAUSE_CAPTURE = 21
        const val TYPE_RESUME_CAPTURE = 22
        const val TYPE_STOP_CAPTURE = 23
        const val TYPE_CLOCK_PING = 24
        const val TYPE_MODEL_HEADER = 25
        const val TYPE_MODEL_CHUNK = 26
        const val TYPE_MODEL_END = 27
        const val TYPE_CLOSE_VIEWER = 28

        /** Protocol version (1 byte), then width, height and rotation (4 bytes each). */
        const val CONFIG_PAYLOAD_BYTES = 13

        /** Flags (1 byte) and presentation time (8 bytes) ahead of a frame's data. */
        const val FRAME_HEADER_BYTES = 9

        const val FLAG_KEYFRAME = 1

        /** Four focal and centre floats, the distortion model (1 byte), then five distortion floats. */
        const val INTRINSICS_PAYLOAD_BYTES = 37

        const val DISTORTION_NONE = 0
        const val DISTORTION_BROWN_CONRADY = 1

        /** Timestamp (8 bytes), position and quaternion (7 floats), then the tracking state (1 byte). */
        const val POSE_PAYLOAD_BYTES = 37

        /** The up vector's three floats, ahead of the description's UTF-8 bytes. */
        const val SESSION_INFO_HEADER_BYTES = 12

        /** Longest description, in UTF-8 bytes. */
        const val MAX_DESCRIPTION_BYTES = 256

        /** Longest [DeviceInfo] or [GlassesStats] JSON, in UTF-8 bytes. */
        const val MAX_JSON_BYTES = 4096

        /** Longest [CalibrationInfo] JSON, in UTF-8 bytes. */
        const val MAX_CALIBRATION_JSON_BYTES = 16384

        /** The sample count (2 bytes) ahead of an [ImuBatch]'s samples. */
        const val IMU_BATCH_HEADER_BYTES = 2

        /** Kind (1 byte), timestamp (8 bytes), then x, y and z (4 bytes each). */
        const val IMU_SAMPLE_BYTES = 21

        const val MAX_IMU_SAMPLES = StreamProtocol.MAX_IMU_SAMPLES

        /** Eight 8-byte timestamps, the size (4 bytes), then the flags (1 byte). */
        const val FRAME_TIMING_PAYLOAD_BYTES = 69

        /** Ping id (4 bytes), then three 8-byte timestamps. */
        const val CLOCK_PONG_PAYLOAD_BYTES = 28

        /** Ping id (4 bytes), then the 8-byte phone timestamp. */
        const val CLOCK_PING_PAYLOAD_BYTES = 12

        /** Longest run id, in UTF-8 bytes. */
        const val MAX_RUN_ID_BYTES = 64

        /** Longest [CaptureStatus] message, in UTF-8 bytes. */
        const val MAX_STATUS_MESSAGE_BYTES = StreamProtocol.MAX_STATUS_MESSAGE_BYTES

        /** Width and height (2 bytes each), fps (1), bitrate and keyframe interval (4 each), IMU rate (2). */
        const val START_SETTINGS_BYTES = 15

        /**
         * What follows a [ModelHeader]'s transfer id: point count and payload size (4 bytes each), the
         * four vectors (12 floats), then the encoding (1 byte). The source name follows as a string.
         */
        const val MODEL_HEADER_FIXED_BYTES = 57

        /** The offset (4 bytes) between a [ModelChunk]'s transfer id and its data. */
        const val MODEL_CHUNK_HEADER_BYTES = 4

        /** The CRC-32 as an unsigned 32-bit value. */
        const val MODEL_END_CRC_BYTES = 4

        /** Bytes so far (4), the glasses timestamp (8): what follows a [ModelStatus]'s state byte and transfer id, ahead of its reason. */
        const val MODEL_STATUS_FIXED_BYTES = 12

        /** Timestamp (8 bytes), fps (4), points drawn (4): what follows a [ViewerStats]'s transfer id. */
        const val VIEWER_STATS_FIXED_BYTES = 16

        const val MAX_MODEL_CHUNK_BYTES = StreamProtocol.MODEL_CHUNK_BYTES
        const val MAX_MODEL_POINTS = StreamProtocol.MAX_MODEL_POINTS
        const val MAX_U32 = 0xFFFF_FFFFL

        /** The length of [components] as a vector. */
        fun lengthOf(vararg components: Float): Double =
            kotlin.math.sqrt(components.sumOf { it.toDouble() * it })

        /** Whether [components] have length 1 within [NORM_TOLERANCE]. */
        fun isUnitLength(vararg components: Float): Boolean {
            val norm = lengthOf(*components)
            return norm >= 1 - NORM_TOLERANCE && norm <= 1 + NORM_TOLERANCE
        }

        const val MAX_U8 = 0xFF
        const val MAX_U16 = 0xFFFF

        /** How far from 1 the length of a quaternion or an up vector may be. */
        const val NORM_TOLERANCE = 0.01

        val VALID_ROTATIONS = setOf(0, 90, 180, 270)
    }
}

/** Brown-Conrady lens distortion: radial k1, k2, k3 and tangential p1, p2, as in OpenCV. */
data class Distortion(val k1: Float, val k2: Float, val p1: Float, val p2: Float, val k3: Float)

/** How well the camera's pose is known; [wire] is its byte on the wire. */
enum class Tracking(val wire: Int) {
    LOST(0),
    LIMITED(1),
    GOOD(2);

    companion object {
        /** The state with this wire value, or null if there is none. */
        fun fromWire(wire: Int): Tracking? = values().firstOrNull { it.wire == wire }
    }
}

/** Which motion sensor an [ImuSample] came from; [wire] is its byte on the wire. */
enum class ImuKind(val wire: Int) {
    ACCEL(1),
    GYRO(2);

    companion object {
        /** The kind with this wire value, or null if there is none. */
        fun fromWire(wire: Int): ImuKind? = values().firstOrNull { it.wire == wire }
    }
}

/** One motion-sensor reading: [timestampNs] on the glasses' elapsed-realtime clock, then x, y and z. */
class ImuSample(val kind: ImuKind, val timestampNs: Long, val x: Float, val y: Float, val z: Float) {
    override fun equals(other: Any?) =
        other is ImuSample &&
            kind == other.kind &&
            timestampNs == other.timestampNs &&
            x.toBits() == other.x.toBits() &&
            y.toBits() == other.y.toBits() &&
            z.toBits() == other.z.toBits()

    override fun hashCode(): Int {
        var result = kind.hashCode()
        result = 31 * result + timestampNs.hashCode()
        result = 31 * result + x.toBits()
        result = 31 * result + y.toBits()
        result = 31 * result + z.toBits()
        return result
    }

    override fun toString() = "ImuSample($kind, t=$timestampNs, x=$x, y=$y, z=$z)"
}

/** What the glasses are doing about capture; [wire] is its byte on the wire. */
enum class CaptureState(val wire: Int) {
    IDLE(0),
    STARTING(1),
    CAPTURING(2),
    PAUSED(3),
    ERROR(4);

    companion object {
        /** The state with this wire value, or null if there is none. */
        fun fromWire(wire: Int): CaptureState? = values().firstOrNull { it.wire == wire }
    }
}

/** Where a model transfer or its viewer has got to on the glasses; [wire] is its byte on the wire. */
enum class ModelState(val wire: Int) {
    RECEIVING(1),
    RECEIVED(2),
    PLACING(3),
    PLACED(4),
    TRACKING_LOST(5),
    FAILED(6),
    CLOSED(7);

    companion object {
        /** The state with this wire value, or null if there is none. */
        fun fromWire(wire: Int): ModelState? = values().firstOrNull { it.wire == wire }
    }
}
