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

    internal companion object {
        const val TYPE_CONFIG = 1
        const val TYPE_CODEC_CONFIG = 2
        const val TYPE_FRAME = 3
        const val TYPE_CAMERA_INTRINSICS = 4
        const val TYPE_CAMERA_POSE = 5
        const val TYPE_SESSION_INFO = 6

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
