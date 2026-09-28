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

    internal companion object {
        const val TYPE_CONFIG = 1
        const val TYPE_CODEC_CONFIG = 2
        const val TYPE_FRAME = 3

        /** Protocol version (1 byte), then width, height and rotation (4 bytes each). */
        const val CONFIG_PAYLOAD_BYTES = 13

        /** Flags (1 byte) and presentation time (8 bytes) ahead of a frame's data. */
        const val FRAME_HEADER_BYTES = 9

        const val FLAG_KEYFRAME = 1

        val VALID_ROTATIONS = setOf(0, 90, 180, 270)
    }
}
