package com.example.streamcore

import java.io.BufferedOutputStream
import java.io.DataOutputStream
import java.io.OutputStream

/** Writes [StreamMessage]s in the wire format. Safe to call from more than one thread. */
class StreamWriter(output: OutputStream) {

    private val out = DataOutputStream(BufferedOutputStream(output))

    /**
     * Writes and flushes one message. Throws [IllegalArgumentException], before writing anything,
     * for a payload larger than the reader accepts and for a [StreamMessage.SessionInfo] whose
     * description is over [StreamMessage.MAX_DESCRIPTION_BYTES] bytes of UTF-8.
     */
    @Synchronized
    fun write(message: StreamMessage) {
        when (message) {
            is StreamMessage.Config -> {
                writeHeader(StreamMessage.TYPE_CONFIG, StreamMessage.CONFIG_PAYLOAD_BYTES)
                out.writeByte(StreamProtocol.VERSION)
                out.writeInt(message.width)
                out.writeInt(message.height)
                out.writeInt(message.rotationDegrees)
            }
            is StreamMessage.CodecConfig -> {
                writeHeader(StreamMessage.TYPE_CODEC_CONFIG, message.data.size)
                out.write(message.data)
            }
            is StreamMessage.Frame -> {
                writeHeader(StreamMessage.TYPE_FRAME, StreamMessage.FRAME_HEADER_BYTES + message.data.size)
                out.writeByte(if (message.isKeyframe) StreamMessage.FLAG_KEYFRAME else 0)
                out.writeLong(message.presentationTimeUs)
                out.write(message.data)
            }
            is StreamMessage.CameraIntrinsics -> {
                writeHeader(StreamMessage.TYPE_CAMERA_INTRINSICS, StreamMessage.INTRINSICS_PAYLOAD_BYTES)
                out.writeFloat(message.fx)
                out.writeFloat(message.fy)
                out.writeFloat(message.cx)
                out.writeFloat(message.cy)
                val distortion = message.distortion
                out.writeByte(
                    if (distortion == null) StreamMessage.DISTORTION_NONE else StreamMessage.DISTORTION_BROWN_CONRADY
                )
                out.writeFloat(distortion?.k1 ?: 0f)
                out.writeFloat(distortion?.k2 ?: 0f)
                out.writeFloat(distortion?.p1 ?: 0f)
                out.writeFloat(distortion?.p2 ?: 0f)
                out.writeFloat(distortion?.k3 ?: 0f)
            }
            is StreamMessage.CameraPose -> {
                writeHeader(StreamMessage.TYPE_CAMERA_POSE, StreamMessage.POSE_PAYLOAD_BYTES)
                out.writeLong(message.timestampUs)
                out.writeFloat(message.px)
                out.writeFloat(message.py)
                out.writeFloat(message.pz)
                out.writeFloat(message.qw)
                out.writeFloat(message.qx)
                out.writeFloat(message.qy)
                out.writeFloat(message.qz)
                out.writeByte(message.tracking.wire)
            }
            is StreamMessage.SessionInfo -> {
                val description = message.description.toByteArray(Charsets.UTF_8)
                require(description.size <= StreamMessage.MAX_DESCRIPTION_BYTES) {
                    "Description of ${description.size} bytes exceeds the ${StreamMessage.MAX_DESCRIPTION_BYTES}-byte limit"
                }
                writeHeader(StreamMessage.TYPE_SESSION_INFO, StreamMessage.SESSION_INFO_HEADER_BYTES + description.size)
                out.writeFloat(message.upX)
                out.writeFloat(message.upY)
                out.writeFloat(message.upZ)
                out.write(description)
            }
        }
        out.flush()
    }

    private fun writeHeader(type: Int, payloadBytes: Int) {
        require(payloadBytes <= StreamProtocol.MAX_PAYLOAD_BYTES) {
            "Payload of $payloadBytes bytes exceeds the ${StreamProtocol.MAX_PAYLOAD_BYTES}-byte limit"
        }
        out.writeByte(type)
        out.writeInt(payloadBytes)
    }
}
