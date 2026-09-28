package com.example.streamcore

import java.io.BufferedOutputStream
import java.io.DataOutputStream
import java.io.OutputStream

/** Writes [StreamMessage]s in the wire format. Safe to call from more than one thread. */
class StreamWriter(output: OutputStream) {

    private val out = DataOutputStream(BufferedOutputStream(output))

    /**
     * Writes and flushes one message. Throws [IllegalArgumentException], before writing anything,
     * for a payload larger than the reader accepts.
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
