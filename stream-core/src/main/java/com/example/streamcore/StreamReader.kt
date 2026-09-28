package com.example.streamcore

import java.io.BufferedInputStream
import java.io.DataInputStream
import java.io.EOFException
import java.io.InputStream
import java.net.ProtocolException

/** Reads [StreamMessage]s in the wire format. Use it from a single reading thread. */
class StreamReader(input: InputStream) {

    private val input = DataInputStream(BufferedInputStream(input))

    /**
     * Returns the next message, or null when the stream ended cleanly between messages.
     * Throws [ProtocolException] for malformed input, including a stream that ends partway
     * through a message and a [StreamMessage.Config] from a different protocol version.
     */
    fun read(): StreamMessage? {
        val type = input.read()
        if (type == -1) return null

        val length = try {
            input.readInt()
        } catch (e: EOFException) {
            throw ProtocolException("Stream ended inside a message header")
        }
        if (length < 0 || length > StreamProtocol.MAX_PAYLOAD_BYTES) {
            throw ProtocolException("Payload length $length is outside 0..${StreamProtocol.MAX_PAYLOAD_BYTES}")
        }

        val payload = ByteArray(length)
        try {
            input.readFully(payload)
        } catch (e: EOFException) {
            throw ProtocolException("Stream ended inside a $length-byte payload")
        }

        return when (type) {
            StreamMessage.TYPE_CONFIG -> parseConfig(payload)
            StreamMessage.TYPE_CODEC_CONFIG -> StreamMessage.CodecConfig(payload)
            StreamMessage.TYPE_FRAME -> parseFrame(payload)
            else -> throw ProtocolException("Unknown message type $type")
        }
    }

    private fun parseConfig(payload: ByteArray): StreamMessage.Config {
        if (payload.size != StreamMessage.CONFIG_PAYLOAD_BYTES) {
            throw ProtocolException(
                "Config payload is ${payload.size} bytes, expected ${StreamMessage.CONFIG_PAYLOAD_BYTES}"
            )
        }
        val data = DataInputStream(payload.inputStream())
        val version = data.readUnsignedByte()
        if (version != StreamProtocol.VERSION) {
            throw ProtocolException(
                "Sender uses protocol version $version but this app uses version ${StreamProtocol.VERSION}"
            )
        }
        val width = data.readInt()
        val height = data.readInt()
        val rotation = data.readInt()
        if (width <= 0 || height <= 0) throw ProtocolException("Invalid video size ${width}x$height")
        if (rotation !in StreamMessage.VALID_ROTATIONS) throw ProtocolException("Invalid rotation $rotation")
        return StreamMessage.Config(width, height, rotation)
    }

    private fun parseFrame(payload: ByteArray): StreamMessage.Frame {
        if (payload.size < StreamMessage.FRAME_HEADER_BYTES) {
            throw ProtocolException("Frame payload is ${payload.size} bytes, shorter than its header")
        }
        val data = DataInputStream(payload.inputStream())
        val flags = data.readUnsignedByte()
        val presentationTimeUs = data.readLong()
        return StreamMessage.Frame(
            isKeyframe = flags and StreamMessage.FLAG_KEYFRAME != 0,
            presentationTimeUs = presentationTimeUs,
            data = payload.copyOfRange(StreamMessage.FRAME_HEADER_BYTES, payload.size),
        )
    }
}
