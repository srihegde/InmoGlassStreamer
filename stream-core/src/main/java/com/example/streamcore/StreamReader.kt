package com.example.streamcore

import java.io.BufferedInputStream
import java.io.DataInputStream
import java.io.EOFException
import java.io.InputStream
import java.net.ProtocolException
import java.nio.ByteBuffer
import java.nio.charset.CharacterCodingException
import java.nio.charset.CodingErrorAction
import kotlin.math.sqrt

/** Reads [StreamMessage]s in the wire format. Use it from a single reading thread. */
class StreamReader(input: InputStream) {

    private val input = DataInputStream(BufferedInputStream(input))

    /**
     * Returns the next message, or null when the stream ended cleanly between messages.
     * Messages of a type this reader doesn't know are skipped, so newer senders can add types.
     * Throws [ProtocolException] for malformed input, including a stream that ends partway
     * through a message and a [StreamMessage.Config] from a different protocol version.
     */
    fun read(): StreamMessage? {
        while (true) {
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

            when (type) {
                StreamMessage.TYPE_CONFIG -> return parseConfig(payload)
                StreamMessage.TYPE_CODEC_CONFIG -> return StreamMessage.CodecConfig(payload)
                StreamMessage.TYPE_FRAME -> return parseFrame(payload)
                StreamMessage.TYPE_CAMERA_INTRINSICS -> return parseIntrinsics(payload)
                StreamMessage.TYPE_CAMERA_POSE -> return parsePose(payload)
                StreamMessage.TYPE_SESSION_INFO -> return parseSessionInfo(payload)
                // Unknown type: its payload is already read and dropped, so go on to the next message.
                else -> Unit
            }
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

    private fun parseIntrinsics(payload: ByteArray): StreamMessage.CameraIntrinsics {
        if (payload.size != StreamMessage.INTRINSICS_PAYLOAD_BYTES) {
            throw ProtocolException(
                "CameraIntrinsics payload is ${payload.size} bytes, expected ${StreamMessage.INTRINSICS_PAYLOAD_BYTES}"
            )
        }
        val data = DataInputStream(payload.inputStream())
        val fx = data.readFinite("fx")
        val fy = data.readFinite("fy")
        val cx = data.readFinite("cx")
        val cy = data.readFinite("cy")
        val model = data.readUnsignedByte()
        val k1 = data.readFinite("k1")
        val k2 = data.readFinite("k2")
        val p1 = data.readFinite("p1")
        val p2 = data.readFinite("p2")
        val k3 = data.readFinite("k3")
        if (fx <= 0f || fy <= 0f) throw ProtocolException("Invalid focal length fx=$fx, fy=$fy")
        val distortion = when (model) {
            StreamMessage.DISTORTION_NONE -> null
            StreamMessage.DISTORTION_BROWN_CONRADY -> Distortion(k1, k2, p1, p2, k3)
            else -> throw ProtocolException("Unknown distortion model $model")
        }
        return StreamMessage.CameraIntrinsics(fx, fy, cx, cy, distortion)
    }

    private fun parsePose(payload: ByteArray): StreamMessage.CameraPose {
        if (payload.size != StreamMessage.POSE_PAYLOAD_BYTES) {
            throw ProtocolException(
                "CameraPose payload is ${payload.size} bytes, expected ${StreamMessage.POSE_PAYLOAD_BYTES}"
            )
        }
        val data = DataInputStream(payload.inputStream())
        val timestampUs = data.readLong()
        val px = data.readFinite("px")
        val py = data.readFinite("py")
        val pz = data.readFinite("pz")
        val qw = data.readFinite("qw")
        val qx = data.readFinite("qx")
        val qy = data.readFinite("qy")
        val qz = data.readFinite("qz")
        val trackingWire = data.readUnsignedByte()
        requireUnitLength("Quaternion", qw, qx, qy, qz)
        val tracking = Tracking.fromWire(trackingWire)
            ?: throw ProtocolException("Unknown tracking state $trackingWire")
        return StreamMessage.CameraPose(timestampUs, px, py, pz, qw, qx, qy, qz, tracking)
    }

    private fun parseSessionInfo(payload: ByteArray): StreamMessage.SessionInfo {
        val descriptionBytes = payload.size - StreamMessage.SESSION_INFO_HEADER_BYTES
        if (descriptionBytes < 0 || descriptionBytes > StreamMessage.MAX_DESCRIPTION_BYTES) {
            throw ProtocolException(
                "SessionInfo payload is ${payload.size} bytes, expected " +
                    "${StreamMessage.SESSION_INFO_HEADER_BYTES}..${StreamMessage.SESSION_INFO_HEADER_BYTES + StreamMessage.MAX_DESCRIPTION_BYTES}"
            )
        }
        val data = DataInputStream(payload.inputStream())
        val upX = data.readFinite("upX")
        val upY = data.readFinite("upY")
        val upZ = data.readFinite("upZ")
        requireUnitLength("Up vector", upX, upY, upZ)
        val description = try {
            Charsets.UTF_8.newDecoder()
                .onMalformedInput(CodingErrorAction.REPORT)
                .onUnmappableCharacter(CodingErrorAction.REPORT)
                .decode(ByteBuffer.wrap(payload, StreamMessage.SESSION_INFO_HEADER_BYTES, descriptionBytes))
                .toString()
        } catch (e: CharacterCodingException) {
            throw ProtocolException("SessionInfo description is not valid UTF-8")
        }
        return StreamMessage.SessionInfo(upX, upY, upZ, description)
    }

    private fun DataInputStream.readFinite(name: String): Float {
        val value = readFloat()
        if (!value.isFinite()) throw ProtocolException("$name is not a finite number")
        return value
    }

    private fun requireUnitLength(what: String, vararg components: Float) {
        val norm = sqrt(components.sumOf { it.toDouble() * it })
        if (norm < 1 - StreamMessage.NORM_TOLERANCE || norm > 1 + StreamMessage.NORM_TOLERANCE) {
            throw ProtocolException("$what has length $norm, expected 1 within ${StreamMessage.NORM_TOLERANCE}")
        }
    }
}
