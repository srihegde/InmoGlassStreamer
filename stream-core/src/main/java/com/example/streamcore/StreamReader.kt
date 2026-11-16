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
                StreamMessage.TYPE_DEVICE_INFO ->
                    return StreamMessage.DeviceInfo(parseJson("DeviceInfo", payload, StreamMessage.MAX_JSON_BYTES))
                StreamMessage.TYPE_IMU_BATCH -> return parseImuBatch(payload)
                StreamMessage.TYPE_FRAME_TIMING -> return parseFrameTiming(payload)
                StreamMessage.TYPE_GLASSES_STATS ->
                    return StreamMessage.GlassesStats(parseJson("GlassesStats", payload, StreamMessage.MAX_JSON_BYTES))
                StreamMessage.TYPE_CLOCK_PONG -> return parseClockPong(payload)
                StreamMessage.TYPE_CAPTURE_STATUS -> return parseCaptureStatus(payload)
                StreamMessage.TYPE_CALIBRATION_INFO ->
                    return StreamMessage.CalibrationInfo(
                        parseJson("CalibrationInfo", payload, StreamMessage.MAX_CALIBRATION_JSON_BYTES)
                    )
                StreamMessage.TYPE_START_CAPTURE -> return parseStartCapture(payload)
                StreamMessage.TYPE_PAUSE_CAPTURE -> return StreamMessage.PauseCapture(parseRunId("PauseCapture", payload))
                StreamMessage.TYPE_RESUME_CAPTURE -> return StreamMessage.ResumeCapture(parseRunId("ResumeCapture", payload))
                StreamMessage.TYPE_STOP_CAPTURE -> return StreamMessage.StopCapture(parseRunId("StopCapture", payload))
                StreamMessage.TYPE_CLOCK_PING -> return parseClockPing(payload)
                StreamMessage.TYPE_MODEL_HEADER -> return parseModelHeader(payload)
                StreamMessage.TYPE_MODEL_CHUNK -> return parseModelChunk(payload)
                StreamMessage.TYPE_MODEL_END -> return parseModelEnd(payload)
                StreamMessage.TYPE_CLOSE_VIEWER ->
                    return StreamMessage.CloseViewer(parseRunId("CloseViewer", payload, "transfer id"))
                StreamMessage.TYPE_MODEL_STATUS -> return parseModelStatus(payload)
                StreamMessage.TYPE_VIEWER_STATS -> return parseViewerStats(payload)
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
        val description = decodeUtf8(
            "SessionInfo description", payload, StreamMessage.SESSION_INFO_HEADER_BYTES, descriptionBytes,
        )
        return StreamMessage.SessionInfo(upX, upY, upZ, description)
    }

    /** The JSON text of a payload that is nothing else. It is checked as UTF-8 but not parsed. */
    private fun parseJson(name: String, payload: ByteArray, maxBytes: Int): String {
        if (payload.size > maxBytes) {
            throw ProtocolException("$name payload is ${payload.size} bytes, over the $maxBytes-byte limit")
        }
        return decodeUtf8("$name JSON", payload, 0, payload.size)
    }

    private fun parseImuBatch(payload: ByteArray): StreamMessage.ImuBatch {
        if (payload.size < StreamMessage.IMU_BATCH_HEADER_BYTES) {
            throw ProtocolException("ImuBatch payload is ${payload.size} bytes, shorter than its header")
        }
        val data = DataInputStream(payload.inputStream())
        val count = data.readUnsignedShort()
        if (count < 1 || count > StreamMessage.MAX_IMU_SAMPLES) {
            throw ProtocolException("ImuBatch has $count samples, expected 1..${StreamMessage.MAX_IMU_SAMPLES}")
        }
        val expected = StreamMessage.IMU_BATCH_HEADER_BYTES + count * StreamMessage.IMU_SAMPLE_BYTES
        if (payload.size != expected) {
            throw ProtocolException("ImuBatch payload is ${payload.size} bytes, expected $expected for $count samples")
        }
        val samples = List(count) {
            val kindWire = data.readUnsignedByte()
            val kind = ImuKind.fromWire(kindWire) ?: throw ProtocolException("Unknown IMU kind $kindWire")
            val timestampNs = data.readLong()
            ImuSample(kind, timestampNs, data.readFinite("x"), data.readFinite("y"), data.readFinite("z"))
        }
        return StreamMessage.ImuBatch(samples)
    }

    private fun parseFrameTiming(payload: ByteArray): StreamMessage.FrameTiming {
        if (payload.size != StreamMessage.FRAME_TIMING_PAYLOAD_BYTES) {
            throw ProtocolException(
                "FrameTiming payload is ${payload.size} bytes, expected ${StreamMessage.FRAME_TIMING_PAYLOAD_BYTES}"
            )
        }
        val data = DataInputStream(payload.inputStream())
        val ptsUs = data.readLong()
        val sensorNs = data.readLong()
        val arrivalNs = data.readLong()
        val encodeInNs = data.readLong()
        val encodeOutNs = data.readLong()
        val enqueueNs = data.readLong()
        val writeStartNs = data.readLong()
        val writeEndNs = data.readLong()
        // An unsigned size of 2^31 or more doesn't fit an Int.
        val sizeBytes = data.readInt()
        val flags = data.readUnsignedByte()
        if (sizeBytes < 0) throw ProtocolException("FrameTiming size is over ${Int.MAX_VALUE} bytes")
        return StreamMessage.FrameTiming(
            ptsUs, sensorNs, arrivalNs, encodeInNs, encodeOutNs, enqueueNs, writeStartNs, writeEndNs,
            sizeBytes, keyframe = flags and StreamMessage.FLAG_KEYFRAME != 0,
        )
    }

    private fun parseClockPong(payload: ByteArray): StreamMessage.ClockPong {
        if (payload.size != StreamMessage.CLOCK_PONG_PAYLOAD_BYTES) {
            throw ProtocolException(
                "ClockPong payload is ${payload.size} bytes, expected ${StreamMessage.CLOCK_PONG_PAYLOAD_BYTES}"
            )
        }
        val data = DataInputStream(payload.inputStream())
        return StreamMessage.ClockPong(data.readInt(), data.readLong(), data.readLong(), data.readLong())
    }

    private fun parseClockPing(payload: ByteArray): StreamMessage.ClockPing {
        if (payload.size != StreamMessage.CLOCK_PING_PAYLOAD_BYTES) {
            throw ProtocolException(
                "ClockPing payload is ${payload.size} bytes, expected ${StreamMessage.CLOCK_PING_PAYLOAD_BYTES}"
            )
        }
        val data = DataInputStream(payload.inputStream())
        return StreamMessage.ClockPing(data.readInt(), data.readLong())
    }

    private fun parseCaptureStatus(payload: ByteArray): StreamMessage.CaptureStatus {
        val data = DataInputStream(payload.inputStream())
        if (data.available() < 1) throw ProtocolException("CaptureStatus payload is empty")
        val stateWire = data.readUnsignedByte()
        val state = CaptureState.fromWire(stateWire) ?: throw ProtocolException("Unknown capture state $stateWire")
        val runId = data.readString("CaptureStatus run id", StreamMessage.MAX_RUN_ID_BYTES)
        val message = data.readString("CaptureStatus message", StreamMessage.MAX_STATUS_MESSAGE_BYTES)
        data.requireNoMoreBytes("CaptureStatus")
        return StreamMessage.CaptureStatus(state, runId, message)
    }

    private fun parseStartCapture(payload: ByteArray): StreamMessage.StartCapture {
        val data = DataInputStream(payload.inputStream())
        val runId = data.readString("StartCapture run id", StreamMessage.MAX_RUN_ID_BYTES)
        if (data.available() != StreamMessage.START_SETTINGS_BYTES) {
            throw ProtocolException(
                "StartCapture has ${data.available()} bytes of settings, expected ${StreamMessage.START_SETTINGS_BYTES}"
            )
        }
        val width = data.readUnsignedShort()
        val height = data.readUnsignedShort()
        val fps = data.readUnsignedByte()
        // The two 32-bit values are read as signed, so one of 2^31 or more is rejected with the zeros.
        val bitrateBps = data.readInt()
        val keyframeIntervalMs = data.readInt()
        val imuRateHz = data.readUnsignedShort()
        if (width <= 0 || height <= 0) throw ProtocolException("Invalid capture size ${width}x$height")
        if (fps <= 0) throw ProtocolException("Invalid frame rate $fps")
        if (bitrateBps <= 0) throw ProtocolException("Invalid bitrate $bitrateBps")
        if (keyframeIntervalMs <= 0) throw ProtocolException("Invalid keyframe interval $keyframeIntervalMs")
        if (imuRateHz <= 0) throw ProtocolException("Invalid IMU rate $imuRateHz")
        return StreamMessage.StartCapture(
            runId, StreamSettings(width, height, fps, bitrateBps, keyframeIntervalMs, imuRateHz),
        )
    }

    private fun parseModelHeader(payload: ByteArray): StreamMessage.ModelHeader {
        val data = DataInputStream(payload.inputStream())
        val transferId = data.readString("ModelHeader transfer id", StreamMessage.MAX_RUN_ID_BYTES)
        data.requireAtLeast("ModelHeader", StreamMessage.MODEL_HEADER_FIXED_BYTES)
        val pointCount = data.readInt()
        val payloadBytes = data.readInt()
        val boxMin = data.readFiniteVector("boxMin")
        val boxMax = data.readFiniteVector("boxMax")
        val up = data.readFiniteVector("up")
        val front = data.readFiniteVector("front")
        val encoding = data.readUnsignedByte()
        val sourceName = data.readString("ModelHeader source name", StreamMessage.MAX_DESCRIPTION_BYTES)
        data.requireNoMoreBytes("ModelHeader")
        if (pointCount < 1 || pointCount > StreamMessage.MAX_MODEL_POINTS) {
            throw ProtocolException("ModelHeader has $pointCount points, expected 1..${StreamMessage.MAX_MODEL_POINTS}")
        }
        if (payloadBytes <= 0) throw ProtocolException("ModelHeader payload size $payloadBytes is not positive")
        if (encoding != StreamProtocol.MODEL_ENCODING_QUANTIZED) throw ProtocolException("Unknown model encoding $encoding")
        if ((0..2).any { boxMin[it] > boxMax[it] }) throw ProtocolException("ModelHeader box min is above its max")
        requireUnitLength("Up vector", up[0], up[1], up[2])
        requireUnitLength("Front vector", front[0], front[1], front[2])
        return StreamMessage.ModelHeader(
            transferId, pointCount, payloadBytes, boxMin, boxMax, up, front, encoding, sourceName,
        )
    }

    private fun parseModelChunk(payload: ByteArray): StreamMessage.ModelChunk {
        val data = DataInputStream(payload.inputStream())
        val transferId = data.readString("ModelChunk transfer id", StreamMessage.MAX_RUN_ID_BYTES)
        data.requireAtLeast("ModelChunk", StreamMessage.MODEL_CHUNK_HEADER_BYTES)
        val offset = data.readInt()
        if (offset < 0) throw ProtocolException("ModelChunk offset is over ${Int.MAX_VALUE}")
        val size = data.available()
        if (size > StreamMessage.MAX_MODEL_CHUNK_BYTES) {
            throw ProtocolException("ModelChunk carries $size bytes, over the ${StreamMessage.MAX_MODEL_CHUNK_BYTES}-byte limit")
        }
        val bytes = ByteArray(size)
        data.readFully(bytes)
        return StreamMessage.ModelChunk(transferId, offset, bytes)
    }

    private fun parseModelEnd(payload: ByteArray): StreamMessage.ModelEnd {
        val data = DataInputStream(payload.inputStream())
        val transferId = data.readString("ModelEnd transfer id", StreamMessage.MAX_RUN_ID_BYTES)
        if (data.available() != StreamMessage.MODEL_END_CRC_BYTES) {
            throw ProtocolException(
                "ModelEnd has ${data.available()} bytes after its transfer id, expected ${StreamMessage.MODEL_END_CRC_BYTES}"
            )
        }
        return StreamMessage.ModelEnd(transferId, data.readInt().toLong() and StreamMessage.MAX_U32)
    }

    private fun parseModelStatus(payload: ByteArray): StreamMessage.ModelStatus {
        val data = DataInputStream(payload.inputStream())
        if (data.available() < 1) throw ProtocolException("ModelStatus payload is empty")
        val stateWire = data.readUnsignedByte()
        val state = ModelState.fromWire(stateWire) ?: throw ProtocolException("Unknown model state $stateWire")
        val transferId = data.readString("ModelStatus transfer id", StreamMessage.MAX_RUN_ID_BYTES)
        data.requireAtLeast("ModelStatus", StreamMessage.MODEL_STATUS_FIXED_BYTES)
        val bytes = data.readInt()
        val glassesNs = data.readLong()
        val reason = data.readString("ModelStatus reason", StreamMessage.MAX_STATUS_MESSAGE_BYTES)
        data.requireNoMoreBytes("ModelStatus")
        if (bytes < 0) throw ProtocolException("ModelStatus byte count is over ${Int.MAX_VALUE}")
        return StreamMessage.ModelStatus(transferId, state, bytes, glassesNs, reason)
    }

    private fun parseViewerStats(payload: ByteArray): StreamMessage.ViewerStats {
        val data = DataInputStream(payload.inputStream())
        val transferId = data.readString("ViewerStats transfer id", StreamMessage.MAX_RUN_ID_BYTES)
        if (data.available() != StreamMessage.VIEWER_STATS_FIXED_BYTES) {
            throw ProtocolException(
                "ViewerStats has ${data.available()} bytes after its transfer id, expected ${StreamMessage.VIEWER_STATS_FIXED_BYTES}"
            )
        }
        val glassesNs = data.readLong()
        val renderFps = data.readFinite("renderFps")
        val pointsDrawn = data.readInt()
        if (renderFps < 0f) throw ProtocolException("ViewerStats render rate $renderFps is negative")
        if (pointsDrawn < 0) throw ProtocolException("ViewerStats points drawn is over ${Int.MAX_VALUE}")
        return StreamMessage.ViewerStats(transferId, glassesNs, renderFps, pointsDrawn)
    }

    /** The run id a pause, resume or stop names: the whole payload is the one string. */
    private fun parseRunId(name: String, payload: ByteArray, what: String = "run id"): String {
        val data = DataInputStream(payload.inputStream())
        val runId = data.readString("$name $what", StreamMessage.MAX_RUN_ID_BYTES)
        data.requireNoMoreBytes(name)
        return runId
    }

    /** A string of up to [maxBytes] UTF-8 bytes behind a 2-byte length. */
    private fun DataInputStream.readString(what: String, maxBytes: Int): String {
        if (available() < 2) throw ProtocolException("$what is missing its length")
        val length = readUnsignedShort()
        if (length > maxBytes) throw ProtocolException("$what is $length bytes, over the $maxBytes-byte limit")
        if (available() < length) throw ProtocolException("$what is cut short: $length bytes expected")
        val bytes = ByteArray(length)
        readFully(bytes)
        return decodeUtf8(what, bytes, 0, length)
    }

    private fun DataInputStream.requireAtLeast(name: String, bytes: Int) {
        if (available() < bytes) throw ProtocolException("$name payload is cut short: $bytes more bytes expected")
    }

    /** Three finite floats, as a vector. */
    private fun DataInputStream.readFiniteVector(name: String): FloatArray =
        floatArrayOf(readFinite("$name x"), readFinite("$name y"), readFinite("$name z"))

    private fun DataInputStream.requireNoMoreBytes(name: String) {
        if (available() != 0) throw ProtocolException("$name payload has ${available()} bytes after its last field")
    }

    private fun decodeUtf8(what: String, bytes: ByteArray, offset: Int, length: Int): String =
        try {
            Charsets.UTF_8.newDecoder()
                .onMalformedInput(CodingErrorAction.REPORT)
                .onUnmappableCharacter(CodingErrorAction.REPORT)
                .decode(ByteBuffer.wrap(bytes, offset, length))
                .toString()
        } catch (e: CharacterCodingException) {
            throw ProtocolException("$what is not valid UTF-8")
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
