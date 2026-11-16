package com.example.streamcore

import java.io.BufferedOutputStream
import java.io.DataOutputStream
import java.io.OutputStream

/**
 * Writes [StreamMessage]s in the wire format, through a buffer of [bufferBytes] (a caller that batches
 * messages sizes it for a batch instead of adding a buffer of its own). Safe to call from more than one
 * thread.
 */
class StreamWriter(output: OutputStream, bufferBytes: Int = DEFAULT_BUFFER_BYTES) {

    private val out = DataOutputStream(BufferedOutputStream(output, bufferBytes))

    /**
     * Writes one message and, unless [flush] is false, flushes it to the stream. Unflushed messages
     * wait in the writer's buffer (bigger ones may still reach the stream) until a later flush, so a
     * caller can send several in one go. Throws [IllegalArgumentException], before writing anything,
     * for a payload larger than the reader accepts, for a [StreamMessage.SessionInfo] whose
     * description is over [StreamMessage.MAX_DESCRIPTION_BYTES] bytes of UTF-8, and for the other
     * messages with a field the reader would reject for its size or range: a string or JSON text over
     * its limit, an [StreamMessage.ImuBatch] of no samples or too many, a negative frame size,
     * [StreamSettings] that are not positive or don't fit their wire fields, or a model message the
     * reader would reject (a [StreamMessage.ModelChunk] over [StreamProtocol.MODEL_CHUNK_BYTES], a
     * [StreamMessage.ModelHeader] with too many points or a vector that isn't finite or unit length).
     */
    @Synchronized
    fun write(message: StreamMessage, flush: Boolean = true) {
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
            is StreamMessage.DeviceInfo -> {
                val json = utf8Limited("DeviceInfo JSON", message.json, StreamMessage.MAX_JSON_BYTES)
                writeHeader(StreamMessage.TYPE_DEVICE_INFO, json.size)
                out.write(json)
            }
            is StreamMessage.ImuBatch -> {
                val count = message.samples.size
                require(count in 1..StreamMessage.MAX_IMU_SAMPLES) {
                    "ImuBatch of $count samples is outside 1..${StreamMessage.MAX_IMU_SAMPLES}"
                }
                writeHeader(
                    StreamMessage.TYPE_IMU_BATCH,
                    StreamMessage.IMU_BATCH_HEADER_BYTES + count * StreamMessage.IMU_SAMPLE_BYTES,
                )
                out.writeShort(count)
                for (sample in message.samples) {
                    out.writeByte(sample.kind.wire)
                    out.writeLong(sample.timestampNs)
                    out.writeFloat(sample.x)
                    out.writeFloat(sample.y)
                    out.writeFloat(sample.z)
                }
            }
            is StreamMessage.FrameTiming -> {
                require(message.sizeBytes >= 0) { "Frame size ${message.sizeBytes} is negative" }
                writeHeader(StreamMessage.TYPE_FRAME_TIMING, StreamMessage.FRAME_TIMING_PAYLOAD_BYTES)
                out.writeLong(message.ptsUs)
                out.writeLong(message.sensorNs)
                out.writeLong(message.arrivalNs)
                out.writeLong(message.encodeInNs)
                out.writeLong(message.encodeOutNs)
                out.writeLong(message.enqueueNs)
                out.writeLong(message.writeStartNs)
                out.writeLong(message.writeEndNs)
                out.writeInt(message.sizeBytes)
                out.writeByte(if (message.keyframe) StreamMessage.FLAG_KEYFRAME else 0)
            }
            is StreamMessage.GlassesStats -> {
                val json = utf8Limited("GlassesStats JSON", message.json, StreamMessage.MAX_JSON_BYTES)
                writeHeader(StreamMessage.TYPE_GLASSES_STATS, json.size)
                out.write(json)
            }
            is StreamMessage.ClockPong -> {
                writeHeader(StreamMessage.TYPE_CLOCK_PONG, StreamMessage.CLOCK_PONG_PAYLOAD_BYTES)
                out.writeInt(message.pingId)
                out.writeLong(message.phoneSendNs)
                out.writeLong(message.glassesRecvNs)
                out.writeLong(message.glassesSendNs)
            }
            is StreamMessage.CaptureStatus -> {
                val runId = utf8Limited("Run id", message.runId, StreamMessage.MAX_RUN_ID_BYTES)
                val text = utf8Limited("Status message", message.message, StreamMessage.MAX_STATUS_MESSAGE_BYTES)
                writeHeader(StreamMessage.TYPE_CAPTURE_STATUS, 1 + 2 + runId.size + 2 + text.size)
                out.writeByte(message.state.wire)
                writeString(runId)
                writeString(text)
            }
            is StreamMessage.CalibrationInfo -> {
                val json = utf8Limited("CalibrationInfo JSON", message.json, StreamMessage.MAX_CALIBRATION_JSON_BYTES)
                writeHeader(StreamMessage.TYPE_CALIBRATION_INFO, json.size)
                out.write(json)
            }
            is StreamMessage.StartCapture -> {
                val runId = utf8Limited("Run id", message.runId, StreamMessage.MAX_RUN_ID_BYTES)
                val settings = message.settings
                require(settings.width in 1..StreamMessage.MAX_U16 && settings.height in 1..StreamMessage.MAX_U16) {
                    "Capture size ${settings.width}x${settings.height} is outside 1..${StreamMessage.MAX_U16}"
                }
                require(settings.fps in 1..StreamMessage.MAX_U8) {
                    "Frame rate ${settings.fps} is outside 1..${StreamMessage.MAX_U8}"
                }
                require(settings.bitrateBps > 0) { "Bitrate ${settings.bitrateBps} is not positive" }
                require(settings.keyframeIntervalMs > 0) {
                    "Keyframe interval ${settings.keyframeIntervalMs} is not positive"
                }
                require(settings.imuRateHz in 1..StreamMessage.MAX_U16) {
                    "IMU rate ${settings.imuRateHz} is outside 1..${StreamMessage.MAX_U16}"
                }
                writeHeader(StreamMessage.TYPE_START_CAPTURE, 2 + runId.size + StreamMessage.START_SETTINGS_BYTES)
                writeString(runId)
                out.writeShort(settings.width)
                out.writeShort(settings.height)
                out.writeByte(settings.fps)
                out.writeInt(settings.bitrateBps)
                out.writeInt(settings.keyframeIntervalMs)
                out.writeShort(settings.imuRateHz)
            }
            is StreamMessage.PauseCapture -> writeRunIdMessage(StreamMessage.TYPE_PAUSE_CAPTURE, message.runId)
            is StreamMessage.ResumeCapture -> writeRunIdMessage(StreamMessage.TYPE_RESUME_CAPTURE, message.runId)
            is StreamMessage.StopCapture -> writeRunIdMessage(StreamMessage.TYPE_STOP_CAPTURE, message.runId)
            is StreamMessage.ClockPing -> {
                writeHeader(StreamMessage.TYPE_CLOCK_PING, StreamMessage.CLOCK_PING_PAYLOAD_BYTES)
                out.writeInt(message.pingId)
                out.writeLong(message.phoneSendNs)
            }
            is StreamMessage.ModelHeader -> {
                val id = utf8Limited("Transfer id", message.transferId, StreamMessage.MAX_RUN_ID_BYTES)
                val name = utf8Limited("Source name", message.sourceName, StreamMessage.MAX_DESCRIPTION_BYTES)
                require(message.pointCount in 1..StreamMessage.MAX_MODEL_POINTS) {
                    "Point count ${message.pointCount} is outside 1..${StreamMessage.MAX_MODEL_POINTS}"
                }
                require(message.payloadBytes > 0) { "Payload size ${message.payloadBytes} is not positive" }
                require(message.encoding == StreamProtocol.MODEL_ENCODING_QUANTIZED) {
                    "Unknown model encoding ${message.encoding}"
                }
                val vectors = listOf(message.boxMin, message.boxMax, message.up, message.front)
                require(vectors.all { v -> v.all { it.isFinite() } }) { "Model header holds a non-finite number" }
                require((0..2).all { message.boxMin[it] <= message.boxMax[it] }) { "Bounding box min is above its max" }
                require(StreamMessage.isUnitLength(*message.up)) { "Up vector is not unit length" }
                require(StreamMessage.isUnitLength(*message.front)) { "Front vector is not unit length" }
                writeHeader(
                    StreamMessage.TYPE_MODEL_HEADER,
                    2 + id.size + StreamMessage.MODEL_HEADER_FIXED_BYTES + 2 + name.size,
                )
                writeString(id)
                out.writeInt(message.pointCount)
                out.writeInt(message.payloadBytes)
                vectors.forEach { v -> v.forEach(out::writeFloat) }
                out.writeByte(message.encoding)
                writeString(name)
            }
            is StreamMessage.ModelChunk -> {
                val id = utf8Limited("Transfer id", message.transferId, StreamMessage.MAX_RUN_ID_BYTES)
                require(message.offset >= 0) { "Chunk offset ${message.offset} is negative" }
                require(message.data.size <= StreamMessage.MAX_MODEL_CHUNK_BYTES) {
                    "Chunk of ${message.data.size} bytes exceeds the ${StreamMessage.MAX_MODEL_CHUNK_BYTES}-byte limit"
                }
                writeHeader(
                    StreamMessage.TYPE_MODEL_CHUNK,
                    2 + id.size + StreamMessage.MODEL_CHUNK_HEADER_BYTES + message.data.size,
                )
                writeString(id)
                out.writeInt(message.offset)
                out.write(message.data)
            }
            is StreamMessage.ModelEnd -> {
                val id = utf8Limited("Transfer id", message.transferId, StreamMessage.MAX_RUN_ID_BYTES)
                require(message.crc32 in 0..StreamMessage.MAX_U32) { "CRC-32 ${message.crc32} is not an unsigned 32-bit value" }
                writeHeader(StreamMessage.TYPE_MODEL_END, 2 + id.size + StreamMessage.MODEL_END_CRC_BYTES)
                writeString(id)
                out.writeInt(message.crc32.toInt())
            }
            is StreamMessage.CloseViewer -> writeRunIdMessage(StreamMessage.TYPE_CLOSE_VIEWER, message.transferId)
            is StreamMessage.ModelStatus -> {
                val id = utf8Limited("Transfer id", message.transferId, StreamMessage.MAX_RUN_ID_BYTES)
                val reason = utf8Limited("Status reason", message.reason, StreamMessage.MAX_STATUS_MESSAGE_BYTES)
                require(message.bytes >= 0) { "Byte count ${message.bytes} is negative" }
                writeHeader(
                    StreamMessage.TYPE_MODEL_STATUS,
                    1 + 2 + id.size + StreamMessage.MODEL_STATUS_FIXED_BYTES + 2 + reason.size,
                )
                out.writeByte(message.state.wire)
                writeString(id)
                out.writeInt(message.bytes)
                out.writeLong(message.glassesNs)
                writeString(reason)
            }
            is StreamMessage.ViewerStats -> {
                val id = utf8Limited("Transfer id", message.transferId, StreamMessage.MAX_RUN_ID_BYTES)
                require(message.renderFps.isFinite() && message.renderFps >= 0f) {
                    "Render rate ${message.renderFps} is not a finite, non-negative number"
                }
                require(message.pointsDrawn >= 0) { "Points drawn ${message.pointsDrawn} is negative" }
                writeHeader(StreamMessage.TYPE_VIEWER_STATS, 2 + id.size + StreamMessage.VIEWER_STATS_FIXED_BYTES)
                writeString(id)
                out.writeLong(message.glassesNs)
                out.writeFloat(message.renderFps)
                out.writeInt(message.pointsDrawn)
            }
        }
        if (flush) out.flush()
    }

    /** Pushes every message written so far out to the stream. */
    @Synchronized
    fun flush() {
        out.flush()
    }

    private fun writeRunIdMessage(type: Int, runId: String) {
        val bytes = utf8Limited("Run id", runId, StreamMessage.MAX_RUN_ID_BYTES)
        writeHeader(type, 2 + bytes.size)
        writeString(bytes)
    }

    /** The text as UTF-8, refusing more than [maxBytes] of it. */
    private fun utf8Limited(what: String, text: String, maxBytes: Int): ByteArray {
        val bytes = text.toByteArray(Charsets.UTF_8)
        require(bytes.size <= maxBytes) { "$what of ${bytes.size} bytes exceeds the $maxBytes-byte limit" }
        return bytes
    }

    /** A 2-byte length, then the bytes. The caller has checked they fit. */
    private fun writeString(bytes: ByteArray) {
        out.writeShort(bytes.size)
        out.write(bytes)
    }

    private fun writeHeader(type: Int, payloadBytes: Int) {
        require(payloadBytes <= StreamProtocol.MAX_PAYLOAD_BYTES) {
            "Payload of $payloadBytes bytes exceeds the ${StreamProtocol.MAX_PAYLOAD_BYTES}-byte limit"
        }
        out.writeByte(type)
        out.writeInt(payloadBytes)
    }

    companion object {
        /** BufferedOutputStream's own default. */
        const val DEFAULT_BUFFER_BYTES = 8192
    }
}
