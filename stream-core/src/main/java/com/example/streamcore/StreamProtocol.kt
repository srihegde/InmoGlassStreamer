package com.example.streamcore

import java.util.UUID

/** Everything the glasses and the phone must agree on to talk to each other. */
object StreamProtocol {

    /** Bluetooth service the phone advertises and the glasses connect to. */
    val SERVICE_UUID: UUID = UUID.fromString("d372c79d-06e6-40c9-b8d1-64fe70e6e4d8")
    const val SERVICE_NAME = "InmoGlassStreamer"

    /** Bumped whenever the wire format changes, so mismatched app builds refuse each other. */
    const val VERSION = 1

    /** Largest payload either side sends or accepts. */
    const val MAX_PAYLOAD_BYTES = 1 shl 20

    /** Most samples one [StreamMessage.ImuBatch] may carry. */
    const val MAX_IMU_SAMPLES = 512

    /** Longest [StreamMessage.CaptureStatus] message, in UTF-8 bytes. */
    const val MAX_STATUS_MESSAGE_BYTES = 256

    /** Most bytes of model data one [StreamMessage.ModelChunk] may carry. */
    const val MODEL_CHUNK_BYTES = 16384

    /** Chunks the phone keeps in flight before it waits for the glasses to acknowledge some. */
    const val MODEL_WINDOW_CHUNKS = 8

    /** Most points one [StreamMessage.ModelHeader] may announce. */
    const val MAX_MODEL_POINTS = 200_000

    /** The model payload layout: 16-bit positions inside the bounding box, then 8-bit RGB. */
    const val MODEL_ENCODING_QUANTIZED = 1

    // Encoder settings, sized for Bluetooth Classic's roughly 1-2 Mbps. Tune them here only.
    const val TARGET_WIDTH = 320
    const val TARGET_HEIGHT = 240
    const val FRAME_RATE = 30
    const val BIT_RATE = 400_000
    const val KEYFRAME_INTERVAL_SECONDS = 1

    /** Frames the glasses may queue before dropping the backlog to stay close to live. */
    const val MAX_QUEUED_FRAMES = 5
}
