package com.example.streamcore

/**
 * How the glasses capture and encode, as the phone asks for them in [StreamMessage.StartCapture].
 * On the wire, width, height and [imuRateHz] are 16 bits and [fps] is 8 bits; the rest are 32 bits.
 */
data class StreamSettings(
    val width: Int = 640,
    val height: Int = 480,
    val fps: Int = 30,
    val bitrateBps: Int = 1_000_000,
    val keyframeIntervalMs: Int = 1000,
    val imuRateHz: Int = 400,
)
