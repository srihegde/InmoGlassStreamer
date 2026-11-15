package com.example.streamcore

import android.media.MediaCodec
import android.media.MediaCodecInfo
import android.media.MediaFormat
import android.os.Bundle
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import java.nio.Buffer
import java.util.concurrent.atomic.AtomicBoolean

/**
 * H.264 encoder for raw YUV frames: [I420Frame]s handed to [encode] come out through [Listener] as
 * encoded frames. [settings] set the frame rate, bitrate and keyframe interval; the picture's size
 * is [width] and [height], so the size in [settings] is not used here.
 */
class H264Encoder(
    val width: Int,
    val height: Int,
    private val listener: Listener,
    private val settings: StreamSettings = DEFAULT_SETTINGS,
) {

    init {
        require(width > 0 && height > 0 && width % 2 == 0 && height % 2 == 0) {
            "Encoder size must be positive and even, was ${width}x$height"
        }
    }

    interface Listener {
        /** SPS and PPS, delivered before the first frame. */
        fun onCodecConfig(data: ByteArray)

        fun onFrame(isKeyframe: Boolean, presentationTimeUs: Long, data: ByteArray)

        fun onError(error: Exception)

        /** A frame has just entered the codec, on the encoder thread. For timing; optional. */
        fun onFrameQueued(presentationTimeUs: Long) = Unit
    }

    private class WaitingFrame(val frame: I420Frame, val presentationTimeUs: Long)

    /**
     * How frames are written into the codec's input buffers. The contiguous layouts are preferred:
     * writing through an input image did not reliably reach the encoder on the Android 9 emulator.
     */
    // The planar formats are deprecated in favour of the flexible (image) format, deliberately used
    // here anyway because the flexible path is the one that proved unreliable.
    @Suppress("DEPRECATION")
    private enum class BufferLayout(val colorFormat: Int) {
        PLANAR(MediaCodecInfo.CodecCapabilities.COLOR_FormatYUV420Planar),
        SEMI_PLANAR(MediaCodecInfo.CodecCapabilities.COLOR_FormatYUV420SemiPlanar),
        IMAGE(MediaCodecInfo.CodecCapabilities.COLOR_FormatYUV420Flexible),
    }

    private val thread = HandlerThread("h264-encoder").apply { start() }
    private val handler = Handler(thread.looper)
    private val codec = MediaCodec.createEncoderByType(MediaFormat.MIMETYPE_VIDEO_AVC)
    private val released = AtomicBoolean(false)
    private var bufferLayout = BufferLayout.IMAGE

    // Touched on the encoder thread alone.
    private val freeInputBuffers = ArrayDeque<Int>()
    private var waitingFrame: WaitingFrame? = null

    init {
        try {
            codec.setCallback(Callback(), handler)
            configure()
            codec.start()
            Log.i(TAG, "Encoding ${width}x$height (${bufferLayout.name.lowercase()} layout) with ${codec.name}")
        } catch (e: Exception) {
            codec.release()
            thread.quitSafely()
            throw e
        }
    }

    /**
     * Submits one frame. If the encoder has no free input buffer yet, the frame waits there,
     * replacing any frame already waiting, so a slow encoder never builds a backlog.
     */
    fun encode(frame: I420Frame, presentationTimeUs: Long) {
        require(frame.width == width && frame.height == height) {
            "Frame is ${frame.width}x${frame.height} but the encoder is ${width}x$height"
        }
        handler.post {
            if (released.get()) return@post
            waitingFrame = WaitingFrame(frame, presentationTimeUs)
            submitWaitingFrame()
        }
    }

    /** Asks for the next frame to be a keyframe, so a receiver can resume decoding from it. */
    fun requestKeyframe() {
        if (released.get()) return
        try {
            codec.setParameters(Bundle().apply { putInt(MediaCodec.PARAMETER_KEY_REQUEST_SYNC_FRAME, 0) })
        } catch (e: IllegalStateException) {
            Log.w(TAG, "Keyframe request ignored: the encoder is not running", e)
        }
    }

    fun release() {
        if (!released.compareAndSet(false, true)) return
        try {
            codec.stop()
        } catch (e: IllegalStateException) {
            Log.d(TAG, "Encoder was already stopped", e)
        }
        codec.release()
        thread.quitSafely()
    }

    /**
     * Requests the Baseline profile where the encoder offers it, since it never makes a frame wait
     * for a later one. Some encoders reject an explicit profile, so fall back to their default.
     */
    private fun configure() {
        try {
            codec.configure(createFormat(withBaselineProfile = true), null, null, MediaCodec.CONFIGURE_FLAG_ENCODE)
        } catch (e: RuntimeException) {
            Log.w(TAG, "Encoder rejected the Baseline profile; using its default profile", e)
            codec.reset()
            codec.setCallback(Callback(), handler)
            codec.configure(createFormat(withBaselineProfile = false), null, null, MediaCodec.CONFIGURE_FLAG_ENCODE)
        }
    }

    private fun createFormat(withBaselineProfile: Boolean): MediaFormat {
        val capabilities = codec.codecInfo.getCapabilitiesForType(MediaFormat.MIMETYPE_VIDEO_AVC)
        bufferLayout = listOf(BufferLayout.PLANAR, BufferLayout.SEMI_PLANAR)
            .firstOrNull { it.colorFormat in capabilities.colorFormats }
            ?: BufferLayout.IMAGE
        return MediaFormat.createVideoFormat(MediaFormat.MIMETYPE_VIDEO_AVC, width, height).apply {
            setInteger(MediaFormat.KEY_COLOR_FORMAT, bufferLayout.colorFormat)
            setInteger(MediaFormat.KEY_BIT_RATE, settings.bitrateBps)
            setInteger(MediaFormat.KEY_FRAME_RATE, settings.fps)
            setFloat(MediaFormat.KEY_I_FRAME_INTERVAL, keyframeIntervalSeconds(settings.keyframeIntervalMs))
            // A steady bitrate suits a narrow Bluetooth link better than bursts.
            val cbr = MediaCodecInfo.EncoderCapabilities.BITRATE_MODE_CBR
            if (capabilities.encoderCapabilities?.isBitrateModeSupported(cbr) == true) {
                setInteger(MediaFormat.KEY_BITRATE_MODE, cbr)
            }
            if (withBaselineProfile) {
                capabilities.profileLevels
                    .firstOrNull { it.profile == MediaCodecInfo.CodecProfileLevel.AVCProfileBaseline }
                    ?.let {
                        setInteger(MediaFormat.KEY_PROFILE, it.profile)
                        setInteger(MediaFormat.KEY_LEVEL, it.level)
                    }
            }
        }
    }

    /** Copies the waiting frame into a free input buffer, if there are both. Encoder thread only. */
    private fun submitWaitingFrame() {
        val waiting = waitingFrame ?: return
        val index = freeInputBuffers.removeFirstOrNull() ?: return
        waitingFrame = null
        try {
            val frame = waiting.frame
            if (bufferLayout == BufferLayout.IMAGE) {
                val image = checkNotNull(codec.getInputImage(index)) { "Encoder returned no input image" }
                val planes = image.planes
                val chromaWidth = width / 2
                val chromaHeight = height / 2
                YuvConverter.writePlane(frame.y, width, height, planes[0].buffer, planes[0].rowStride, planes[0].pixelStride)
                YuvConverter.writePlane(frame.u, chromaWidth, chromaHeight, planes[1].buffer, planes[1].rowStride, planes[1].pixelStride)
                YuvConverter.writePlane(frame.v, chromaWidth, chromaHeight, planes[2].buffer, planes[2].rowStride, planes[2].pixelStride)
            } else {
                val buffer = checkNotNull(codec.getInputBuffer(index)) { "Encoder returned no input buffer" }
                YuvConverter.writeContiguous(frame, buffer, semiPlanar = bufferLayout == BufferLayout.SEMI_PLANAR)
            }
            codec.queueInputBuffer(index, 0, width * height * 3 / 2, waiting.presentationTimeUs, 0)
            listener.onFrameQueued(waiting.presentationTimeUs)
        } catch (e: IllegalStateException) {
            if (!released.get()) listener.onError(e)
        }
    }

    private inner class Callback : MediaCodec.Callback() {

        override fun onInputBufferAvailable(codec: MediaCodec, index: Int) {
            if (released.get()) return
            freeInputBuffers.addLast(index)
            submitWaitingFrame()
        }

        override fun onOutputBufferAvailable(codec: MediaCodec, index: Int, info: MediaCodec.BufferInfo) {
            if (released.get()) return
            try {
                val buffer = codec.getOutputBuffer(index)
                if (buffer != null && info.size > 0) {
                    val data = ByteArray(info.size)
                    // Cast to Buffer: ByteBuffer's own limit/position overloads are missing on older Android.
                    (buffer as Buffer).limit(info.offset + info.size)
                    (buffer as Buffer).position(info.offset)
                    buffer.get(data)
                    if (info.flags and MediaCodec.BUFFER_FLAG_CODEC_CONFIG != 0) {
                        listener.onCodecConfig(data)
                    } else {
                        val isKeyframe = info.flags and MediaCodec.BUFFER_FLAG_KEY_FRAME != 0
                        listener.onFrame(isKeyframe, info.presentationTimeUs, data)
                    }
                }
                codec.releaseOutputBuffer(index, false)
            } catch (e: IllegalStateException) {
                // Also thrown when release() stops the codec while a buffer is being handled.
                if (!released.get()) listener.onError(e)
            }
        }

        override fun onError(codec: MediaCodec, e: MediaCodec.CodecException) {
            if (!released.get()) listener.onError(e)
        }

        override fun onOutputFormatChanged(codec: MediaCodec, format: MediaFormat) = Unit
    }

    companion object {
        private const val TAG = "H264Encoder"

        /** The settings the encoder uses when given none: the constants in [StreamProtocol]. */
        val DEFAULT_SETTINGS = StreamSettings(
            width = StreamProtocol.TARGET_WIDTH,
            height = StreamProtocol.TARGET_HEIGHT,
            fps = StreamProtocol.FRAME_RATE,
            bitrateBps = StreamProtocol.BIT_RATE,
            keyframeIntervalMs = StreamProtocol.KEYFRAME_INTERVAL_SECONDS * 1000,
        )

        /** The interval in seconds. MediaFormat takes a fraction from API 25, so 500 ms stays 0.5 s. */
        internal fun keyframeIntervalSeconds(intervalMs: Int): Float = intervalMs / 1000f
    }
}
