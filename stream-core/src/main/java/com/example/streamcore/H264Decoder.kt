package com.example.streamcore

import android.media.MediaCodec
import android.media.MediaFormat
import android.os.Build
import android.util.Log
import android.view.Surface
import java.nio.Buffer
import java.nio.ByteBuffer

/**
 * H.264 decoder that draws each frame onto [surface] as soon as it is decoded, with no pacing,
 * because the view should be as close to live as possible.
 *
 * Not thread-safe: call it from the thread that reads the stream.
 */
class H264Decoder(
    config: StreamMessage.Config,
    codecConfig: StreamMessage.CodecConfig,
    surface: Surface,
) {

    private val codec = MediaCodec.createDecoderByType(MediaFormat.MIMETYPE_VIDEO_AVC)
    private val bufferInfo = MediaCodec.BufferInfo()
    private var waitingForKeyframe = true
    private var released = false

    init {
        val format = MediaFormat.createVideoFormat(MediaFormat.MIMETYPE_VIDEO_AVC, config.width, config.height).apply {
            val parameterSets = H264ParameterSets.split(codecConfig.data)
            if (parameterSets != null) {
                setByteBuffer("csd-0", ByteBuffer.wrap(parameterSets.first))
                setByteBuffer("csd-1", ByteBuffer.wrap(parameterSets.second))
            } else {
                setByteBuffer("csd-0", ByteBuffer.wrap(codecConfig.data))
            }
            // Applied by the decoder itself when it renders onto a Surface.
            if (config.rotationDegrees != 0) setInteger(MediaFormat.KEY_ROTATION, config.rotationDegrees)
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) setInteger(MediaFormat.KEY_LOW_LATENCY, 1)
        }
        try {
            codec.configure(format, surface, null, 0)
            codec.start()
        } catch (e: RuntimeException) {
            codec.release()
            throw e
        }
    }

    /**
     * Decodes [frame] and renders any finished output. Returns false when the frame was skipped:
     * before the first keyframe, or when the decoder had no free input buffer. After a skip,
     * decoding resumes at the next keyframe, so no frame is shown with its reference missing.
     */
    fun decode(frame: StreamMessage.Frame): Boolean {
        if (waitingForKeyframe) {
            if (!frame.isKeyframe) return false
            waitingForKeyframe = false
        }
        val index = codec.dequeueInputBuffer(INPUT_TIMEOUT_US)
        if (index < 0) {
            Log.w(TAG, "Decoder has no free input buffer; skipping to the next keyframe")
            waitingForKeyframe = true
            renderReadyFrames()
            return false
        }
        val input = checkNotNull(codec.getInputBuffer(index)) { "Decoder returned no input buffer" }
        // Cast to Buffer: ByteBuffer's own clear() overload is missing on older Android.
        (input as Buffer).clear()
        input.put(frame.data)
        codec.queueInputBuffer(index, 0, frame.data.size, frame.presentationTimeUs, 0)
        renderReadyFrames()
        return true
    }

    fun release() {
        if (released) return
        released = true
        try {
            codec.stop()
        } catch (e: IllegalStateException) {
            Log.d(TAG, "Decoder was already stopped", e)
        }
        codec.release()
    }

    private fun renderReadyFrames() {
        while (true) {
            val index = codec.dequeueOutputBuffer(bufferInfo, 0)
            when {
                index >= 0 -> codec.releaseOutputBuffer(index, true)
                index == MediaCodec.INFO_TRY_AGAIN_LATER -> return
                // Format and buffer-set changes need no action when rendering to a surface.
            }
        }
    }

    private companion object {
        const val TAG = "H264Decoder"
        const val INPUT_TIMEOUT_US = 10_000L
    }
}
