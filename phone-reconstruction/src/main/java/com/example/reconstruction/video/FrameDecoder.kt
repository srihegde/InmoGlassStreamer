package com.example.reconstruction.video

import android.graphics.ImageFormat
import android.media.Image
import android.media.ImageReader
import android.media.MediaCodec
import android.media.MediaFormat
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import com.example.streamcore.H264ParameterSets
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.YuvConverter
import java.io.Closeable
import java.nio.Buffer
import java.nio.ByteBuffer
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference

/** A decoded video frame in the encoded image's orientation, and its time on the stream clock. */
class DecodedFrame(val image: I420Frame, val presentationTimeUs: Long)

/** Takes a stream's encoded frames. */
interface FrameSink : Closeable {
    /** Returns false when [frame] was skipped. */
    fun decode(frame: StreamMessage.Frame): Boolean
}

/**
 * H.264 decoder whose frames come out as CPU-readable I420 images, through [onFrame] on the decoder's
 * own thread ("frame-decoder"). Config's rotation is not applied: frames stay in the encoded image's
 * orientation, the one the camera intrinsics describe.
 *
 * Each frame is delivered as soon as the codec finishes it, on the thread that also runs the codec's
 * callbacks, so [onFrame] must return quickly: while it runs, the codec's input buffers aren't handed
 * back, and [decode] skips frames (to the next keyframe) when none is free. Images that finish while
 * [onFrame] is busy are dropped except the newest.
 *
 * Not thread-safe: call [decode] and [close] from the thread that reads the stream.
 */
class FrameDecoder(
    config: StreamMessage.Config,
    codecConfig: StreamMessage.CodecConfig,
    private val onFrame: (DecodedFrame) -> Unit,
) : FrameSink {

    private val width = config.width
    private val height = config.height
    private val codec = MediaCodec.createDecoderByType(MediaFormat.MIMETYPE_VIDEO_AVC)
    private val thread = HandlerThread("frame-decoder").apply { start() }
    private val handler = Handler(thread.looper)
    private val imageReader = ImageReader.newInstance(width, height, ImageFormat.YUV_420_888, MAX_IMAGES)

    // Filled by the codec's callbacks on the decoder thread, drained by decode().
    private val freeInputBuffers = LinkedBlockingQueue<Int>()
    private val failure = AtomicReference<MediaCodec.CodecException?>()
    @Volatile private var closed = false
    private var waitingForKeyframe = true

    init {
        try {
            imageReader.setOnImageAvailableListener({ deliverLatestImage(it) }, handler)
            codec.setCallback(Callback(), handler)
            codec.configure(createFormat(codecConfig), imageReader.surface, null, 0)
            codec.start()
        } catch (e: RuntimeException) {
            codec.release()
            imageReader.close()
            thread.quitSafely()
            throw e
        }
    }

    /**
     * Queues [frame] for decoding. Returns false when it was skipped: before the first keyframe, when
     * the decoder had no free input buffer, or when the frame is larger than the input buffer. After a
     * skip, decoding resumes at the next keyframe, so no frame is decoded with its reference missing.
     * Throws the codec's error, if it reported one.
     */
    override fun decode(frame: StreamMessage.Frame): Boolean {
        failure.get()?.let { throw it }
        if (waitingForKeyframe) {
            if (!frame.isKeyframe) return false
            waitingForKeyframe = false
        }
        val index = try {
            freeInputBuffers.poll(INPUT_TIMEOUT_MS, TimeUnit.MILLISECONDS)
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
            null
        }
        if (index == null) {
            Log.w(TAG, "Decoder has no free input buffer; skipping to the next keyframe")
            waitingForKeyframe = true
            return false
        }
        val input = checkNotNull(codec.getInputBuffer(index)) { "Decoder returned no input buffer" }
        if (frame.data.size > input.capacity()) {
            Log.w(
                TAG,
                "A ${frame.data.size}-byte frame doesn't fit the decoder's ${input.capacity()}-byte input buffer; " +
                    "skipping to the next keyframe",
            )
            freeInputBuffers.add(index) // still ours, for the next frame
            waitingForKeyframe = true
            return false
        }
        // Cast to Buffer: ByteBuffer's own clear() overload is missing on older Android.
        (input as Buffer).clear()
        input.put(frame.data)
        codec.queueInputBuffer(index, 0, frame.data.size, frame.presentationTimeUs, 0)
        return true
    }

    /** Releases the codec and the image reader. Once it returns, [onFrame] is not called again. */
    override fun close() {
        if (closed) return
        closed = true
        // On the decoder thread, so no callback or frame delivery runs while the codec and reader go away.
        handler.post {
            try {
                codec.stop()
            } catch (e: IllegalStateException) {
                Log.d(TAG, "Decoder was already stopped", e)
            }
            codec.release()
            imageReader.close()
        }
        thread.quitSafely()
        if (Thread.currentThread() !== thread) {
            try {
                thread.join(CLOSE_TIMEOUT_MS)
            } catch (e: InterruptedException) {
                Thread.currentThread().interrupt()
            }
        }
    }

    private fun createFormat(codecConfig: StreamMessage.CodecConfig): MediaFormat =
        MediaFormat.createVideoFormat(MediaFormat.MIMETYPE_VIDEO_AVC, width, height).apply {
            val parameterSets = H264ParameterSets.split(codecConfig.data)
            if (parameterSets != null) {
                setByteBuffer("csd-0", ByteBuffer.wrap(parameterSets.first))
                setByteBuffer("csd-1", ByteBuffer.wrap(parameterSets.second))
            } else {
                setByteBuffer("csd-0", ByteBuffer.wrap(codecConfig.data))
            }
            setInteger(MediaFormat.KEY_LOW_LATENCY, 1)
        }

    /** Copies the newest decoded image out and hands it to [onFrame]. Decoder thread only. */
    private fun deliverLatestImage(reader: ImageReader) {
        if (closed) return
        val image = reader.acquireLatestImage() ?: return
        val frame = try {
            DecodedFrame(toI420(image), image.timestamp / 1000)
        } finally {
            image.close()
        }
        onFrame(frame)
    }

    private fun toI420(image: Image): I420Frame {
        val planes = image.planes
        val chromaWidth = width / 2
        val chromaHeight = height / 2
        return I420Frame(
            width,
            height,
            readPlane(planes[0], width, height),
            readPlane(planes[1], chromaWidth, chromaHeight),
            readPlane(planes[2], chromaWidth, chromaHeight),
        )
    }

    private fun readPlane(plane: Image.Plane, planeWidth: Int, planeHeight: Int): ByteArray =
        YuvConverter.readPlane(plane.buffer, planeWidth, planeHeight, plane.rowStride, plane.pixelStride)

    private inner class Callback : MediaCodec.Callback() {

        override fun onInputBufferAvailable(codec: MediaCodec, index: Int) {
            if (!closed) freeInputBuffers.add(index)
        }

        override fun onOutputBufferAvailable(codec: MediaCodec, index: Int, info: MediaCodec.BufferInfo) {
            if (closed) return
            try {
                // Rendering sends the frame to the image reader, stamped with its presentation time in ns.
                codec.releaseOutputBuffer(index, true)
            } catch (e: IllegalStateException) {
                Log.w(TAG, "Could not render a decoded frame", e)
            }
        }

        override fun onError(codec: MediaCodec, e: MediaCodec.CodecException) {
            if (!closed) failure.set(e)
        }

        override fun onOutputFormatChanged(codec: MediaCodec, format: MediaFormat) = Unit
    }

    private companion object {
        const val TAG = "FrameDecoder"
        const val MAX_IMAGES = 4
        const val INPUT_TIMEOUT_MS = 10L
        const val CLOSE_TIMEOUT_MS = 2_000L
    }
}
