package com.example.glass_transmitter

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.RectF
import android.util.Log
import androidx.core.graphics.createBitmap
import com.example.streamcore.H264Encoder
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.YuvConverter
import java.io.IOException

/**
 * Test mode: streams the PNGs bundled in assets/frames instead of the camera, each for
 * [IMAGE_DURATION_MS], looping, at the camera's frame rate. Each image is converted to YUV once.
 */
class TestFrameSource(private val context: Context) : StreamSource {

    @Volatile private var running = false
    @Volatile private var encoder: H264Encoder? = null
    private var thread: Thread? = null

    override fun start(sink: (StreamMessage) -> Unit, onError: (Exception) -> Unit) {
        if (running) return
        running = true
        thread = Thread({ run(sink, onError) }, "test-frame-source").apply { start() }
    }

    override fun stop() {
        if (!running) return
        running = false
        thread?.interrupt()
        thread?.join(JOIN_TIMEOUT_MS)
        thread = null
    }

    override fun requestKeyframe() {
        encoder?.requestKeyframe()
    }

    private fun run(sink: (StreamMessage) -> Unit, reportError: (Exception) -> Unit) {
        val frames = try {
            loadFrames()
        } catch (e: IOException) {
            reportError(e)
            return
        }
        if (frames.isEmpty()) {
            reportError(IllegalStateException("No PNG frames found in assets/$ASSET_DIR"))
            return
        }
        Log.i(TAG, "Streaming ${frames.size} test images, ${IMAGE_DURATION_MS}ms each")

        val width = StreamProtocol.TARGET_WIDTH
        val height = StreamProtocol.TARGET_HEIGHT
        sink(StreamMessage.Config(width, height, rotationDegrees = 0))
        val activeEncoder = try {
            H264Encoder(width, height, encoderListener(sink, reportError))
        } catch (e: Exception) {
            reportError(e)
            return
        }
        encoder = activeEncoder

        val startNs = System.nanoTime()
        try {
            while (running) {
                val elapsedNs = System.nanoTime() - startNs
                val image = ((elapsedNs / 1_000_000 / IMAGE_DURATION_MS) % frames.size).toInt()
                activeEncoder.encode(frames[image], presentationTimeUs = elapsedNs / 1_000)
                Thread.sleep(1_000L / StreamProtocol.FRAME_RATE)
            }
        } catch (e: InterruptedException) {
            Log.d(TAG, "Test images stopped")
        } finally {
            if (encoder === activeEncoder) encoder = null
            activeEncoder.release()
        }
    }

    private fun loadFrames(): List<I420Frame> {
        val names = context.assets.list(ASSET_DIR)
            ?.filter { it.endsWith(".png", ignoreCase = true) }
            ?.sorted()
            .orEmpty()
        return names.mapNotNull { name ->
            val bitmap = context.assets.open("$ASSET_DIR/$name").use { BitmapFactory.decodeStream(it) }
            if (bitmap == null) Log.w(TAG, "Could not decode $name")
            bitmap?.let(::toFrame)
        }
    }

    /** Scales [bitmap] to fit the encoder size, letterboxed on black, and converts it to YUV. */
    private fun toFrame(bitmap: Bitmap): I420Frame {
        val width = StreamProtocol.TARGET_WIDTH
        val height = StreamProtocol.TARGET_HEIGHT
        val letterboxed = createBitmap(width, height)
        val scale = minOf(width / bitmap.width.toFloat(), height / bitmap.height.toFloat())
        val scaledWidth = bitmap.width * scale
        val scaledHeight = bitmap.height * scale
        val left = (width - scaledWidth) / 2
        val top = (height - scaledHeight) / 2
        Canvas(letterboxed).apply {
            drawColor(Color.BLACK)
            drawBitmap(bitmap, null, RectF(left, top, left + scaledWidth, top + scaledHeight), Paint(Paint.FILTER_BITMAP_FLAG))
        }
        bitmap.recycle()

        val pixels = IntArray(width * height)
        letterboxed.getPixels(pixels, 0, width, 0, 0, width, height)
        letterboxed.recycle()
        return YuvConverter.argbToI420(pixels, width, height)
    }

    private companion object {
        const val TAG = "TestFrameSource"
        const val ASSET_DIR = "frames"
        const val IMAGE_DURATION_MS = 500L
        const val JOIN_TIMEOUT_MS = 1_000L
    }
}
