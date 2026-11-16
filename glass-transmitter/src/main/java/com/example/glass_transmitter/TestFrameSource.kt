package com.example.glass_transmitter

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.RectF
import android.os.SystemClock
import android.util.Log
import androidx.core.graphics.createBitmap
import com.example.streamcore.H264Encoder
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import com.example.streamcore.YuvConverter
import java.io.IOException

/**
 * Test mode: streams the PNGs bundled in assets/frames instead of the camera, each for
 * [IMAGE_DURATION_MS], looping, at the capture's size and frame rate. Each image is converted to YUV
 * once per capture. A frame's pts is when it was made, on the elapsed-realtime clock like the camera's.
 */
class TestFrameSource(
    private val context: Context,
    private val timing: FrameTimingTracker,
    private val clock: () -> Long = SystemClock::elapsedRealtimeNanos,
) : StreamSource {

    /** One start-to-stop run, so a quick restart never touches the previous run's encoder. */
    private class Run(val settings: StreamSettings, val output: (StreamMessage) -> Unit) {
        @Volatile var active = true
        @Volatile var encoder: H264Encoder? = null
    }

    @Volatile private var run: Run? = null
    private var thread: Thread? = null

    @Synchronized
    override fun start(settings: StreamSettings, output: (StreamMessage) -> Unit, onError: (String) -> Unit) {
        stop()
        val current = Run(settings, output)
        run = current
        thread = Thread({ produce(current, onError) }, "test-frame-source").apply { start() }
    }

    /** Doesn't wait for the producing thread, which releases its encoder as it ends. */
    @Synchronized
    override fun stop() {
        run?.active = false
        run = null
        thread?.interrupt()
        thread = null
    }

    override fun requestKeyframe() {
        run?.encoder?.requestKeyframe()
    }

    // The test images never open a camera.
    override val isCameraClosed: Boolean get() = true

    override fun release() = stop()

    private fun produce(current: Run, reportError: (String) -> Unit) {
        val settings = current.settings
        val frames = try {
            loadFrames(settings.width, settings.height)
        } catch (e: IOException) {
            reportError("the test images couldn't be read (${e.message})")
            return
        }
        if (frames.isEmpty()) {
            reportError("there are no test images in assets/$ASSET_DIR")
            return
        }
        // Loading takes a while; don't start an encoder for a capture that has already stopped.
        if (!current.active) return
        Log.i(TAG, "Streaming ${frames.size} test images, ${IMAGE_DURATION_MS}ms each, at $settings")

        val guarded: (StreamMessage) -> Unit = { if (current.active) current.output(it) }
        guarded(StreamMessage.Config(settings.width, settings.height, rotationDegrees = 0))
        val encoder = try {
            H264Encoder(
                settings.width,
                settings.height,
                encoderListener(guarded, timing, clock) { error -> reportError("the encoder failed (${error.message})") },
                settings,
            )
        } catch (e: Exception) {
            reportError("the encoder couldn't start (${e.message})")
            return
        }
        current.encoder = encoder

        val startNs = clock()
        try {
            while (current.active) {
                val nowNs = clock()
                val image = ((nowNs - startNs) / 1_000_000 / IMAGE_DURATION_MS % frames.size).toInt()
                val ptsUs = nowNs / 1_000
                timing.onSensor(ptsUs, sensorNs = nowNs, arrivalNs = nowNs)
                encoder.encode(frames[image], ptsUs)
                Thread.sleep(1_000L / settings.fps)
            }
        } catch (e: InterruptedException) {
            Log.d(TAG, "Test images stopped")
        } finally {
            current.encoder = null
            encoder.release()
        }
    }

    private fun loadFrames(width: Int, height: Int): List<I420Frame> {
        val names = context.assets.list(ASSET_DIR)
            ?.filter { it.endsWith(".png", ignoreCase = true) }
            ?.sorted()
            .orEmpty()
        return names.mapNotNull { name ->
            val bitmap = context.assets.open("$ASSET_DIR/$name").use { BitmapFactory.decodeStream(it) }
            if (bitmap == null) Log.w(TAG, "Could not decode $name")
            bitmap?.let { toFrame(it, width, height) }
        }
    }

    /** Scales [bitmap] to fit [width]x[height], letterboxed on black, and converts it to YUV. */
    private fun toFrame(bitmap: Bitmap, width: Int, height: Int): I420Frame {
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
    }
}
