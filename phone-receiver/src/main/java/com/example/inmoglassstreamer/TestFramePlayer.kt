package com.example.inmoglassstreamer

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Rect
import android.os.Handler
import android.os.Looper
import android.util.Log

/**
 * Test mode: draws the PNGs bundled in assets/frames onto [view], each for [IMAGE_DURATION_MS],
 * looping, to check the video area renders without the glasses.
 */
class TestFramePlayer(private val context: Context, private val view: VideoSurfaceView) {

    private val mainHandler = Handler(Looper.getMainLooper())
    @Volatile private var running = false
    private var thread: Thread? = null

    fun start() {
        if (running) return
        running = true
        thread = Thread({ loop() }, "test-frame-player").apply { start() }
    }

    fun stop() {
        if (!running) return
        running = false
        thread?.interrupt()
        thread?.join(JOIN_TIMEOUT_MS)
        thread = null
    }

    private fun loop() {
        val images = loadImages()
        if (images.isEmpty()) {
            Log.e(TAG, "No PNG frames found in assets/$ASSET_DIR")
            return
        }
        Log.i(TAG, "Looping ${images.size} images, ${IMAGE_DURATION_MS}ms each")
        var index = 0
        try {
            while (running) {
                val (name, bitmap) = images[index % images.size]
                mainHandler.post { view.setVideoSize(bitmap.width, bitmap.height) }
                if (draw(bitmap)) Log.d(TAG, "Drew $name")
                index++
                Thread.sleep(IMAGE_DURATION_MS)
            }
        } catch (e: InterruptedException) {
            Log.d(TAG, "Test images stopped")
        }
    }

    /** Draws [bitmap] over the whole surface, which already has its aspect ratio. False if no surface. */
    private fun draw(bitmap: Bitmap): Boolean {
        val holder = view.holder
        val canvas = holder.lockCanvas() ?: return false
        try {
            canvas.drawColor(Color.BLACK)
            canvas.drawBitmap(bitmap, null, Rect(0, 0, canvas.width, canvas.height), Paint(Paint.FILTER_BITMAP_FLAG))
        } finally {
            holder.unlockCanvasAndPost(canvas)
        }
        return true
    }

    private fun loadImages(): List<Pair<String, Bitmap>> {
        val names = context.assets.list(ASSET_DIR)
            ?.filter { it.endsWith(".png", ignoreCase = true) }
            ?.sorted()
            .orEmpty()
        return names.mapNotNull { name ->
            val bitmap = context.assets.open("$ASSET_DIR/$name").use { BitmapFactory.decodeStream(it) }
            if (bitmap == null) Log.w(TAG, "Could not decode $name")
            bitmap?.let { name to it }
        }
    }

    private companion object {
        const val TAG = "TestFramePlayer"
        const val ASSET_DIR = "frames"
        const val IMAGE_DURATION_MS = 500L
        const val JOIN_TIMEOUT_MS = 1_000L
    }
}
