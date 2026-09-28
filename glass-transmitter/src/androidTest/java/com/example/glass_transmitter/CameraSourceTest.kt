package com.example.glass_transmitter

import android.Manifest
import android.graphics.ImageFormat
import android.media.ImageReader
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import androidx.test.core.app.ActivityScenario
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import com.example.streamcore.H264Decoder
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicReference
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The glasses' real path: CameraX frames copied into the encoder, then decoded, must show real
 * content. Needs a device or emulator with a camera.
 */
@RunWith(AndroidJUnit4::class)
class CameraSourceTest {

    @Before
    fun grantPermissions() {
        val instrumentation = InstrumentationRegistry.getInstrumentation()
        val packageName = instrumentation.targetContext.packageName
        val permissions = buildList {
            add(Manifest.permission.CAMERA)
            add(Manifest.permission.RECORD_AUDIO)
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) add(Manifest.permission.BLUETOOTH_CONNECT)
        }
        permissions.forEach { instrumentation.uiAutomation.grantRuntimePermission(packageName, it) }
    }

    @Test
    fun cameraFramesComeOutOfTheEncoderWithContent() {
        val messages = CopyOnWriteArrayList<StreamMessage>()
        val framesSeen = CountDownLatch(MIN_FRAMES)
        val sourceError = AtomicReference<Exception?>()

        ActivityScenario.launch(MainActivity::class.java).use { scenario ->
            var source: CameraSource? = null
            scenario.onActivity { activity ->
                source = CameraSource(activity).also {
                    it.start(
                        sink = { message ->
                            messages.add(message)
                            if (message is StreamMessage.Frame) framesSeen.countDown()
                        },
                        onError = { error -> sourceError.set(error) },
                    )
                }
            }
            val enoughFrames = framesSeen.await(30, TimeUnit.SECONDS)
            scenario.onActivity { source?.stop() }
            assertNull("camera source failed: ${sourceError.get()}", sourceError.get())
            assertTrue("fewer than $MIN_FRAMES encoded camera frames", enoughFrames)
        }

        val config = messages.filterIsInstance<StreamMessage.Config>().first()
        val codecConfig = messages.filterIsInstance<StreamMessage.CodecConfig>().first()
        val frames = messages.filterIsInstance<StreamMessage.Frame>()
        assertTrue("first frame must be a keyframe", frames.first().isKeyframe)
        val (imagesDecoded, spread) = decodeAndMeasure(config, codecConfig, frames)
        assertTrue(
            "decoded camera frames are blank (luma spread $spread over $imagesDecoded decoded images, ${frames.size} frames sent)",
            spread > MIN_LUMA_SPREAD,
        )
    }

    /** Decodes [frames] into an ImageReader; returns how many images arrived and the widest luma range. */
    private fun decodeAndMeasure(
        config: StreamMessage.Config,
        codecConfig: StreamMessage.CodecConfig,
        frames: List<StreamMessage.Frame>,
    ): Pair<Int, Int> {
        val largest = AtomicInteger()
        val decoded = AtomicInteger()
        val thread = HandlerThread("camera-test-images").apply { start() }
        val reader = ImageReader.newInstance(config.width, config.height, ImageFormat.YUV_420_888, 2)
        reader.setOnImageAvailableListener({ source ->
            val image = source.acquireLatestImage() ?: return@setOnImageAvailableListener
            try {
                decoded.incrementAndGet()
                val plane = image.planes[0]
                var min = 255
                var max = 0
                for (y in 0 until image.height step 8) {
                    for (x in 0 until image.width step 8) {
                        val index = y * plane.rowStride + x * plane.pixelStride
                        if (index >= plane.buffer.limit()) continue
                        val luma = plane.buffer.get(index).toInt() and 0xFF
                        min = minOf(min, luma)
                        max = maxOf(max, luma)
                    }
                }
                largest.accumulateAndGet(max - min) { a, b -> maxOf(a, b) }
            } finally {
                image.close()
            }
        }, Handler(thread.looper))

        // Rotation is for display only; decode unrotated so the ImageReader size matches.
        val decoder = H264Decoder(config.copy(rotationDegrees = 0), codecConfig, reader.surface)
        try {
            // At the live frame rate, as the phone receives them: a burst overruns slow decoders.
            frames.forEach {
                decoder.decode(it)
                Thread.sleep(1_000L / StreamProtocol.FRAME_RATE)
            }
            val deadline = System.currentTimeMillis() + 5_000
            while (largest.get() == 0 && System.currentTimeMillis() < deadline) Thread.sleep(50)
        } finally {
            decoder.release()
            reader.close()
            thread.quitSafely()
        }
        return decoded.get() to largest.get()
    }

    private companion object {
        // About 3 seconds: an emulated camera's first frames can be black.
        const val MIN_FRAMES = 90
        const val MIN_LUMA_SPREAD = 20
    }
}
