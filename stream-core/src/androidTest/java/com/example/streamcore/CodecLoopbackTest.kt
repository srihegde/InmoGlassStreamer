package com.example.streamcore

import android.graphics.Color
import android.graphics.ImageFormat
import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import androidx.test.ext.junit.runners.AndroidJUnit4
import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicReference
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Runs the real H.264 encoder and decoder end to end, with the wire format in between and no
 * Bluetooth: frames into the encoder, messages written to memory, read back, decoded into an
 * ImageReader.
 */
@RunWith(AndroidJUnit4::class)
class CodecLoopbackTest {

    private val width = StreamProtocol.TARGET_WIDTH
    private val height = StreamProtocol.TARGET_HEIGHT

    @Test
    fun yuvFramesSurviveEncodeTransportAndDecode() {
        val wire = encodeToWire { encoder, index, presentationTimeUs ->
            encoder.encode(YuvConverter.argbToI420(patternPixels(index), width, height), presentationTimeUs)
        }
        assertDecodesToVisibleFrames(wire)
    }

    /** Feeds [FRAME_COUNT] frames through [submitFrame] and returns everything the encoder wrote. */
    private fun encodeToWire(
        submitFrame: (encoder: H264Encoder, index: Int, presentationTimeUs: Long) -> Unit,
    ): ByteArray {
        val wire = ByteArrayOutputStream()
        val writer = StreamWriter(wire)
        writer.write(StreamMessage.Config(width, height, rotationDegrees = 0))

        val framesEncoded = CountDownLatch(MIN_ENCODED_FRAMES)
        val encoderError = AtomicReference<Exception?>()
        val encoder = H264Encoder(width, height, object : H264Encoder.Listener {
            override fun onCodecConfig(data: ByteArray) {
                writer.write(StreamMessage.CodecConfig(data))
            }

            override fun onFrame(isKeyframe: Boolean, presentationTimeUs: Long, data: ByteArray) {
                writer.write(StreamMessage.Frame(isKeyframe, presentationTimeUs, data))
                framesEncoded.countDown()
            }

            override fun onError(error: Exception) {
                encoderError.set(error)
            }
        })
        try {
            repeat(FRAME_COUNT) { index ->
                submitFrame(encoder, index, index * 1_000_000L / StreamProtocol.FRAME_RATE)
                Thread.sleep(1000L / StreamProtocol.FRAME_RATE)
            }
            val enoughFrames = framesEncoded.await(5, TimeUnit.SECONDS)
            assertNull("encoder reported an error: ${encoderError.get()}", encoderError.get())
            assertTrue("encoder produced fewer than $MIN_ENCODED_FRAMES frames", enoughFrames)
        } finally {
            encoder.release()
        }
        return wire.toByteArray()
    }

    private fun assertDecodesToVisibleFrames(wire: ByteArray) {
        val reader = StreamReader(ByteArrayInputStream(wire))
        val messages = generateSequence { reader.read() }.toList()
        val config = messages.filterIsInstance<StreamMessage.Config>().single()
        val codecConfig = messages.filterIsInstance<StreamMessage.CodecConfig>().first()
        val frames = messages.filterIsInstance<StreamMessage.Frame>()
        assertEquals(width, config.width)
        assertEquals(height, config.height)
        assertTrue("first frame must be a keyframe", frames.first().isKeyframe)

        val imagesDecoded = AtomicInteger()
        val largestLumaSpread = AtomicInteger()
        val imageThread = HandlerThread("loopback-images").apply { start() }
        val imageReader = ImageReader.newInstance(width, height, ImageFormat.YUV_420_888, 2)
        imageReader.setOnImageAvailableListener({ source ->
            val image = source.acquireLatestImage() ?: return@setOnImageAvailableListener
            try {
                imagesDecoded.incrementAndGet()
                val spread = lumaSpread(image)
                largestLumaSpread.accumulateAndGet(spread) { a, b -> maxOf(a, b) }
            } finally {
                image.close()
            }
        }, Handler(imageThread.looper))

        val decoder = H264Decoder(config, codecConfig, imageReader.surface)
        try {
            // At the live frame rate, as the phone receives them: a burst overruns slow decoders.
            frames.forEach {
                decoder.decode(it)
                Thread.sleep(1_000L / StreamProtocol.FRAME_RATE)
            }
            val deadline = System.currentTimeMillis() + 5_000
            while (imagesDecoded.get() == 0 && System.currentTimeMillis() < deadline) Thread.sleep(50)
        } finally {
            decoder.release()
            imageReader.close()
            imageThread.quitSafely()
        }

        assertTrue("no frames were decoded from ${frames.size} sent", imagesDecoded.get() > 0)
        assertTrue(
            "decoded frames are blank (luma spread ${largestLumaSpread.get()})",
            largestLumaSpread.get() > MIN_LUMA_SPREAD,
        )
    }

    /** Black frame with a white bar that moves each frame, so every frame differs. */
    private fun patternPixels(index: Int): IntArray {
        val barLeft = barLeft(index)
        return IntArray(width * height) { i ->
            if (i % width in barLeft until barLeft + width / 4) Color.WHITE else Color.BLACK
        }
    }

    private fun barLeft(index: Int) = (index * 8) % (width - width / 4)

    /** Difference between the brightest and darkest sampled luma values. */
    private fun lumaSpread(image: Image): Int {
        val plane = image.planes[0]
        val buffer = plane.buffer
        var min = 255
        var max = 0
        for (y in 0 until image.height step 8) {
            for (x in 0 until image.width step 8) {
                val index = y * plane.rowStride + x * plane.pixelStride
                if (index >= buffer.limit()) continue
                val luma = buffer.get(index).toInt() and 0xFF
                if (luma < min) min = luma
                if (luma > max) max = luma
            }
        }
        return max - min
    }

    private companion object {
        const val FRAME_COUNT = 45
        const val MIN_ENCODED_FRAMES = 10
        const val MIN_LUMA_SPREAD = 100
    }
}
