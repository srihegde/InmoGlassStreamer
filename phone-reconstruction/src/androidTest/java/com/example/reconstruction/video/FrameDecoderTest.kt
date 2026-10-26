package com.example.reconstruction.video

import androidx.test.ext.junit.runners.AndroidJUnit4
import com.example.streamcore.H264Encoder
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.atomic.AtomicReference
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Runs the real H.264 encoder into [FrameDecoder] and checks the CPU-readable frames that come out.
 *
 * Hardware codecs hold the last few frames back until more input arrives (the Pixel 8a's decoder
 * about three), and a live stream never sends end-of-stream. So the [TESTED_FRAMES] under test are
 * followed by [TRAILING_FRAMES] more, on both the encoder and the decoder side, to push them out.
 *
 * The decoder is fed every [DECODE_INTERVAL_MS], slower than live: in a debug build, copying each
 * 640x480 image out takes 10-50 ms on the decoder thread, and when that falls behind FrameDecoder
 * drops the older images by design. This test checks what is decoded, not throughput.
 */
@RunWith(AndroidJUnit4::class)
class FrameDecoderTest {

    private val width = 640
    private val height = 480

    @Test
    fun decodesFramesWithTimestamps() {
        val (codecConfig, frames) = encodeFrames()
        checkDecodes(codecConfig, frames)
    }

    @Test
    fun aFrameLargerThanTheInputBufferIsSkippedAndDecodingGoesOn() {
        val (codecConfig, frames) = encodeFrames()
        // Far larger than any decoder's input buffer for 640 x 480.
        val oversized = StreamMessage.Frame(true, OVERSIZED_PTS, ByteArray(16 shl 20))
        checkDecodes(codecConfig, frames) { decoder ->
            assertFalse("the oversized frame is skipped, not thrown", decoder.decode(oversized))
        }
    }

    /**
     * Decodes [frames] after [first] has used the decoder, and checks the tested ones come out right:
     * the right size and timestamps, dark on the left and bright on the right.
     */
    private fun checkDecodes(
        codecConfig: StreamMessage.CodecConfig,
        frames: List<StreamMessage.Frame>,
        first: (FrameDecoder) -> Unit = {},
    ) {
        val sentPts = frames.map { it.presentationTimeUs }.toSet()
        val testedPts = frames.take(TESTED_FRAMES).map { it.presentationTimeUs }

        val decoded = CopyOnWriteArrayList<DecodedFrame>()
        val skippedPts = mutableListOf<Long>()
        FrameDecoder(StreamMessage.Config(width, height, 0), codecConfig) { decoded += it }.use { decoder ->
            first(decoder)
            frames.forEach {
                if (!decoder.decode(it)) skippedPts += it.presentationTimeUs
                Thread.sleep(DECODE_INTERVAL_MS)
            }
            val deadline = System.currentTimeMillis() + 3_000
            while (!decoded.map { it.presentationTimeUs }.containsAll(testedPts) && System.currentTimeMillis() < deadline) {
                Thread.sleep(20)
            }
        }

        val decodedPts = decoded.map { it.presentationTimeUs }
        assertTrue(
            "tested pts $testedPts, decoded $decodedPts, skipped $skippedPts",
            decodedPts.containsAll(testedPts),
        )
        for (frame in decoded) {
            assertEquals(width, frame.image.width)
            assertEquals(height, frame.image.height)
            assertTrue("pts ${frame.presentationTimeUs} was never sent", frame.presentationTimeUs in sentPts)
            val left = meanLuma(frame.image, 0 until width / 2)
            val right = meanLuma(frame.image, width / 2 until width)
            assertTrue("left mean Y $left should be below right mean Y $right", left < right)
        }
    }

    /**
     * Encodes frames, dark on the left half and bright on the right, at pts k x 33,333, until the
     * encoder has emitted [TESTED_FRAMES] + [TRAILING_FRAMES] of them; returns those in output order.
     * Feeding on past the tested frames is what pushes them out of an encoder that holds frames back.
     */
    private fun encodeFrames(): Pair<StreamMessage.CodecConfig, List<StreamMessage.Frame>> {
        val wanted = TESTED_FRAMES + TRAILING_FRAMES
        val codecConfig = AtomicReference<ByteArray?>()
        val frames = CopyOnWriteArrayList<StreamMessage.Frame>()
        val encoderError = AtomicReference<Exception?>()
        val encoder = H264Encoder(width, height, object : H264Encoder.Listener {
            override fun onCodecConfig(data: ByteArray) = codecConfig.set(data)

            override fun onFrame(isKeyframe: Boolean, presentationTimeUs: Long, data: ByteArray) {
                frames += StreamMessage.Frame(isKeyframe, presentationTimeUs, data)
            }

            override fun onError(error: Exception) = encoderError.set(error)
        })
        val image = halves()
        var submitted = 0
        try {
            while (frames.size < wanted && submitted < MAX_SUBMITTED && encoderError.get() == null) {
                encoder.encode(image, submitted * FRAME_INTERVAL_US)
                submitted++
                Thread.sleep(FRAME_INTERVAL_US / 1000)
            }
            // A slow encoder may still be finishing the frames it has.
            val deadline = System.currentTimeMillis() + 2_000
            while (frames.size < wanted && System.currentTimeMillis() < deadline) Thread.sleep(20)
        } finally {
            encoder.release()
        }
        assertNull("encoder reported an error: ${encoderError.get()}", encoderError.get())
        assertTrue(
            "encoder emitted ${frames.size} of $wanted frames from $submitted submitted: " +
                "pts ${frames.map { it.presentationTimeUs }}",
            frames.size >= wanted,
        )
        assertTrue("first frame must be a keyframe", frames.first().isKeyframe)
        val parameterSets = checkNotNull(codecConfig.get()) { "encoder sent no codec config" }
        return StreamMessage.CodecConfig(parameterSets) to frames.take(wanted)
    }

    private fun halves(): I420Frame {
        val y = ByteArray(width * height) { (if (it % width < width / 2) 40 else 200).toByte() }
        val chroma = width * height / 4
        return I420Frame(width, height, y, ByteArray(chroma) { 128.toByte() }, ByteArray(chroma) { 128.toByte() })
    }

    private fun meanLuma(image: I420Frame, columns: IntRange): Double {
        var sum = 0L
        for (row in 0 until image.height) {
            for (col in columns) sum += image.y[row * image.width + col].toInt() and 0xFF
        }
        return sum.toDouble() / (image.height * (columns.last - columns.first + 1))
    }

    private companion object {
        const val TESTED_FRAMES = 10

        /** More than the roughly three frames the Pixel 8a's codecs hold back. */
        const val TRAILING_FRAMES = 6

        /** Three seconds of video: far more than an encoder that drops or holds a few frames needs. */
        const val MAX_SUBMITTED = 90
        const val FRAME_INTERVAL_US = 33_333L

        /** Three frame intervals: room for the slowest image copy seen, about 50 ms for the first frame. */
        const val DECODE_INTERVAL_MS = 100L

        /** A timestamp no encoded frame has. */
        const val OVERSIZED_PTS = 999_999_999L
    }
}
