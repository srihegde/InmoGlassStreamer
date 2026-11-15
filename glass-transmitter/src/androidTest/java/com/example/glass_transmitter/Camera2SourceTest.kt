package com.example.glass_transmitter

import android.Manifest
import android.os.SystemClock
import android.util.Log
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import java.util.concurrent.CopyOnWriteArrayList
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith

/** Camera 0 on the real glasses: frames at the requested settings, and refusals for what it can't do. */
@RunWith(AndroidJUnit4::class)
class Camera2SourceTest {

    private val instrumentation = InstrumentationRegistry.getInstrumentation()
    private val messages = CopyOnWriteArrayList<StreamMessage>()
    private val errors = CopyOnWriteArrayList<String>()
    private val source = Camera2Source(instrumentation.targetContext, FrameTimingTracker())

    @Before
    fun grantCamera() {
        instrumentation.uiAutomation.grantRuntimePermission(instrumentation.targetContext.packageName, Manifest.permission.CAMERA)
    }

    @After
    fun release() {
        source.release()
    }

    @Test
    fun deliversFramesAtRequestedSettings() {
        for (settings in listOf(StreamSettings(640, 480, 30), StreamSettings(1280, 720, 30))) {
            val frames = capture(settings, CAPTURE_SECONDS)

            assertEquals(StreamMessage.Config(settings.width, settings.height, 0), messages.first())
            assertTrue("no codec config at $settings", messages.any { it is StreamMessage.CodecConfig })
            assertTrue("the first frame must be a keyframe", frames.first().isKeyframe)
            val pts = frames.map { it.presentationTimeUs }
            assertTrue("sensor timestamps must increase at $settings", pts.zipWithNext().all { (a, b) -> b > a })
            val ageUs = SystemClock.elapsedRealtimeNanos() / 1_000 - pts.last()
            assertTrue("pts must be on the elapsed-realtime clock (last frame ${ageUs}µs old)", ageUs in 0..1_000_000)

            val inWindow = pts.count { it - pts.first() < CAPTURE_SECONDS * 1_000_000L }
            val expected = CAPTURE_SECONDS * settings.fps
            val meanIntervalMs = (pts.last() - pts.first()) / 1_000.0 / (pts.size - 1)
            Log.i(TAG, "${settings.width}x${settings.height}@${settings.fps}: $inWindow of $expected frames in ${CAPTURE_SECONDS}s, mean interval ${"%.2f".format(meanIntervalMs)} ms")
            assertTrue("$inWindow of $expected frames at $settings", inWindow >= expected * 9 / 10)
        }
    }

    @Test
    fun rejectsUnofferedSize() {
        source.start(StreamSettings(width = 1000, height = 1000), { messages += it }, { errors += it })

        val deadline = SystemClock.elapsedRealtime() + 5_000
        while (errors.isEmpty() && SystemClock.elapsedRealtime() < deadline) Thread.sleep(20)

        assertEquals(listOf("camera 0 doesn't offer 1000×1000"), errors)
        assertTrue("no frames for refused settings", messages.none { it is StreamMessage.Frame })
    }

    @Test
    fun keyframesFollowTheInterval() {
        for (intervalMs in listOf(500, 1000)) {
            val frames = capture(StreamSettings(640, 480, 30, keyframeIntervalMs = intervalMs), CAPTURE_SECONDS)

            val keyIndices = frames.indices.filter { frames[it].isKeyframe }
            val gaps = keyIndices.zipWithNext { a, b -> b - a }
            val expected = intervalMs * 30 / 1000
            Log.i(TAG, "Keyframe interval $intervalMs ms: keyframes at frames $keyIndices of ${frames.size}, gaps $gaps")
            assertTrue("too few keyframes to measure: $keyIndices", gaps.size >= 2)
            assertTrue("gaps $gaps, expected about $expected", gaps.all { it in expected - 2..expected + 2 })
        }
    }

    /** Runs a capture for [seconds] after its first frame and returns its frames. */
    private fun capture(settings: StreamSettings, seconds: Int): List<StreamMessage.Frame> {
        messages.clear()
        errors.clear()
        source.start(settings, { messages += it }, { errors += it })
        val firstFrameDeadline = SystemClock.elapsedRealtime() + 10_000
        while (messages.none { it is StreamMessage.Frame } && errors.isEmpty() && SystemClock.elapsedRealtime() < firstFrameDeadline) {
            Thread.sleep(20)
        }
        Thread.sleep(seconds * 1_000L + 500)
        source.stop()
        // Let the last frames leave the encoder, then stop counting.
        Thread.sleep(300)
        assertEquals("camera errors at $settings", emptyList<String>(), errors)
        return messages.filterIsInstance<StreamMessage.Frame>().also { assertTrue("no frames at $settings", it.isNotEmpty()) }
    }

    private companion object {
        const val TAG = "Camera2SourceTest"
        const val CAPTURE_SECONDS = 5
    }
}
