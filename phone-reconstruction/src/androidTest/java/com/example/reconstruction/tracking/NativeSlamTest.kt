package com.example.reconstruction.tracking

import android.content.res.AssetManager
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.os.Debug
import android.os.SystemClock
import android.util.Log
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import com.example.reconstruction.link.ImuMeasurement
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import org.junit.runner.RunWith
import java.io.File
import java.util.Locale

/**
 * Runs ORB-SLAM3 through [NativeSlam] on a EuRoC V1_01_easy segment, in real time. The segment is made
 * by tools/replay/make_slam_test_assets.py into src/androidTest/assets/euroc (not in git).
 *
 * The instrumentation argument frameStep (am instrument -e frameStep 2) feeds every n-th frame only,
 * at the camera's rate divided by n, to measure tracking with the frame rate decimated.
 */
@RunWith(AndroidJUnit4::class)
class NativeSlamTest {
    private val instrumentation = InstrumentationRegistry.getInstrumentation()
    private val app = instrumentation.targetContext
    private val testAssets = instrumentation.context.assets

    @Test
    fun tracksEurocSegmentInRealTime() {
        val step = InstrumentationRegistry.getArguments().getString("frameStep")?.toInt() ?: 1
        val segment = EurocSegment.read(testAssets)
        val installStart = SystemClock.elapsedRealtimeNanos()
        val vocabulary = OrbVocabulary.install(app)
        val installMs = msSince(installStart)
        val settings = copySettings(step)
        val fed = segment.frames.indices.filter { it % step == 0 }
        val heapBefore = Debug.getNativeHeapAllocatedSize()

        val createStart = SystemClock.elapsedRealtimeNanos()
        val results = ArrayList<TrackResult>()
        val memory: String
        NativeSlam(vocabulary.path, settings.path).use { slam ->
            val createMs = msSince(createStart)
            Log.i(TAG, "Vocabulary copy %.0f ms (0 if already in filesDir); NativeSlam created (vocabulary + setup) in %.0f ms; native heap +%d MB"
                .format(Locale.ROOT, installMs, createMs, (Debug.getNativeHeapAllocatedSize() - heapBefore) shr 20))
            val decoder = FrameDecoder()
            // Frame i is due at runStart + (t_i - t_0); reading and decoding it count against its time.
            val runStart = SystemClock.elapsedRealtimeNanos()
            for ((n, i) in fed.withIndex()) {
                val dueNs = runStart + ((segment.frames[i].tSec - segment.t0) * 1e9).toLong()
                val waitMs = (dueNs - SystemClock.elapsedRealtimeNanos()) / 1_000_000
                if (waitMs > 0) Thread.sleep(waitMs)
                val gray = decoder.decode(testAssets, segment.frames[i].asset)
                val imu = segment.imuBetween(fed.getOrNull(n - 1), i)
                results.add(slam.track(gray, decoder.width, decoder.height, segment.frames[i].tSec, imu))
            }
            memory = memoryReport(heapBefore)
        }

        val t = fed.map { segment.frames[it].tSec - segment.t0 }
        val hasPose = results.indexOfFirst { it.state == TrackState.INITIALISING || it.state == TrackState.TRACKING }
        val tracking = results.indexOfFirst { it.state == TrackState.TRACKING }
        val after = if (tracking >= 0) results.subList(tracking, results.size) else emptyList()
        val trackingShare = after.count { it.state == TrackState.TRACKING }.toDouble() / after.size.coerceAtLeast(1)
        val ms = results.map { it.trackMs }
        val msFromPose = if (hasPose >= 0) ms.subList(hasPose, ms.size) else emptyList()
        val msTracking = results.filter { it.state == TrackState.TRACKING }.map { it.trackMs }
        Log.i(TAG, "%d frames (%.1f s, every %d): first pose at %.2f s, TRACKING from %.2f s, %.1f%% TRACKING after that"
            .format(Locale.ROOT, results.size, t.last(), step, t.getOrElse(hasPose) { -1.0 }, t.getOrElse(tracking) { -1.0 }, 100 * trackingShare))
        Log.i(TAG, "trackMs, all frames: mean %.1f, p95 %.1f, max %.1f; from the first pose: mean %.1f, p95 %.1f; TRACKING frames (%d): mean %.1f, p95 %.1f"
            .format(
                Locale.ROOT, ms.average(), percentile(ms, 0.95), ms.max(), msFromPose.average(), percentile(msFromPose, 0.95),
                msTracking.size, msTracking.average(), percentile(msTracking, 0.95),
            ))
        Log.i(TAG, "States: %s".format(Locale.ROOT, results.groupingBy { it.state }.eachCount()))
        Log.i(TAG, memory)
        writeTrajectory(fed.map { segment.frames[it].tSec }, results)

        assertTrue("no pose within 5 s of data (first at ${t.getOrNull(hasPose)} s)", hasPose >= 0 && t[hasPose] <= 5.0)
        assertTrue("never reached TRACKING (VIBA 2) in the segment", tracking >= 0)
        assertTrue("only ${100 * trackingShare}% of frames TRACKING after the first", trackingShare >= 0.90)
        assertTrue("TRACKING without a pose", results.none { it.state == TrackState.TRACKING && it.cameraToWorld == null })
    }

    @Test
    fun tracksEurocSegmentWithTheCameraOnly() {
        val segment = EurocSegment.read(testAssets)
        val vocabulary = OrbVocabulary.install(app).path
        // Monocular mode reads no IMU keys, so the monocular-inertial settings serve as they are.
        val settings = copySettings(1).path
        val decoder = FrameDecoder()
        val results = ArrayList<TrackResult>()
        NativeSlam(vocabulary, settings, TrackingMode.CAMERA).use { slam ->
            val runStart = SystemClock.elapsedRealtimeNanos()
            for (i in segment.frames.indices) {
                val dueNs = runStart + ((segment.frames[i].tSec - segment.t0) * 1e9).toLong()
                val waitMs = (dueNs - SystemClock.elapsedRealtimeNanos()) / 1_000_000
                if (waitMs > 0) Thread.sleep(waitMs)
                val gray = decoder.decode(testAssets, segment.frames[i].asset)
                // The IMU is passed as the app does; a camera-only tracker ignores it.
                results.add(slam.track(gray, decoder.width, decoder.height, segment.frames[i].tSec, segment.imuBetween(if (i == 0) null else i - 1, i)))
            }
        }

        val t = segment.frames.map { it.tSec - segment.t0 }
        val tracking = results.indexOfFirst { it.state == TrackState.TRACKING }
        val after = if (tracking >= 0) results.subList(tracking, results.size) else emptyList()
        val trackingShare = after.count { it.state == TrackState.TRACKING }.toDouble() / after.size.coerceAtLeast(1)
        val tracked = results.filter { it.state == TrackState.TRACKING }
        val pointCounts = tracked.map { (it.trackedPoints?.size ?: 0) / 3 }
        val msTracking = tracked.map { it.trackMs }
        Log.i(TAG, "Camera only: %d frames, TRACKING from %.2f s, %.1f%% TRACKING after that; states %s"
            .format(Locale.ROOT, results.size, t.getOrElse(tracking) { -1.0 }, 100 * trackingShare, results.groupingBy { it.state }.eachCount()))
        Log.i(TAG, "Camera only: tracked points per TRACKING frame: median %d, min %d; trackMs mean %.1f, p95 %.1f"
            .format(Locale.ROOT, pointCounts.sorted().getOrElse(pointCounts.size / 2) { 0 }, pointCounts.minOrNull() ?: 0, msTracking.average(), percentile(msTracking, 0.95)))

        assertTrue("never TRACKING within 5 s of data (first at ${t.getOrNull(tracking)} s)", tracking >= 0 && t[tracking] <= 5.0)
        assertTrue("only ${100 * trackingShare}% of frames TRACKING after the first", trackingShare >= 0.90)
        assertTrue("no INITIALISING without an IMU", results.none { it.state == TrackState.INITIALISING })
        assertTrue("a TRACKING frame without its points", tracked.all { it.trackedPoints != null })
        assertTrue("too few tracked points for a scale sample", pointCounts.sorted()[pointCounts.size / 2] >= DepthScale.MIN_POINTS)
        // Keypoints are undistorted, so near the edges of EuRoC's wide lens they can land outside the
        // image (DepthScale skips those); a gross error would put them far outside.
        var outside = 0
        var all = 0
        for (r in tracked) {
            val p = r.trackedPoints!!
            assertTrue("at most 1000 points", p.size / 3 <= 1000)
            for (k in 0 until p.size / 3) {
                val u = p[3 * k]
                val v = p[3 * k + 1]
                assertTrue("a point behind the camera", p[3 * k + 2] > 0f)
                assertTrue("a keypoint far outside the image: $u, $v", u > -0.5f * decoder.width && u < 1.5f * decoder.width && v > -0.5f * decoder.height && v < 1.5f * decoder.height)
                all++
                if (u < 0f || u >= decoder.width || v < 0f || v >= decoder.height) outside++
            }
        }
        Log.i(TAG, "Camera only: %d of %d tracked keypoints (undistorted) fall outside the image".format(Locale.ROOT, outside, all))
        assertTrue("most keypoints are inside the image", outside < all / 10)
        assertTrue("an untracked frame with points", results.filter { it.state != TrackState.TRACKING }.all { it.trackedPoints == null })
    }

    @Test
    fun closeReleasesNativeState() {
        val segment = EurocSegment.read(testAssets)
        val vocabulary = OrbVocabulary.install(app).path
        val settings = copySettings(1).path
        val decoder = FrameDecoder()
        // In real time, as the camera would send them, so local mapping keeps up and builds the map.
        fun feed(slam: Tracker, frames: Int): List<TrackResult> {
            val runStart = SystemClock.elapsedRealtimeNanos()
            return (0 until frames).map { i ->
                val dueNs = runStart + ((segment.frames[i].tSec - segment.t0) * 1e9).toLong()
                val waitMs = (dueNs - SystemClock.elapsedRealtimeNanos()) / 1_000_000
                if (waitMs > 0) Thread.sleep(waitMs)
                val gray = decoder.decode(testAssets, segment.frames[i].asset)
                slam.track(gray, decoder.width, decoder.height, segment.frames[i].tSec, segment.imuBetween(if (i == 0) null else i - 1, i))
            }
        }

        val heapBefore = Debug.getNativeHeapAllocatedSize()
        val first = NativeSlam(vocabulary, settings)
        // About 6 s of data: past visual initialisation (about 2 s in), so close() destroys a map with
        // keyframes and map points, and local mapping's thread has work in hand.
        val firstResults = feed(first, POPULATED_FRAMES)
        val heapOpen = Debug.getNativeHeapAllocatedSize()
        Log.i(TAG, "Before close: %d frames, states %s, map %d"
            .format(Locale.ROOT, firstResults.size, firstResults.groupingBy { it.state }.eachCount(), firstResults.last().mapId))
        assertTrue("the first instance never made a map", firstResults.any { it.cameraToWorld != null })
        first.close()
        first.close()
        val heapClosed = Debug.getNativeHeapAllocatedSize()
        Log.i(TAG, "Native heap: %d MB before, %d MB open, %d MB after close"
            .format(Locale.ROOT, heapBefore shr 20, heapOpen shr 20, heapClosed shr 20))
        try {
            first.track(ByteArray(decoder.width * decoder.height), decoder.width, decoder.height, 0.0, emptyList())
            fail("track after close must throw")
        } catch (expected: IllegalStateException) {
        }
        // The vocabulary alone is hundreds of MB; most of what was allocated must be freed.
        assertTrue("close freed too little native memory", heapClosed - heapBefore < (heapOpen - heapBefore) / 4)

        NativeSlam(vocabulary, settings).use { second ->
            val results = feed(second, 20)
            // ORB-SLAM3's static ids start again: the second instance's first map is map 0 too.
            assertEquals(0, results.last().mapId)
            assertNotEquals(TrackState.LOST, results.last().state)
        }
    }

    @Test
    fun onlyOneOpenAtATime() {
        val vocabulary = OrbVocabulary.install(app).path
        val settings = copySettings(1).path
        NativeSlam(vocabulary, settings).use {
            try {
                NativeSlam(vocabulary, settings)
                fail("a second open NativeSlam must be refused")
            } catch (expected: IllegalStateException) {
            }
        }
    }

    /** The segment's settings, copied to cacheDir, with the frame rate divided by [step]. */
    private fun copySettings(step: Int): File {
        val text = testAssets.open("euroc/settings.yaml").bufferedReader().use { it.readText() }
        val fps = Regex("^Camera\\.fps:\\s*(\\d+)", RegexOption.MULTILINE)
        val rate = fps.find(text)?.groupValues?.get(1)?.toInt() ?: error("No Camera.fps in the settings")
        val file = File(app.cacheDir, "settings.yaml")
        file.writeText(fps.replace(text, "Camera.fps: ${rate / step}"))
        return file
    }

    /** Each frame's time, state, map and pose, for scoring on the Mac (adb pull from the app's external files). */
    private fun writeTrajectory(times: List<Double>, results: List<TrackResult>) {
        val file = File(app.getExternalFilesDir(null), "native_slam_euroc.txt")
        file.printWriter().use { out ->
            out.println("# t state mapId trackMs tx ty tz qx qy qz qw (camera-to-world, re-anchored)")
            for ((i, r) in results.withIndex()) {
                val p = r.cameraToWorld
                val pose = if (p == null) "" else " %.6f %.6f %.6f %.7f %.7f %.7f %.7f".format(
                    Locale.ROOT, p.position.x, p.position.y, p.position.z, p.rotation.x, p.rotation.y, p.rotation.z, p.rotation.w,
                )
                out.println("%.6f %s %d %.2f%s".format(Locale.ROOT, times[i], r.state, r.mapId, r.trackMs, pose))
            }
        }
        Log.i(TAG, "Wrote $file")
    }

    /** Peak and current resident memory of the process, from /proc/self/status, and the native heap. */
    private fun memoryReport(heapBefore: Long): String {
        val status = File("/proc/self/status").readLines()
        fun field(name: String) = status.firstOrNull { it.startsWith("$name:") }?.substringAfter(':')?.trim() ?: "?"
        return "Memory while open: VmHWM ${field("VmHWM")}, VmRSS ${field("VmRSS")}, native heap +%d MB"
            .format(Locale.ROOT, (Debug.getNativeHeapAllocatedSize() - heapBefore) shr 20)
    }

    private fun msSince(startNs: Long) = (SystemClock.elapsedRealtimeNanos() - startNs) / 1e6

    private fun percentile(values: List<Double>, p: Double): Double {
        if (values.isEmpty()) return 0.0
        val sorted = values.sorted()
        return sorted[minOf(sorted.size - 1, (p * (sorted.size - 1) + 0.5).toInt())]
    }

    /** Decodes the 8-bit grayscale PNG frames into a reused buffer. */
    private class FrameDecoder {
        var width = 0
            private set
        var height = 0
            private set
        private var pixels = IntArray(0)
        private val options = BitmapFactory.Options().apply { inPreferredConfig = Bitmap.Config.ARGB_8888 }

        fun decode(assets: AssetManager, asset: String): ByteArray {
            val bitmap = assets.open(asset).use { BitmapFactory.decodeStream(it, null, options) }
                ?: throw IllegalStateException("Can't decode $asset")
            width = bitmap.width
            height = bitmap.height
            if (pixels.size != width * height) pixels = IntArray(width * height)
            bitmap.getPixels(pixels, 0, width, 0, 0, width, height)
            bitmap.recycle()
            // Gray, so red, green and blue are equal.
            return ByteArray(pixels.size) { (pixels[it] shr 16).toByte() }
        }
    }

    private class Frame(val tSec: Double, val asset: String)

    /** The test segment: frames in time order, and the IMU readings as ORB-SLAM3's EuRoC example feeds them. */
    private class EurocSegment(val frames: List<Frame>, private val imu: List<ImuMeasurement>) {
        val t0 = frames.first().tSec

        private val firstReading = imu.indexOfLast { it.tSec <= t0 }.coerceAtLeast(0)

        /**
         * The readings for frame [i] when the frame fed before it was [previous]: none for the first frame
         * fed, then those after the previous frame up to this one (after the segment's first frame, from
         * the last reading at or before it, as ORB-SLAM3's EuRoC example does).
         */
        fun imuBetween(previous: Int?, i: Int): List<ImuMeasurement> {
            if (previous == null) return emptyList()
            val from = if (previous == 0) firstReading else imu.indexOfFirst { it.tSec > frames[previous].tSec }
            val to = imu.indexOfLast { it.tSec <= frames[i].tSec }
            return if (from < 0 || to < from) emptyList() else imu.subList(from, to + 1)
        }

        companion object {
            fun read(assets: AssetManager): EurocSegment {
                val names = assets.list("euroc/frames")?.filter { it.endsWith(".png") }.orEmpty()
                check(names.isNotEmpty()) { "No test frames: run tools/replay/make_slam_test_assets.py" }
                val frames = names.map { Frame(it.removeSuffix(".png").toLong() / 1e9, "euroc/frames/$it") }.sortedBy { it.tSec }
                val imu = assets.open("euroc/imu.csv").bufferedReader().useLines { lines ->
                    lines.filter { it.isNotBlank() && !it.startsWith("#") }.map { line ->
                        val v = line.split(',')
                        // EuRoC's columns: t (ns), gyro x y z, accel x y z.
                        ImuMeasurement(
                            v[0].trim().toLong() / 1e9,
                            ax = v[4].trim().toFloat(), ay = v[5].trim().toFloat(), az = v[6].trim().toFloat(),
                            gx = v[1].trim().toFloat(), gy = v[2].trim().toFloat(), gz = v[3].trim().toFloat(),
                        )
                    }.toList()
                }
                return EurocSegment(frames, imu)
            }
        }
    }

    private companion object {
        const val TAG = "NativeSlamTest"

        /** Frames fed to the first instance in [closeReleasesNativeState]: 6 s at 20 Hz. */
        const val POPULATED_FRAMES = 120
    }
}
