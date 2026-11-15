package com.example.reconstruction.capture

import com.example.reconstruction.calibration.CalibrationFixtures
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.link.ImuMeasurement
import com.example.reconstruction.tracking.FusionGate
import com.example.reconstruction.tracking.MapMerge
import com.example.reconstruction.tracking.TrackResult
import com.example.reconstruction.tracking.TrackState
import com.example.reconstruction.tracking.Tracker
import com.example.reconstruction.tracking.TrackingMode
import com.example.reconstruction.video.DecodedFrame
import com.example.streamcore.I420Frame
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Collections
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Semaphore
import java.util.concurrent.TimeUnit

/** [CaptureTracking] on its own, with a tracker that tracks every frame. */
class CaptureTrackingTest {
    private val ms = 1_000_000L
    private val calibration = CalibrationFixtures.calibration().copy(width = 64, height = 48, timeOffsetS = 0.0)
    private val results = Semaphore(0)
    private val tracking = CaptureTracking(
        trackerFactory = { _, _, _ -> MergingTracker() },
        findCalibration = { _, _, _ -> null },
        nanoClock = System::nanoTime,
        onTrackResult = { _, _ -> results.release() },
    )

    @After
    fun closeTracking() = tracking.close()

    private fun frameMs(i: Int) = 1_000L + 50L * i

    /** Every frame TRACKING in map 0; frame [MERGE_FRAME] also reports a merge. */
    private class MergingTracker : Tracker {
        override fun track(gray: ByteArray, width: Int, height: Int, tSec: Double, imu: List<ImuMeasurement>): TrackResult {
            val index = (((tSec * 1_000).toLong() - 1_000) / 50).toInt()
            val merge = if (index == MERGE_FRAME) MapMerge(1, 0) else null
            return TrackResult(TrackState.TRACKING, Pose(Vec3(0.2 * index, 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0)), 0, 25.0, null, merge = merge)
        }

        override fun reset() = Unit
        override val worldUp = Vec3(0.0, 0.0, 1.0)
        override fun close() = Unit
    }

    private class RecordingListener(private val onMerge: () -> Unit) : CaptureTracking.Listener {
        val gates: MutableList<Pair<FusionGate, Boolean>> = Collections.synchronizedList(mutableListOf())
        override fun onGate(gate: FusionGate, forGood: Boolean) {
            gates += gate to forGood
        }
        override fun onFirstTracked(worldUp: Vec3) = Unit
        override fun onMapMerged(merge: MapMerge) = onMerge()
        override fun onPoseFused(pose: Pose) = Unit
        override fun onOpenFailed(reason: String) = throw AssertionError("The tracker should open: $reason")
    }

    private fun imu(fromMs: Long, toMs: Long) = StreamMessage.ImuBatch(
        (fromMs..toMs step 5).flatMap { t ->
            listOf(ImuSample(ImuKind.GYRO, t * ms, 0f, 0f, 0f), ImuSample(ImuKind.ACCEL, t * ms, 0f, 0f, 9.8f))
        },
    )

    private fun frame(i: Int) =
        DecodedFrame(I420Frame(64, 48, ByteArray(64 * 48) { (it + i).toByte() }, ByteArray(32 * 24) { -128 }, ByteArray(32 * 24) { -128 }), frameMs(i) * 1_000)

    @Test
    fun anOldTrackersGateIsNotReportedAfterAClockJumpRestartHasReplacedIt() {
        val inWindow = CountDownLatch(1)
        val restarted = CountDownLatch(1)
        // The merge is reported after the worker checked that its pipeline is current, and before it reports its gate.
        val listener = RecordingListener {
            inWindow.countDown()
            assertTrue("the test never restarted the tracker", restarted.await(5, TimeUnit.SECONDS))
        }
        val run = tracking.start(CaptureTracking.Plan(calibration, 15, TrackingMode.CAMERA_IMU), 0L, listener)
        val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5)
        while (run.pipeline == null) {
            assertTrue("the tracker never opened", System.nanoTime() < deadline)
            Thread.sleep(2)
        }

        run.onImu(imu(900, frameMs(0) + 10))
        for (i in 0 until MERGE_FRAME) {
            if (i > 0) run.onImu(imu(frameMs(i - 1) + 15, frameMs(i) + 10))
            assertTrue(run.track(frame(i)))
            assertTrue("frame $i was tracked", results.tryAcquire(5, TimeUnit.SECONDS))
        }
        assertEquals("fusion opened", FusionGate.OPEN to false, listener.gates.last())

        run.onImu(imu(frameMs(MERGE_FRAME - 1) + 15, frameMs(MERGE_FRAME) + 10))
        run.track(frame(MERGE_FRAME))
        assertTrue("the worker reached the merge", inWindow.await(5, TimeUnit.SECONDS))
        // The glasses rebooted: their IMU clock starts again. Fusion had opened, so the new tracker stays paused.
        run.onImu(imu(0, 10))
        assertEquals(FusionGate.PAUSED_NEW_MAP to true, listener.gates.last())
        restarted.countDown()
        assertTrue("the old worker finished the frame", results.tryAcquire(5, TimeUnit.SECONDS))

        assertEquals("the old worker's OPEN is stale", FusionGate.PAUSED_NEW_MAP to true, listener.gates.last())
        run.stop()
    }

    private companion object {
        const val MERGE_FRAME = 8
    }
}
