package com.example.reconstruction.pipeline

import com.example.reconstruction.depth.DepthInput
import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.Framing
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Collections
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import kotlin.concurrent.thread

class ReconstructionPipelineTest {

    private class Recorder : PipelineListener {
        val fused: MutableList<FusedKeyframe> = Collections.synchronizedList(mutableListOf())
        val errors: MutableList<Throwable> = Collections.synchronizedList(mutableListOf())
        @Volatile var budgetReports = 0

        override fun onKeyframeFused(r: FusedKeyframe) {
            fused += r
        }

        override fun onBudgetReached() {
            budgetReports++
        }

        override fun onError(e: Throwable) {
            errors += e
        }
    }

    private val depth = FakeDepthModel()
    private val fusion = FakeFusion()
    private val recorder = Recorder()
    private val pipelines = mutableListOf<ReconstructionPipeline>()

    /** A 64 x 48 camera with TUM fr3's field of view. */
    private val intrinsics = StreamMessage.CameraIntrinsics(53.54f, 53.92f, 32.01f, 24.76f, null)
    private val frame = I420Frame(64, 48, ByteArray(64 * 48) { 100 }, ByteArray(32 * 24) { -128 }, ByteArray(32 * 24) { -128 })

    /** Keyframe [i] is at x = [i] metres. */
    private fun keyframe(i: Int) = Keyframe(frame, i * 33_333L, Pose(Vec3(i.toDouble(), 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0)))

    private fun pipeline(queueAll: Boolean) =
        ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, queueAll, recorder).also { pipelines += it }

    private fun fusedXs() = fusion.poses.map { it.position.x.toInt() }

    @After
    fun closePipelines() = pipelines.forEach(ReconstructionPipeline::close)

    @Test
    fun latestWinsWhileBusy() {
        val p = pipeline(queueAll = false)
        val accepted = Collections.synchronizedList(mutableListOf<Long>())
        p.onAccepted = { accepted += it.timestampUs }
        val gate = CountDownLatch(1).also { depth.gate = it }

        p.submit(keyframe(0))
        depth.awaitEntered()
        p.submit(keyframe(1))
        p.submit(keyframe(2))
        assertEquals(1, p.skippedCount)

        gate.countDown()
        p.drain()
        assertEquals(listOf(0, 2), fusedXs())
        assertEquals(listOf(0L, 2 * 33_333L), accepted)
        assertEquals(2, p.fusedCount)
        assertEquals(1, p.skippedCount)
    }

    @Test
    fun queueAllProcessesEveryKeyframeInOrder() {
        val p = pipeline(queueAll = true)
        val gate = CountDownLatch(1).also { depth.gate = it }
        for (i in 0 until 5) assertTrue(p.submit(keyframe(i)))
        gate.countDown()
        p.drain()
        assertEquals(listOf(0, 1, 2, 3, 4), fusedXs())
        assertEquals(listOf(0L, 1L, 2L, 3L, 4L), recorder.fused.map { it.keyframe.timestampUs / 33_333 })
        assertEquals(5, p.fusedCount)
        assertEquals(0, p.skippedCount)
    }

    @Test
    fun drainWaitsForIdle() {
        val p = pipeline(queueAll = true)
        val gate = CountDownLatch(1).also { depth.gate = it }
        p.submit(keyframe(0))
        p.submit(keyframe(1))
        val drained = CountDownLatch(1)
        thread { p.drain(); drained.countDown() }
        assertFalse("drain returned while a keyframe was in progress", drained.await(200, TimeUnit.MILLISECONDS))

        gate.countDown()
        assertTrue(drained.await(5, TimeUnit.SECONDS))
        assertEquals(2, p.fusedCount)
        assertEquals(listOf(0, 1), fusedXs())
    }

    @Test
    fun depthErrorReportedAndWorkerContinues() {
        val p = pipeline(queueAll = true)
        depth.failingCalls = 1
        p.submit(keyframe(0))
        p.submit(keyframe(1))
        p.drain()
        assertEquals("simulated depth failure", recorder.errors.single().message)
        assertEquals(listOf(1), fusedXs())
        assertEquals(1, p.fusedCount)
        assertEquals("chosen and never fused", 1, p.skippedCount)
    }

    @Test
    fun runningOutOfMemoryStopsTheModelGrowingAndTheWorkerCarriesOn() {
        // A thread that dies of an uncaught error takes an Android app with it.
        val uncaught = Collections.synchronizedList(mutableListOf<Throwable>())
        val previousHandler = Thread.getDefaultUncaughtExceptionHandler()
        Thread.setDefaultUncaughtExceptionHandler { _, e -> uncaught += e }
        try {
            val p = pipeline(queueAll = true)
            val gate = CountDownLatch(1).also { depth.gate = it }
            depth.outOfMemoryCalls = 1
            p.submit(keyframe(0))
            depth.awaitEntered()
            p.submit(keyframe(1))
            p.submit(keyframe(2))
            gate.countDown()

            val drained = CountDownLatch(1)
            thread(isDaemon = true) { p.drain(); drained.countDown() }
            assertTrue("the pipeline never became idle", drained.await(5, TimeUnit.SECONDS))
            assertEquals("nothing escaped the worker", emptyList<Throwable>(), uncaught.toList())
            assertEquals("out of memory counts as the memory budget", 1, recorder.budgetReports)
            assertTrue("it isn't a failed keyframe", recorder.errors.isEmpty())
            assertEquals(0, p.fusedCount)
            assertEquals("the one that ran out and the waiting ones are never fused", 3, p.skippedCount)
            assertFalse("and no more are taken", p.submit(keyframe(3)))
            assertEquals(1, depth.calls)
        } finally {
            Thread.setDefaultUncaughtExceptionHandler(previousHandler)
        }
    }

    @Test
    fun budgetReachedReportedOnce() {
        val p = pipeline(queueAll = true)
        fusion.budgetReached = true
        for (i in 0 until 3) p.submit(keyframe(i))
        p.drain()
        assertEquals(1, recorder.budgetReports)
        assertEquals(3, p.fusedCount)
    }

    @Test
    fun finishCurrentDropsWaiting() {
        val p = pipeline(queueAll = false)
        val gate = CountDownLatch(1).also { depth.gate = it }
        p.submit(keyframe(0))
        depth.awaitEntered()
        p.submit(keyframe(1))

        val finished = CountDownLatch(1)
        thread { p.finishCurrent(); finished.countDown() }
        assertFalse("finishCurrent returned while a keyframe was in progress", finished.await(200, TimeUnit.MILLISECONDS))
        gate.countDown()
        assertTrue(finished.await(5, TimeUnit.SECONDS))
        assertEquals(1, p.fusedCount)

        p.drain()
        assertEquals("the waiting keyframe is never processed", listOf(0), fusedXs())
        assertEquals(1, depth.calls)
    }

    @Test
    fun closingDepthModelWaitsForEstimateInProgress() {
        val p = pipeline(queueAll = false)
        val gate = CountDownLatch(1).also { depth.gate = it }
        p.submit(keyframe(0))
        depth.awaitEntered()

        val closed = CountDownLatch(1)
        thread { ReconstructionPipeline.closeDepthModel(depth); closed.countDown() }
        assertFalse("closed while estimate was running", closed.await(200, TimeUnit.MILLISECONDS))
        assertFalse(depth.closed)

        gate.countDown()
        assertTrue(closed.await(5, TimeUnit.SECONDS))
        assertTrue(depth.closed)
        assertFalse(depth.closedDuringEstimate)
    }

    @Test
    fun metricDepthUsesModelFocal() {
        val p = pipeline(queueAll = false)
        p.submit(keyframe(0))
        p.drain()
        // PAD scales the 64-pixel-wide frame by 448 / 64 = 7.
        val fxModel = intrinsics.fx * 7f
        assertEquals(fxModel, fusion.lastK!!.fx, 1e-3f)
        val centre = SIZE / 2 * SIZE + SIZE / 2
        assertEquals(2f * fxModel * DepthPreprocessor.NETWORK_FOCAL_SCALE / 1000f, fusion.lastDepth[centre], 1e-4f)
        assertEquals("rows above the picture are padding", 0f, fusion.lastDepth[SIZE / 2], 0f)
        assertEquals(1, fusion.filtered)
    }

    @Test
    fun depthStageScalesDepthBeforeMasking() {
        val stage = object : DepthStage {
            var seen = FloatArray(0)

            override fun beforeFusion(keyframe: Keyframe, input: DepthInput, metricDepth: FloatArray): Pair<Double, Double?> {
                seen = metricDepth.copyOf()
                return 1.5 to 1.4
            }
        }
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, false, recorder, stage).also { pipelines += it }
        p.submit(keyframe(0))
        p.drain()

        val metric = 2f * intrinsics.fx * 7f * DepthPreprocessor.NETWORK_FOCAL_SCALE / 1000f
        val centre = SIZE / 2 * SIZE + SIZE / 2
        assertEquals("the stage gets the unscaled depth", metric, stage.seen[centre], 1e-4f)
        assertEquals("and gets it before the padding is masked", metric, stage.seen[SIZE / 2], 1e-4f)
        assertEquals(1.5f * metric, fusion.lastDepth[centre], 1e-4f)
        assertEquals("padding is still masked", 0f, fusion.lastDepth[SIZE / 2], 0f)
        val fused = recorder.fused.single()
        assertEquals(1.5, fused.scaleApplied, 0.0)
        assertEquals(1.4, fused.perKeyframeScale!!, 0.0)
    }

    @Test
    fun depthTapSeesUnscaledDepth() {
        val stage = object : DepthStage {
            override fun beforeFusion(keyframe: Keyframe, input: DepthInput, metricDepth: FloatArray) = 2.0 to 1.9
        }
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, false, recorder, stage).also { pipelines += it }
        val tapped = Collections.synchronizedList(mutableListOf<Tapped>())
        p.depthTap = { keyframe, input, metricDepth, scaleApplied ->
            // The array is the pipeline's own and is scaled in place afterwards, so look now.
            tapped += Tapped(keyframe.timestampUs, input.intrinsics.fx, metricDepth.copyOf(), scaleApplied)
        }
        p.submit(keyframe(3))
        p.drain()

        val metric = 2f * intrinsics.fx * 7f * DepthPreprocessor.NETWORK_FOCAL_SCALE / 1000f
        val centre = SIZE / 2 * SIZE + SIZE / 2
        val t = tapped.single()
        assertEquals(3 * 33_333L, t.timestampUs)
        assertEquals(intrinsics.fx * 7f, t.fx, 1e-3f)
        assertEquals("the tap gets the metric depth before the scale", metric, t.depth[centre], 1e-4f)
        assertEquals("and before the padding is masked", metric, t.depth[SIZE / 2], 1e-4f)
        assertEquals(2.0, t.scaleApplied, 0.0)
        assertEquals("fusion gets the depth times the scale", 2f * metric, fusion.lastDepth[centre], 1e-4f)
    }

    @Test
    fun stopIntakeRefusesLaterKeyframesButFinishesTheOnesAlreadyAccepted() {
        val p = pipeline(queueAll = true)
        val gate = CountDownLatch(1).also { depth.gate = it }
        assertTrue(p.submit(keyframe(0)))
        depth.awaitEntered()
        assertTrue(p.submit(keyframe(1)))

        p.stopIntake()
        assertFalse("after the stop, a keyframe that was still being chosen is refused", p.submit(keyframe(2)))

        gate.countDown()
        p.drain()
        assertEquals("the keyframes accepted before the stop are fused, nothing after", listOf(0, 1), fusedXs())
        assertEquals(2, p.fusedCount)
        assertEquals("a refused keyframe was never submitted, so it isn't a skipped one", 0, p.skippedCount)
        assertFalse(p.submit(keyframe(3)))
        assertEquals(2, depth.calls)
    }

    @Test
    fun stopGrowingDropsTheWaitingKeyframesAndRefusesMore() {
        val p = pipeline(queueAll = true)
        val gate = CountDownLatch(1).also { depth.gate = it }
        assertTrue(p.submit(keyframe(0)))
        depth.awaitEntered()
        assertTrue(p.submit(keyframe(1)))
        assertTrue(p.submit(keyframe(2)))

        p.stopGrowing()
        assertFalse(p.submit(keyframe(3)))
        gate.countDown()
        p.drain()
        assertEquals("only the keyframe in progress is fused", listOf(0), fusedXs())
        assertEquals("the waiting ones count as skipped", 2, p.skippedCount)
        assertEquals(0, recorder.budgetReports)
    }

    private class Tapped(val timestampUs: Long, val fx: Float, val depth: FloatArray, val scaleApplied: Double)

    private companion object {
        const val SIZE = DepthPreprocessor.SIZE
    }

    @Test
    fun aHoldDecidesWhenAndAtWhichPoseKeyframesAreFused() {
        // Holds every keyframe until the third, then releases them all, moved 10 m along y; drops none.
        val held = mutableListOf<FusionHold.Ready>()
        val hold = object : FusionHold {
            override fun afterDepth(ready: FusionHold.Ready): FusionHold.Release {
                held += ready
                if (held.size < 3) return FusionHold.Release(emptyList())
                val out = held.map { r ->
                    val k = r.keyframe
                    FusionHold.Ready(Keyframe(k.frame, k.timestampUs, Pose(k.pose.position + Vec3(0.0, 10.0, 0.0), k.pose.rotation)), r.input, r.metricDepth, r.depthMs)
                }
                held.clear()
                return FusionHold.Release(out, dropped = 1)
            }
        }
        val stages = Collections.synchronizedList(mutableListOf<Pair<Long, KeyframeStage>>())
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, queueAll = true, listener = recorder, hold = hold).also { pipelines += it }
        p.onStage = { k, stage -> stages += k.timestampUs to stage }
        for (i in 0 until 2) p.submit(keyframe(i))
        p.drain()
        assertEquals("held: depth only", 0, fusion.poses.size)
        assertEquals(List(2) { KeyframeStage.DEPTH_DONE }, stages.map { it.second })

        p.submit(keyframe(2))
        p.drain()
        assertEquals(listOf(0, 1, 2), fusedXs())
        assertTrue(fusion.poses.all { it.position.y == 10.0 })
        assertEquals(listOf(0L, 33_333L, 66_666L), recorder.fused.map { it.keyframe.timestampUs })
        assertEquals(3, p.fusedCount)
        assertEquals("what the hold dropped", 1, p.skippedCount)
        // Each keyframe's stages stay in order: depth when it was measured, the rest when it was fused.
        for (i in 0 until 3) {
            assertEquals(KeyframeStage.values().toList(), stages.filter { it.first == i * 33_333L }.map { it.second })
        }
    }

    /** Holds every keyframe until the third, then releases all three; [dropHeld] forgets what it holds. */
    private class HoldThree : FusionHold {
        val kept = mutableListOf<FusionHold.Ready>()

        override val held: Int get() = kept.size

        override fun afterDepth(ready: FusionHold.Ready): FusionHold.Release {
            kept += ready
            if (kept.size < 3) return FusionHold.Release(emptyList())
            return FusionHold.Release(kept.toList()).also { kept.clear() }
        }

        override fun dropHeld(): Int = kept.size.also { kept.clear() }
    }

    @Test
    fun aReleasedBatchGoesOnPastAKeyframeThatFails() {
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, queueAll = true, listener = recorder, hold = HoldThree()).also { pipelines += it }
        p.depthTap = { k, _, _, _ -> if (k.timestampUs == 33_333L) throw IllegalStateException("simulated fusion failure") }
        for (i in 0 until 3) p.submit(keyframe(i))
        p.drain()
        assertEquals("the failing keyframe alone is lost", listOf(0, 2), fusedXs())
        assertEquals("simulated fusion failure", recorder.errors.single().message)
        assertEquals(2, p.fusedCount)
        assertEquals("chosen and never fused", 1, p.skippedCount)
    }

    @Test
    fun aBatchCutShortByClosingCountsTheRestAsSkipped() {
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, queueAll = true, listener = recorder, hold = HoldThree())
        val inFirst = CountDownLatch(1)
        val release = CountDownLatch(1)
        p.depthTap = { k, _, _, _ ->
            if (k.timestampUs == 0L) {
                inFirst.countDown()
                assertTrue(release.await(5, TimeUnit.SECONDS))
            }
        }
        for (i in 0 until 3) p.submit(keyframe(i))
        assertTrue(inFirst.await(5, TimeUnit.SECONDS))
        val closing = thread { p.close() }
        // close() marks the pipeline closed, then waits for the worker.
        val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5)
        while (closing.state != Thread.State.WAITING) {
            assertTrue("close never waited for the worker", System.nanoTime() < deadline)
            Thread.sleep(1)
        }
        release.countDown()
        closing.join(5_000)
        assertEquals(1, p.fusedCount)
        assertEquals("the two after it", 2, p.skippedCount)
    }

    @Test
    fun aBatchCutShortByRunningOutOfMemoryCountsItAndTheRestAsSkipped() {
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, queueAll = true, listener = recorder, hold = HoldThree()).also { pipelines += it }
        p.depthTap = { k, _, _, _ -> if (k.timestampUs == 33_333L) throw OutOfMemoryError("simulated") }
        for (i in 0 until 3) p.submit(keyframe(i))
        p.drain()
        assertEquals(listOf(0), fusedXs())
        assertEquals(1, recorder.budgetReports)
        assertEquals("the one that ran out and the one after it", 2, p.skippedCount)
        assertEquals(0, p.pendingCount)
    }

    @Test
    fun keyframesStillHeldWhenTheCaptureEndsCountAsSkipped() {
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, queueAll = true, listener = recorder, hold = HoldThree()).also { pipelines += it }
        for (i in 0 until 5) p.submit(keyframe(i))
        p.drain()
        assertEquals("two held", 2, p.pendingCount)
        p.dropHeld()
        assertEquals("not before intake has stopped", 0, p.skippedCount)
        p.stopIntake()
        p.drain()
        p.dropHeld()
        assertEquals(3, p.fusedCount)
        assertEquals("the two held", 2, p.skippedCount)
        p.dropHeld()
        assertEquals("counted once", 2, p.skippedCount)
    }

    @Test
    fun pendingCountsAReleasedBatchUntilEachOfItsKeyframesIsFused() {
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, queueAll = true, listener = recorder, hold = HoldThree()).also { pipelines += it }
        val inSecond = CountDownLatch(1)
        val release = CountDownLatch(1)
        p.depthTap = { k, _, _, _ ->
            if (k.timestampUs == 33_333L) {
                inSecond.countDown()
                assertTrue(release.await(5, TimeUnit.SECONDS))
            }
        }
        for (i in 0 until 4) p.submit(keyframe(i))
        assertTrue(inSecond.await(5, TimeUnit.SECONDS))
        // Keyframe 0 is fused, 1 is being fused, 2 waits its turn in the batch, 3 waits to be taken.
        assertEquals(1, p.fusedCount)
        assertEquals(0, p.skippedCount)
        assertEquals("every keyframe once", 3, p.pendingCount)
        release.countDown()
        p.drain()
        assertEquals(3, p.fusedCount)
        assertEquals("keyframe 3, held", 1, p.pendingCount)
        assertEquals(4, p.fusedCount + p.skippedCount + p.pendingCount)
    }

    @Test
    fun runningOutOfMemoryInTheListenerSkipsTheRestOfTheBatch() {
        val listener = object : PipelineListener {
            var calls = 0
            val budget = CountDownLatch(1)
            override fun onKeyframeFused(r: FusedKeyframe) {
                if (++calls == 2) throw OutOfMemoryError("simulated, while showing the model")
            }
            override fun onBudgetReached() = budget.countDown()
            override fun onError(e: Throwable) = throw AssertionError("not a failed keyframe", e)
        }
        val p = ReconstructionPipeline(depth, fusion, intrinsics, Framing.PAD, queueAll = true, listener = listener, hold = HoldThree()).also { pipelines += it }
        for (i in 0 until 3) p.submit(keyframe(i))
        p.drain()
        assertTrue(listener.budget.await(5, TimeUnit.SECONDS))
        assertEquals("the second is fused; the third isn't tried", listOf(0, 1), fusedXs())
        assertEquals(2, p.fusedCount)
        assertEquals(1, p.skippedCount)
        assertEquals(0, p.pendingCount)
        assertFalse("and no more are taken", p.submit(keyframe(3)))
    }
}
