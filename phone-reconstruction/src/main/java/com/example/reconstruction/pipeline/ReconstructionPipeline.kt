package com.example.reconstruction.pipeline

import android.util.Log
import com.example.reconstruction.depth.DepthInput
import com.example.reconstruction.depth.DepthModel
import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.Framing
import com.example.reconstruction.fusion.BlockPoints
import com.example.reconstruction.fusion.Fusion
import com.example.reconstruction.geometry.Pose
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import java.io.Closeable
import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock

/** A frame chosen for fusion, and where the camera was at its [timestampUs]. */
class Keyframe(val frame: I420Frame, val timestampUs: Long, val pose: Pose)

/** How long each stage took for one keyframe, in milliseconds. */
data class StageTimings(val depthMs: Long, val alignMs: Long, val fuseMs: Long, val extractMs: Long)

/**
 * One keyframe's result: the points of every block it changed (a block with no points has lost
 * them), the scale its depth was multiplied by, and the scale measured on this keyframe alone, if any.
 */
class FusedKeyframe(
    val keyframe: Keyframe,
    val changedBlocks: List<BlockPoints>,
    val scaleApplied: Double,
    val perKeyframeScale: Double?,
    val timings: StageTimings,
)

/** Hears from the pipeline, on its worker thread. */
interface PipelineListener {
    fun onKeyframeFused(r: FusedKeyframe)

    /**
     * Fusion has reached its memory budget, or a keyframe ran out of Java heap: the model stops growing
     * (after running out of heap the pipeline takes no more keyframes, see [ReconstructionPipeline.stopGrowing]).
     * Called once.
     */
    fun onBudgetReached()

    /** A keyframe failed (other than by running out of memory); the worker carries on with the next one. */
    fun onError(e: Throwable)
}

/** A step between depth estimation and fusion that may rescale the depth (scale alignment). */
interface DepthStage {
    /**
     * Returns the scale to multiply [metricDepth] by, and the scale measured on this keyframe alone
     * (null if it couldn't be measured). [metricDepth] is the model's depth in metres, before any
     * masking or filtering. Called on the worker thread.
     */
    fun beforeFusion(keyframe: Keyframe, input: DepthInput, metricDepth: FloatArray): Pair<Double, Double?>
}

/**
 * Turns keyframes into fused geometry on one worker thread of its own: depth, metric scale, the
 * optional [alignment], masking, filtering, fusion and point extraction, one keyframe at a time.
 * Callers never wait for it: [submit] returns at once. While the worker is busy, a newer keyframe
 * replaces one that is still waiting (counted in [skippedCount]), unless [queueAll] is set, when
 * every keyframe waits its turn, in order.
 *
 * The [depth] model may be shared with a pipeline that is still closing down. It isn't thread-safe,
 * so calls to it are serialised on the model itself, and [closeDepthModel] closes it under the same
 * monitor. [fusion] is this pipeline's alone while it runs. Neither is closed by [close].
 */
class ReconstructionPipeline(
    private val depth: DepthModel,
    private val fusion: Fusion,
    private val intrinsics: StreamMessage.CameraIntrinsics,
    private val framing: Framing,
    private val queueAll: Boolean,
    private val listener: PipelineListener,
    private val alignment: DepthStage? = null,
) : Closeable {

    /** Called on the worker when it starts on a keyframe, before any of its stages. */
    @Volatile var onAccepted: ((Keyframe) -> Unit)? = null

    /**
     * Called on the worker once alignment has decided the scale and before the depth is multiplied by
     * it: [metricDepth] is the unscaled metric depth, which the pipeline goes on to change in place, so
     * copy what you keep. If it throws, the keyframe fails. For developer tools (see DepthDumper).
     */
    @Volatile var depthTap: ((keyframe: Keyframe, input: DepthInput, metricDepth: FloatArray, scaleApplied: Double) -> Unit)? = null

    private val lock = ReentrantLock()
    private val changed = lock.newCondition()

    // Guarded by lock.
    private val waiting = ArrayDeque<Keyframe>()
    private var busy = false
    private var closed = false
    private var intakeStopped = false
    private var fused = 0
    private var skipped = 0

    private var budgetReported = false // worker thread only

    val fusedCount: Int get() = lock.withLock { fused }

    /** Keyframes that were submitted but never fused: replaced while waiting, or dropped by [finishCurrent]. */
    val skippedCount: Int get() = lock.withLock { skipped }

    // Last, so everything the worker uses is initialised before it starts.
    private val worker = Thread(::work, "reconstruction").apply { start() }

    /** Hands [k] to the worker. False, and [k] is dropped, once the pipeline is closed or [stopIntake] has been called. */
    fun submit(k: Keyframe): Boolean = lock.withLock {
        if (closed || intakeStopped) return false
        if (!queueAll) dropWaiting()
        waiting.addLast(k)
        changed.signalAll()
        true
    }

    /**
     * From now on [submit] refuses every keyframe. Keyframes already waiting or in progress carry on,
     * so after [drain] or [finishCurrent] returns nothing more will be fused. Callers that pick
     * keyframes on another thread use this to end a capture: a keyframe still being chosen when it is
     * called is refused rather than fused later.
     */
    fun stopIntake() = lock.withLock { intakeStopped = true }

    /**
     * Ends the model's growth: as [stopIntake], and the waiting keyframes are dropped too (counted in
     * [skippedCount]), so nothing more is fused once the one in progress, if any, is done. Never blocks,
     * so the worker's own listener may call it.
     */
    fun stopGrowing() = lock.withLock {
        intakeStopped = true
        dropWaiting()
        changed.signalAll()
    }

    /** Blocks until every submitted keyframe has been fused (or the pipeline is closed). */
    fun drain() {
        checkNotWorker()
        lock.withLock {
            while ((busy || waiting.isNotEmpty()) && !closed) changed.await()
        }
    }

    /** Drops the waiting keyframes, then blocks until the one in progress, if any, is done. */
    fun finishCurrent() {
        checkNotWorker()
        lock.withLock {
            dropWaiting()
            while (busy && !closed) changed.await()
        }
    }

    /** Drops the waiting keyframes, lets the one in progress finish, and stops the worker. */
    override fun close() {
        lock.withLock {
            closed = true
            dropWaiting()
            changed.signalAll()
        }
        if (Thread.currentThread() !== worker) worker.join()
    }

    /** Holding lock. */
    private fun dropWaiting() {
        skipped += waiting.size
        waiting.clear()
    }

    private fun checkNotWorker() =
        check(Thread.currentThread() !== worker) { "The worker can't wait for itself" }

    private fun work() {
        while (true) {
            val keyframe = lock.withLock {
                try {
                    while (waiting.isEmpty() && !closed) changed.await()
                } catch (e: InterruptedException) {
                    return
                }
                if (closed) return
                busy = true
                waiting.removeFirst()
            }
            try {
                onAccepted?.invoke(keyframe)
                process(keyframe)
            } catch (e: OutOfMemoryError) {
                // The Java heap is full. Growing on would only fail again, and an error escaping this
                // thread would end the app and lose the model: stop growing, as at the memory budget,
                // and stay alive so Stop can still finish and save.
                Log.e(TAG, "Out of memory on the keyframe at ${keyframe.timestampUs} us; the model stops growing", e)
                stopGrowing()
                reportBudget()
            } catch (e: Exception) {
                listener.onError(e)
            } finally {
                lock.withLock {
                    busy = false
                    changed.signalAll()
                }
            }
        }
    }

    private fun process(keyframe: Keyframe) {
        val start = System.nanoTime()
        val input = DepthPreprocessor.prepare(keyframe.frame, intrinsics, framing)
        val modelStart = System.nanoTime()
        val canonical = synchronized(depth) { depth.estimate(input.chw) }
        val modelEnd = System.nanoTime()
        val metric = DepthPreprocessor.toMetric(canonical, input.intrinsics)
        val depthDone = System.nanoTime()

        val (scaleApplied, perKeyframeScale) = alignment?.beforeFusion(keyframe, input, metric) ?: (1.0 to null)
        depthTap?.invoke(keyframe, input, metric, scaleApplied)
        if (scaleApplied != 1.0) {
            val scale = scaleApplied.toFloat()
            for (i in metric.indices) metric[i] *= scale
        }
        val alignDone = System.nanoTime()

        DepthPreprocessor.maskOutsideValid(metric, input.framing)
        fusion.filterDepth(metric, input.intrinsics.width, input.intrinsics.height)
        val outcome = fusion.integrate(metric, input.rgb, input.intrinsics, keyframe.pose)
        val fuseDone = System.nanoTime()

        val changedBlocks = fusion.takeChangedBlocks().map(fusion::extractBlock)
        val extractDone = System.nanoTime()

        val timings = StageTimings(
            depthMs = millis(start, depthDone),
            alignMs = millis(depthDone, alignDone),
            fuseMs = millis(alignDone, fuseDone),
            extractMs = millis(fuseDone, extractDone),
        )
        val (fusedSoFar, skippedSoFar) = lock.withLock {
            fused++
            fused to skipped
        }
        Log.i(
            TAG,
            "Keyframe $fusedSoFar at ${keyframe.timestampUs} us: depth ${timings.depthMs} ms " +
                "(model ${millis(modelStart, modelEnd)}), align ${timings.alignMs}, fuse ${timings.fuseMs}, " +
                "extract ${timings.extractMs} ms; scale $scaleApplied; ${outcome.blocksUpdated} blocks updated, " +
                "${changedBlocks.size} changed; $skippedSoFar skipped so far",
        )
        listener.onKeyframeFused(FusedKeyframe(keyframe, changedBlocks, scaleApplied, perKeyframeScale, timings))
        if (outcome.budgetReached) reportBudget()
    }

    /** Worker thread. */
    private fun reportBudget() {
        if (budgetReported) return
        budgetReported = true
        listener.onBudgetReached()
    }

    private fun millis(fromNs: Long, toNs: Long): Long = (toNs - fromNs) / 1_000_000

    companion object {
        private const val TAG = "Pipeline"

        /**
         * Closes [depth] once no pipeline is running it. Pipelines call the model under its own monitor,
         * so this waits for a keyframe in progress. A model shared with pipelines must only be closed
         * through here.
         */
        fun closeDepthModel(depth: DepthModel) = synchronized(depth) { depth.close() }
    }
}
