package com.example.reconstruction.pipeline

import com.example.reconstruction.depth.DepthModel
import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.ModelIntrinsics
import com.example.reconstruction.fusion.BlockPoints
import com.example.reconstruction.fusion.Fusion
import com.example.reconstruction.fusion.IntegrateOutcome
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.settings.Processor
import org.junit.Assert.assertTrue
import java.util.Collections
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Semaphore
import java.util.concurrent.TimeUnit

private const val SIZE = DepthPreprocessor.SIZE

/** Canonical depth 2.0 everywhere. While [gate] is set, each call waits for it to open. */
internal class FakeDepthModel : DepthModel {
    override val processor = Processor.CPU
    @Volatile var gate: CountDownLatch? = null

    /** How many of the next calls throw. */
    @Volatile var failingCalls = 0

    /** How many of the next calls run out of memory. */
    @Volatile var outOfMemoryCalls = 0
    @Volatile var calls = 0
    @Volatile var closed = false

    /** Whether [close] ran while a call to [estimate] was still in progress. */
    @Volatile var closedDuringEstimate = false
    @Volatile private var inEstimate = false
    private val entered = Semaphore(0)

    override fun estimate(chw: FloatArray): FloatArray {
        inEstimate = true
        try {
            calls++
            entered.release()
            gate?.let { assertTrue("the test never opened the gate", it.await(5, TimeUnit.SECONDS)) }
            if (failingCalls > 0) {
                failingCalls--
                throw IllegalStateException("simulated depth failure")
            }
            if (outOfMemoryCalls > 0) {
                outOfMemoryCalls--
                throw OutOfMemoryError("simulated: the Java heap is full")
            }
            return FloatArray(SIZE * SIZE) { 2f }
        } finally {
            inEstimate = false
        }
    }

    override fun close() {
        closedDuringEstimate = inEstimate
        closed = true
    }

    /** Waits until a call to [estimate] has begun. */
    fun awaitEntered() = assertTrue(entered.tryAcquire(5, TimeUnit.SECONDS))
}

/** Records what it is asked to fuse; each integrate changes one new block of one point. */
internal class FakeFusion : Fusion {
    val poses: MutableList<Pose> = Collections.synchronizedList(mutableListOf())
    @Volatile var lastDepth = FloatArray(0)
    @Volatile var lastK: ModelIntrinsics? = null
    @Volatile var budgetReached = false
    @Volatile var filtered = 0
    @Volatile var closed = false

    /** How many of the next calls to [blockKeys], which begin reading the whole model out, throw [readOutError]. */
    @Volatile var failingReadOuts = 0
    @Volatile var readOutError: () -> Throwable = { IllegalStateException("simulated extract failure") }
    private var nextKey = 0L
    private val changed = mutableListOf<Long>()

    override fun filterDepth(depth: FloatArray, width: Int, height: Int) {
        filtered++
    }

    override fun integrate(depth: FloatArray, rgb: ByteArray, k: ModelIntrinsics, cameraToWorld: Pose): IntegrateOutcome {
        poses += cameraToWorld
        lastDepth = depth.copyOf()
        lastK = k
        changed += nextKey++
        return IntegrateOutcome(1, budgetReached)
    }

    override fun takeChangedBlocks(): LongArray = changed.toLongArray().also { changed.clear() }

    override fun extractBlock(key: Long) = BlockPoints(key, FloatArray(3), floatArrayOf(0f, 0f, 1f), ByteArray(3))

    override fun blockKeys(): LongArray {
        if (failingReadOuts > 0) {
            failingReadOuts--
            throw readOutError()
        }
        return LongArray(nextKey.toInt()) { it.toLong() }
    }

    override val blockCount: Int get() = nextKey.toInt()

    override fun clear() = Unit

    override fun close() {
        closed = true
    }
}
