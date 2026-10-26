package com.example.reconstruction.fusion

import com.example.reconstruction.depth.ModelIntrinsics
import com.example.reconstruction.geometry.Pose
import java.io.Closeable

/** What the fusion volume needs to know: voxel size and depth range in metres, and its memory cap. */
data class FusionSettings(
    val voxelSize: Float,
    val minDepth: Float,
    val maxDepth: Float,
    val memoryBudgetBytes: Long,
)

/** What one [Fusion.integrate] did: how many blocks it changed, and whether the memory cap has been hit. */
class IntegrateOutcome(val blocksUpdated: Int, val budgetReached: Boolean)

/**
 * The surface points of one block, in the same order in each array: [positions] and [normals] are
 * x, y, z per point (world metres, unit normals), [colors] is r, g, b per point (0 to 255).
 */
class BlockPoints(
    val key: Long,
    val positions: FloatArray,
    val normals: FloatArray,
    val colors: ByteArray,
)

/** A truncated signed distance volume that depth maps are fused into, and the points read back out. */
interface Fusion : Closeable {
    /** Cleans [depth] (metres, row-major, [width] x [height]) in place; invalid pixels become 0. */
    fun filterDepth(depth: FloatArray, width: Int, height: Int)

    /**
     * Fuses [depth] (metres, row-major, 0 = invalid) and its colour image [rgb] (interleaved 8-bit
     * RGB), both on the pixel grid of [k], taken from [cameraToWorld].
     */
    fun integrate(depth: FloatArray, rgb: ByteArray, k: ModelIntrinsics, cameraToWorld: Pose): IntegrateOutcome

    /** The keys of the blocks whose points may have changed since the last call, then forgets them. */
    fun takeChangedBlocks(): LongArray

    /** The points of the block [key]; empty if it has none or does not exist. */
    fun extractBlock(key: Long): BlockPoints

    /** The key of every block, with points or not; see [blocksOneAtATime]. */
    fun blockKeys(): LongArray

    val blockCount: Int

    /** Forgets everything fused so far. */
    fun clear()
}

/**
 * Every block's points, read out of the volume a block at a time on each pass over them, so the model
 * is never copied whole: on the Java heap, a second copy of a large model is what runs out. Use it
 * only while nothing is fused into the volume, so every pass gives the same points.
 */
fun Fusion.blocksOneAtATime(): Iterable<BlockPoints> {
    val keys = blockKeys()
    return Iterable { keys.asSequence().map(::extractBlock).iterator() }
}

/**
 * [Fusion] backed by the C++ volume in librecon.so. Every call after [close] throws
 * [IllegalStateException]. The volume is not thread-safe, so the calls are serialised.
 */
class NativeFusion(private val settings: FusionSettings) : Fusion {
    private var handle: Long

    init {
        require(settings.voxelSize > 0f) { "voxelSize must be positive: ${settings.voxelSize}" }
        require(settings.minDepth > 0f && settings.maxDepth > settings.minDepth) {
            "need 0 < minDepth < maxDepth: ${settings.minDepth}, ${settings.maxDepth}"
        }
        require(settings.memoryBudgetBytes > 0L) { "memoryBudgetBytes must be positive" }
        handle = nativeCreate(
            settings.voxelSize,
            settings.minDepth,
            settings.maxDepth,
            settings.memoryBudgetBytes,
            THREADS,
        )
    }

    @Synchronized
    override fun filterDepth(depth: FloatArray, width: Int, height: Int) {
        checkOpen()
        require(width > 0 && height > 0 && depth.size >= width.toLong() * height) {
            "depth has ${depth.size} values, need $width x $height"
        }
        nativeFilterDepth(depth, width, height, settings.minDepth, settings.maxDepth)
    }

    @Synchronized
    override fun integrate(depth: FloatArray, rgb: ByteArray, k: ModelIntrinsics, cameraToWorld: Pose): IntegrateOutcome {
        val h = checkOpen()
        val pixels = k.width.toLong() * k.height
        require(k.width > 0 && k.height > 0 && depth.size >= pixels) {
            "depth has ${depth.size} values, need ${k.width} x ${k.height}"
        }
        require(rgb.size >= pixels * 3) { "rgb has ${rgb.size} bytes, need ${k.width} x ${k.height} x 3" }
        return nativeIntegrate(
            h, depth, rgb, k.fx, k.fy, k.cx, k.cy, k.width, k.height,
            cameraToWorld.rotationRowMajor(), cameraToWorld.translation(),
        )
    }

    @Synchronized
    override fun takeChangedBlocks(): LongArray = nativeTakeChangedBlocks(checkOpen())

    @Synchronized
    override fun extractBlock(key: Long): BlockPoints = nativeExtractBlock(checkOpen(), key)

    @Synchronized
    override fun blockKeys(): LongArray = nativeBlockKeys(checkOpen())

    override val blockCount: Int
        @Synchronized get() = nativeBlockCount(checkOpen())

    @Synchronized
    override fun clear() = nativeClear(checkOpen())

    @Synchronized
    override fun close() {
        if (handle == 0L) return
        nativeDestroy(handle)
        handle = 0L
    }

    private fun checkOpen(): Long {
        check(handle != 0L) { "NativeFusion is closed" }
        return handle
    }

    // The Java types the native side builds (BlockPoints, IntegrateOutcome) are found by constructor
    // signature in jni_bridge.cpp, so changing their constructors means changing it too.
    private external fun nativeCreate(
        voxelSize: Float,
        minDepth: Float,
        maxDepth: Float,
        memoryBudgetBytes: Long,
        threads: Int,
    ): Long

    private external fun nativeDestroy(handle: Long)

    private external fun nativeFilterDepth(depth: FloatArray, width: Int, height: Int, minDepth: Float, maxDepth: Float)

    private external fun nativeIntegrate(
        handle: Long,
        depth: FloatArray,
        rgb: ByteArray,
        fx: Float,
        fy: Float,
        cx: Float,
        cy: Float,
        width: Int,
        height: Int,
        rotation: FloatArray,
        translation: FloatArray,
    ): IntegrateOutcome

    private external fun nativeTakeChangedBlocks(handle: Long): LongArray

    private external fun nativeExtractBlock(handle: Long, key: Long): BlockPoints

    private external fun nativeBlockKeys(handle: Long): LongArray

    private external fun nativeBlockCount(handle: Long): Int

    private external fun nativeClear(handle: Long)

    private companion object {
        /** Worker threads for one integrate. */
        const val THREADS = 4

        init {
            System.loadLibrary("recon")
        }
    }
}
