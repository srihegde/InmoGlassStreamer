package com.example.reconstruction.tracking

import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.ModelFraming
import kotlin.math.abs
import kotlin.math.roundToInt

/**
 * The metric scale of one camera-only map, from the depth model (camera-only amendment, 2026-11-02). A
 * monocular map has an unknown scale; each keyframe gives a sample ([sample]): the depth model's metric
 * depth over the map's own depth at its tracked map points. The map's [scale] is the running median of
 * its last [window] samples. It is [settled] once there are at least [minSamples] of them and their
 * spread, the median absolute deviation over the median, is under [maxSpread]; it stays settled from
 * then on, whatever later samples do. Before that [scale] is null. A new map starts again ([reset]).
 *
 * Thread-safe: the reconstruction worker adds samples while the tracker reads the scale.
 */
class DepthScale(
    val window: Int = 20,
    val minSamples: Int = 5,
    val maxSpread: Double = 0.10,
) {
    private val recent = ArrayDeque<Double>()
    private var taken = 0
    private var settledScale: Double? = null

    /** Whether the scale has settled. */
    val settled: Boolean @Synchronized get() = settledScale != null

    /** The map's scale (metres per map unit): the running median once settled, null before. */
    val scale: Double? @Synchronized get() = settledScale

    /** How many samples this map has had. */
    val samples: Int @Synchronized get() = taken

    /** Adds a keyframe's [sample]; true if this one settled the scale (once per map). */
    @Synchronized
    fun add(sample: Double): Boolean {
        require(sample.isFinite() && sample > 0) { "A scale sample must be positive, got $sample" }
        recent.addLast(sample)
        if (recent.size > window) recent.removeFirst()
        taken++
        val median = median(recent)
        val wasSettled = settledScale != null
        if (wasSettled) {
            settledScale = median
            return false
        }
        if (recent.size < minSamples) return false
        val spread = median(recent.map { abs(it - median) }) / median
        if (spread >= maxSpread) return false
        settledScale = median
        return true
    }

    /** Forgets the samples, for a new map. */
    @Synchronized
    fun reset() {
        recent.clear()
        taken = 0
        settledScale = null
    }

    companion object {
        /** A sample needs at least this many points with a usable depth (as project 1's ScaleEstimator). */
        const val MIN_POINTS = 30

        /** Ratios outside this range are mismatches (a point on another surface, or a bad depth), left out. */
        const val MIN_RATIO = 0.05
        const val MAX_RATIO = 20.0

        /**
         * One keyframe's scale sample: the median of model depth / map depth over the [points] that have a
         * usable model depth, or null with fewer than [MIN_POINTS] of them.
         *
         * [points] are u, v, z triples: u and v the undistorted keypoint in pixels of the calibration's
         * pinhole camera, z the map point's depth in the keyframe's camera, in map units. [depth] is the
         * model's metric depth, [width] model pixels a row, for the keyframe's undistorted image, which has
         * those same pinhole intrinsics (Undistorter keeps them), so a keypoint's pixel is that image's
         * pixel. [framing] maps it into the model's grid exactly as DepthPreprocessor resampled the image:
         * the nearest model pixel to (framing.modelX(u), framing.modelY(v)). Both grids have integer pixel
         * centres, as OpenCV keypoints do. This needs ORB-SLAM3 to undistort the keypoints whenever the
         * Undistorter undistorts the image. Their triggers differ (ORB-SLAM3 looks at k1 alone, the
         * Undistorter at every coefficient), so SlamSettingsWriter writes a k1 of 0 with another coefficient
         * set as a negligible non-zero one, and both undistort. Points that land in the padding or outside
         * the model image, have no positive model depth there, aren't in front of the camera, or whose ratio
         * is outside [[MIN_RATIO], [MAX_RATIO]] are left out.
         */
        fun sample(points: FloatArray, depth: FloatArray, framing: ModelFraming, width: Int = DepthPreprocessor.SIZE): Double? {
            val ratios = ArrayList<Double>(points.size / 3)
            for (i in 0 until points.size / 3) {
                val z = points[3 * i + 2]
                if (!(z > 0f) || !z.isFinite()) continue
                val x = framing.modelX(points[3 * i])
                val y = framing.modelY(points[3 * i + 1])
                if (!x.isFinite() || !y.isFinite()) continue
                val col = x.roundToInt()
                val row = y.roundToInt()
                if (col < framing.validLeft || col >= framing.validRight || row < framing.validTop || row >= framing.validBottom) continue
                val d = depth[row * width + col]
                if (!(d > 0f) || !d.isFinite()) continue
                val ratio = d.toDouble() / z
                if (ratio in MIN_RATIO..MAX_RATIO) ratios += ratio
            }
            if (ratios.size < MIN_POINTS) return null
            return median(ratios)
        }

        private fun median(values: Collection<Double>): Double {
            val sorted = values.sorted()
            val mid = sorted.size / 2
            return if (sorted.size % 2 == 1) sorted[mid] else (sorted[mid - 1] + sorted[mid]) / 2
        }
    }
}
