package com.example.reconstruction.tracking

import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.ModelFraming
import kotlin.math.abs
import kotlin.math.roundToInt

/** What a scale sample did, as scale-samples.csv names it ([csv]). */
enum class ScaleOutcome(val csv: String) {
    /** The keyframe gave no sample (too few tracked points with a usable depth). */
    NO_SAMPLE("no_sample"),

    /** Too few points, or points that disagree too much ([DepthScale.Measurement.reliable]): not counted. */
    UNRELIABLE("unreliable"),

    /** Not the map being measured, or one given up on: ignored. */
    IGNORED("ignored"),

    /** Taken before the camera was [DepthScale.minTravel] from its map's origin: not counted toward settling. */
    WAITING("waiting"),

    /** Counted toward settling the scale. */
    MEASURING("measuring"),

    /** Settled the scale. */
    SETTLED("settled"),

    /** Agreed with the settled scale and joined its running median. */
    AGREED("agreed"),

    /** Disagreed with the settled scale and was left out. */
    DISAGREED("disagreed"),

    /** Disagreed, and made the settled scale uncertain: fusion waits. */
    UNCERTAIN("uncertain"),

    /** Agreed, and made an uncertain scale certain again: fusion goes on. */
    RESTORED("restored"),

    /** Taken while a carried-over map's scale is checked ([MapScale.startCarryoverCheck]). */
    CARRYOVER_CHECK("carryover_check"),
}

/**
 * The metric scale of one camera-only map, from the depth model (camera-only amendment, 2026-11-02). A
 * monocular map has an unknown scale; each keyframe gives a sample ([sample]): the depth model's metric
 * depth over the map's own depth at its tracked map points. Only samples taken once the camera is at least
 * [minTravel] map units from the map's origin count toward settling: before that the map's points were
 * triangulated over a short baseline and their samples read low (2026-11-22: on EuRoC they rose from 0.96 to
 * 2.0 over the first 0.4 map units, against 2.15 true). The scale is [settled] once the latest [window] counted
 * samples number at least [minSamples] and their spread, the median absolute deviation over the median, is
 * under [maxSpread]; it stays settled from then on. Before that [scale] is null. A new map starts again
 * ([reset]). On the replays of 2026-11-22 this settled within 9% of the later samples (or the truth), against
 * 54% with 5 samples and no distance.
 *
 * Once settled, the scale is the median of every sample that agrees with it: within a factor of [agreement]
 * either way. A median of the latest few followed Metric3D's view-to-view bias (EuRoC: 1.38-2.32 after settling
 * at 2.08); the median of them all stayed within 8%. A sample that disagrees is left out, so a burst of bad
 * samples can't drag the scale away (2026-11-22: one replay's scale climbed from 1.46 to 8.1 within a map,
 * and keyframes were fused at it). The factor is wide because Metric3D's own scale varies by about 30% from
 * view to view: on replays of EuRoC and three glasses captures, 1.15 left out 25-93% of keyframes, while 1.5
 * still rejects the gross outliers (samples of 5x the scale). [uncertainAfter] disagreeing samples in a row make the scale [uncertain]:
 * the map's scale may really have changed, so fusion should wait. [restoreAfter] agreeing samples in a row
 * make it certain again.
 *
 * Thread-safe: the reconstruction worker adds samples while the tracker reads the scale.
 */
class DepthScale(
    val window: Int = 20,
    val minSamples: Int = 10,
    val minTravel: Double = 0.5,
    val maxSpread: Double = 0.10,
    val agreement: Double = 1.5,
    val uncertainAfter: Int = 3,
    val restoreAfter: Int = 2,
) {
    private val recent = ArrayDeque<Double>()
    private val agreeing = ArrayList<Double>() // once settled: the settling samples and every one that agreed
    private var taken = 0
    private var settledScale: Double? = null
    private var disagreeing = 0
    private var agreeingInARow = 0
    private var isUncertain = false

    /** Whether the settled scale is uncertain: its latest samples disagree with it. */
    val uncertain: Boolean @Synchronized get() = isUncertain

    /** Whether the scale has settled. */
    val settled: Boolean @Synchronized get() = settledScale != null

    /** The map's scale (metres per map unit): the running median once settled, null before. */
    val scale: Double? @Synchronized get() = settledScale

    /** How many samples this map has had. */
    val samples: Int @Synchronized get() = taken

    /** Adds a keyframe's [sample], taken [travel] map units from the map's origin; true if this one settled the scale (once per map). */
    fun add(sample: Double, travel: Double): Boolean = take(sample, travel) == ScaleOutcome.SETTLED

    /** Adds a keyframe's [sample], taken [travel] map units from the map's origin, and says what it did (see the class notes). */
    @Synchronized
    fun take(sample: Double, travel: Double): ScaleOutcome {
        require(sample.isFinite() && sample > 0) { "A scale sample must be positive, got $sample" }
        taken++
        val settled = settledScale
        if (settled != null) return afterSettling(sample, settled)
        if (!(travel >= minTravel)) return ScaleOutcome.WAITING
        recent.addLast(sample)
        if (recent.size > window) recent.removeFirst()
        val median = median(recent)
        if (recent.size < minSamples) return ScaleOutcome.MEASURING
        val spread = median(recent.map { abs(it - median) }) / median
        if (spread >= maxSpread) return ScaleOutcome.MEASURING
        settledScale = median
        agreeing += recent
        return ScaleOutcome.SETTLED
    }

    /** Holding the lock: [sample] for a scale settled at [settled]. */
    private fun afterSettling(sample: Double, settled: Double): ScaleOutcome {
        val ratio = sample / settled
        if (ratio < 1 / agreement || ratio > agreement) {
            agreeingInARow = 0
            disagreeing++
            if (!isUncertain && disagreeing >= uncertainAfter) {
                isUncertain = true
                return ScaleOutcome.UNCERTAIN
            }
            return ScaleOutcome.DISAGREED
        }
        disagreeing = 0
        agreeing += sample
        settledScale = median(agreeing)
        if (!isUncertain) return ScaleOutcome.AGREED
        agreeingInARow++
        if (agreeingInARow < restoreAfter) return ScaleOutcome.AGREED
        isUncertain = false
        agreeingInARow = 0
        return ScaleOutcome.RESTORED
    }

    /** Forgets the samples, for a new map. */
    @Synchronized
    fun reset() {
        recent.clear()
        agreeing.clear()
        taken = 0
        settledScale = null
        disagreeing = 0
        agreeingInARow = 0
        isUncertain = false
    }

    /** A keyframe's [sample] (null with too few points), the [points] it used and their [spread]: see [measure]. */
    data class Measurement(val sample: Double?, val points: Int, val spread: Double?) {
        /**
         * Whether the sample is worth counting: at least [RELIABLE_POINTS] points whose spread is at most
         * [MAX_RELIABLE_SPREAD]. Every wild sample in the replays of 2026-11-22 (0.17 to 7.4 against about 1.2)
         * failed one or the other.
         */
        val reliable: Boolean get() = sample != null && points >= RELIABLE_POINTS && spread != null && spread <= MAX_RELIABLE_SPREAD
    }

    companion object {
        /** A sample needs at least this many points with a usable depth (as project 1's ScaleEstimator). */
        const val MIN_POINTS = 30

        /** A [Measurement] is reliable with at least this many points... */
        const val RELIABLE_POINTS = 100

        /** ...whose spread is at most this. */
        const val MAX_RELIABLE_SPREAD = 0.25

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
        fun sample(points: FloatArray, depth: FloatArray, framing: ModelFraming, width: Int = DepthPreprocessor.SIZE): Double? =
            measure(points, depth, framing, width).sample

        /**
         * [sample], with what went into it, for scale-samples.csv: the number of points with a usable ratio, and
         * their spread (the median absolute deviation of the ratios over their median; null without a sample).
         */
        fun measure(points: FloatArray, depth: FloatArray, framing: ModelFraming, width: Int = DepthPreprocessor.SIZE): Measurement {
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
            if (ratios.size < MIN_POINTS) return Measurement(null, ratios.size, null)
            val median = median(ratios)
            return Measurement(median, ratios.size, median(ratios.map { abs(it - median) }) / median)
        }

        private fun median(values: Collection<Double>): Double {
            val sorted = values.sorted()
            val mid = sorted.size / 2
            return if (sorted.size % 2 == 1) sorted[mid] else (sorted[mid - 1] + sorted[mid]) / 2
        }
    }
}
