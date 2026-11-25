package com.example.reconstruction.tracking

import android.util.Log
import com.example.reconstruction.depth.DepthInput
import com.example.reconstruction.pipeline.FusionHold
import com.example.reconstruction.pipeline.Keyframe

/**
 * The camera-only capture's [FusionHold] (camera-only amendment, 2026-11-02): each keyframe's depth gives
 * its map a scale sample ([DepthScale.sample] at the keyframe's tracked points), and nothing is fused
 * until the map's scale has settled ([MapScale]). Until then keyframes of the map being measured are kept,
 * with their depth, at most [maxKept] (the oldest goes first); keyframes of a map that is no longer the
 * one followed are dropped. When the scale settles, the kept keyframes and the one that settled it are
 * fused, then each later keyframe at once. Every keyframe is fused at its map-unit pose with the
 * translation multiplied by the map's scale at that moment (the running median of the samples that agree
 * with it, see [DepthScale]; geometry already fused isn't rescaled).
 *
 * Once settled, a keyframe whose own sample disagrees with the scale is dropped: its depth doesn't fit the
 * map. While the scale is uncertain ([MapScale.scaleUncertain]) the other keyframes are kept as before it
 * settled, and fused when it is restored.
 *
 * A sample that isn't [DepthScale.Measurement.reliable] isn't counted: its keyframe goes on as one without a
 * sample. Each sample goes with the camera's distance from its map's origin (in map units: ORB-SLAM3 puts a
 * map's origin at its first keyframe), which [DepthScale] needs before it settles.
 *
 * Every keyframe's sample is reported to [onSample], for scale-samples.csv.
 *
 * A keyframe without a [Keyframe.track] (not from the camera-only tracker) is fused as it is. When the
 * capture ends before the scale settles, the kept keyframes are dropped ([dropHeld]). Called on the
 * reconstruction's worker only, or once it is idle for good.
 */
class DepthScaleHold(
    private val scale: MapScale,
    private val maxKept: Int = MAX_KEPT,
    private val onSample: (ScaleSampleRecord) -> Unit = {},
) : FusionHold {
    private val kept = ArrayDeque<FusionHold.Ready>()

    @Volatile
    override var held = 0
        private set

    override fun afterDepth(ready: FusionHold.Ready): FusionHold.Release {
        val k = ready.keyframe
        val track = k.track ?: return FusionHold.Release(listOf(ready))
        val measured = DepthScale.measure(track.points, ready.metricDepth, ready.input.framing, ready.input.intrinsics.width)
        val sample = measured.sample
        val travel = track.rawPose.position.norm()
        val result = if (measured.reliable) scale.addSample(track.token, sample!!, travel) else null
        val settledNow = result?.releases == true
        onSample(
            if (result != null) {
                ScaleSampleRecord(k.timestampUs, result.mapId, measured.points, sample, measured.spread, travel, result.outcome, result.scale)
            } else {
                val mapId = scale.mapOf(track.token)
                val outcome = if (sample == null) ScaleOutcome.NO_SAMPLE else ScaleOutcome.UNRELIABLE
                ScaleSampleRecord(k.timestampUs, mapId, measured.points, sample, measured.spread, travel, outcome, mapId?.let { scale.scale })
            },
        )
        var dropped = 0
        // Keyframes of a map that was given up on will never get a scale.
        while (kept.isNotEmpty() && !scale.isCurrent(kept.first().keyframe.track!!.token)) {
            kept.removeFirst()
            dropped++
        }
        held = kept.size
        if (result?.outcome == ScaleOutcome.DISAGREED || result?.outcome == ScaleOutcome.UNCERTAIN) {
            Log.i(TAG, "Keyframe at ${k.timestampUs} us: scale sample $sample disagrees with the map's ${scale.scale}; not fused")
            return FusionHold.Release(emptyList(), dropped + 1)
        }
        val s = scale.scaleFor(track.token)
        Log.i(
            TAG,
            "Keyframe at ${k.timestampUs} us: ${track.points.size / 3} tracked points, scale sample $sample, " +
                "map scale $s${if (settledNow) " (settled now; fusing ${kept.size} kept keyframes)" else ""}",
        )
        if (s == null) {
            if (!scale.isCurrent(track.token)) return FusionHold.Release(emptyList(), dropped + 1)
            // Without the model's 2.4 MB input, which fusion doesn't use: about 1.9 MB a keyframe stays.
            val input = ready.input
            kept.addLast(FusionHold.Ready(k, DepthInput(FloatArray(0), input.rgb, input.framing, input.intrinsics), ready.metricDepth, ready.depthMs))
            if (kept.size > maxKept) {
                kept.removeFirst()
                dropped++
            }
            held = kept.size
            return FusionHold.Release(emptyList(), dropped)
        }
        val fuse = (kept + ready).map { posed(it, s) }
        kept.clear()
        held = 0
        return FusionHold.Release(fuse, dropped)
    }

    override fun dropHeld(): Int = kept.size.also {
        if (it > 0) Log.i(TAG, "The capture ended before the map's scale settled: $it kept keyframes aren't fused")
        kept.clear()
        held = 0
    }

    /** [r] at its map-unit pose with the translation scaled by [s]. */
    private fun posed(r: FusionHold.Ready, s: Double): FusionHold.Ready {
        val k = r.keyframe
        val track = k.track!!
        return FusionHold.Ready(Keyframe(k.frame, k.timestampUs, FrameTrack.scaled(track.rawPose, s), track), r.input, r.metricDepth, r.depthMs)
    }

    private companion object {
        const val TAG = "DepthScaleHold"

        /** The amendment's cap on keyframes kept while the scale settles. */
        const val MAX_KEPT = 20
    }
}

/**
 * One keyframe's scale sample, for scale-samples.csv: its frame time ([ptsUs]), the map it counted for ([mapId],
 * null if none), the tracked points with a usable depth ([points]), the [sample] (null with too few points) and
 * the spread of its ratios ([spread]), the camera's distance from its map's origin in map units ([travel]), what
 * it did ([outcome]), and the map's scale after it ([scale], null until settled).
 */
data class ScaleSampleRecord(
    val ptsUs: Long,
    val mapId: Int?,
    val points: Int,
    val sample: Double?,
    val spread: Double?,
    val travel: Double,
    val outcome: ScaleOutcome,
    val scale: Double?,
)
