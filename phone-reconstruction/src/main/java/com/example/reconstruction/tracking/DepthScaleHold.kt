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
 * translation multiplied by the map's scale at that moment (the running median, which follows a slow
 * drift; geometry already fused isn't rescaled).
 *
 * A keyframe without a [Keyframe.track] (not from the camera-only tracker) is fused as it is. When the
 * capture ends before the scale settles, the kept keyframes are dropped ([dropHeld]). Called on the
 * reconstruction's worker only, or once it is idle for good.
 */
class DepthScaleHold(private val scale: MapScale, private val maxKept: Int = MAX_KEPT) : FusionHold {
    private val kept = ArrayDeque<FusionHold.Ready>()

    @Volatile
    override var held = 0
        private set

    override fun afterDepth(ready: FusionHold.Ready): FusionHold.Release {
        val k = ready.keyframe
        val track = k.track ?: return FusionHold.Release(listOf(ready))
        val sample = DepthScale.sample(track.points, ready.metricDepth, ready.input.framing, ready.input.intrinsics.width)
        val settledNow = sample != null && scale.addSample(track.token, sample)
        var dropped = 0
        // Keyframes of a map that was given up on will never get a scale.
        while (kept.isNotEmpty() && !scale.isCurrent(kept.first().keyframe.track!!.token)) {
            kept.removeFirst()
            dropped++
        }
        held = kept.size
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
