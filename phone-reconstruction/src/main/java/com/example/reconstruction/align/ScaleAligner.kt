package com.example.reconstruction.align

import android.util.Log
import com.example.reconstruction.depth.DepthInput
import com.example.reconstruction.depth.ModelFraming
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.pipeline.DepthStage
import com.example.reconstruction.pipeline.Keyframe
import com.example.streamcore.StreamMessage
import kotlin.math.roundToInt

/**
 * Corrects what is left of the depth model's scale error using the received metric poses. Features
 * matched between a keyframe and an earlier one are triangulated with the known poses; the ratio of
 * triangulated to predicted depth at those pixels gives the keyframe's scale, which [estimator] smooths
 * into the scale applied. Scale only, no shift: the model's depth is already metric.
 *
 * [intrinsics] are for the keyframes' images, which must be undistorted (they are treated as pinhole).
 * Remembers the last [history] keyframes. One per capture; the pipeline calls it on its worker thread.
 */
class ScaleAligner(
    private val matcher: FeatureMatching,
    private val intrinsics: StreamMessage.CameraIntrinsics,
    private val estimator: ScaleEstimator = ScaleEstimator(),
    private val history: Int = 8,
) : DepthStage {

    private class Seen(val image: GrayImage, val pose: Pose)

    private val earlier = ArrayDeque<Seen>()

    override fun beforeFusion(keyframe: Keyframe, input: DepthInput, metricDepth: FloatArray): Pair<Double, Double?> {
        val frame = keyframe.frame
        val current = Seen(GrayImage(frame.y, frame.width, frame.height), keyframe.pose)
        val result = measure(keyframe.timestampUs, current, input, metricDepth)
        earlier.addLast(current)
        if (earlier.size > history) earlier.removeFirst()
        return result
    }

    /** Forgets the earlier keyframes and the running scale. */
    fun reset() {
        earlier.clear()
        estimator.reset()
    }

    private fun measure(timestampUs: Long, current: Seen, input: DepthInput, metricDepth: FloatArray): Pair<Double, Double?> {
        val framing = input.framing
        val stride = input.intrinsics.width
        val partner = medianValidDepth(metricDepth, framing, stride)?.let { median ->
            earlier.lastOrNull {
                it.pose.distanceTo(current.pose) >= MIN_BASELINE_FRACTION * median &&
                    it.pose.angleDegTo(current.pose) <= MAX_ROTATION_DEG
            }
        }
        if (partner == null) {
            val applied = estimator.accept(null)
            Log.i(TAG, "Keyframe at $timestampUs us: no partner keyframe; applied scale $applied")
            return applied to null
        }

        val matches = matcher.match(partner.image, current.image)
        var triangulated = 0
        val ratios = ArrayList<Double>(matches.size)
        for (m in matches) {
            val point = Triangulator.triangulate(m, partner.pose, current.pose, intrinsics) ?: continue
            triangulated++
            val col = framing.modelX(m.uB).roundToInt()
            val row = framing.modelY(m.vB).roundToInt()
            if (!framing.isValid(col, row)) continue
            val predicted = metricDepth[row * stride + col]
            if (!(predicted > 0f)) continue
            ratios += point.depthInB / predicted
        }
        val keyframeScale = estimator.keyframeScale(ratios.toDoubleArray())
        val applied = estimator.accept(keyframeScale)
        Log.i(
            TAG,
            "Keyframe at $timestampUs us: baseline ${"%.3f".format(partner.pose.distanceTo(current.pose))} m, " +
                "${matches.size} matches, $triangulated triangulated, ${ratios.size} ratios; " +
                "keyframe scale $keyframeScale, applied scale $applied",
        )
        return applied to keyframeScale
    }

    /** The median positive depth inside the picture, sampled every [MEDIAN_STEP] pixels; null if there is none. */
    private fun medianValidDepth(depth: FloatArray, framing: ModelFraming, stride: Int): Float? {
        val samples = ArrayList<Float>()
        for (row in framing.validTop until framing.validBottom step MEDIAN_STEP) {
            for (col in framing.validLeft until framing.validRight step MEDIAN_STEP) {
                val d = depth[row * stride + col]
                if (d > 0f && d.isFinite()) samples += d
            }
        }
        if (samples.isEmpty()) return null
        samples.sort()
        return samples[samples.size / 2]
    }

    private fun ModelFraming.isValid(col: Int, row: Int) =
        col >= validLeft && col < validRight && row >= validTop && row < validBottom

    private companion object {
        const val TAG = "ScaleAligner"

        /** A partner keyframe needs a baseline of at least this fraction of the median depth. */
        const val MIN_BASELINE_FRACTION = 0.08

        /** ...and must look within this many degrees of the same way, so the two views overlap. */
        const val MAX_ROTATION_DEG = 30.0

        const val MEDIAN_STEP = 4
    }
}
