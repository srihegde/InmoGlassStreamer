package com.example.reconstruction.align

import com.example.reconstruction.depth.DepthInput
import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.Framing
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.pipeline.Keyframe
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import kotlin.random.Random

/**
 * The scene is the plane z = 3 + 0.3 x (world), seen by 640 x 480 TUM fr3 cameras. The depth model is
 * simulated as predicting 0.8 times the true depth, so the true scale is 1.25.
 */
class ScaleAlignerTest {

    private val k = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)
    private val identity = Quat(1.0, 0.0, 0.0, 0.0)

    /** Each keyframe's Y plane starts with its index, so the matcher knows whose pose it is. */
    private val poses = mutableMapOf<Int, Pose>()

    /** Returns the exact projections of [points], in front of both cameras, until [enabled] is cleared. */
    private inner class ProjectingMatcher(var points: List<Vec3>) : FeatureMatching {
        var enabled = true
        var calls = 0

        override fun match(a: GrayImage, b: GrayImage): List<Match> {
            calls++
            if (!enabled) return emptyList()
            val poseA = poses.getValue(a.data[0].toInt())
            val poseB = poses.getValue(b.data[0].toInt())
            return points.mapNotNull { p ->
                val (uA, vA) = project(p, poseA) ?: return@mapNotNull null
                val (uB, vB) = project(p, poseB) ?: return@mapNotNull null
                Match(uA.toFloat(), vA.toFloat(), uB.toFloat(), vB.toFloat())
            }
        }
    }

    private fun project(p: Vec3, pose: Pose): Pair<Double, Double>? {
        val c = pose.inverseTransform(p)
        if (c.z <= 0) return null
        return k.fx * c.x / c.z + k.cx to k.fy * c.y / c.z + k.cy
    }

    /** How far along the ray from [origin] in direction [dir] it meets the plane. */
    private fun hitPlane(origin: Vec3, dir: Vec3): Double {
        val n = Vec3(-PLANE_SLOPE, 0.0, 1.0)
        return (PLANE_Z - n.dot(origin)) / n.dot(dir)
    }

    /** The world direction of pixel ([u], [v]) of [pose], with a camera z of 1. */
    private fun ray(pose: Pose, u: Double, v: Double): Vec3 =
        pose.rotation.rotate(Vec3((u - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0))

    /** [n] points of the plane, seen by [pose] at pixels drawn from [us] x [vs]. */
    private fun planePoints(
        pose: Pose,
        us: ClosedFloatingPointRange<Double>,
        vs: ClosedFloatingPointRange<Double>,
        n: Int,
        seed: Int,
    ): List<Vec3> {
        val random = Random(seed)
        return List(n) {
            val dir = ray(pose, random.nextDouble(us.start, us.endInclusive), random.nextDouble(vs.start, vs.endInclusive))
            pose.position + dir * hitPlane(pose.position, dir)
        }
    }

    private fun keyframe(index: Int, pose: Pose): Keyframe {
        poses[index] = pose
        val y = ByteArray(W * H).also { it[0] = index.toByte() }
        return Keyframe(I420Frame(W, H, y, ByteArray(W * H / 4), ByteArray(W * H / 4)), index * 1_000_000L, pose)
    }

    /** The model's input for [keyframe] and its metric depth: 0.8 x the plane's depth, and [PADDING_DEPTH] outside the picture. */
    private fun depthFor(keyframe: Keyframe): Pair<DepthInput, FloatArray> {
        val input = DepthPreprocessor.prepare(keyframe.frame, k, Framing.PAD)
        val f = input.framing
        val depth = FloatArray(SIZE * SIZE) { PADDING_DEPTH }
        for (row in f.validTop until f.validBottom) {
            for (col in f.validLeft until f.validRight) {
                val dir = ray(keyframe.pose, f.imageX(col.toFloat()).toDouble(), f.imageY(row.toFloat()).toDouble())
                depth[row * SIZE + col] = (PREDICTED_FRACTION * hitPlane(keyframe.pose.position, dir)).toFloat()
            }
        }
        return input to depth
    }

    private fun ScaleAligner.feed(keyframe: Keyframe): Pair<Double, Double?> {
        val (input, depth) = depthFor(keyframe)
        return beforeFusion(keyframe, input, depth)
    }

    private fun atX(x: Double, rotation: Quat = identity) = Pose(Vec3(x, 0.0, 0.0), rotation)

    /** Points every camera between x = 0 and 0.75 m sees. */
    private fun sharedPoints() = planePoints(atX(0.375), 150.0..490.0, 40.0..440.0, 200, seed = 1)

    @Test
    fun convergesToTrueScale() {
        val aligner = ScaleAligner(ProjectingMatcher(sharedPoints()), k)
        val results = (0 until 4).map { aligner.feed(keyframe(it, atX(0.25 * it))) }

        assertEquals("the first keyframe has no partner", 1.0 to null, results[0])
        for (i in 1 until 4) assertEquals("keyframe $i", 1.25, results[i].second!!, 0.01)
        assertEquals(1.25, results[3].first, 0.01)
    }

    @Test
    fun pureRotationKeepsPreviousScale() {
        val estimator = ScaleEstimator().apply { accept(1.25) }
        val matcher = ProjectingMatcher(sharedPoints())
        val aligner = ScaleAligner(matcher, k, estimator)

        assertEquals(1.25 to null, aligner.feed(keyframe(0, atX(0.0))))
        val turned = Quat.fromAxisAngle(Vec3(0.0, 1.0, 0.0), Math.toRadians(10.0))
        assertEquals(1.25 to null, aligner.feed(keyframe(1, atX(0.0, turned))))
        assertEquals("no baseline, no partner to match against", 0, matcher.calls)
    }

    @Test
    fun rotatedPartnerIsSkipped() {
        val matcher = ProjectingMatcher(sharedPoints())
        val aligner = ScaleAligner(matcher, k)
        aligner.feed(keyframe(0, atX(0.0)))
        val turned = Quat.fromAxisAngle(Vec3(0.0, 1.0, 0.0), Math.toRadians(35.0))
        assertEquals(1.0 to null, aligner.feed(keyframe(1, atX(0.25, turned))))
        assertEquals("35 degrees is more than 30", 0, matcher.calls)
    }

    @Test
    fun noMatchesKeepsPreviousScale() {
        val matcher = ProjectingMatcher(sharedPoints())
        val aligner = ScaleAligner(matcher, k)
        aligner.feed(keyframe(0, atX(0.0)))
        assertEquals(1.25, aligner.feed(keyframe(1, atX(0.25))).first, 0.01)

        matcher.enabled = false
        val (applied, perKeyframe) = aligner.feed(keyframe(2, atX(0.5)))
        assertNull(perKeyframe)
        assertEquals(1.25, applied, 0.01)
    }

    @Test
    fun outOfValidRectPixelsIgnored() {
        val b = atX(0.25)
        // Most points are just above B's picture, where the model image is padding with a depth that
        // would read as a scale of about 3.
        val inside = planePoints(b, 50.0..590.0, 20.0..460.0, 80, seed = 2)
        val above = planePoints(b, 50.0..590.0, -70.0..-10.0, 120, seed = 3)
        val aligner = ScaleAligner(ProjectingMatcher(inside + above), k)
        aligner.feed(keyframe(0, atX(0.0)))

        val (applied, perKeyframe) = aligner.feed(keyframe(1, b))
        assertEquals(1.25, perKeyframe!!, 0.01)
        assertEquals(1.25, applied, 0.01)
    }

    private companion object {
        const val W = 640
        const val H = 480
        const val SIZE = DepthPreprocessor.SIZE
        const val PLANE_Z = 3.0
        const val PLANE_SLOPE = 0.3
        const val PREDICTED_FRACTION = 0.8
        const val PADDING_DEPTH = 1.0f
    }
}
