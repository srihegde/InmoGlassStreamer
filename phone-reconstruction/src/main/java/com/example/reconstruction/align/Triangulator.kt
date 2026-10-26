package com.example.reconstruction.align

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Vec3
import com.example.streamcore.StreamMessage
import kotlin.math.atan2
import kotlin.math.hypot

/** A triangulated point in world coordinates, and its depth (camera z) in camera B. */
class Triangulated(val pointWorld: Vec3, val depthInB: Double)

/** Places matched pixels in 3D using the cameras' known, metric poses. */
object Triangulator {

    /**
     * The midpoint of the closest approach of the two rays through [m]'s pixels, from [poseA] and
     * [poseB] (camera-to-world). [k] is treated as a pinhole camera: its distortion is ignored, so the
     * pixels must already be undistorted. Null if the rays meet at less than [minParallaxDeg], if the
     * point is not in front of both cameras, or if it reprojects more than [maxReprojPx] from either
     * pixel (the match disagrees with the poses).
     */
    fun triangulate(
        m: Match,
        poseA: Pose,
        poseB: Pose,
        k: StreamMessage.CameraIntrinsics,
        minParallaxDeg: Double = 2.0,
        maxReprojPx: Double = 2.0,
    ): Triangulated? {
        val dirA = poseA.rotation.rotate(ray(m.uA, m.vA, k)).normalized()
        val dirB = poseB.rotation.rotate(ray(m.uB, m.vB, k)).normalized()
        val cos = dirA.dot(dirB)
        val parallaxDeg = Math.toDegrees(atan2(dirA.cross(dirB).norm(), cos))
        if (parallaxDeg < minParallaxDeg) return null

        // Closest points cA + s dirA and cB + t dirB, for unit directions.
        val w = poseA.position - poseB.position
        val d = dirA.dot(w)
        val e = dirB.dot(w)
        val denominator = 1 - cos * cos
        val s = (cos * e - d) / denominator
        val t = (e - cos * d) / denominator
        val point = (poseA.position + dirA * s + poseB.position + dirB * t) * 0.5

        val inA = poseA.inverseTransform(point)
        val inB = poseB.inverseTransform(point)
        if (inA.z <= 0 || inB.z <= 0) return null
        if (reprojectionError(inA, m.uA, m.vA, k) > maxReprojPx) return null
        if (reprojectionError(inB, m.uB, m.vB, k) > maxReprojPx) return null
        return Triangulated(point, inB.z)
    }

    /** The camera-space ray through pixel ([u], [v]), with z = 1. */
    private fun ray(u: Float, v: Float, k: StreamMessage.CameraIntrinsics) =
        Vec3((u.toDouble() - k.cx) / k.fx, (v.toDouble() - k.cy) / k.fy, 1.0)

    /** How far camera-space point [p] projects from pixel ([u], [v]). */
    private fun reprojectionError(p: Vec3, u: Float, v: Float, k: StreamMessage.CameraIntrinsics): Double =
        hypot(k.fx * p.x / p.z + k.cx - u, k.fy * p.y / p.z + k.cy - v)
}
