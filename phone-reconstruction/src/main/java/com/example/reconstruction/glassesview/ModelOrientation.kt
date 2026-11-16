package com.example.reconstruction.glassesview

import com.example.reconstruction.export.KeyframeRecord
import com.example.reconstruction.geometry.Vec3

/** Which way the model's front faces, so that it arrives facing the wearer. */
object ModelOrientation {
    /** Below this, a direction has too little left once [up] is removed to say which way it points. */
    private const val MIN_HORIZONTAL = 0.1

    private val WORLD_X = Vec3(1.0, 0.0, 0.0)
    private val WORLD_Z = Vec3(0.0, 0.0, 1.0)

    /**
     * The unit vector, perpendicular to [up], that the front of the model looks along: the first
     * camera's forward direction with its [up] part removed. Where that is missing or nearly parallel
     * to [up] (the camera looked straight up or down), world x is used the same way, and world z if
     * that is parallel to [up] as well.
     */
    fun front(up: Vec3, firstCameraForward: Vec3?): Vec3 {
        val u = up.normalized()
        return (firstCameraForward?.let { horizontal(it, u) }
            ?: horizontal(WORLD_X, u)
            ?: horizontal(WORLD_Z, u)
            ?: error("No horizontal direction for up $up"))
    }

    /** [v] (taken as a direction) without its [up] component, as a unit vector; null if little is left. */
    private fun horizontal(v: Vec3, up: Vec3): Vec3? {
        val length = v.norm()
        if (length == 0.0) return null
        val d = v * (1.0 / length)
        val flat = d - up * d.dot(up)
        val n = flat.norm()
        return if (n < MIN_HORIZONTAL) null else flat * (1.0 / n)
    }
}

/**
 * The camera's forward axis in world coordinates: its +z (OpenCV axes), turned by the pose, which is
 * camera-to-world.
 */
fun KeyframeRecord.cameraForward(): Vec3 = rotation.rotate(Vec3(0.0, 0.0, 1.0))
