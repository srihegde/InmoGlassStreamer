package com.example.reconstruction.viewer

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Vec3
import com.example.streamcore.StreamMessage
import java.nio.ByteBuffer
import java.nio.FloatBuffer

/**
 * [count] coloured points: x, y, z floats in metres (world frame) in [positions] and r, g, b bytes
 * in [colors], both from index 0. Never changed once handed over, so any thread may read it.
 */
class PointSnapshot(val positions: FloatBuffer, val colors: ByteBuffer, val count: Int)

/**
 * Everything the 3D view draws, as of one moment. Never changed once made.
 *
 * - [path]: where the camera has been, as x, y, z floats in metres (world frame).
 * - [currentPose]: the camera to draw as a frustum, or null for none.
 * - [intrinsics], [imageWidth], [imageHeight]: the camera model for the frustum, for the encoded
 *   image (0 x 0 until the input's Config arrives).
 * - [rotationDegrees]: how far to turn the camera inset clockwise for display.
 * - [dimmed]: draw everything darker, while paused.
 */
class SceneSnapshot(
    val points: PointSnapshot?,
    val path: FloatArray,
    val currentPose: Pose?,
    val intrinsics: StreamMessage.CameraIntrinsics?,
    val imageWidth: Int,
    val imageHeight: Int,
    val worldUp: Vec3,
    val dimmed: Boolean,
    val rotationDegrees: Int = 0,
) {
    companion object {
        /** The up direction until the input's SessionInfo says otherwise. */
        val DEFAULT_WORLD_UP = Vec3(0.0, 0.0, 1.0)

        /** Nothing but the grid. */
        val EMPTY = SceneSnapshot(null, FloatArray(0), null, null, 0, 0, DEFAULT_WORLD_UP, false)
    }
}
