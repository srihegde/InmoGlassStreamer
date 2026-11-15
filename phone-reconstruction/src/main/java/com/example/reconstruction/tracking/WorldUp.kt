package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.link.ImuMeasurement

/**
 * The world's up direction for a camera-only map, which has no gravity of its own (camera-only
 * amendment, 2026-11-02): the mean accelerometer direction over the map's first [windowS] seconds. At
 * rest the accelerometer reads gravity's reaction, along up; walking adds accelerations that average out.
 *
 * Each frame's readings ([add]) are turned into the camera frame with the calibration's camera-IMU
 * rotation ([tImuCam], camera to IMU, 4 x 4 row-major, as Calibration.tImuCam), then into the world with
 * that frame's camera-to-world pose, and summed: the head turns while they come in. The window starts at
 * the map's first frame. Without any reading, up is the first frame's camera -y (up for an upright camera,
 * OpenCV axes), and before any frame the world's -y.
 *
 * Not thread-safe: the tracker's worker adds frames and reads [up].
 */
class WorldUp(tImuCam: DoubleArray, private val windowS: Double = 1.0) {
    // The rotation part of camera to IMU; its transpose takes IMU vectors into the camera frame.
    private val r = DoubleArray(9) { tImuCam[(it / 3) * 4 + it % 3] }

    private var startS: Double? = null
    private var firstCamera: Pose? = null
    private var sumX = 0.0
    private var sumY = 0.0
    private var sumZ = 0.0
    private var readings = 0

    init {
        require(tImuCam.size == 16) { "tImuCam must be a 4x4 matrix, got ${tImuCam.size} values" }
    }

    /** A tracked frame of the map at [tSec], at [cameraToWorld], with the IMU readings since the previous one. */
    fun add(tSec: Double, cameraToWorld: Pose, imu: List<ImuMeasurement>) {
        val start = startS ?: tSec.also {
            startS = it
            firstCamera = cameraToWorld
        }
        if (tSec - start > windowS) return
        for (m in imu) {
            val inCamera = Vec3(
                r[0] * m.ax + r[3] * m.ay + r[6] * m.az,
                r[1] * m.ax + r[4] * m.ay + r[7] * m.az,
                r[2] * m.ax + r[5] * m.ay + r[8] * m.az,
            )
            val inWorld = cameraToWorld.rotation.rotate(inCamera)
            sumX += inWorld.x
            sumY += inWorld.y
            sumZ += inWorld.z
            readings++
        }
    }

    /** Up in the map's world, a unit vector. */
    val up: Vec3
        get() {
            val sum = Vec3(sumX, sumY, sumZ)
            if (readings > 0 && sum.norm() > 0.0) return sum.normalized()
            return firstCamera?.rotation?.rotate(MINUS_Y) ?: MINUS_Y
        }

    /** Starts again, for a new map. */
    fun reset() {
        startS = null
        firstCamera = null
        sumX = 0.0
        sumY = 0.0
        sumZ = 0.0
        readings = 0
    }

    private companion object {
        val MINUS_Y = Vec3(0.0, -1.0, 0.0)
    }
}
