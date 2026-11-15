package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.link.ImuMeasurement
import org.junit.Assert.assertEquals
import org.junit.Test

class WorldUpTest {
    private val identity4 = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)

    /** The world's true up, in the tests' world. */
    private val trueUp = Vec3(0.2, -0.9, 0.3).normalized()

    private fun assertVec(expected: Vec3, actual: Vec3, tolerance: Double = 1e-6) {
        assertEquals("x", expected.x, actual.x, tolerance)
        assertEquals("y", expected.y, actual.y, tolerance)
        assertEquals("z", expected.z, actual.z, tolerance)
    }

    /** A 4 x 4 row-major camera-to-IMU transform with rotation [r] (and a lever arm, which up ignores). */
    private fun tImuCam(r: Quat): DoubleArray {
        val x = r.rotate(Vec3(1.0, 0.0, 0.0))
        val y = r.rotate(Vec3(0.0, 1.0, 0.0))
        val z = r.rotate(Vec3(0.0, 0.0, 1.0))
        return doubleArrayOf(x.x, y.x, z.x, 0.05, x.y, y.y, z.y, -0.02, x.z, y.z, z.z, 0.01, 0.0, 0.0, 0.0, 1.0)
    }

    /**
     * What the accelerometer reads at rest for a camera at [cameraToWorld], with the IMU turned by
     * [imuFromCamera] against the camera: gravity's reaction, 9.81 m/s² along up, in the IMU's axes.
     */
    private fun reading(t: Double, cameraToWorld: Pose, imuFromCamera: Quat, jolt: Vec3 = Vec3(0.0, 0.0, 0.0)): ImuMeasurement {
        val inCamera = cameraToWorld.rotation.conjugate().rotate(trueUp * 9.81 + jolt)
        val a = imuFromCamera.rotate(inCamera)
        return ImuMeasurement(t, a.x.toFloat(), a.y.toFloat(), a.z.toFloat(), 0f, 0f, 0f)
    }

    private val turnedImu = Quat.fromAxisAngle(Vec3(0.0, 1.0, 0.0), Math.PI / 2) * Quat.fromAxisAngle(Vec3(1.0, 0.0, 0.0), 0.3)

    @Test
    fun upIsTheMeanAccelerometerDirectionInTheWorld() {
        val up = WorldUp(tImuCam(turnedImu))
        // The head turns while the readings come in: each frame's readings go through that frame's pose.
        for (i in 0 until 10) {
            val pose = Pose(Vec3(0.1 * i, 0.0, 0.0), Quat.fromAxisAngle(Vec3(0.0, 1.0, 0.2).normalized(), 0.05 * i))
            val t = 10.0 + 0.05 * i
            up.add(t, pose, listOf(reading(t - 0.01, pose, turnedImu), reading(t, pose, turnedImu)))
        }
        assertVec(trueUp, up.up)
    }

    @Test
    fun motionAveragesOut() {
        val up = WorldUp(identity4)
        val pose = Pose(Vec3(0.0, 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0))
        val readings = listOf(1.0, -1.0, 0.5, -0.5).mapIndexed { i, s ->
            reading(0.01 * i, pose, Quat(1.0, 0.0, 0.0, 0.0), jolt = Vec3(s, 0.0, -s))
        }
        up.add(0.0, pose, readings)
        assertVec(trueUp, up.up)
    }

    @Test
    fun onlyTheFirstSecondOfTheMapCounts() {
        val up = WorldUp(identity4)
        val pose = Pose(Vec3(0.0, 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0))
        up.add(5.0, pose, listOf(reading(5.0, pose, Quat(1.0, 0.0, 0.0, 0.0))))
        up.add(5.9, pose, listOf(reading(5.9, pose, Quat(1.0, 0.0, 0.0, 0.0))))
        // Over a second after the map's first frame: ignored, however wrong.
        val wrong = ImuMeasurement(6.5, 9.81f, 0f, 0f, 0f, 0f, 0f)
        up.add(6.5, pose, listOf(wrong))
        assertVec(trueUp, up.up)
    }

    @Test
    fun withoutImuUpIsTheFirstCamerasMinusY() {
        val up = WorldUp(identity4)
        val first = Pose(Vec3(1.0, 2.0, 3.0), Quat.fromAxisAngle(Vec3(1.0, 0.0, 0.0), Math.PI / 2))
        up.add(0.0, first, emptyList())
        up.add(0.1, Pose(Vec3(0.0, 0.0, 0.0), Quat.fromAxisAngle(Vec3(0.0, 0.0, 1.0), 1.0)), emptyList())
        assertVec(first.rotation.rotate(Vec3(0.0, -1.0, 0.0)), up.up)
    }

    @Test
    fun beforeAnyFrameUpIsMinusY() {
        assertVec(Vec3(0.0, -1.0, 0.0), WorldUp(identity4).up)
    }

    @Test
    fun resetStartsANewMap() {
        val up = WorldUp(identity4)
        val pose = Pose(Vec3(0.0, 0.0, 0.0), Quat(1.0, 0.0, 0.0, 0.0))
        up.add(0.0, pose, listOf(ImuMeasurement(0.0, 9.81f, 0f, 0f, 0f, 0f, 0f)))
        up.reset()
        // The new map's first second starts at its own first frame, 30 s later.
        up.add(30.0, pose, listOf(reading(30.0, pose, Quat(1.0, 0.0, 0.0, 0.0))))
        assertVec(trueUp, up.up)
    }
}
