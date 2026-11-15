package com.example.reconstruction.tracking

import com.example.reconstruction.calibration.Calibration

/**
 * The settings file ORB-SLAM3 reads for monocular-inertial or monocular tracking, made from a
 * [Calibration]. It follows the pinned source's `Examples/Monocular-Inertial/EuRoC.yaml` and the keys its
 * `Settings.cc` reads, except for the ORB extractor, which is tuned for the glasses' frames and used for
 * every stream and both modes. Monocular mode ([TrackingMode.CAMERA]) reads no IMU keys, so its file has
 * none: only the calibration's intrinsics and distortion matter there.
 *
 * ORB-SLAM3 gets the camera's raw frames and undistorts them itself from the distortion written here.
 * The calibration's time offset isn't a setting: whoever feeds the frames and IMU readings applies it.
 */
object SlamSettingsWriter {
    // ORB-SLAM3 reads every viewer key whether or not a viewer runs, so they are the example's.
    private val VIEWER = """
        Viewer.KeyFrameSize: 0.05
        Viewer.KeyFrameLineWidth: 1.0
        Viewer.GraphLineWidth: 0.9
        Viewer.PointSize: 2.0
        Viewer.CameraSize: 0.08
        Viewer.CameraLineWidth: 3.0
        Viewer.ViewpointX: 0.0
        Viewer.ViewpointY: -0.7
        Viewer.ViewpointZ: -3.5
        Viewer.ViewpointF: 500.0
    """.trimIndent()

    /** The YAML for [c] with the camera running at [fps] frames per second, for a tracker in [mode]. */
    fun yaml(c: Calibration, fps: Int, mode: TrackingMode = TrackingMode.CAMERA_IMU): String {
        require(fps > 0) { "fps must be positive, got $fps" }
        val d = c.distortion
        val (type, coefficients) = when (c.distortionModel) {
            Calibration.RADTAN -> "PinHole" to listOf("k1" to radtanK1(d), "k2" to d[1], "p1" to d[2], "p2" to d[3], "k3" to d[4])
            Calibration.EQUIDISTANT -> "KannalaBrandt8" to listOf("k1" to d[0], "k2" to d[1], "k3" to d[2], "k4" to d[3])
            else -> throw IllegalArgumentException("No ORB-SLAM3 camera model for ${c.distortionModel}")
        }
        val t = c.tImuCam
        val rows = (0 until 4).joinToString(",\n          ") { r -> (0 until 4).joinToString(", ") { col -> real(t[r * 4 + col]) } }
        return buildString {
            appendLine("%YAML:1.0")
            appendLine()
            appendLine("File.version: \"1.0\"")
            appendLine()
            appendLine("Camera.type: \"$type\"")
            appendLine("Camera1.fx: ${real(c.fx)}")
            appendLine("Camera1.fy: ${real(c.fy)}")
            appendLine("Camera1.cx: ${real(c.cx)}")
            appendLine("Camera1.cy: ${real(c.cy)}")
            for ((name, value) in coefficients) appendLine("Camera1.$name: ${real(value)}")
            appendLine("Camera.width: ${c.width}")
            appendLine("Camera.height: ${c.height}")
            appendLine("Camera.fps: $fps")
            appendLine("Camera.RGB: 1")
            appendLine()
            if (mode == TrackingMode.CAMERA_IMU) {
                appendLine("# Camera to IMU: points in the camera frame to the IMU frame")
                appendLine("IMU.T_b_c1: !!opencv-matrix")
                appendLine("   rows: 4")
                appendLine("   cols: 4")
                appendLine("   dt: f")
                appendLine("   data: [$rows]")
                appendLine()
                appendLine("IMU.NoiseGyro: ${real(c.gyroNoiseDensity)}")
                appendLine("IMU.NoiseAcc: ${real(c.accelNoiseDensity)}")
                appendLine("IMU.GyroWalk: ${real(c.gyroRandomWalk)}")
                appendLine("IMU.AccWalk: ${real(c.accelRandomWalk)}")
                appendLine("IMU.Frequency: ${real(c.imuRateHz.toDouble())}")
                appendLine()
            }
            // More features at lower FAST thresholds than EuRoC's 1000 / 20 / 7: the glasses' H.264 frames give
            // about half EuRoC's corners, and with EuRoC's values no map lived long enough to initialise.
            appendLine("ORBextractor.nFeatures: 2000")
            appendLine("ORBextractor.scaleFactor: 1.2")
            appendLine("ORBextractor.nLevels: 8")
            appendLine("ORBextractor.iniThFAST: 10")
            appendLine("ORBextractor.minThFAST: 5")
            appendLine()
            appendLine(VIEWER)
        }
    }

    /**
     * The radtan k1 to write. ORB-SLAM3 undistorts keypoints only when k1 (as a float) isn't 0
     * (Frame::UndistortKeyPoints), whatever the other coefficients, while the depth path's Undistorter
     * undistorts the keyframe whenever any of them isn't. With k1 = 0 and another coefficient set, the
     * tracked points' pixels (DepthScale) would then be distorted ones looked up in an undistorted depth
     * map, and ORB-SLAM3 would track with the distortion left in. So k1 = 0 is written as [TINY_K1] there,
     * which turns ORB-SLAM3's undistortion on and changes no pixel by a measurable amount.
     */
    private fun radtanK1(d: DoubleArray): Double {
        val othersSet = (1 until 5).any { d[it].toFloat() != 0f }
        return if (d[0].toFloat() == 0f && othersSet) TINY_K1 else d[0]
    }

    /** A k1 that counts as set for ORB-SLAM3 and is negligible: r² k1 is 1e-14 at a radius of 10 (normalised). */
    private const val TINY_K1 = 1e-16

    /**
     * [x] as OpenCV's YAML reader takes a real number: always with a decimal point (it refuses an integer
     * where ORB-SLAM3 wants a real) and with a lowercase exponent, like 1.7e-4.
     */
    private fun real(x: Double): String = x.toString().replace('E', 'e')
}
