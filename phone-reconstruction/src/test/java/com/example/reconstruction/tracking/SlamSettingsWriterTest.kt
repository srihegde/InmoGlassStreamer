package com.example.reconstruction.tracking

import com.example.reconstruction.calibration.Calibration
import com.example.reconstruction.calibration.CalibrationFixtures
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class SlamSettingsWriterTest {
    /** The `key: value` lines of [yaml], the way OpenCV's reader sees a flat file. */
    private fun values(yaml: String): Map<String, String> =
        yaml.lines().mapNotNull { Regex("""^([A-Za-z0-9_.]+):\s*(.*?)\s*(#.*)?$""").find(it) }
            .associate { it.groupValues[1] to it.groupValues[2] }

    private fun yaml(c: Calibration = CalibrationFixtures.calibration(), fps: Int = 30) = SlamSettingsWriter.yaml(c, fps)

    @Test
    fun startsLikeAnOpenCvYamlFileAndNamesTheFormatVersion() {
        val y = yaml()
        assertTrue(y.startsWith("%YAML:1.0\n"))
        assertEquals("\"1.0\"", values(y)["File.version"])
    }

    @Test
    fun cameraKeysCarryTheCalibration() {
        val v = values(yaml())
        assertEquals("\"PinHole\"", v["Camera.type"])
        assertEquals("458.654", v["Camera1.fx"])
        assertEquals("457.296", v["Camera1.fy"])
        assertEquals("320.5", v["Camera1.cx"])
        assertEquals("240.25", v["Camera1.cy"])
        assertEquals("-0.2834", v["Camera1.k1"])
        assertEquals("0.0739", v["Camera1.k2"])
        // Small values may come out with an exponent, so they are compared as numbers.
        assertEquals(0.00019, v["Camera1.p1"]!!.toDouble(), 0.0)
        assertEquals(0.000017, v["Camera1.p2"]!!.toDouble(), 0.0)
        assertEquals("0.0", v["Camera1.k3"])
        assertEquals("640", v["Camera.width"])
        assertEquals("480", v["Camera.height"])
        assertEquals("30", v["Camera.fps"])
        assertEquals("1", v["Camera.RGB"])
    }

    @Test
    fun theFrameRateIsTheOneAsked() {
        assertEquals("15", values(yaml(fps = 15))["Camera.fps"])
        assertThrows(IllegalArgumentException::class.java) { yaml(fps = 0) }
    }

    @Test
    fun aWholeNumberIsStillWrittenAsARealNumber() {
        // ORB-SLAM3 reads these as reals and aborts on an integer node, so 500 must read 500.0.
        val c = CalibrationFixtures.calibration().copy(fx = 500.0, fy = 500.0, cx = 320.0, cy = 240.0)
        val y = yaml(c)
        assertTrue(y, y.contains("Camera1.fx: 500.0\n"))
        val v = values(y)
        assertEquals("320.0", v["Camera1.cx"])
        assertEquals("240.0", v["Camera1.cy"])
    }

    @Test
    fun smallNumbersUseALowercaseExponent() {
        val c = CalibrationFixtures.calibration().copy(distortion = doubleArrayOf(0.1, 0.01, 1.0e-6, -2.5e-5, 0.0))
        val v = values(yaml(c))
        assertEquals("1.0e-6", v["Camera1.p1"])
        assertEquals("-2.5e-5", v["Camera1.p2"])
    }

    @Test
    fun aZeroK1WithOtherCoefficientsSetStillTurnsOrbSlam3sUndistortionOn() {
        // ORB-SLAM3 undistorts keypoints only when k1 isn't 0; the depth path whenever any coefficient isn't.
        val tangential = CalibrationFixtures.calibration().copy(distortion = doubleArrayOf(0.0, 0.02, 1.0e-3, 0.0, 0.0))
        val v = values(yaml(tangential))
        assertEquals("1.0e-16", v["Camera1.k1"])
        assertTrue("non-zero as a float too", v["Camera1.k1"]!!.toFloat() != 0f)
        assertEquals("0.02", v["Camera1.k2"])
        // No distortion at all stays none for both.
        val pinhole = CalibrationFixtures.calibration().copy(distortion = DoubleArray(5))
        assertEquals("0.0", values(yaml(pinhole))["Camera1.k1"])
    }

    @Test
    fun theImuToCameraTransformIsAFourByFourOpenCvMatrix() {
        val y = yaml()
        assertTrue(y, y.contains("IMU.T_b_c1: !!opencv-matrix\n"))
        val block = y.substringAfter("IMU.T_b_c1: !!opencv-matrix\n").substringBefore("\n\n")
        assertTrue(block, Regex("""rows: 4\s+cols: 4\s+dt: f\s+data: \[""").containsMatchIn(block))
        val data = block.substringAfter("data: [").substringBefore("]").split(",").map { it.trim().toDouble() }
        // The calibration's T_imu_cam, row by row: it carries camera points into the IMU frame, as ORB-SLAM3's Tbc does.
        assertArrayEquals(CalibrationFixtures.calibration().tImuCam, data.toDoubleArray(), 0.0)
    }

    @Test
    fun imuNoiseAndRateComeFromTheCalibration() {
        val v = values(yaml())
        assertEquals(1.7e-4, v["IMU.NoiseGyro"]!!.toDouble(), 0.0)
        assertEquals(2.0e-3, v["IMU.NoiseAcc"]!!.toDouble(), 0.0)
        assertEquals(1.9e-5, v["IMU.GyroWalk"]!!.toDouble(), 0.0)
        assertEquals(3.0e-3, v["IMU.AccWalk"]!!.toDouble(), 0.0)
        // A real number, like the noise: ORB-SLAM3 reads IMU.Frequency as a float.
        assertEquals("400.0", v["IMU.Frequency"])
        assertEquals("200.0", values(yaml(CalibrationFixtures.calibration().copy(imuRateHz = 200)))["IMU.Frequency"])
    }

    @Test
    fun theExtractorFindsMoreCornersThanEuRoCsAndTheViewerKeepsItsDefaults() {
        // The glasses' encoded frames give about half EuRoC's FAST corners, so the extractor asks for more
        // features at lower thresholds (room-capture diagnosis, 2026-11-02); scale factor and levels stay EuRoC's.
        for (fps in listOf(15, 24, 30)) {
            val v = values(yaml(fps = fps))
            assertEquals("2000", v["ORBextractor.nFeatures"])
            assertEquals("1.2", v["ORBextractor.scaleFactor"])
            assertEquals("8", v["ORBextractor.nLevels"])
            assertEquals("10", v["ORBextractor.iniThFAST"])
            assertEquals("5", v["ORBextractor.minThFAST"])
        }
        val v = values(yaml())
        // ORB-SLAM3 reads every one of these, whether or not a viewer runs.
        for (key in listOf(
            "Viewer.KeyFrameSize", "Viewer.KeyFrameLineWidth", "Viewer.GraphLineWidth", "Viewer.PointSize",
            "Viewer.CameraSize", "Viewer.CameraLineWidth", "Viewer.ViewpointX", "Viewer.ViewpointY",
            "Viewer.ViewpointZ", "Viewer.ViewpointF",
        )) {
            assertTrue(key, v.containsKey(key))
            v.getValue(key).toDouble()
        }
    }

    @Test
    fun everyKeyTheMonocularInertialLoaderReadsIsThere() {
        val keys = values(yaml()).keys
        val required = listOf(
            "Camera.type", "Camera1.fx", "Camera1.fy", "Camera1.cx", "Camera1.cy", "Camera.width", "Camera.height",
            "Camera.fps", "Camera.RGB", "IMU.NoiseGyro", "IMU.NoiseAcc", "IMU.GyroWalk", "IMU.AccWalk", "IMU.Frequency",
            "IMU.T_b_c1", "ORBextractor.nFeatures", "ORBextractor.scaleFactor", "ORBextractor.nLevels",
            "ORBextractor.iniThFAST", "ORBextractor.minThFAST", "Viewer.KeyFrameSize",
        )
        assertEquals(emptyList<String>(), required.filter { it !in keys })
        // No resizing: the keys that would rescale the intrinsics are left out.
        assertFalse(keys.contains("Camera.newWidth"))
        assertFalse(keys.contains("Camera.newHeight"))
    }

    @Test
    fun equidistantIsKannalaBrandt8() {
        val c = CalibrationFixtures.calibration().copy(distortionModel = "equidistant", distortion = doubleArrayOf(0.1, 0.01, 0.001, 0.0001))
        val v = values(yaml(c))
        assertEquals("\"KannalaBrandt8\"", v["Camera.type"])
        assertEquals("0.1", v["Camera1.k1"])
        assertEquals("0.01", v["Camera1.k2"])
        assertEquals("0.001", v["Camera1.k3"])
        assertEquals("1.0e-4", v["Camera1.k4"])
        assertNull(v["Camera1.p1"])
        assertNull(v["Camera1.p2"])
    }

    @Test
    fun monocularHasTheCameraAndExtractorButNoImuKeys() {
        val camera = values(yaml())
        val v = values(SlamSettingsWriter.yaml(CalibrationFixtures.calibration(), 30, TrackingMode.CAMERA))
        val required = listOf(
            "Camera.type", "Camera1.fx", "Camera1.fy", "Camera1.cx", "Camera1.cy", "Camera1.k1", "Camera.width",
            "Camera.height", "Camera.fps", "Camera.RGB", "ORBextractor.nFeatures", "ORBextractor.iniThFAST",
            "ORBextractor.minThFAST", "Viewer.KeyFrameSize",
        )
        for (key in required) assertEquals(key, camera[key], v[key])
        assertEquals(emptyList<String>(), v.keys.filter { it.startsWith("IMU.") })
    }
}
