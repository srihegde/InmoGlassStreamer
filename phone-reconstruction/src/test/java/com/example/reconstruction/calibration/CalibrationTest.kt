package com.example.reconstruction.calibration

import com.example.streamcore.Distortion
import com.example.streamcore.StreamMessage
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class CalibrationTest {
    private fun rejected(message: String, change: (JSONObject) -> Unit) {
        val json = CalibrationFixtures.obj().also(change).toString()
        val e = assertThrows(IllegalArgumentException::class.java) { Calibration.fromJson(json) }
        assertTrue("'${e.message}' should name '$message'", e.message!!.contains(message))
    }

    private fun rejectedText(message: String, change: (String) -> String) {
        val e = assertThrows(IllegalArgumentException::class.java) { Calibration.fromJson(change(CalibrationFixtures.json())) }
        assertTrue("'${e.message}' should name '$message'", e.message!!.contains(message))
    }

    @Test
    fun parsesTheSchemaExample() {
        val c = CalibrationFixtures.calibration()
        assertEquals("glasses-1", c.deviceId)
        assertEquals(640, c.width)
        assertEquals(480, c.height)
        assertEquals(458.654, c.fx, 0.0)
        assertEquals(457.296, c.fy, 0.0)
        assertEquals(320.5, c.cx, 0.0)
        assertEquals(240.25, c.cy, 0.0)
        assertEquals("radtan", c.distortionModel)
        assertArrayEquals(doubleArrayOf(-0.2834, 0.0739, 0.00019, 0.000017, 0.0), c.distortion, 0.0)
        // Row-major.
        assertArrayEquals(
            doubleArrayOf(0.0, -1.0, 0.0, 0.01, 1.0, 0.0, 0.0, -0.02, 0.0, 0.0, 1.0, 0.005, 0.0, 0.0, 0.0, 1.0),
            c.tImuCam,
            0.0,
        )
        assertEquals(0.0035, c.timeOffsetS, 0.0)
        assertEquals(400, c.imuRateHz)
        assertEquals(1.7e-4, c.gyroNoiseDensity, 0.0)
        assertEquals(1.9e-5, c.gyroRandomWalk, 0.0)
        assertEquals(2.0e-3, c.accelNoiseDensity, 0.0)
        assertEquals(3.0e-3, c.accelRandomWalk, 0.0)
        assertTrue(c.imuIsDefault)
        assertEquals(0.21, c.reprojectionErrorPx!!, 0.0)
    }

    @Test
    fun nullReprojectionErrorIsKept() {
        val c = Calibration.fromJson(CalibrationFixtures.obj().put("reprojectionErrorPx", JSONObject.NULL).toString())
        assertNull(c.reprojectionErrorPx)
    }

    @Test
    fun extraKeysAreAllowed() {
        val json = CalibrationFixtures.obj().put("tool", "later").put("imu", CalibrationFixtures.obj().getJSONObject("imu").put("extra", 1))
        assertEquals(CalibrationFixtures.calibration(), Calibration.fromJson(json.toString()))
    }

    @Test
    fun equidistantTakesFourCoefficients() {
        val json = CalibrationFixtures.obj().put(
            "distortion",
            JSONObject().put("model", "equidistant").put("k1", 0.1).put("k2", 0.01).put("k3", 0.001).put("k4", 0.0001),
        )
        val c = Calibration.fromJson(json.toString())
        assertEquals("equidistant", c.distortionModel)
        assertArrayEquals(doubleArrayOf(0.1, 0.01, 0.001, 0.0001), c.distortion, 0.0)
    }

    @Test
    fun rejectsATopLevelKeyThatIsMissing() {
        val keys = listOf(
            "schema", "deviceId", "width", "height", "fx", "fy", "cx", "cy", "distortion", "T_imu_cam",
            "timeOffsetS", "imu", "reprojectionErrorPx", "source", "createdAt",
        )
        for (key in keys) rejected(key) { it.remove(key) }
    }

    @Test
    fun rejectsANestedKeyThatIsMissing() {
        for (key in listOf("k1", "k2", "p1", "p2", "k3", "model")) {
            rejected("distortion.$key") { it.getJSONObject("distortion").remove(key) }
        }
        for (key in listOf("rateHz", "gyroNoiseDensity", "gyroRandomWalk", "accelNoiseDensity", "accelRandomWalk", "isDefault")) {
            rejected("imu.$key") { it.getJSONObject("imu").remove(key) }
        }
        // Equidistant needs k4, which radtan does not.
        rejected("distortion.k4") {
            it.put("distortion", JSONObject().put("model", "equidistant").put("k1", 0).put("k2", 0).put("k3", 0))
        }
    }

    @Test
    fun rejectsAnUnknownSchemaOrDistortionModel() {
        rejected("schema") { it.put("schema", 2) }
        rejected("distortion.model") { it.getJSONObject("distortion").put("model", "fisheye") }
    }

    @Test
    fun rejectsATransformThatIsNotFourByFour() {
        val identity = listOf(listOf(1, 0, 0, 0), listOf(0, 1, 0, 0), listOf(0, 0, 1, 0), listOf(0, 0, 0, 1))
        fun matrix(rows: List<List<Number>>) = JSONArray(rows.map { JSONArray(it) })
        rejected("T_imu_cam") { it.put("T_imu_cam", matrix(identity.take(3))) }
        rejected("T_imu_cam") { it.put("T_imu_cam", matrix(identity.map { row -> row.take(3) })) }
        rejected("T_imu_cam") { it.put("T_imu_cam", matrix(identity + listOf(listOf(0, 0, 0, 1)))) }
        rejected("T_imu_cam") { it.put("T_imu_cam", JSONArray(List(16) { 1 })) }
        rejected("T_imu_cam") { it.put("T_imu_cam", "identity") }
        rejected("T_imu_cam") { it.put("T_imu_cam", matrix(identity).also { m -> m.getJSONArray(1).put(1, "x") }) }
    }

    @Test
    fun rejectsATransformThatIsNotRigid() {
        rejected("last row") { it.getJSONArray("T_imu_cam").getJSONArray(3).put(2, 0.5) }
        rejected("rotation") { it.getJSONArray("T_imu_cam").getJSONArray(0).put(0, 2.0) }
        // A mirror has the right lengths but is not a rotation.
        rejected("rotation") { it.getJSONArray("T_imu_cam").getJSONArray(2).put(2, -1.0) }
    }

    @Test
    fun rejectsValuesOfTheWrongKind() {
        rejected("deviceId") { it.put("deviceId", "") }
        rejected("deviceId") { it.put("deviceId", 7) }
        rejected("source") { it.put("source", "") }
        rejected("width") { it.put("width", 0) }
        // org.json writes 640.0 as 640, so the text is changed instead.
        rejectedText("width") { it.replace("\"width\": 640,", "\"width\": 640.0,") }
        rejected("width") { it.put("width", "640") }
        rejected("height") { it.put("height", -480) }
        rejected("fx") { it.put("fx", 0) }
        rejected("fy") { it.put("fy", -1.0) }
        rejected("cx") { it.put("cx", "x") }
        rejected("cy") { it.put("cy", JSONObject.NULL) }
        rejected("timeOffsetS") { it.put("timeOffsetS", true) }
        rejected("distortion.k1") { it.getJSONObject("distortion").put("k1", "0.1") }
        rejected("imu.rateHz") { it.getJSONObject("imu").put("rateHz", 0) }
        rejected("imu.rateHz") { it.getJSONObject("imu").put("rateHz", 400.5) }
        rejected("imu.gyroNoiseDensity") { it.getJSONObject("imu").put("gyroNoiseDensity", -1e-4) }
        rejected("imu.isDefault") { it.getJSONObject("imu").put("isDefault", "true") }
        rejected("reprojectionErrorPx") { it.put("reprojectionErrorPx", -0.1) }
        rejected("createdAt") { it.put("createdAt", "yesterday") }
        rejected("distortion") { it.put("distortion", "radtan") }
        rejected("imu") { it.put("imu", 400) }
    }

    @Test
    fun rejectsTextThatIsNotAJsonObject() {
        for (text in listOf("", "not json", "[1, 2]", "{\"schema\": 1")) {
            assertThrows(text, IllegalArgumentException::class.java) { Calibration.fromJson(text) }
        }
    }

    @Test
    fun radtanBecomesTheIntrinsicsMessage() {
        val message = CalibrationFixtures.calibration().toIntrinsicsMessage()
        assertEquals(
            StreamMessage.CameraIntrinsics(
                458.654f, 457.296f, 320.5f, 240.25f,
                Distortion(-0.2834f, 0.0739f, 0.00019f, 0.000017f, 0.0f),
            ),
            message,
        )
    }

    @Test
    fun equidistantCannotBecomeTheIntrinsicsMessage() {
        val c = CalibrationFixtures.calibration().copy(distortionModel = "equidistant", distortion = doubleArrayOf(0.1, 0.0, 0.0, 0.0))
        val e = assertThrows(IllegalStateException::class.java) { c.toIntrinsicsMessage() }
        assertTrue(e.message!!.contains("equidistant"))
    }

    @Test
    fun equalityComparesTheArrays() {
        val a = CalibrationFixtures.calibration()
        val b = CalibrationFixtures.calibration()
        assertEquals(a, b)
        assertEquals(a.hashCode(), b.hashCode())
        assertNotEquals(a, a.copy(tImuCam = a.tImuCam.copyOf().also { it[3] = 0.5 }))
        assertNotEquals(a, a.copy(distortion = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0)))
        assertFalse(a.equals(null))
    }
}
