package com.example.reconstruction.calibration

import com.example.streamcore.Distortion
import com.example.streamcore.StreamMessage
import java.time.DateTimeException
import java.time.LocalDate
import java.time.LocalDateTime
import java.time.OffsetDateTime
import kotlin.math.abs
import kotlin.math.floor
import kotlin.math.max
import org.json.JSONArray
import org.json.JSONException
import org.json.JSONObject

/**
 * The camera and IMU calibration of one pair of glasses at one resolution, read from the schema 1 JSON
 * that tools/replay/calibration_json.py writes (the keys are described there). [tImuCam], row-major,
 * carries points from the camera frame into the IMU frame; IMU time is camera time plus [timeOffsetS].
 * The noise values are continuous-time densities, and [imuIsDefault] says they are guesses.
 *
 * [distortionModel] is "radtan" (k1, k2, p1, p2, k3) or "equidistant" (k1, k2, k3, k4), and
 * [distortion] holds that model's coefficients in that order.
 */
data class Calibration(
    val deviceId: String,
    val width: Int,
    val height: Int,
    val fx: Double,
    val fy: Double,
    val cx: Double,
    val cy: Double,
    val distortionModel: String,
    val distortion: DoubleArray,
    val tImuCam: DoubleArray,
    val timeOffsetS: Double,
    val imuRateHz: Int,
    val gyroNoiseDensity: Double,
    val gyroRandomWalk: Double,
    val accelNoiseDensity: Double,
    val accelRandomWalk: Double,
    val imuIsDefault: Boolean,
    val reprojectionErrorPx: Double?,
) {
    /**
     * The stream's intrinsics message. Throws [IllegalStateException] unless the model is radtan: the
     * message holds radtan distortion only, and project 1's undistortion is radtan only.
     */
    fun toIntrinsicsMessage(): StreamMessage.CameraIntrinsics {
        check(distortionModel == RADTAN) { "The intrinsics message holds radtan distortion, not $distortionModel" }
        return StreamMessage.CameraIntrinsics(
            fx.toFloat(), fy.toFloat(), cx.toFloat(), cy.toFloat(),
            Distortion(distortion[0].toFloat(), distortion[1].toFloat(), distortion[2].toFloat(), distortion[3].toFloat(), distortion[4].toFloat()),
        )
    }

    // The arrays make the generated versions compare references.
    override fun equals(other: Any?): Boolean =
        other is Calibration &&
            deviceId == other.deviceId &&
            width == other.width &&
            height == other.height &&
            fx == other.fx &&
            fy == other.fy &&
            cx == other.cx &&
            cy == other.cy &&
            distortionModel == other.distortionModel &&
            distortion.contentEquals(other.distortion) &&
            tImuCam.contentEquals(other.tImuCam) &&
            timeOffsetS == other.timeOffsetS &&
            imuRateHz == other.imuRateHz &&
            gyroNoiseDensity == other.gyroNoiseDensity &&
            gyroRandomWalk == other.gyroRandomWalk &&
            accelNoiseDensity == other.accelNoiseDensity &&
            accelRandomWalk == other.accelRandomWalk &&
            imuIsDefault == other.imuIsDefault &&
            reprojectionErrorPx == other.reprojectionErrorPx

    override fun hashCode(): Int {
        var result = deviceId.hashCode()
        result = 31 * result + width
        result = 31 * result + height
        result = 31 * result + fx.hashCode()
        result = 31 * result + fy.hashCode()
        result = 31 * result + cx.hashCode()
        result = 31 * result + cy.hashCode()
        result = 31 * result + distortionModel.hashCode()
        result = 31 * result + distortion.contentHashCode()
        result = 31 * result + tImuCam.contentHashCode()
        result = 31 * result + timeOffsetS.hashCode()
        result = 31 * result + imuRateHz
        result = 31 * result + gyroNoiseDensity.hashCode()
        result = 31 * result + gyroRandomWalk.hashCode()
        result = 31 * result + accelNoiseDensity.hashCode()
        result = 31 * result + accelRandomWalk.hashCode()
        result = 31 * result + imuIsDefault.hashCode()
        result = 31 * result + (reprojectionErrorPx?.hashCode() ?: 0)
        return result
    }

    companion object {
        const val RADTAN = "radtan"
        const val EQUIDISTANT = "equidistant"

        private const val SCHEMA = 1
        private const val ROTATION_TOLERANCE = 1e-3

        private val DISTORTION_KEYS = mapOf(
            RADTAN to listOf("k1", "k2", "p1", "p2", "k3"),
            EQUIDISTANT to listOf("k1", "k2", "k3", "k4"),
        )

        /**
         * Reads a calibration, checking it as the Python tool's `validate` does (unknown extra keys are
         * allowed). Throws [IllegalArgumentException], naming the key, if [json] isn't a valid one.
         * The IMU rate must also be a whole number of hertz.
         */
        fun fromJson(json: String): Calibration {
            val d = try {
                JSONObject(json)
            } catch (e: JSONException) {
                throw IllegalArgumentException("A calibration is a JSON object: ${e.message}", e)
            }
            require(d.opt("schema").let { it is Int && it == SCHEMA }) { "schema is ${d.opt("schema")}, expected $SCHEMA" }
            val deviceId = d.nonEmptyString("deviceId")
            d.nonEmptyString("source")
            val width = d.positiveInt("width")
            val height = d.positiveInt("height")
            val fx = d.number("fx").also { require(it > 0) { "fx must be a positive number, got $it" } }
            val fy = d.number("fy").also { require(it > 0) { "fy must be a positive number, got $it" } }
            val cx = d.number("cx")
            val cy = d.number("cy")
            val timeOffsetS = d.number("timeOffsetS")
            val (model, distortion) = parseDistortion(d.opt("distortion"))
            val tImuCam = parseTransform(d.opt("T_imu_cam"))
            val imu = d.opt("imu") as? JSONObject ?: throw IllegalArgumentException("imu must be an object")
            val rate = imu.number("rateHz", "imu.rateHz")
            require(rate > 0 && rate == floor(rate) && rate <= Int.MAX_VALUE) {
                "imu.rateHz must be a positive whole number, got ${imu.opt("rateHz")}"
            }
            val gyroNoise = imu.nonNegative("gyroNoiseDensity")
            val gyroWalk = imu.nonNegative("gyroRandomWalk")
            val accelNoise = imu.nonNegative("accelNoiseDensity")
            val accelWalk = imu.nonNegative("accelRandomWalk")
            val isDefault = imu.opt("isDefault") as? Boolean
                ?: throw IllegalArgumentException("imu.isDefault must be true or false, got ${imu.opt("isDefault")}")
            require(d.has("reprojectionErrorPx")) { "reprojectionErrorPx must be null or a non-negative number, got null" }
            val error = if (d.isNull("reprojectionErrorPx")) {
                null
            } else {
                d.number("reprojectionErrorPx").also { require(it >= 0) { "reprojectionErrorPx must be null or a non-negative number, got $it" } }
            }
            require(isIsoTime(d.opt("createdAt"))) { "createdAt must be an ISO-8601 time, got ${d.opt("createdAt")}" }
            return Calibration(
                deviceId, width, height, fx, fy, cx, cy, model, distortion, tImuCam, timeOffsetS, rate.toInt(),
                gyroNoise, gyroWalk, accelNoise, accelWalk, isDefault, error,
            )
        }

        private fun JSONObject.nonEmptyString(key: String): String {
            val v = opt(key)
            require(v is String && v.isNotEmpty()) { "$key must be a non-empty string" }
            return v
        }

        /** An integer that is greater than zero; 640.0 and "640" don't count, as in the Python tool. */
        private fun JSONObject.positiveInt(key: String): Int {
            val v = opt(key)
            require(v is Int && v > 0) { "$key must be a positive integer, got $v" }
            return v
        }

        private fun JSONObject.number(key: String, path: String = key): Double {
            val v = opt(key)
            require(v is Number && v.toDouble().isFinite()) { "$path must be a finite number, got $v" }
            return v.toDouble()
        }

        private fun JSONObject.nonNegative(key: String): Double =
            number(key, "imu.$key").also { require(it >= 0) { "imu.$key must be a non-negative number, got $it" } }

        private fun parseDistortion(v: Any?): Pair<String, DoubleArray> {
            val d = v as? JSONObject
            val model = d?.opt("model") as? String
            val keys = DISTORTION_KEYS[model]
            require(d != null && model != null && keys != null) { "distortion.model must be one of ${DISTORTION_KEYS.keys.sorted()}" }
            return model to DoubleArray(keys.size) { d.number(keys[it], "distortion.${keys[it]}") }
        }

        /** A 4x4 rigid transform, row-major: last row [0, 0, 0, 1] and a proper rotation in the top left. */
        private fun parseTransform(v: Any?): DoubleArray {
            val shape = "T_imu_cam must be a 4x4 matrix of finite numbers"
            val rows = v as? JSONArray
            require(rows != null && rows.length() == 4) { shape }
            val m = DoubleArray(16)
            for (r in 0 until 4) {
                val row = rows.opt(r) as? JSONArray
                require(row != null && row.length() == 4) { shape }
                for (c in 0 until 4) {
                    val x = row.opt(c)
                    require(x is Number && x.toDouble().isFinite()) { shape }
                    m[r * 4 + c] = x.toDouble()
                }
            }
            require(m[12] == 0.0 && m[13] == 0.0 && m[14] == 0.0 && m[15] == 1.0) {
                "T_imu_cam's last row must be [0, 0, 0, 1], got ${m.slice(12..15)}"
            }
            var worst = 0.0 // the biggest gap between R times R transposed and the identity
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    var dot = 0.0
                    for (k in 0 until 3) dot += m[i * 4 + k] * m[j * 4 + k]
                    worst = max(worst, abs(dot - if (i == j) 1.0 else 0.0))
                }
            }
            val det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8])
            require(worst <= ROTATION_TOLERANCE && det >= 0) { "T_imu_cam's upper-left 3x3 must be a rotation" }
            return m
        }

        /** True for a string that is a date or a date and time in ISO-8601, with or without an offset. */
        private fun isIsoTime(v: Any?): Boolean {
            if (v !is String) return false
            return listOf<(String) -> Any>(OffsetDateTime::parse, LocalDateTime::parse, LocalDate::parse).any {
                try {
                    it(v)
                    true
                } catch (e: DateTimeException) {
                    false
                }
            }
        }
    }
}
