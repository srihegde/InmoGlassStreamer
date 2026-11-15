package com.example.reconstruction.calibration

import org.json.JSONObject

/**
 * A calibration as tools/replay/calibration_json.py writes it (see resources/calibration), for the
 * tests that read, store or turn one into settings.
 */
object CalibrationFixtures {
    const val DEVICE_ID = "glasses-1"
    const val WIDTH = 640
    const val HEIGHT = 480

    /** The fixture's JSON text. */
    fun json(): String =
        checkNotNull(CalibrationFixtures::class.java.getResourceAsStream("/calibration/${DEVICE_ID}_${WIDTH}x$HEIGHT.json")) {
            "Missing test resource"
        }.use { String(it.readBytes(), Charsets.UTF_8) }

    /** The fixture's JSON, for a test to change before it reads it back with [JSONObject.toString]. */
    fun obj(): JSONObject = JSONObject(json())

    fun calibration(): Calibration = Calibration.fromJson(json())
}
