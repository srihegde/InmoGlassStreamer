package com.example.reconstruction.calibration

import android.util.Log
import java.io.File

/**
 * The calibrations kept on the phone in [dir] (the app passes `getExternalFilesDir(DIR_NAME)`), one file
 * per pair of glasses and resolution, named `<deviceId>_<width>x<height>.json` (the calibration tool
 * installs them with `adb push`). A file that can't be read, isn't a valid calibration, or holds a
 * different device or resolution than its name says is skipped, and [warn] says why.
 */
class CalibrationStore(
    private val dir: File,
    private val warn: (String) -> Unit = { Log.w(TAG, it) },
) {
    /** The calibration of [deviceId] at [width] x [height], or null if there isn't a good one. */
    fun find(deviceId: String, width: Int, height: Int): Calibration? {
        // The id comes from the glasses, so it must not point outside the folder.
        if (deviceId.isEmpty() || deviceId.any { it == '/' || it == '\\' || it == '\u0000' }) return null
        val file = File(dir, fileName(deviceId, width, height))
        return if (file.isFile) read(file) else null
    }

    /** Every good calibration, in the order of device, then width, then height. */
    fun all(): List<Calibration> =
        dir.listFiles { f -> f.isFile && f.name.endsWith(EXTENSION) }.orEmpty()
            .mapNotNull { read(it) }
            .sortedWith(compareBy({ it.deviceId }, { it.width }, { it.height }))

    private fun read(file: File): Calibration? {
        val c = try {
            Calibration.fromJson(file.readText())
        } catch (e: Exception) { // unreadable, or not a calibration
            warn("Ignoring the calibration file ${file.name}: ${e.message}")
            return null
        }
        if (file.name != fileName(c.deviceId, c.width, c.height)) {
            warn("Ignoring the calibration file ${file.name}: it holds ${c.deviceId} at ${c.width}x${c.height}")
            return null
        }
        return c
    }

    private fun fileName(deviceId: String, width: Int, height: Int) = "${deviceId}_${width}x$height$EXTENSION"

    companion object {
        /** The folder in the app's external files (`getExternalFilesDir`) that holds the calibrations. */
        const val DIR_NAME = "calibration"

        private const val TAG = "CalibrationStore"
        private const val EXTENSION = ".json"
    }
}
