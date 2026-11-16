package com.example.reconstruction.settings

import com.example.reconstruction.calibration.Calibration
import kotlin.math.roundToInt

/** The words the settings sheet shows for the values, and the choices it offers. */
object SettingsText {
    /** The point spacings the sheet offers, in centimetres. */
    val DETAIL_CHOICES_CM = listOf(1, 2, 3, 4, 5)

    /** The depth ranges the sheet offers, in metres. */
    val DEPTH_RANGE_CHOICES_M = listOf(4, 5, 6, 8, 10, 12, 15)

    /** The video sizes the sheet offers for the glasses, as width and height in pixels. */
    val RESOLUTION_CHOICES = listOf(320 to 240, 640 to 480, 1280 to 720)

    /** The frame rates the sheet offers, in frames per second. */
    val FPS_CHOICES = listOf(15, 24, 30)

    /** The video bitrates the sheet offers, in bits per second. */
    val BITRATE_CHOICES_BPS = listOf(500_000, 1_000_000, 1_500_000, 2_000_000, 3_000_000)

    /** The keyframe intervals the sheet offers, in milliseconds. */
    val KEYFRAME_CHOICES_MS = listOf(500, 1000, 2000)

    /** E.g. "2 cm points". */
    fun detail(s: ReconSettings): String = "${(s.voxelSizeM * 100).roundToInt()} cm points"

    /** E.g. "up to 8 m". */
    fun depthRange(s: ReconSettings): String = "up to ${metres(s.maxDepthM)} m"

    /** "set by room size" while the value follows the room size; null once it has been overridden. */
    fun overrideNote(isOverride: Boolean): String? = if (isOverride) null else "set by room size"

    /** [bps] in megabits per second without a needless ".0": "0.5", "1", "1.5". */
    fun megabitsPerSecond(bps: Int): String = trimmed(bps / 1_000_000.0)

    /** A point count in thousands: "50k", "100k". */
    fun thousands(points: Int): String = "${trimmed(points / 1000.0)}k"

    /** [ms] in seconds without a needless ".0": "0.5", "1", "2". */
    fun seconds(ms: Int): String = trimmed(ms / 1000.0)

    /** The sizes [deviceId] has a calibration for, smallest first. */
    fun calibratedResolutions(all: List<Calibration>, deviceId: String): List<Pair<Int, Int>> =
        all.filter { it.deviceId == deviceId }.map { it.width to it.height }.sortedWith(compareBy({ it.first }, { it.second }))

    private fun trimmed(x: Double): String = if (x == x.roundToInt().toDouble()) "${x.roundToInt()}" else x.toString()

    private fun metres(m: Float): String = if (m == m.roundToInt().toFloat()) "${m.roundToInt()}" else m.toString()
}
