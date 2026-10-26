package com.example.reconstruction.settings

import kotlin.math.roundToInt

/** The words the settings sheet shows for the values, and the choices it offers. */
object SettingsText {
    /** The point spacings the sheet offers, in centimetres. */
    val DETAIL_CHOICES_CM = listOf(1, 2, 3, 4, 5)

    /** The depth ranges the sheet offers, in metres. */
    val DEPTH_RANGE_CHOICES_M = listOf(4, 5, 6, 8, 10, 12, 15)

    /** E.g. "2 cm points". */
    fun detail(s: ReconSettings): String = "${(s.voxelSizeM * 100).roundToInt()} cm points"

    /** E.g. "up to 8 m". */
    fun depthRange(s: ReconSettings): String = "up to ${metres(s.maxDepthM)} m"

    /** "set by room size" while the value follows the room size; null once it has been overridden. */
    fun overrideNote(isOverride: Boolean): String? = if (isOverride) null else "set by room size"

    private fun metres(m: Float): String = if (m == m.roundToInt().toFloat()) "${m.roundToInt()}" else m.toString()
}
