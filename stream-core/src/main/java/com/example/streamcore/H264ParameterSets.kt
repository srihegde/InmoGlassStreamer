package com.example.streamcore

/**
 * Splits the H.264 codec config the encoder emits into its SPS and PPS units. Android decoders
 * expect them as separate buffers ("csd-0" and "csd-1"); some reject both packed into one.
 */
object H264ParameterSets {

    private const val NAL_TYPE_SPS = 7
    private const val NAL_TYPE_PPS = 8
    private const val NAL_TYPE_MASK = 0x1F

    /**
     * Returns the SPS and PPS units from Annex-B [codecConfig], each including its start code,
     * or null when either is missing.
     */
    fun split(codecConfig: ByteArray): Pair<ByteArray, ByteArray>? {
        // Where each start code begins, and where the unit after it begins.
        val codeStarts = mutableListOf<Int>()
        val unitStarts = mutableListOf<Int>()
        var i = 0
        while (i + 2 < codecConfig.size) {
            if (codecConfig[i] == ZERO && codecConfig[i + 1] == ZERO && codecConfig[i + 2] == ONE) {
                // 00 00 01 preceded by a zero is the four-byte form 00 00 00 01.
                codeStarts += if (i > 0 && codecConfig[i - 1] == ZERO) i - 1 else i
                unitStarts += i + 3
                i += 3
            } else {
                i++
            }
        }

        var sps: ByteArray? = null
        var pps: ByteArray? = null
        for (k in codeStarts.indices) {
            val end = if (k + 1 < codeStarts.size) codeStarts[k + 1] else codecConfig.size
            if (unitStarts[k] >= end) continue
            val unit = codecConfig.copyOfRange(codeStarts[k], end)
            when (codecConfig[unitStarts[k]].toInt() and NAL_TYPE_MASK) {
                NAL_TYPE_SPS -> sps = unit
                NAL_TYPE_PPS -> pps = unit
            }
        }
        return if (sps != null && pps != null) sps to pps else null
    }

    private const val ZERO: Byte = 0
    private const val ONE: Byte = 1
}
