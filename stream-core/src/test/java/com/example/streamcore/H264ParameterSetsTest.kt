package com.example.streamcore

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class H264ParameterSetsTest {

    private val sps = byteArrayOf(0x67, 0x42, 0x00, 0x1e)
    private val pps = byteArrayOf(0x68, 0xce.toByte(), 0x3c, 0x80.toByte())
    private val fourByteStart = byteArrayOf(0, 0, 0, 1)
    private val threeByteStart = byteArrayOf(0, 0, 1)

    @Test
    fun splitsUnitsWithFourByteStartCodes() {
        val split = H264ParameterSets.split(fourByteStart + sps + fourByteStart + pps)

        assertNotNull(split)
        assertArrayEquals(fourByteStart + sps, split!!.first)
        assertArrayEquals(fourByteStart + pps, split.second)
    }

    @Test
    fun splitsUnitsWithThreeByteStartCodes() {
        val split = H264ParameterSets.split(threeByteStart + sps + threeByteStart + pps)

        assertNotNull(split)
        assertArrayEquals(threeByteStart + sps, split!!.first)
        assertArrayEquals(threeByteStart + pps, split.second)
    }

    @Test
    fun findsParameterSetsInEitherOrder() {
        val split = H264ParameterSets.split(fourByteStart + pps + fourByteStart + sps)

        assertNotNull(split)
        assertArrayEquals(fourByteStart + sps, split!!.first)
        assertArrayEquals(fourByteStart + pps, split.second)
    }

    @Test
    fun returnsNullWhenPpsIsMissing() {
        assertNull(H264ParameterSets.split(fourByteStart + sps))
    }

    @Test
    fun returnsNullWithoutStartCodes() {
        assertNull(H264ParameterSets.split(sps + pps))
    }
}
