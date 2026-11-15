package com.example.reconstruction.link

import com.example.streamcore.StreamMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class ClockOffsetEstimatorTest {
    private val ms = 1_000_000L
    private val trueOffsetNs = 5_000 * ms // glasses = phone + 5 s

    /** A round trip that left the phone at [phoneSendNs], with the given one-way delays and glasses processing time. */
    private fun sample(
        id: Int,
        phoneSendNs: Long,
        upNs: Long,
        downNs: Long,
        offsetNs: Long = trueOffsetNs,
        processingNs: Long = 1 * ms,
    ): ClockSample {
        val glassesRecv = phoneSendNs + upNs + offsetNs
        val glassesSend = glassesRecv + processingNs
        val phoneRecv = glassesSend - offsetNs + downNs
        return ClockSample(id, phoneSendNs, glassesRecv, glassesSend, phoneRecv)
    }

    private fun symmetric(id: Int, oneWayNs: Long = 10 * ms, offsetNs: Long = trueOffsetNs) =
        sample(id, 100_000 * ms + id * 1_000 * ms, oneWayNs, oneWayNs, offsetNs)

    @Test
    fun exactOffsetWithSymmetricDelay() {
        val e = ClockOffsetEstimator()
        for (i in 0 until 8) e.add(symmetric(i))
        assertEquals(trueOffsetNs.toDouble(), e.offsetNs!!.toDouble(), 0.1 * ms)
        // 10 ms each way plus 1 ms on the glasses; the glasses' processing time is not part of the round trip.
        assertEquals(20.0 * ms, e.rttNs!!.toDouble(), 0.1 * ms)
    }

    @Test
    fun sampleComputesRttAndOffsetFromTheFourTimestamps() {
        val s = ClockSample(pingId = 7, phoneSendNs = 1_000, glassesRecvNs = 5_000_000_500, glassesSendNs = 5_000_000_900, phoneRecvNs = 2_000)
        assertEquals(1_000L - 400L, s.rttNs)
        assertEquals(((5_000_000_500L - 1_000L) + (5_000_000_900L - 2_000L)) / 2, s.offsetNs)
    }

    @Test
    fun sampleBuildsFromAPong() {
        val pong = StreamMessage.ClockPong(pingId = 3, phoneSendNs = 10, glassesRecvNs = 20, glassesSendNs = 30)
        val s = ClockSample(pong.pingId, pong.phoneSendNs, pong.glassesRecvNs, pong.glassesSendNs, phoneRecvNs = 50)
        assertEquals(3, s.pingId)
        assertEquals((50L - 10L) - (30L - 20L), s.rttNs)
    }

    @Test
    fun lowRttSamplesWinOverSpikes() {
        val e = ClockOffsetEstimator()
        for (i in 0 until 32) {
            val sendNs = 100_000 * ms + i * 1_000 * ms
            // Three in every eight are spikes: 200 ms round trip, 190 ms up and 10 ms down, which skews the offset by 90 ms.
            if (i % 8 < 3) e.add(sample(i, sendNs, upNs = 190 * ms, downNs = 10 * ms))
            else e.add(sample(i, sendNs, upNs = 2_500_000, downNs = 2_500_000))
        }
        assertEquals(trueOffsetNs.toDouble(), e.offsetNs!!.toDouble(), 1.0 * ms)
        assertEquals(5.0 * ms, e.rttNs!!.toDouble(), 0.1 * ms)
    }

    @Test
    fun lowRttSamplesWinEvenWhenSpikesAreTheMajority() {
        val e = ClockOffsetEstimator()
        for (i in 0 until 32) {
            val sendNs = 100_000 * ms + i * 1_000 * ms
            // Twenty of the 32 are spikes, so the median of all of them would be off by 90 ms.
            if (i % 8 < 5) e.add(sample(i, sendNs, upNs = 190 * ms, downNs = 10 * ms))
            else e.add(sample(i, sendNs, upNs = 2_500_000, downNs = 2_500_000))
        }
        assertEquals(trueOffsetNs.toDouble(), e.offsetNs!!.toDouble(), 1.0 * ms)
    }

    @Test
    fun spikesAloneAreStillUsedWhenTheyAreAllThereIs() {
        val e = ClockOffsetEstimator()
        for (i in 0 until 3) e.add(sample(i, i * 1_000 * ms, upNs = 190 * ms, downNs = 10 * ms))
        assertEquals((trueOffsetNs + 90 * ms).toDouble(), e.offsetNs!!.toDouble(), 0.1 * ms)
    }

    @Test
    fun windowForgetsOldSamples() {
        val e = ClockOffsetEstimator(window = 8, bestFraction = 0.5)
        for (i in 0 until 8) e.add(symmetric(i, offsetNs = 1_000 * ms))
        assertEquals(1_000.0 * ms, e.offsetNs!!.toDouble(), 0.1 * ms)
        for (i in 8 until 16) e.add(symmetric(i, offsetNs = 2_000 * ms))
        assertEquals(2_000.0 * ms, e.offsetNs!!.toDouble(), 0.1 * ms)
    }

    @Test
    fun nullUntilThreeSamples() {
        val e = ClockOffsetEstimator()
        assertNull(e.offsetNs)
        assertNull(e.rttNs)
        assertNull(e.glassesToPhone(1_000))
        e.add(symmetric(0))
        e.add(symmetric(1))
        assertNull(e.offsetNs)
        assertNull(e.rttNs)
        assertNull(e.glassesToPhone(1_000))
        e.add(symmetric(2))
        assertNotNull(e.offsetNs)
        assertNotNull(e.rttNs)
        assertNotNull(e.glassesToPhone(1_000))
    }

    @Test
    fun glassesToPhoneSubtractsOffset() {
        val e = ClockOffsetEstimator()
        for (i in 0 until 4) e.add(symmetric(i))
        val offset = e.offsetNs!!
        assertEquals(12_000 * ms - offset, e.glassesToPhone(12_000 * ms))
        assertEquals(7_000.0 * ms, e.glassesToPhone(12_000 * ms)!!.toDouble(), 0.1 * ms)
    }
}
