package com.example.glass_transmitter

import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class ImuBatcherTest {

    private val batches = mutableListOf<StreamMessage.ImuBatch>()
    private val batcher = ImuBatcher(emit = { batches += it })

    @Test
    fun emitsAt64Samples() {
        repeat(63) { batcher.add(sample(it), nowNs = 0L) }
        assertTrue(batches.isEmpty())

        batcher.add(sample(63), nowNs = 0L)

        assertEquals(listOf((0 until 64).map(::sample)), batches.map { it.samples })
    }

    @Test
    fun emitsOnceTheFirstSampleIs15msOld() {
        batcher.add(sample(0), nowNs = 100_000_000L)
        batcher.add(sample(1), nowNs = 105_000_000L)
        batcher.add(sample(2), nowNs = 114_999_999L)
        assertTrue(batches.isEmpty())

        batcher.add(sample(3), nowNs = 115_000_000L)
        assertEquals(listOf((0..3).map(::sample)), batches.map { it.samples })

        batcher.add(sample(4), nowNs = 120_000_000L)
        assertEquals("the next batch's age starts at its own first sample", 1, batches.size)
        batcher.add(sample(5), nowNs = 135_000_000L)
        assertEquals(listOf((0..3).map(::sample), (4..5).map(::sample)), batches.map { it.samples })
    }

    @Test
    fun flushEmitsTheRest() {
        repeat(3) { batcher.add(sample(it), nowNs = 0L) }

        batcher.flush()

        assertEquals(listOf((0..2).map(::sample)), batches.map { it.samples })
    }

    @Test
    fun neverEmitsAnEmptyBatch() {
        batcher.flush()
        assertTrue(batches.isEmpty())

        repeat(64) { batcher.add(sample(it), nowNs = 0L) }
        batcher.flush()

        assertEquals(1, batches.size)
        assertTrue(batches.all { it.samples.isNotEmpty() })
    }

    private fun sample(i: Int) =
        ImuSample(if (i % 2 == 0) ImuKind.GYRO else ImuKind.ACCEL, 1_000_000L + i * 1_250_000L, i.toFloat(), -i.toFloat(), 0.5f)
}
