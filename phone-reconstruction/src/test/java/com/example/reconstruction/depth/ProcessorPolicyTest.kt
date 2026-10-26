package com.example.reconstruction.depth

import com.example.reconstruction.settings.Processor
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ProcessorPolicyTest {
    private fun trial(
        processor: Processor,
        inferenceMs: Double,
        available: Boolean = true,
        matchesCpu: Boolean = true,
    ) = ProcessorTrial(processor, available, matchesCpu, inferenceMs)

    private val reference = FloatArray(100) { 2f + it * 0.01f }

    private fun scaled(factor: Float) = FloatArray(reference.size) { reference[it] * factor }

    @Test
    fun automaticOrderIsAcceleratorThenGpuThenCpu() {
        assertEquals(listOf(Processor.ACCELERATOR, Processor.GPU, Processor.CPU), ProcessorPolicy.AUTOMATIC_ORDER)
    }

    @Test
    fun choosesFastestMatching() {
        val trials = listOf(
            trial(Processor.ACCELERATOR, 30.0),
            trial(Processor.GPU, 20.0),
            trial(Processor.CPU, 100.0),
        )
        assertEquals(Processor.GPU, ProcessorPolicy.choose(trials))
    }

    @Test
    fun ignoresUnavailable() {
        val trials = listOf(
            trial(Processor.ACCELERATOR, 1.0, available = false),
            trial(Processor.GPU, 20.0),
            trial(Processor.CPU, 100.0),
        )
        assertEquals(Processor.GPU, ProcessorPolicy.choose(trials))
    }

    @Test
    fun ignoresNonMatching() {
        val trials = listOf(
            trial(Processor.ACCELERATOR, 5.0, matchesCpu = false),
            trial(Processor.GPU, 20.0, matchesCpu = false),
            trial(Processor.CPU, 100.0),
        )
        assertEquals(Processor.CPU, ProcessorPolicy.choose(trials))
    }

    @Test
    fun fallsBackToCpu() {
        val unusable = listOf(
            trial(Processor.ACCELERATOR, 5.0, available = false),
            trial(Processor.GPU, 20.0, matchesCpu = false),
        )
        assertEquals(Processor.CPU, ProcessorPolicy.choose(unusable))
        assertEquals(Processor.CPU, ProcessorPolicy.choose(emptyList()))
    }

    @Test
    fun matchesWithinTwoPercent() {
        assertTrue(ProcessorPolicy.matches(scaled(1.01f), reference))
        assertFalse(ProcessorPolicy.matches(scaled(1.05f), reference))
        assertTrue(ProcessorPolicy.matches(scaled(0.99f), reference))
        assertFalse(ProcessorPolicy.matches(scaled(0.95f), reference))
    }

    @Test
    fun matchesUsesTheMedianSoAFewWildPixelsDoNotCount() {
        val candidate = scaled(1.01f)
        for (i in 0 until 10) candidate[i] = 1000f
        assertTrue(ProcessorPolicy.matches(candidate, reference))
    }

    @Test
    fun matchesIgnoresNonFiniteReference() {
        val ref = reference.copyOf()
        val candidate = scaled(1.01f)
        // Most of the reference is unusable (NaN, infinite, zero or negative) and the candidate disagrees
        // there; the 40 usable pixels agree to 1%. Counting the unusable ones would fail the match.
        val unusable = floatArrayOf(Float.NaN, Float.POSITIVE_INFINITY, 0f, -1f)
        for (i in 0 until 60) {
            ref[i] = unusable[i % unusable.size]
            candidate[i] = 500f
        }
        assertTrue(ProcessorPolicy.matches(candidate, ref))
        assertEquals(0.01, ProcessorPolicy.medianRelativeDifference(candidate, ref), 1e-4)
    }

    @Test
    fun aNonFiniteCandidateDoesNotMatch() {
        val broken = FloatArray(reference.size) { Float.NaN }
        assertFalse(ProcessorPolicy.matches(broken, reference))
        val halfBroken = scaled(1.0f)
        for (i in 0 until 60) halfBroken[i] = Float.NaN
        assertFalse(ProcessorPolicy.matches(halfBroken, reference))
    }

    @Test
    fun noUsableReferenceOrDifferentSizesDoNotMatch() {
        val noDepth = FloatArray(reference.size) { Float.NaN }
        assertFalse(ProcessorPolicy.matches(reference, noDepth))
        assertFalse(ProcessorPolicy.matches(reference.copyOf(50), reference))
    }
}
