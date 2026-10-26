package com.example.reconstruction.depth

import com.example.reconstruction.settings.Processor
import kotlin.math.abs

/** What one processor did on the check image: whether it ran, whether it agrees with the CPU, and how fast. */
data class ProcessorTrial(
    val processor: Processor,
    val available: Boolean,
    val matchesCpu: Boolean,
    val inferenceMs: Double,
)

/** How Automatic picks the processor for the depth model. */
object ProcessorPolicy {
    /** The order Automatic tries processors in, and falls back along. */
    val AUTOMATIC_ORDER: List<Processor> = listOf(Processor.ACCELERATOR, Processor.GPU, Processor.CPU)

    /** A processor's output must differ from the CPU's by less than this, as a median fraction of the CPU's. */
    private const val MATCH_TOLERANCE = 0.02

    /** True when [candidate] agrees with the CPU's [reference] output to within [MATCH_TOLERANCE]. */
    fun matches(candidate: FloatArray, reference: FloatArray): Boolean =
        medianRelativeDifference(candidate, reference) < MATCH_TOLERANCE

    /**
     * The median of |c - r| / r over the pixels where the reference r is finite and above 0. A
     * non-finite candidate value counts as an infinite difference. NaN when the sizes differ or no
     * pixel has a usable reference.
     */
    fun medianRelativeDifference(candidate: FloatArray, reference: FloatArray): Double {
        if (candidate.size != reference.size) return Double.NaN
        val differences = DoubleArray(reference.size)
        var count = 0
        for (i in reference.indices) {
            val r = reference[i]
            if (!r.isFinite() || r <= 0f) continue
            val c = candidate[i]
            differences[count++] = if (c.isFinite()) abs(c - r).toDouble() / r else Double.POSITIVE_INFINITY
        }
        if (count == 0) return Double.NaN
        differences.sort(0, count)
        return (differences[(count - 1) / 2] + differences[count / 2]) / 2
    }

    /** The fastest processor that ran and matches the CPU. The CPU when none does. */
    fun choose(trials: List<ProcessorTrial>): Processor =
        trials.filter { it.available && it.matchesCpu }.minByOrNull { it.inferenceMs }?.processor ?: Processor.CPU
}
