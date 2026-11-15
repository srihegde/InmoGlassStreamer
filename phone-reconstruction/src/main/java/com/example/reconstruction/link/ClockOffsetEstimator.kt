package com.example.reconstruction.link

import kotlin.math.ceil
import kotlin.math.max

/**
 * One ping/pong round trip. The phone times are on the phone's clock and the glasses times on the
 * glasses' clock: the phone sent the ping at [phoneSendNs], the glasses got it at [glassesRecvNs] and
 * answered at [glassesSendNs], and the phone got the answer at [phoneRecvNs].
 */
class ClockSample(
    val pingId: Int,
    val phoneSendNs: Long,
    val glassesRecvNs: Long,
    val glassesSendNs: Long,
    val phoneRecvNs: Long,
) {
    /** The time on the wire, both ways: the round trip without what the glasses spent answering. */
    val rttNs: Long = (phoneRecvNs - phoneSendNs) - (glassesSendNs - glassesRecvNs)

    /** How far the glasses' clock is ahead of the phone's (glasses = phone + offset), assuming equal delay each way. */
    val offsetNs: Long = ((glassesRecvNs - phoneSendNs) + (glassesSendNs - phoneRecvNs)) / 2
}

/**
 * Estimates the glasses' clock offset from the most recent [window] round trips. Delay that differs
 * between the two directions is the only thing that makes a sample's offset wrong, and it hurts most
 * when the round trip is long, so only the lowest-RTT [bestFraction] of the window counts (at least
 * one sample) and the answer is their median.
 *
 * Called from the input thread and read from others, so every method is synchronized.
 */
class ClockOffsetEstimator(val window: Int = 32, val bestFraction: Double = 0.25) {
    private val samples = ArrayDeque<ClockSample>()

    init {
        require(window >= MIN_SAMPLES) { "window must be at least $MIN_SAMPLES, was $window" }
        require(bestFraction > 0.0 && bestFraction <= 1.0) { "bestFraction must be in (0, 1], was $bestFraction" }
    }

    /** Adds a round trip, forgetting the oldest beyond [window]. */
    @Synchronized
    fun add(s: ClockSample) {
        samples.addLast(s)
        while (samples.size > window) samples.removeFirst()
    }

    /** The median offset of the lowest-RTT samples (glasses = phone + offset), or null until there are [MIN_SAMPLES] samples. */
    val offsetNs: Long?
        @Synchronized get() = best()?.let { median(it.map { s -> s.offsetNs }) }

    /** The median round-trip time of the same samples as [offsetNs], or null until there are [MIN_SAMPLES] samples. */
    val rttNs: Long?
        @Synchronized get() = best()?.let { median(it.map { s -> s.rttNs }) }

    /** [glassesNs] on the phone's clock, or null while [offsetNs] is. */
    @Synchronized
    fun glassesToPhone(glassesNs: Long): Long? = offsetNs?.let { glassesNs - it }

    private fun best(): List<ClockSample>? {
        if (samples.size < MIN_SAMPLES) return null
        val count = max(1, ceil(samples.size * bestFraction).toInt())
        return samples.sortedBy { it.rttNs }.take(count)
    }

    private fun median(values: List<Long>): Long {
        val sorted = values.sorted()
        val mid = sorted.size / 2
        return if (sorted.size % 2 == 1) sorted[mid] else sorted[mid - 1] + (sorted[mid] - sorted[mid - 1]) / 2
    }

    companion object {
        const val MIN_SAMPLES = 3
    }
}
