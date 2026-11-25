package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Pose

/**
 * A camera-only frame the tracker tracked, kept for the keyframe selection: its pose in the map's own
 * units ([rawPose]), its tracked map points (u, v, z triples, see [TrackResult.trackedPoints]), the
 * [MapScale] token of its map, and the map's scale when it was tracked, if settled.
 */
class FrameTrack(val rawPose: Pose, val points: FloatArray, val token: Int, val scale: Double?) {
    /** The pose to select keyframes with: metric once the scale is known, in map units before. */
    val pose: Pose get() = scale?.let { scaled(rawPose, it) } ?: rawPose

    companion object {
        /** [p] with its translation multiplied by [scale]: a map-unit pose in metres. */
        fun scaled(p: Pose, scale: Double) = Pose(p.position * scale, p.rotation)
    }
}

/**
 * The map a camera-only capture builds its model in, and that map's [DepthScale] (camera-only
 * amendment, 2026-11-02). The tracker's worker [follow]s the map it tracks in; the reconstruction's
 * worker adds each keyframe's scale sample for the map that keyframe was tracked in. Until the scale
 * has settled nothing is fused, so another map simply becomes the map: its scale starts again, and
 * keyframes and samples of the old one are ignored, which a new token per map makes easy to tell. Once
 * the scale settles the map is locked for the rest of the capture: its kept keyframes are fused, and the
 * gate opens for it alone.
 *
 * A tracker that replaces another one (the glasses' clock jumped back) [restart]s it: its map ids start
 * again, so they are told apart by generation, and frames still coming from the old tracker are ignored.
 *
 * When ORB-SLAM3 merges a later map into the locked one, the merged map goes on under the later map's id
 * ([merged]) in the locked map's frame and units, so its scale goes on too: the merge has already
 * rescaled the later map's part to the locked map's units.
 *
 * When the locked map itself is merged into an older map, the tracker carries it over in its own frame,
 * its units converted through the merge's Sim3 (see [Tracker.keepFrameOf]). That scale is only as good as
 * the merge's, so it is checked before anything more is fused ([startCarryoverCheck]; fix round 2's
 * ruling): until [CARRYOVER_SAMPLES] new samples have come, [scaleFor] is null, so keyframes are held as
 * while the scale settled. Then the median of those samples over the carried scale must be within
 * [[CARRYOVER_MIN_RATIO], [CARRYOVER_MAX_RATIO]]: if it is, the samples join the map's scale and the held
 * keyframes are fused; if not, the map is given up on for good ([carryoverRejected]): its held and later
 * keyframes are dropped.
 *
 * Once settled, the scale can become uncertain: its latest samples disagree with it ([DepthScale.uncertain]).
 * Meanwhile [scaleFor] is null, so keyframes are held as while the scale settled, until agreeing samples
 * make it certain again ([ScaleOutcome.RESTORED]); [scaleUncertain] tells the tracker's policy.
 *
 * [onSettled] hears when the scale settles, and [onCarryover] when a carry-over is checked (the ratio, and
 * whether it was accepted), for the run log, on the reconstruction's worker. Thread-safe.
 */
class MapScale(
    private val onSettled: (scale: Double, samples: Int) -> Unit = { _, _ -> },
    private val onCarryover: (ratio: Double, accepted: Boolean) -> Unit = { _, _ -> },
    newDepthScale: () -> DepthScale = ::DepthScale,
) {
    /**
     * What a keyframe's scale sample did ([outcome]), for scale-samples.csv: the map it counted for ([mapId],
     * null if ignored), the map's scale after it ([scale], null until settled), and whether keyframes held for
     * a scale can be fused now ([releases]: the scale settled, a carry-over check passed, or it was restored).
     */
    data class SampleResult(val outcome: ScaleOutcome, val mapId: Int?, val scale: Double?, val releases: Boolean)

    /** One map's scale, for run.json: its id, how many samples it had, and its scale at the end (null if it never settled). */
    data class MapRecord(val mapId: Int, val samples: Int, val finalScale: Double?)

    private val depthScale = newDepthScale()
    private var generation = 0
    private var mapId: Int? = null
    private var mapGeneration = 0 // the tracker generation the followed map belongs to
    private var token = 0
    private var locked = false
    private val past = ArrayList<MapRecord>()

    // A carry-over being checked: the scale carried, and the new samples so far; and whether one was rejected.
    private var carried: Double? = null
    private val carryoverSamples = ArrayList<Double>()
    private var rejected = false

    /** Whether a carry-over is being checked: keyframes are held meanwhile. */
    val checkingCarryover: Boolean @Synchronized get() = carried != null

    /** Whether the locked map's scale is uncertain: keyframes are held meanwhile. */
    val scaleUncertain: Boolean @Synchronized get() = locked && !rejected && depthScale.uncertain

    /** Whether the scale has settled and the map is locked. */
    val isLocked: Boolean @Synchronized get() = locked

    /** The map's scale once settled; null before. */
    val scale: Double? @Synchronized get() = depthScale.scale

    /** Every map that was followed, oldest first, with its samples and scale so far. */
    val records: List<MapRecord>
        @Synchronized get() = past + listOfNotNull(mapId?.let { MapRecord(it, depthScale.samples, depthScale.scale) })

    /** The samples taken over every map. */
    val totalSamples: Int @Synchronized get() = records.sumOf { it.samples }

    /**
     * A new tracker took over; returns its generation. Unless the map is locked (then the new tracker's
     * frames are never fused), the map is forgotten and the next one followed starts again.
     */
    @Synchronized
    fun restart(): Int {
        generation++
        if (!locked) forgetMap()
        return generation
    }

    /**
     * The tracker of [generation] tracked a frame in map [id]: returns that map's token, or null when the
     * frame doesn't count (an old tracker's, or another map than the locked one). Before the lock a map
     * other than the one followed becomes the one followed, with a new token and its scale started again.
     */
    @Synchronized
    fun follow(generation: Int, id: Int): Int? {
        if (generation != this.generation) return null
        if (id == mapId && generation == mapGeneration) return token
        if (locked) return null
        forgetMap()
        mapId = id
        mapGeneration = generation
        return token
    }

    /**
     * The tracker of [generation] started a new map, or reset the one followed in place (it keeps its id):
     * unless locked, the map followed is forgotten, so what was measured before can't count for it. Returns
     * the locked map's id if the scale had already settled, null otherwise.
     */
    @Synchronized
    fun newMap(generation: Int): Int? {
        if (locked) return lockedMap(generation)
        if (generation == this.generation && mapId != null) forgetMap()
        return null
    }

    /**
     * The tracker of [generation] merged map [from] into map [into]: if [into] is the locked map, the merged
     * map, under [from]'s id, is the locked map from now on, with the same token and scale. True if it was.
     */
    @Synchronized
    fun merged(generation: Int, from: Int, into: Int): Boolean {
        if (!locked || generation != mapGeneration || mapId != into) return false
        mapId = from
        return true
    }

    /**
     * The locked map of tracker [generation] has been merged into an older map and carried over in its own
     * frame: checks the carried scale against the next samples (see the class notes). False, and nothing is
     * checked, if it isn't the locked map's tracker or the map was given up on.
     */
    @Synchronized
    fun startCarryoverCheck(generation: Int): Boolean {
        if (!locked || rejected || generation != mapGeneration) return false
        carried = carried ?: depthScale.scale
        carryoverSamples.clear()
        return carried != null
    }

    /** Whether the locked map of tracker [generation] was given up on because a carry-over's samples disagreed. */
    @Synchronized
    fun carryoverRejected(generation: Int): Boolean = rejected && generation == mapGeneration

    /** The locked map's id, if the scale has settled while tracker [generation] tracked it. */
    @Synchronized
    fun lockedMap(generation: Int): Int? = if (locked && generation == mapGeneration) mapId else null

    /** Whether [token] is the map being followed. */
    @Synchronized
    fun isCurrent(token: Int): Boolean = mapId != null && token == this.token && !rejected

    /** The id of the map of [token], if it is the one followed. */
    @Synchronized
    fun mapOf(token: Int): Int? = if (isCurrent(token)) mapId else null

    /**
     * A keyframe's scale [sample] for the map of [token], taken [travel] map units from the map's origin, and
     * what it did (see [SampleResult]). Settling the scale locks the map.
     */
    fun addSample(token: Int, sample: Double, travel: Double): SampleResult {
        var checked: Pair<Double, Boolean>? = null
        val result = synchronized(this) {
            if (!isCurrent(token)) return SampleResult(ScaleOutcome.IGNORED, null, null, false)
            val c = carried
            if (c != null) {
                carryoverSamples += sample
                if (carryoverSamples.size < CARRYOVER_SAMPLES) return SampleResult(ScaleOutcome.CARRYOVER_CHECK, mapId, null, false)
                val ratio = median(carryoverSamples) / c
                val accepted = ratio in CARRYOVER_MIN_RATIO..CARRYOVER_MAX_RATIO
                checked = ratio to accepted
                // The map is settled, so how far its samples were taken doesn't matter.
                if (accepted) carryoverSamples.forEach { depthScale.take(it, Double.POSITIVE_INFINITY) } else rejected = true
                carried = null
                carryoverSamples.clear()
                SampleResult(ScaleOutcome.CARRYOVER_CHECK, mapId, depthScale.scale, accepted)
            } else {
                val outcome = depthScale.take(sample, travel)
                if (outcome == ScaleOutcome.SETTLED) locked = true
                val releases = outcome == ScaleOutcome.SETTLED || outcome == ScaleOutcome.RESTORED
                SampleResult(outcome, mapId, depthScale.scale, releases)
            }
        }
        checked?.let { (ratio, accepted) -> onCarryover(ratio, accepted) }
            ?: run { if (result.outcome == ScaleOutcome.SETTLED) onSettled(result.scale ?: sample, depthScale.samples) }
        return result
    }

    /**
     * The settled scale for the map of [token]; null before it settles, while a carry-over is checked, while
     * the scale is uncertain, or for another map.
     */
    @Synchronized
    fun scaleFor(token: Int): Double? = if (isCurrent(token) && carried == null && !depthScale.uncertain) depthScale.scale else null

    /** Holding the lock: the followed map, if any, goes into the records and a new one starts. */
    private fun forgetMap() {
        mapId?.let { past += MapRecord(it, depthScale.samples, depthScale.scale) }
        mapId = null
        token++
        depthScale.reset()
    }

    companion object {
        /** A carry-over is checked on this many new samples (fix round 2's ruling). */
        const val CARRYOVER_SAMPLES = 3

        /** Their median over the carried scale must be in this range for the carry-over to stand. */
        const val CARRYOVER_MIN_RATIO = 0.8
        const val CARRYOVER_MAX_RATIO = 1.25

        private fun median(values: List<Double>): Double {
            val sorted = values.sorted()
            val mid = sorted.size / 2
            return if (sorted.size % 2 == 1) sorted[mid] else (sorted[mid - 1] + sorted[mid]) / 2
        }
    }
}
