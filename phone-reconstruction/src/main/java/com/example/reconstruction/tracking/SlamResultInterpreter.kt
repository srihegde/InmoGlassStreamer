package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import kotlin.math.atan2

/**
 * What ORB-SLAM3 reported for one frame, in its own world frame. [cameraToWorld] is there only when the
 * frame was tracked; [originToWorld] is the current pose of the map's first keyframe ([originKfId]),
 * there only when the map has keyframes. Both were read together under the map's update lock (patches
 * 0006 and 0008), so local mapping can't have moved the map between them. [statusValid] is false when
 * ORB-SLAM3 returned before reaching the map (its state is then the previous frame's), and the map
 * fields are then empty. [trackedPoints] are the tracked frame's map points as u, v, z triples (patch
 * 0009), when they were asked for.
 *
 * The merge fields are ORB-SLAM3's latest merge of the active map into another (patch 0010): how many
 * merges have started ([mergeCount]), whether the latest has finished, the two maps' ids before it, its
 * change of units ([mergeScale]: a distance in the merged map over the same distance in the "from" map
 * before), and the current poses of the two maps' first keyframes from before the merge
 * ([mergeFromOriginToWorld], [mergeIntoOriginToWorld]) while they aren't culled. In the active map they
 * were read with the frame's pose; in a stored map they no longer move.
 */
internal class SlamFrame(
    val orbState: Int,
    val statusValid: Boolean,
    val cameraToWorld: Pose?,
    val mapId: Long,
    val imuInitialised: Boolean,
    val inertialBA1Done: Boolean,
    val inertialBA2Done: Boolean,
    val originKfId: Long?,
    val originToWorld: Pose?,
    val trackedPoints: FloatArray? = null,
    val mergeCount: Int = 0,
    val mergeFinished: Boolean = false,
    val mergeFromId: Long = 0L,
    val mergeIntoId: Long = 0L,
    val mergeIntoOriginToWorld: Pose? = null,
    val mergeScale: Double = 1.0,
    val mergeFromOriginToWorld: Pose? = null,
) {
    companion object {
        // ORB-SLAM3's Tracking::eTrackingState.
        const val NO_IMAGES_YET = 0
        const val NOT_INITIALIZED = 1
        const val OK = 2
        const val RECENTLY_LOST = 3
        const val LOST = 4
        const val OK_KLT = 5

        /** The length of the array slam_jni.cpp fills (its kOutSize): see [fromNative]. */
        const val SIZE = 46

        /**
         * Reads slam_jni.cpp's output: state, status valid, frame tracked, map id, IMU initialised,
         * VIBA 1 done, VIBA 2 done, has a first keyframe, its id, then the camera's and the first
         * keyframe's camera-to-world poses as px, py, pz, qw, qx, qy, qz; then the merges started, the
         * latest finished, its from and into map ids, whether the into map's first keyframe is reported,
         * its id and its camera-to-world pose; then the merge's scale, whether the from map's first keyframe
         * is reported, its id and its camera-to-world pose. Flags are 0 or 1. [points] are the tracked map
         * points slam_jni.cpp returned, if any; they are kept only for a tracked frame.
         */
        fun fromNative(out: DoubleArray, points: FloatArray? = null): SlamFrame {
            require(out.size >= SIZE) { "Need $SIZE values, got ${out.size}" }
            val valid = out[1] != 0.0
            val tracked = valid && out[2] != 0.0
            val hasOrigin = valid && out[7] != 0.0
            val hasIntoOrigin = valid && out[27] != 0.0
            val hasFromOrigin = valid && out[37] != 0.0
            val scale = out[36]
            return SlamFrame(
                orbState = out[0].toInt(),
                statusValid = valid,
                cameraToWorld = if (tracked) pose(out, 9) else null,
                mapId = if (valid) out[3].toLong() else 0L,
                imuInitialised = valid && out[4] != 0.0,
                inertialBA1Done = valid && out[5] != 0.0,
                inertialBA2Done = valid && out[6] != 0.0,
                originKfId = if (hasOrigin) out[8].toLong() else null,
                originToWorld = if (hasOrigin) pose(out, 16) else null,
                trackedPoints = if (tracked) points else null,
                mergeCount = if (valid) out[23].toInt() else 0,
                mergeFinished = valid && out[24] != 0.0,
                mergeFromId = if (valid) out[25].toLong() else 0L,
                mergeIntoId = if (valid) out[26].toLong() else 0L,
                mergeIntoOriginToWorld = if (hasIntoOrigin) pose(out, 29) else null,
                mergeScale = if (valid && scale.isFinite() && scale > 0) scale else 1.0,
                mergeFromOriginToWorld = if (hasFromOrigin) pose(out, 39) else null,
            )
        }

        private fun pose(out: DoubleArray, at: Int) = Pose(
            Vec3(out[at], out[at + 1], out[at + 2]),
            Quat(out[at + 3], out[at + 4], out[at + 5], out[at + 6]).normalized(),
        )
    }
}

/**
 * Turns ORB-SLAM3's output for each frame into a [TrackResult], for a tracker in [mode].
 *
 * States: with the IMU, a frame tracked in a map is [TrackState.INITIALISING] until that map's second
 * inertial bundle adjustment (VIBA 2) has finished, then [TrackState.TRACKING]. ORB-SLAM3 marks the IMU
 * initialised before its first inertial BA has moved the map, so that alone isn't enough. With the camera
 * only there is no inertial stage: a frame tracked in a map with a first keyframe is TRACKING. A frame in
 * a map id not seen before, or in a map that was reset (it lost its first keyframe, or has another one),
 * is [TrackState.NEW_MAP]; a return to a map seen before isn't.
 *
 * Poses are re-anchored at the map's first keyframe. With the IMU the world is moved so that keyframe is
 * at the origin, with its heading (the azimuth of its right and viewing directions) along +x and +y. Only
 * a translation and a turn about the vertical are removed, so once the IMU is initialised z stays up. The
 * inertial BAs and scale refinements move the whole map, first keyframe included, so this cancels the
 * jumps they cause in the poses (see docs/superpowers/notes/2026-10-30-orbslam3-spike.md). With the camera
 * only there is no gravity to keep, so the first keyframe's whole pose is removed: the world is that
 * keyframe's camera frame, whatever bundle adjustment or loop closing later does to the map's frame.
 *
 * Merges (patch 0010): ORB-SLAM3 merges the tracked map ("from") into a map it had before ("into") when
 * it comes back to a place seen in that map. The merged map keeps the from map's id and is in the into
 * map's world frame and units. With the camera only (MergeLocal) it is the into map's own object, first
 * keyframe included, and the from map's keyframes were moved and rescaled into it by a Sim3; with the IMU
 * (MergeLocal2) it is the from map's object, moved (and slightly rescaled) into the into map's frame,
 * having taken its keyframes. Either way the merged map's poses carry on one of the two maps' frames:
 * - by default the into map's: re-anchored where it was anchored, at its first keyframe (or wherever that
 *   map was anchored itself, after an earlier merge);
 * - the from map's when it is the map whose frame is kept ([keepFrameOf]: the map the model is built in):
 *   re-anchored at its first keyframe, now inside the merged map, and with its translations (and the
 *   tracked points' depths) multiplied by 1 / [SlamFrame.mergeScale], so they stay in its own units.
 * An anchor is a keyframe's live pose (times an offset after a chain of merges), read on each frame while
 * ORB-SLAM3 reports that keyframe, so moves and rescalings of the whole map after the merge cancel as they
 * do for a first keyframe. When the kept map is the from map, the merge moved and scaled it, so the offset,
 * its pose relative to its own first keyframe, is scaled by [SlamFrame.mergeScale] too. A later rescaling of
 * the whole map (the IMU's scale refinement, a monocular bundle adjustment) also scales the offset by how
 * much the distance between the anchor keyframe and the merged map's first keyframe changed. That needs the
 * two to be apart: where the anchor keyframe is the first keyframe (the camera-only into map's, the IMU's
 * from map's), or they are too close for a reliable ratio, a non-zero offset stays as it was (a limit,
 * reached only after a chain of merges). When the anchor keyframe isn't reported (a later merge, or culled),
 * the anchor's last pose relative to the map's own first keyframe is used. While a merge runs, its frames are INITIALISING
 * (the map is being moved), and a change of first keyframe it brings isn't a reset. The first result after
 * it carries the [MapMerge]. A merge that can't be anchored is reported as a NEW_MAP instead.
 *
 * Not thread-safe, except [worldUp].
 */
internal class SlamResultInterpreter(private val mode: TrackingMode = TrackingMode.CAMERA_IMU) {
    /** Which keyframe an [Anchor] follows: merge [Anchor.merge]'s into or from map's first. */
    private enum class Ref { INTO, FROM }

    /**
     * Where a map's poses are re-anchored: the live pose of keyframe [ref] times [offset] (its translation
     * scaled by the change of [baseDistance], see the class notes), or, while that keyframe isn't reported,
     * the map's first keyframe times [relToOrigin], the anchor's last pose relative to it. [baseDistance] is
     * the distance from the merged map's first keyframe to keyframe [ref] when the merge finished, null if
     * unknown or too short to measure a rescaling by.
     */
    private class Anchor(val ref: Ref, val merge: Int, val offset: Pose?, var relToOrigin: Pose?, val baseDistance: Double?)

    private val seenMaps = HashSet<Long>()
    private val firstKeyframeOfMap = HashMap<Long, Long>()
    private var lastMapId = 0L

    /** A merged map's anchor, where it isn't simply its first keyframe. */
    private val anchorOfMap = HashMap<Long, Anchor>()

    /** A merged map's units: its poses' translations are multiplied by this (1 unless it kept the from map's frame). */
    private val unitsOfMap = HashMap<Long, Double>()

    /** The map whose frame is kept through merges (see [keepFrameOf]), under its current id. */
    private var keptMap: Long? = null

    /** The merges ORB-SLAM3 has started so far, as far as seen; not reset by [forget], as ORB-SLAM3 keeps counting. */
    private var mergesSeen = 0

    /** The merge that has started and not finished yet: from and into map ids. */
    private var merging: Pair<Long, Long>? = null

    @Volatile
    private var imuInitialised = false

    /**
     * Up in the output world: z once the current map's IMU is initialised. Before that, and always with
     * the camera only, the world is the first keyframe's camera frame, and up is taken as that camera's up
     * (-y in OpenCV axes).
     */
    val worldUp: Vec3 get() = if (imuInitialised) Z else Vec3(0.0, -1.0, 0.0)

    /** Keeps map [mapId]'s frame and units through merges, as it becomes another id (see the class notes). */
    fun keepFrameOf(mapId: Long) {
        keptMap = mapId
    }

    fun interpret(frame: SlamFrame, trackMs: Double): TrackResult {
        val inertial = mode == TrackingMode.CAMERA_IMU
        var merged: Pair<Long, Long>? = null
        if (frame.statusValid) {
            if (frame.mergeCount > mergesSeen) {
                mergesSeen = frame.mergeCount
                merging = frame.mergeFromId to frame.mergeIntoId
            }
            if (frame.mergeFinished) merged = merging.also { merging = null }
        }
        // Until the merge has finished, and on the frame it is seen finished, the map's first keyframe may change.
        val mergingMap = (merging ?: merged)?.first
        val mapChanged = frame.statusValid && noteMap(frame, mergingMap)
        val merge = merged?.let { (from, into) -> anchorMerged(frame, from, into) }
        val camera = frame.cameraToWorld
        val anchor = anchorPose(frame, anchorOfMap[lastMapId])
        val units = unitsOfMap[lastMapId] ?: 1.0
        val pose = when {
            camera == null || anchor == null -> null
            inertial -> reanchor(camera, anchor)
            else -> reanchorRigid(camera, anchor)
        }?.let { if (units == 1.0) it else Pose(it.position * units, it.rotation) }
        val state = when {
            mapChanged || (merged != null && merge == null) -> TrackState.NEW_MAP
            camera == null -> if (frame.orbState in IN_A_MAP) TrackState.LOST else TrackState.NOT_INITIALISED
            merging?.first == lastMapId -> TrackState.INITIALISING
            pose != null && (frame.inertialBA2Done || !inertial) -> TrackState.TRACKING
            else -> TrackState.INITIALISING
        }
        val points = if (state == TrackState.TRACKING) frame.trackedPoints?.let { scaledDepths(it, units) } else null
        return TrackResult(state, pose, lastMapId.toInt(), trackMs, points, merge = merge)
    }

    /** Forgets the maps seen, after ORB-SLAM3 has been reset. */
    fun forget() {
        seenMaps.clear()
        firstKeyframeOfMap.clear()
        anchorOfMap.clear()
        unitsOfMap.clear()
        keptMap = null
        merging = null
        lastMapId = 0L
        imuInitialised = false
    }

    /**
     * Records the frame's map; true if it is a new map or the same map reset. A change of first keyframe in
     * [mergingMap], the map being merged, is the merge's, not a reset.
     */
    private fun noteMap(frame: SlamFrame, mergingMap: Long?): Boolean {
        val id = frame.mapId
        lastMapId = id
        imuInitialised = frame.imuInitialised
        val isNew = seenMaps.isNotEmpty() && id !in seenMaps
        seenMaps.add(id)
        val known = firstKeyframeOfMap[id]
        val first = frame.originKfId
        val wasReset = known != null && known != first && id != mergingMap
        if (wasReset) {
            anchorOfMap.remove(id)
            unitsOfMap.remove(id)
        }
        if (first == null) firstKeyframeOfMap.remove(id) else firstKeyframeOfMap[id] = first
        return isNew || wasReset
    }

    /**
     * The world pose [a] anchors the current map at (its first keyframe without one), refreshing its pose
     * relative to that keyframe while its own keyframe is reported; null without either.
     */
    private fun anchorPose(frame: SlamFrame, a: Anchor?): Pose? {
        val origin = frame.originToWorld
        if (a == null) return origin
        val live = when (a.ref) {
            Ref.INTO -> frame.mergeIntoOriginToWorld.takeIf { frame.mergeCount == a.merge }
            Ref.FROM -> frame.mergeFromOriginToWorld.takeIf { frame.mergeCount == a.merge }
        }
        if (live != null) {
            // The whole map rescaled since the merge: the offset with it.
            val rescale = a.baseDistance?.let { base -> origin?.let { relative(it, live).position.norm() / base } } ?: 1.0
            val p = a.offset?.let { compose(live, scaled(it, rescale)) } ?: live
            if (origin != null) a.relToOrigin = relative(origin, p)
            return p
        }
        return a.relToOrigin?.let { r -> origin?.let { compose(it, r) } }
    }

    /**
     * Map [from] has been merged into map [into] (see the class notes): anchors the merged map, kept under
     * [from]'s id, in the kept map's frame if [from] is it, otherwise where [into] was anchored. Returns the
     * merge, or null if it can't be anchored.
     */
    private fun anchorMerged(frame: SlamFrame, from: Long, into: Long): MapMerge? {
        val n = frame.mergeCount
        val keepFrom = keptMap == from
        // The merged map's first keyframe: the into map's with the camera only, the from map's with the IMU.
        val survivorOrigin = if (mode == TrackingMode.CAMERA) frame.mergeIntoOriginToWorld else frame.mergeFromOriginToWorld
        val side = if (keepFrom) from else into
        val sideOrigin = if (keepFrom) frame.mergeFromOriginToWorld else frame.mergeIntoOriginToWorld
        // The kept side's anchor relative to its own first keyframe, from before the merge.
        val previous = anchorOfMap[side]
        val before = if (previous == null) null else previous.relToOrigin ?: return unanchored(from, into)
        // The from map was moved and scaled into the merged map; the into map wasn't.
        val offset = if (keepFrom) before?.let { scaled(it, frame.mergeScale) } else before
        val relToOrigin = when {
            survivorOrigin != null && sideOrigin != null -> relative(survivorOrigin, offset?.let { compose(sideOrigin, it) } ?: sideOrigin)
            // With the camera only the into map's first keyframe is the merged map's.
            !keepFrom && mode == TrackingMode.CAMERA -> offset
            else -> return unanchored(from, into)
        }
        val units = if (keepFrom) (unitsOfMap[from] ?: 1.0) / frame.mergeScale else unitsOfMap[into] ?: 1.0
        anchorOfMap.remove(into)
        unitsOfMap.remove(into)
        val base = if (survivorOrigin != null && sideOrigin != null) relative(survivorOrigin, sideOrigin).position.norm() else null
        val measurable = base?.takeIf { it > MIN_BASE_DISTANCE && it >= MIN_BASE_RATIO * (offset?.position?.norm() ?: 0.0) }
        anchorOfMap[from] = Anchor(if (keepFrom) Ref.FROM else Ref.INTO, n, offset, relToOrigin, measurable)
        if (units == 1.0) unitsOfMap.remove(from) else unitsOfMap[from] = units
        if (keptMap == into) keptMap = from
        return MapMerge(from.toInt(), into.toInt(), keptFromFrame = keepFrom)
    }

    /** A merge that can't be anchored: the merged map's frame is unknown. */
    private fun unanchored(from: Long, into: Long): MapMerge? {
        for (id in listOf(from, into)) {
            anchorOfMap.remove(id)
            unitsOfMap.remove(id)
        }
        return null
    }

    private companion object {
        val Z = Vec3(0.0, 0.0, 1.0)

        /** States in which ORB-SLAM3 has a map to be tracked in. */
        val IN_A_MAP = setOf(SlamFrame.OK, SlamFrame.RECENTLY_LOST, SlamFrame.LOST, SlamFrame.OK_KLT)

        /** [camera] in the world of the first keyframe [origin], keeping only its position and heading. */
        fun reanchor(camera: Pose, origin: Pose): Pose {
            val toAnchor = Quat.fromAxisAngle(Z, -heading(origin.rotation))
            return Pose(toAnchor.rotate(camera.position - origin.position), (toAnchor * camera.rotation).normalized())
        }

        /** [camera] in the camera frame of the first keyframe [origin]. */
        fun reanchorRigid(camera: Pose, origin: Pose): Pose = relative(origin, camera)

        /** [b] in [a]'s frame: a⁻¹ · b, both camera-to-world. */
        fun relative(a: Pose, b: Pose): Pose {
            val toA = a.rotation.conjugate()
            return Pose(toA.rotate(b.position - a.position), (toA * b.rotation).normalized())
        }

        /** [b], given in [a]'s frame, in [a]'s world: a · b. */
        fun compose(a: Pose, b: Pose): Pose = Pose(a.transform(b.position), (a.rotation * b.rotation).normalized())

        /** A rescaling is measured only on a base at least this long (map units)... */
        const val MIN_BASE_DISTANCE = 1e-6

        /** ...and at least this fraction of the offset it rescales, so its noise stays small next to it. */
        const val MIN_BASE_RATIO = 0.05

        /** [p] with its translation multiplied by [k]. */
        fun scaled(p: Pose, k: Double): Pose = if (k == 1.0) p else Pose(p.position * k, p.rotation)

        /** u, v, z [points] with each z multiplied by [units]. */
        fun scaledDepths(points: FloatArray, units: Double): FloatArray {
            if (units == 1.0) return points
            return FloatArray(points.size) { i -> if (i % 3 == 2) (points[i] * units).toFloat() else points[i] }
        }

        /**
         * The azimuth of a camera's right direction, read from its right and its viewing direction turned
         * a quarter right; both point the same way for an upright camera. Together they still give it
         * when the camera looks straight up or down, or is rolled onto its side.
         */
        fun heading(q: Quat): Double {
            val right = q.rotate(Vec3(1.0, 0.0, 0.0))
            val forward = q.rotate(Vec3(0.0, 0.0, 1.0))
            return atan2(right.y - forward.x, right.x + forward.y)
        }
    }
}
