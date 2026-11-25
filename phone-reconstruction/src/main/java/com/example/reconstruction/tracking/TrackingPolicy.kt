package com.example.reconstruction.tracking

/**
 * Whether the tracker's poses may go into the model: [OPEN], or why not. [WAITING_INIT] until the
 * tracker first reports TRACKING (the screen asks the user to walk a few steps slowly); [PAUSED_LOST]
 * while it is lost (the screen asks to look back at what was scanned, where it may relocalise);
 * [PAUSED_NEW_MAP] while it tracks in a map other than the one the model was built in, until ORB-SLAM3
 * merges that map back into the model's (the screen asks to go back to a place already scanned).
 */
enum class FusionGate { OPEN, PAUSED_LOST, PAUSED_NEW_MAP, WAITING_INIT }

/**
 * Decides the [FusionGate] from each frame's [TrackResult]. The model is built in one world frame,
 * that of the first map the tracker reports TRACKING in, so its id is remembered and the gate is OPEN
 * only while TRACKING in it:
 * - [FusionGate.WAITING_INIT] until the first TRACKING;
 * - [FusionGate.PAUSED_LOST] on LOST, back to OPEN when TRACKING resumes in the first map
 *   (ORB-SLAM3 relocalised into it);
 * - [FusionGate.PAUSED_NEW_MAP] on NEW_MAP or any other result in another map, which stays paused
 *   unless the first map's id comes back. A NEW_MAP with the first map's own id means ORB-SLAM3 reset that
 *   map in place: its world frame is gone, so the gate stays PAUSED_NEW_MAP for good.
 * - Merges ([TrackResult.merge], addendum of 2026-11-13): when ORB-SLAM3 merges the map it tracks into the
 *   first map (the wearer came back to a place scanned before), the merged map, which keeps the newer
 *   map's id, is in the first map's world frame and units, so it becomes the first map: the gate opens
 *   again at its next TRACKING, and [fusionResumes] counts it. With the camera only its scale goes on
 *   ([MapScale.merged]). A merge into another map changes nothing (still paused). When the first map itself
 *   is merged into another one, the tracker keeps reporting it in its own frame and units
 *   ([Tracker.keepFrameOf], [MapMerge.keptFromFrame]; the fix round's ruling of 2026-11-13), so fusion can
 *   go on; it never paused, so no resume is counted. With the camera only the carried scale is checked first
 *   ([MapScale.startCarryoverCheck], fix round 2): meanwhile the gate is WAITING_INIT and the scale is being
 *   measured, as before it first settled; if the check fails, the gate is PAUSED_NEW_MAP for good. If the
 *   tracker couldn't keep the frame, the gate is PAUSED_NEW_MAP for good, as after a reset.
 * - With the camera only, while the settled scale is uncertain ([MapScale.scaleUncertain]: its latest samples
 *   disagree with it), the gate is WAITING_INIT and the scale is being measured, as during a carry-over
 *   check, until agreeing samples restore it.
 * - [pausedForGood] says the gate can never open again (a reset in place, a frame that couldn't be kept,
 *   or a policy made [pausedForGood]); the screen then says to press Stop to save. [firstMap] is the map
 *   whose frame the tracker must keep.
 * - A frame still INITIALISING (also while a merge runs) or NOT_INITIALISED in the first map leaves the
 *   gate as it is; it has no pose to fuse, and the gate only lets TRACKING poses in.
 *
 * A policy made [pausedForGood] is for a tracker that replaced one whose poses were already fused (see
 * [com.example.reconstruction.capture.CaptureTracking]): its world frame isn't the model's, so the gate
 * is [FusionGate.PAUSED_NEW_MAP] from the start and stays so.
 *
 * Camera-only tracking (with a [scale], for the tracker of [generation]) also waits for the map's depth
 * scale: the gate stays [FusionGate.WAITING_INIT] while a map is tracked and its scale settles, and the
 * model's map is the one whose scale settled ([MapScale.lockedMap]), from then on as above. Before that
 * nothing has been fused, so a TRACKING frame in another map makes that one the map ([MapScale.follow]),
 * and a NEW_MAP (a new map, or the map reset in place) or a merge (the map changed frame and units) starts
 * its scale again ([MapScale.newMap]). [measuringScale] says whether a map is being measured: it has been
 * tracked, and the scale hasn't settled; LOST ends it until the map is tracked again.
 *
 * Not thread-safe, except [gate] and [measuringScale], which may be read from any thread.
 */
class TrackingPolicy(pausedForGood: Boolean = false, private val scale: MapScale? = null, private val generation: Int = 0) {
    private var firstMapId: Int? = null

    @Volatile
    private var firstMapReset = pausedForGood

    /** Whether the gate is PAUSED_NEW_MAP for the rest of the tracker's life. */
    val pausedForGood: Boolean get() = firstMapReset

    /** The map the model is built in, under its current id, once known and while fusion can go on in it. */
    val firstMap: Int? get() = firstMapId.takeUnless { firstMapReset }

    @Volatile
    var gate = if (pausedForGood) FusionGate.PAUSED_NEW_MAP else FusionGate.WAITING_INIT
        private set

    /** Camera-only: a map is tracked and its scale is being measured (the gate is WAITING_INIT meanwhile). */
    @Volatile
    var measuringScale = false
        private set

    /** How often the gate has opened again after a merge into the first map. */
    @Volatile
    var fusionResumes = 0
        private set

    /** Whether the latest [update] opened the gate again after a merge into the first map. */
    var resumedNow = false
        private set

    // A merge into the first map was seen and the gate hasn't opened since.
    private var mergedBack = false

    /** The gate after [r], the result for the next frame. */
    fun update(r: TrackResult): FusionGate {
        var first = firstMapId ?: scale?.lockedMap(generation)?.also { firstMapId = it }
        val merge = r.merge
        if (merge != null && first != null && !firstMapReset) {
            if (merge.intoMapId == first) {
                // The merged map, under the newer id, is the first map from now on (and, with the camera only,
                // the locked one: if it somehow isn't, its poses wouldn't be scaled, so fusion can't go on).
                first = merge.fromMapId
                firstMapId = first
                if (scale != null && !scale.merged(generation, merge.fromMapId, merge.intoMapId)) firstMapReset = true
                mergedBack = true
            } else if (merge.fromMapId == first) {
                if (!merge.keptFromFrame || (scale != null && !scale.startCarryoverCheck(generation))) firstMapReset = true
            }
        }
        val before = gate
        gate = when {
            firstMapReset -> FusionGate.PAUSED_NEW_MAP
            first == null && scale != null -> when {
                r.state == TrackState.NEW_MAP || merge != null -> {
                    measuringScale = false
                    // A map reset in place keeps its id, and a merged map the newer one: its scale starts again
                    // too. If the scale settled meanwhile, that map is the model's, and this new map isn't (nor
                    // the reset or merged one, whose frame has changed).
                    scale.newMap(generation)?.let {
                        firstMapId = it
                        if (r.mapId == it) firstMapReset = true
                        FusionGate.PAUSED_NEW_MAP
                    } ?: FusionGate.WAITING_INIT
                }
                r.state == TrackState.TRACKING -> {
                    measuringScale = scale.follow(generation, r.mapId) != null
                    FusionGate.WAITING_INIT
                }
                r.state == TrackState.NOT_INITIALISED || r.state == TrackState.LOST -> {
                    measuringScale = false
                    FusionGate.WAITING_INIT
                }
                else -> FusionGate.WAITING_INIT
            }
            first == null -> if (r.state == TrackState.TRACKING) {
                firstMapId = r.mapId
                FusionGate.OPEN
            } else {
                FusionGate.WAITING_INIT
            }
            r.state == TrackState.NEW_MAP -> {
                if (r.mapId == first) firstMapReset = true
                FusionGate.PAUSED_NEW_MAP
            }
            r.state == TrackState.LOST -> FusionGate.PAUSED_LOST
            r.mapId != first -> FusionGate.PAUSED_NEW_MAP
            r.state == TrackState.TRACKING -> FusionGate.OPEN
            else -> gate
        }
        if (scale != null && first != null && !firstMapReset) {
            if (scale.carryoverRejected(generation)) {
                // The carried map's samples disagreed with its scale: nothing more is fused in it.
                firstMapReset = true
                gate = FusionGate.PAUSED_NEW_MAP
            } else if ((scale.checkingCarryover || scale.scaleUncertain) && gate == FusionGate.OPEN) {
                gate = FusionGate.WAITING_INIT
                measuringScale = true
            }
        }
        resumedNow = mergedBack && gate == FusionGate.OPEN && before != FusionGate.OPEN
        if (resumedNow) fusionResumes++
        if (gate == FusionGate.OPEN || firstMapReset) mergedBack = false
        if (gate != FusionGate.WAITING_INIT) measuringScale = false
        return gate
    }
}
