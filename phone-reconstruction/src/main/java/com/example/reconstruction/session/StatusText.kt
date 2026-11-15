package com.example.reconstruction.session

import com.example.reconstruction.input.InputKind
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.tracking.FusionGate

/** What the banner above Start says, in READY. */
enum class Banner {
    /** The depth model can't run on the chosen processor. */
    DEPTH_UNAVAILABLE,

    /** The glasses' camera didn't start when Start was pressed. */
    CAMERA_FAILED,

    /** The phone's tracker couldn't open when Start was pressed. */
    TRACKER_FAILED,

    /** The glasses send motion data, but the phone has no calibration for them at the chosen resolution. */
    NEEDS_CALIBRATION,

    /** The replay has sent no camera poses or intrinsics, nor motion data, for a while. */
    NO_POSES,

    /** The glasses have said for a while that they send no motion data, or nothing about it at all (an old build). */
    NO_MOTION_DATA,

    /** No input is connected: how to start the replay. */
    WAITING,

    /** The depth model is still opening, so Start waits for it. */
    DEPTH_PREPARING,

    CONNECTED,
}

/** What the banner says during a capture (see [StatusText.captureBanner]). */
enum class CaptureBanner {
    /** The glasses' camera stopped; the capture is paused until Resume. */
    CAMERA_STOPPED,

    /** The phone's tracker hasn't initialised yet: walk a few steps slowly. */
    TRACKING_STARTING,

    /** Camera-only: the map is tracked and its depth scale is being measured: keep moving. */
    MEASURING_SCALE,

    /** The tracker is lost; it may relocalise in the model's map, so look back at what was scanned. */
    TRACKING_LOST,

    /**
     * The tracker went on in a new map: fusion resumes once ORB-SLAM3 merges it back into the model's map,
     * so go back to a place already scanned (Stop still saves).
     */
    TRACKING_NEW_MAP,

    /** Fusion can never resume in this capture (a reset in place, a tracker restart after fusing): Stop and save. */
    TRACKING_STOPPED,

    /** The run's log stopped for lack of space. */
    LOGGING_STOPPED,
}

/** The words for the status chip and the stats line, and which banner to show. */
object StatusText {
    /** How long an input may go without poses before the banner says so. */
    const val NO_POSES_NOTICE_MS = 2_000L

    /**
     * The banner for an input of [kind] in [input] (null before its first report), without poses for
     * [noPosesForMs], after a Start that failed with [cameraError] or [trackerError] if it did. Depth model
     * trouble outranks the rest, then the camera that didn't start, then the tracker that didn't, then
     * the input's status, and an input problem outranks
     * the depth model still opening: that only matters once the input is fine, when Start waits for it.
     * A missing calibration shows at once; no poses only after [NO_POSES_NOTICE_MS], which gives the
     * glasses time to say what they send.
     */
    fun banner(
        input: InputStatus?,
        noPosesForMs: Long,
        depthOpening: Boolean,
        depthUnavailable: Boolean,
        kind: InputKind = InputKind.MAC,
        cameraError: String? = null,
        trackerError: String? = null,
    ): Banner = when {
        depthUnavailable -> Banner.DEPTH_UNAVAILABLE
        cameraError != null -> Banner.CAMERA_FAILED
        trackerError != null -> Banner.TRACKER_FAILED
        input == InputStatus.NEEDS_CALIBRATION -> Banner.NEEDS_CALIBRATION
        input == InputStatus.NO_POSES && noPosesForMs >= NO_POSES_NOTICE_MS ->
            if (kind == InputKind.GLASSES) Banner.NO_MOTION_DATA else Banner.NO_POSES
        input == null || input == InputStatus.DISCONNECTED -> Banner.WAITING
        depthOpening -> Banner.DEPTH_PREPARING
        else -> Banner.CONNECTED
    }

    /**
     * The banner during a capture, if any: why the glasses' camera stopped, otherwise what the phone's
     * tracker needs (see [com.example.reconstruction.tracking.FusionGate]), otherwise that the run's log
     * stopped for lack of space (which stays on in Done). A lost tracker may come back to the model's map;
     * after a new map, fusion resumes when ORB-SLAM3 merges the new map into the model's, which it does
     * when the wearer comes back to a place already scanned, so that banner asks for that (addendum of
     * 2026-11-13). After a reset in place, a tracker restart once something was fused, or any other pause
     * for good ([SessionState.fusionStopped]) it never resumes, and the banner says to Stop and save.
     */
    fun captureBanner(state: SessionState): CaptureBanner? = when {
        state.phase == Phase.PAUSED && state.cameraError != null -> CaptureBanner.CAMERA_STOPPED
        state.fusionGate == FusionGate.WAITING_INIT -> if (state.measuringScale) CaptureBanner.MEASURING_SCALE else CaptureBanner.TRACKING_STARTING
        state.fusionGate == FusionGate.PAUSED_LOST -> CaptureBanner.TRACKING_LOST
        state.fusionGate == FusionGate.PAUSED_NEW_MAP ->
            if (state.fusionStopped) CaptureBanner.TRACKING_STOPPED else CaptureBanner.TRACKING_NEW_MAP
        state.loggingStopped -> CaptureBanner.LOGGING_STOPPED
        else -> null
    }

    /** The chip's text; null in READY, where there is no chip. Input loss outranks tracking loss. */
    fun chip(state: SessionState): String? = when (state.phase) {
        Phase.READY -> null
        Phase.CAPTURING -> when {
            state.inputLost -> "Input lost"
            state.trackingLost -> "Tracking lost"
            else -> "Capturing ${clock(state.elapsedMs)}"
        }
        Phase.PAUSED -> "Paused ${clock(state.elapsedMs)}"
        Phase.DONE -> "Done · ${clock(state.elapsedMs)}"
    }

    /** E.g. "86 keyframes · 412 k points". Thousands and tenths of millions are rounded down. */
    fun stats(keyframes: Int, points: Int): String = "$keyframes keyframes · ${pointCount(points)}"

    /** [ms] as m:ss, rounded down to whole seconds. */
    fun clock(ms: Long): String {
        val totalSeconds = ms.coerceAtLeast(0) / 1_000
        return "${totalSeconds / 60}:${(totalSeconds % 60).toString().padStart(2, '0')}"
    }

    private fun pointCount(points: Int): String = when {
        points < 1_000 -> "$points points"
        points < 1_000_000 -> "${points / 1_000} k points"
        else -> {
            val tenths = points / 100_000
            "${tenths / 10}.${tenths % 10} M points"
        }
    }
}
