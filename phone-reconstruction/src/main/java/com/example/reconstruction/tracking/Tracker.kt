package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.link.ImuMeasurement
import java.io.Closeable

/** What the tracker tracks with: the camera alone, or the camera and the IMU. [logName] is run.json's word for it. */
enum class TrackingMode(val logName: String) {
    /** ORB-SLAM3 in monocular mode; the metric scale comes from the depth model (see DepthScale). */
    CAMERA("camera"),

    /** ORB-SLAM3 in monocular-inertial mode: metric and gravity-aligned from the IMU. */
    CAMERA_IMU("camera+imu"),
}

/** How a frame was tracked. */
enum class TrackState {
    /** No map yet: the tracker is still looking for enough motion to start one. */
    NOT_INITIALISED,

    /**
     * Tracked, but the map's scale and world frame can still change: don't fuse these poses. With the IMU,
     * while the map's IMU initialisation hasn't finished; in either mode, while ORB-SLAM3 merges the map
     * into another one (see [MapMerge]).
     */
    INITIALISING,

    /**
     * Tracked in a map whose IMU initialisation has finished: the pose can be fused. With the camera only,
     * every tracked frame: its pose is then in the map's own units until [TrackResult.scale] is known.
     */
    TRACKING,

    /** Not tracked: the camera is lost (no pose). */
    LOST,

    /** ORB-SLAM3 started a new map in its atlas, or reset the current one, at this frame. */
    NEW_MAP,
}

/**
 * ORB-SLAM3 merged map [fromMapId], the one being tracked, into map [intoMapId], which it had seen again:
 * the merged map goes on under [fromMapId], and [intoMapId] isn't reported again. Its poses carry on
 * [intoMapId]'s frame and units, re-anchored where that map's were; or, with [keptFromFrame], [fromMapId]'s
 * own (it is the map whose frame is kept, see [Tracker.keepFrameOf]), through the merge's Sim3.
 */
data class MapMerge(val fromMapId: Int, val intoMapId: Int, val keptFromFrame: Boolean = false)

/**
 * The outcome of one [Tracker.track]. [cameraToWorld] is camera-to-world with OpenCV camera axes, or null
 * when the frame has no pose: in metres with the IMU; with the camera only, in the map's own units, or in
 * metres once [scale] (the map's depth scale, applied to its translation by TrackingPipeline) is set.
 * [mapId] is the id of the map the frame was tracked in, so a change shows a new map. [trackMs] is how
 * long the call took. [trackedPoints], camera-only and only for a tracked frame, are the frame's tracked
 * map points as u, v, z triples: the undistorted keypoint in pixels of the calibration's pinhole camera,
 * and the point's depth in the frame's camera in the map's own units. [merge] is set on the first result
 * after ORB-SLAM3 finished merging the tracked map into another one; the frames tracked while it merged
 * were INITIALISING.
 */
class TrackResult(
    val state: TrackState,
    val cameraToWorld: Pose?,
    val mapId: Int,
    val trackMs: Double,
    val trackedPoints: FloatArray? = null,
    val scale: Double? = null,
    val merge: MapMerge? = null,
)

/** Tracking of a camera, visual or visual-inertial, one frame at a time. */
interface Tracker : Closeable {
    /**
     * Tracks the 8-bit grayscale frame [gray] ([width] x [height], row-major, no padding) taken at
     * [tSec] seconds, given the IMU readings since the previous frame. [imu] is on the same clock as
     * [tSec], in time order; a camera-only tracker ignores it.
     */
    fun track(gray: ByteArray, width: Int, height: Int, tSec: Double, imu: List<ImuMeasurement>): TrackResult

    /** Forgets every map; tracking starts again from the next frame. */
    fun reset()

    /**
     * The model is built in map [mapId]'s world: from now on, when ORB-SLAM3 merges that map (under whatever
     * id it has by then) into an earlier one, results go on in its frame and units rather than the earlier
     * map's ([MapMerge.keptFromFrame]). A tracker without merges ignores it.
     */
    fun keepFrameOf(mapId: Int) {}

    /**
     * The world's up direction (opposite to gravity), a unit vector, once the IMU is initialised. A
     * camera-only tracker has no gravity and gives the first camera's up (TrackingPipeline uses WorldUp).
     */
    val worldUp: Vec3
}
