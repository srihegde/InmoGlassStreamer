package com.example.reconstruction.tracking

import android.util.Log
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.link.ImuMeasurement
import com.example.reconstruction.link.ImuSync
import com.example.reconstruction.link.SyncedFrame
import com.example.reconstruction.pose.PoseBuffer
import com.example.reconstruction.video.DecodedFrame
import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking
import java.io.Closeable
import java.util.Locale
import java.util.TreeMap
import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock

/**
 * Runs [tracker] on the decoded frames and the IMU, on a worker thread of its own, and files the poses
 * the [FusionGate] lets through in [poses].
 *
 * [onFrame] copies the frame's luma, exactly as decoded (distorted and unrotated: the calibration
 * describes that image, and ORB-SLAM3 undistorts its keypoints itself), and returns at once. [imuSync]
 * pairs each frame with the IMU since the previous one; it is called right after each IMU batch and
 * each frame, with [glassesNow] as its clock, which must only run forwards. A frame it can't give IMU
 * for is dropped. Each frame's time for the tracker is on the IMU clock: pts plus the sync's time offset.
 *
 * While the stream runs faster than [SCHEDULE_ABOVE_FPS] ([streamFps], its measured frame rate, null
 * until known), the tracker gets every other frame on a fixed schedule: frames are numbered as they
 * arrive, and the odd ones are skipped before they reach the sync, so the next frame's IMU runs on from
 * the last frame tracked. ORB-SLAM3 with the glasses' extractor settings needs about twice a 30 fps
 * frame period per frame on the phone, and an even schedule tracks better than the queue thinning the
 * frames unevenly (room-capture diagnosis, 2026-11-02). Skipped frames count in [scheduledSkips].
 *
 * The worker tracks one frame at a time; at most [maxWaiting] frames wait for it, and when another
 * arrives the oldest waiting one is dropped. Whatever drops a frame, the sync, the queue, or the tracker
 * throwing on it, its IMU readings go to the next frame the tracker gets, so the frames the tracker does
 * see carry every reading handed out since the last one it saw: ORB-SLAM3 integrates the IMU from frame
 * to frame. Frames that were never tracked count in [droppedFrames]; those the queue dropped (or that
 * came too late to be placed in order) also in [queueDroppedFrames], those the sync dropped in [imuSync]'s
 * own count. What is carried is capped at the last [MAX_CARRY_S] of
 * readings: a longer stretch of dropped frames (the IMU lagging the video beyond the sync's wait, or the
 * tracker stalled) is a gap over a second, which ORB-SLAM3 treats as a timestamp jump anyway (it starts
 * a new map). The readings trimmed off count in [trimmedImuReadings], and the first trim of a stretch
 * (until the tracker next gets a frame) is logged.
 *
 * Each result goes through a [TrackingPolicy] (made [pausedForGood] for a tracker that replaced one whose
 * poses were fused): a TRACKING pose with the gate OPEN goes into [poses] as
 * a GOOD [StreamMessage.CameraPose] at the frame's pts (camera clock). Then [onPose] gets the frame's pts
 * and result, for every frame tracked, on the worker thread; [gate] is already updated by then. A frame
 * the tracker throws on is logged and skipped. Every result is logged at debug level (tag
 * TrackingPipeline): tracking time, the frames waiting, the drops and the pose. For the run logs' phone
 * timing, [onTrackStart] and [onTrackEnd] get each frame's pts on the worker, just before the tracker gets
 * the frame and as soon as it returns.
 *
 * Camera-only tracking (a [scale] is given; camera-only amendment, 2026-11-02): the tracker ignores the
 * IMU, so a frame the sync drops is still tracked (with the readings handed out with it, for [up]). The
 * policy also waits for the map's depth scale (see [TrackingPolicy]), which the reconstruction measures
 * on keyframes; the tracker [generation] tells this tracker's frames apart from a replaced one's. While
 * a map is tracked and its scale settles, and once the gate is OPEN, each TRACKING frame with tracked
 * points is kept as a [FrameTrack] for the keyframe selection ([trackAt], the last [MAX_TRACKS]). Once the
 * scale has settled, results carry it ([TrackResult.scale]) and their pose's translation is multiplied by
 * it, for [poses], [onPose] and the logs; before that their pose is in the map's units. [up] estimates the
 * map's up direction from the IMU, for [worldUp].
 *
 * Once the policy knows the model's map, the tracker is told to keep its frame through ORB-SLAM3's merges
 * ([Tracker.keepFrameOf]), and told again as that map takes another id.
 *
 * The pipeline owns [tracker]: [close] stops the worker, waiting for the frame in progress, then closes
 * it. ORB-SLAM3's close joins its threads, so don't call [close] on the main thread. The tracker is never
 * reset; a new capture makes a new one. Thread-safe.
 */
class TrackingPipeline(
    private val tracker: Tracker,
    private val imuSync: ImuSync,
    val onPose: (ptsUs: Long, result: TrackResult) -> Unit,
    private val glassesNow: () -> Long,
    private val poses: PoseBuffer,
    val maxWaiting: Int = MAX_WAITING_FRAMES,
    private val onTrackStart: (ptsUs: Long) -> Unit = {},
    private val onTrackEnd: (ptsUs: Long) -> Unit = {},
    private val streamFps: () -> Int? = { null },
    pausedForGood: Boolean = false,
    private val scale: MapScale? = null,
    private val generation: Int = 0,
    private val up: WorldUp? = null,
) : Closeable {

    /** A frame's luma, waiting for its IMU and then for the tracker. */
    private class Luma(val ptsUs: Long, val gray: ByteArray, val width: Int, val height: Int) {
        /** The IMU readings since the previous frame the tracker saw; set once the sync has them. */
        var imu: List<ImuMeasurement> = emptyList()
    }

    private val policy = TrackingPolicy(pausedForGood, scale, generation)
    private val lock = ReentrantLock()
    private val changed = lock.newCondition()

    // Guarded by lock.
    private val waitingForImu = TreeMap<Long, Luma>()
    private val waiting = ArrayDeque<Luma>()
    private var lastSyncedPtsUs = Long.MIN_VALUE
    private var arrivals = 0L
    private var skipped = 0
    private var syncDropped = 0
    private var queueDropped = 0
    private var trimmed = 0
    private var trimReported = false

    /** Camera-only: the latest tracked frames, by pts, for the keyframe selection. Guarded by itself. */
    private val tracks = object : LinkedHashMap<Long, FrameTrack>() {
        override fun removeEldestEntry(eldest: MutableMap.MutableEntry<Long, FrameTrack>?) = size > MAX_TRACKS
    }

    // Worker thread only: the map [up] is estimating, and the map the tracker was last told to keep the frame of.
    private var upToken: Int? = null
    private var keptMap: Int? = null

    /** Camera-only: the latest up estimate. */
    @Volatile private var latestUp: Vec3? = null

    /** The IMU readings of frames the sync dropped since the last frame queued, for the next one. */
    private var carried: List<ImuMeasurement> = emptyList()
    private var closed = false

    /** Frames that were never tracked: dropped from the queue, out of order, or without IMU. Not the scheduled skips. */
    val droppedFrames: Int get() = lock.withLock { syncDropped + queueDropped }

    /** Frames the queue dropped, or that came too late to be placed in order. */
    val queueDroppedFrames: Int get() = lock.withLock { queueDropped }

    /** Frames left out by the every-other-frame schedule. */
    val scheduledSkips: Int get() = lock.withLock { skipped }

    /** This pipeline's counts for the run log, so far. */
    val counts: TrackerCounts
        get() = lock.withLock { TrackerCounts(skipped, imuSync.droppedFrames, queueDropped, trimmed) }

    /** IMU readings of dropped frames that were trimmed off the carry, beyond its last [MAX_CARRY_S]. */
    val trimmedImuReadings: Int get() = lock.withLock { trimmed }

    /** Frames waiting for the worker, not counting the one it is tracking. */
    val queueDepth: Int get() = lock.withLock { waiting.size }

    /** The gate after the latest frame tracked. */
    val gate: FusionGate get() = policy.gate

    /** Camera-only: a map is tracked and its scale is being measured (see [TrackingPolicy.measuringScale]). */
    val measuringScale: Boolean get() = policy.measuringScale

    /**
     * Whether the latest frame tracked opened the gate again after a merge into the model's map (see
     * [TrackingPolicy.resumedNow]). Read it from [onPose], on the worker thread.
     */
    val fusionResumed: Boolean get() = policy.resumedNow

    /** Whether the gate can never open again (see [TrackingPolicy.pausedForGood]). */
    val pausedForGood: Boolean get() = policy.pausedForGood

    /** The pts of the latest frame the worker has finished: its pose, if the gate let it in, is in [poses]. */
    @Volatile var trackedUpToUs: Long? = null
        private set

    /** The world's up direction: the tracker's (see [Tracker.worldUp]), or with the camera only, [up]'s for the map. */
    val worldUp: Vec3 get() = if (scale != null) latestUp ?: tracker.worldUp else tracker.worldUp

    /** Camera-only: the frame at [ptsUs] as tracked, if it is among the latest kept (see the class notes). */
    fun trackAt(ptsUs: Long): FrameTrack? = synchronized(tracks) { tracks[ptsUs] }

    // Last, so everything the worker uses is initialised before it starts.
    private val worker = Thread(::work, "tracker").apply { start() }

    /** Called on the input's thread with every IMU batch. */
    fun onImu(batch: StreamMessage.ImuBatch) {
        lock.withLock {
            if (closed) return
            imuSync.addImu(batch.samples)
            take(imuSync.poll(glassesNow()))
        }
    }

    /**
     * Called on the decoder's thread with every frame; copies its luma, unless the schedule skips it, and
     * returns. False if the frame will never be tracked: skipped by the schedule, too late, or closed.
     */
    fun onFrame(frame: DecodedFrame): Boolean {
        val everyOther = (streamFps() ?: 0) > SCHEDULE_ABOVE_FPS
        lock.withLock {
            if (closed) return false
            if (arrivals++ % 2 == 1L && everyOther) {
                skipped++
                return false
            }
        }
        val image = frame.image
        val luma = Luma(frame.presentationTimeUs, image.y.copyOf(image.width * image.height), image.width, image.height)
        lock.withLock {
            if (closed) return false
            if (luma.ptsUs <= lastSyncedPtsUs) {
                // Too late to be placed in order; the sync would ignore it.
                queueDropped++
                return false
            }
            waitingForImu[luma.ptsUs] = luma
            imuSync.addFrame(luma.ptsUs)
            take(imuSync.poll(glassesNow()))
        }
        return true
    }

    /** Stops the worker, after the frame in progress, and closes the tracker. Later frames and IMU are ignored. */
    override fun close() {
        lock.withLock {
            if (closed) return
            closed = true
            waiting.clear()
            waitingForImu.clear()
            changed.signalAll()
        }
        try {
            worker.join()
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
        tracker.close()
    }

    /**
     * Holding lock: queues the frames the sync has finished with, each with the IMU of the dropped ones
     * before it, and drops the oldest beyond [maxWaiting].
     */
    private fun take(synced: List<SyncedFrame>) {
        for (s in synced) {
            lastSyncedPtsUs = s.ptsUs
            // Every frame before this one has been emitted too, in order.
            waitingForImu.headMap(s.ptsUs).clear()
            val luma = waitingForImu.remove(s.ptsUs)
            val imu = if (carried.isEmpty()) s.imu else carried + s.imu
            // With the camera only the IMU is not the tracker's, so a frame without it is still tracked.
            if ((s.dropped && scale == null) || luma == null) {
                if (s.dropped) syncDropped++
                carried = capped(imu)
                continue
            }
            carried = emptyList()
            luma.imu = imu
            waiting.addLast(luma)
            if (waiting.size > maxWaiting) {
                val oldest = waiting.removeFirst()
                val next = waiting.first()
                next.imu = capped(oldest.imu) + next.imu
                queueDropped++
            }
            changed.signalAll()
        }
    }

    /**
     * Holding lock: the readings of a frame the tracker didn't track go to the next frame it gets, the
     * first waiting one or, with none waiting, whichever comes next (ahead of what is carried already).
     */
    private fun passOn(readings: List<ImuMeasurement>) {
        val next = waiting.firstOrNull()
        if (next != null) next.imu = capped(readings) + next.imu else carried = capped(readings + carried)
    }

    /**
     * Holding lock: [readings] without those more than [MAX_CARRY_S] older than the newest, which are
     * counted in [trimmedImuReadings].
     */
    private fun capped(readings: List<ImuMeasurement>): List<ImuMeasurement> {
        val newest = readings.lastOrNull()?.tSec ?: return readings
        val keepFrom = readings.indexOfFirst { newest - it.tSec <= MAX_CARRY_S }
        if (keepFrom <= 0) return readings
        trimmed += keepFrom
        if (!trimReported) {
            trimReported = true
            Log.w(TAG, "Dropped frames carry over ${MAX_CARRY_S}s of IMU; keeping the last ${MAX_CARRY_S}s ($trimmed trimmed so far)")
        }
        return readings.subList(keepFrom, readings.size).toList()
    }

    private fun work() {
        while (true) {
            val frame = lock.withLock {
                while (waiting.isEmpty() && !closed) changed.await()
                if (closed) return
                // A new stretch of trimming, if any, starts after this frame.
                trimReported = false
                waiting.removeFirst()
            }
            // The frame's time on the IMU clock: IMU time = camera time + the calibration's offset.
            val tSec = frame.ptsUs * 1e-6 + imuSync.timeOffsetNs * 1e-9
            val raw = try {
                onTrackStart(frame.ptsUs)
                tracker.track(frame.gray, frame.width, frame.height, tSec, frame.imu).also { onTrackEnd(frame.ptsUs) }
            } catch (e: Exception) {
                Log.e(TAG, "Couldn't track the frame at ${frame.ptsUs} us; skipping it", e)
                lock.withLock { passOn(frame.imu) }
                continue
            }
            val gate = policy.update(raw)
            // The tracker keeps the model's map's frame through merges (Tracker.keepFrameOf).
            policy.firstMap?.let {
                if (it != keptMap) {
                    keptMap = it
                    tracker.keepFrameOf(it)
                }
            }
            val result = if (scale != null) cameraOnly(frame, tSec, raw, gate, scale) else raw
            val pose = result.cameraToWorld
            if (gate == FusionGate.OPEN && result.state == TrackState.TRACKING && pose != null) {
                val p = pose.position
                val q = pose.rotation
                poses.add(
                    StreamMessage.CameraPose(
                        frame.ptsUs, p.x.toFloat(), p.y.toFloat(), p.z.toFloat(),
                        q.w.toFloat(), q.x.toFloat(), q.y.toFloat(), q.z.toFloat(), Tracking.GOOD,
                    ),
                )
            }
            trackedUpToUs = frame.ptsUs
            log(frame, result, gate)
            onPose(frame.ptsUs, result)
        }
    }

    /**
     * Worker thread, camera-only: feeds [up] and keeps the frame for the keyframe selection (see the class
     * notes), and returns [raw] with its pose scaled once the map's scale has settled.
     */
    private fun cameraOnly(frame: Luma, tSec: Double, raw: TrackResult, gate: FusionGate, scale: MapScale): TrackResult {
        val pose = raw.cameraToWorld
        val token = if (raw.state == TrackState.TRACKING && pose != null) scale.follow(generation, raw.mapId) else null
        val s = token?.let(scale::scaleFor)
        if (token != null && pose != null) {
            up?.let {
                if (token != upToken) {
                    it.reset()
                    upToken = token
                }
                it.add(tSec, pose, frame.imu)
                latestUp = it.up
            }
            val points = raw.trackedPoints
            if (points != null && (gate == FusionGate.OPEN || gate == FusionGate.WAITING_INIT)) {
                synchronized(tracks) { tracks[frame.ptsUs] = FrameTrack(pose, points, token, s) }
            }
        }
        val scaledPose = if (s != null && pose != null) FrameTrack.scaled(pose, s) else pose
        return TrackResult(raw.state, scaledPose, raw.mapId, raw.trackMs, raw.trackedPoints, s, raw.merge)
    }

    private fun log(frame: Luma, r: TrackResult, gate: FusionGate) {
        val pose = r.cameraToWorld?.let {
            val p = it.position
            val q = it.rotation
            String.format(Locale.ROOT, " pose=%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f", p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        }.orEmpty()
        Log.d(
            TAG,
            String.format(
                Locale.ROOT, "frame ptsUs=%d state=%s map=%d gate=%s trackMs=%.2f imu=%d waiting=%d dropped=%d noImu=%d skipped=%d imuTrimmed=%d%s%s",
                frame.ptsUs, r.state, r.mapId, gate, r.trackMs, frame.imu.size, queueDepth, droppedFrames, imuSync.droppedFrames,
                scheduledSkips, trimmedImuReadings, pose,
                if (scale == null) "" else " scale=${r.scale} points=${(r.trackedPoints?.size ?: 0) / 3}",
            ),
        )
    }

    private companion object {
        const val TAG = "TrackingPipeline"

        /** The brief's queue: at most 3 frames wait for the tracker. */
        const val MAX_WAITING_FRAMES = 3

        /** How much IMU dropped frames carry to the next tracked frame, at most, in seconds. */
        const val MAX_CARRY_S = 1.0

        /** A stream faster than this (in frames per second) is tracked every other frame. */
        const val SCHEDULE_ABOVE_FPS = 20

        /**
         * Camera-only: how many tracked frames are kept for the keyframe selection, which looks a frame up
         * once the tracker has finished with it (a few frames later at most, see CaptureTracking).
         */
        const val MAX_TRACKS = 64
    }
}
