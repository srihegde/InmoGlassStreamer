package com.example.reconstruction.capture

import android.util.Log
import com.example.reconstruction.calibration.Calibration
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.input.InputKind
import com.example.reconstruction.input.StreamSession
import com.example.reconstruction.link.ImuSync
import com.example.reconstruction.logging.Stage
import com.example.reconstruction.pose.PoseBuffer
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.tracking.FrameTrack
import com.example.reconstruction.tracking.FusionGate
import com.example.reconstruction.tracking.MapMerge
import com.example.reconstruction.tracking.MapScale
import com.example.reconstruction.tracking.TrackResult
import com.example.reconstruction.tracking.TrackState
import com.example.reconstruction.tracking.Tracker
import com.example.reconstruction.tracking.TrackerCounts
import com.example.reconstruction.tracking.TrackingMode
import com.example.reconstruction.tracking.TrackingPipeline
import com.example.reconstruction.tracking.WorldUp
import com.example.reconstruction.video.DecodedFrame
import com.example.streamcore.StreamMessage
import java.io.Closeable
import java.util.concurrent.Executors
import java.util.concurrent.RejectedExecutionException
import java.util.concurrent.TimeUnit
import kotlin.math.roundToInt
import kotlin.math.roundToLong

/**
 * The phone's tracker for [CaptureCoordinator]'s captures, when a connection's poses come from it:
 * what each capture's tracker gets ([plan]), and the trackers themselves ([start]), each in a [Run].
 *
 * [trackerFactory] opens a tracker in the plan's mode; it is slow (ORB-SLAM3 loads its vocabulary), and closing one joins
 * ORB-SLAM3's threads, so both happen on a thread of their own, one at a time and in order: only one
 * tracker is ever open. [findCalibration] looks up the phone's calibrations. [nanoClock] is the phone's
 * elapsedRealtimeNanos. Every tracker result goes to [onTrackResult], and each frame's
 * [Stage.TRACKER_IN] and [Stage.POSE_OUT] to [stage], on the tracker's worker thread (for the run logs).
 * [close] waits for the trackers to close; call it off the main thread.
 */
internal class CaptureTracking(
    private val trackerFactory: (calibration: Calibration, fps: Int, mode: TrackingMode) -> Tracker,
    private val findCalibration: (deviceId: String, width: Int, height: Int) -> Calibration?,
    private val nanoClock: () -> Long,
    private val onTrackResult: (ptsUs: Long, result: TrackResult) -> Unit,
    private val stage: (ptsUs: Long, stage: Stage) -> Unit = { _, _ -> },
) : Closeable {

    /** What a capture's tracker gets: its calibration, its frame rate, and what it tracks with. */
    class Plan(val calibration: Calibration, val fps: Int, val mode: TrackingMode = TrackingMode.CAMERA_IMU)

    /** What a [Run] tells its capture. */
    interface Listener {
        /**
         * The gate changed, on the tracker's worker thread, [forGood] once it can never open again (see
         * [TrackingPipeline.pausedForGood]). The capture starts with WAITING_INIT.
         */
        fun onGate(gate: FusionGate, forGood: Boolean)

        /**
         * The tracker's first TRACKING result (camera-only: the gate's first OPEN, once the map's up is
         * known): [worldUp] is the world's up direction from now on.
         */
        fun onFirstTracked(worldUp: Vec3)

        /** Camera-only: whether the map's scale is being measured (see [TrackingPipeline.measuringScale]) changed. */
        fun onScaleMeasuring(measuring: Boolean) {}

        /** ORB-SLAM3 merged the tracked map into an earlier one ([TrackResult.merge]), on the tracker's worker thread, before [onGate]. */
        fun onMapMerged(merge: MapMerge) {}

        /**
         * The gate opened again after ORB-SLAM3 merged the new map into the model's map, which goes on as map
         * [mapId] (see [TrackingPipeline.fusionResumed]), on the tracker's worker thread, after [onGate].
         */
        fun onFusionResumed(mapId: Int) {}

        /** A pose the gate let in, on the tracker's worker thread. */
        fun onPoseFused(pose: Pose)

        /** The tracker couldn't open, for [reason], on the tracker thread. Not called once the run is stopped. */
        fun onOpenFailed(reason: String)
    }

    private val lifecycle = Executors.newSingleThreadExecutor { Thread(it, "tracker-lifecycle") }

    // Guarded by this: the stream's latest frame time and frame intervals, for its frame rate, and the
    // frames decoded since the connection was made.
    private var lastFrameUs: Long? = null
    private val frameIntervalsUs = ArrayDeque<Long>()
    private var framesDecoded = 0
    private var rateFallbackLogged = false

    /** A new connection: its frame rate is measured afresh. */
    @Synchronized
    fun onConnected() {
        lastFrameUs = null
        frameIntervalsUs.clear()
        framesDecoded = 0
        rateFallbackLogged = false
    }

    /** Every decoded frame, on the decoder's thread. */
    @Synchronized
    fun onFrameDecoded(ptsUs: Long) {
        framesDecoded++
        val last = lastFrameUs
        lastFrameUs = ptsUs
        val interval = if (last == null) return else ptsUs - last
        if (interval <= 0 || interval > MAX_FRAME_INTERVAL_US) return
        frameIntervalsUs.addLast(interval)
        while (frameIntervalsUs.size > FRAME_INTERVALS) frameIntervalsUs.removeFirst()
    }

    /**
     * The stream's frame rate from its recent frames: the median interval, so dropped frames don't skew
     * it. Null until there are a few.
     */
    @Synchronized
    fun streamFps(): Int? {
        if (frameIntervalsUs.size < MIN_FRAME_INTERVALS) return null
        val sorted = frameIntervalsUs.sorted()
        return (US_PER_S / sorted[sorted.size / 2]).roundToInt().coerceAtLeast(1)
    }

    /**
     * Whether a replay's frame rate is settled for autostart: measured, or not measurable after
     * [RATE_FALLBACK_FRAMES] frames (too few intervals within a second), when the configured rate is used
     * and that is logged once.
     */
    @Synchronized
    fun frameRateSettled(): Boolean {
        if (streamFps() != null) return true
        if (framesDecoded < RATE_FALLBACK_FRAMES) return false
        if (!rateFallbackLogged) {
            rateFallbackLogged = true
            Log.w(TAG, "The stream's frame rate can't be measured after $framesDecoded frames; the configured rate is used")
        }
        return true
    }

    /**
     * What [session]'s tracker gets with [settings], tracking with [ReconSettings.trackingMode]. A replay that brings its own calibration is tracked
     * with it, at the rate its frames have been arriving (the configured rate until enough have). Glasses
     * are tracked with the phone's calibration for them at the configured stream resolution, at the
     * configured frame rate, which they capture at. A replay without a calibration of its own (a glasses
     * run played back over USB) uses the phone's calibration for its glasses at the size its Config gives,
     * at the rate its frames arrive. Null without a calibration ([noPlanReason] says why).
     */
    fun plan(session: StreamSession?, settings: ReconSettings): Plan? {
        val current = session ?: return null
        val stream = settings.stream
        val mode = settings.trackingMode
        current.streamCalibration?.let { return Plan(it, streamFps() ?: stream.fps, mode) }
        val deviceId = current.deviceId ?: return null
        val (width, height) = lookupSize(current, settings)
        val fps = if (settings.input == InputKind.MAC) streamFps() ?: stream.fps else stream.fps
        return findCalibration(deviceId, width, height)?.let { Plan(it, fps, mode) }
    }

    /** Why [plan] has nothing for [session] with [settings], for the banner. */
    fun noPlanReason(session: StreamSession?, settings: ReconSettings): String {
        val deviceId = session?.deviceId ?: return "the input didn't say which glasses it is"
        val (width, height) = lookupSize(session, settings)
        return "no calibration for $deviceId at ${width}x$height"
    }

    /** The size to look a calibration up at: a replay's own Config, if it has come; otherwise the configured one. */
    private fun lookupSize(session: StreamSession, settings: ReconSettings): Pair<Int, Int> {
        val config = session.streamConfig
        return if (settings.input == InputKind.MAC && config != null) config.width to config.height else settings.stream.width to settings.stream.height
    }

    /** [c]'s intrinsics for the depth path, which undistorts radtan only; null for another model. */
    fun depthIntrinsics(c: Calibration): StreamMessage.CameraIntrinsics? =
        try {
            c.toIntrinsicsMessage()
        } catch (e: IllegalStateException) {
            Log.w(TAG, "The depth path can't use this calibration: ${e.message}")
            null
        }

    /**
     * Starts a capture's tracking with [plan]; its tracker opens on the tracker thread. The IMU sync
     * times its waits on the glasses' clock as [clockOffsetNs] gives it (glasses = phone + offset), fixed
     * for the capture so that it only runs forwards. A camera-only plan needs the capture's [scale], which
     * its reconstruction measures.
     */
    fun start(plan: Plan, clockOffsetNs: Long, listener: Listener, scale: MapScale? = null): Run {
        require((plan.mode == TrackingMode.CAMERA) == (scale != null)) { "A camera-only plan needs a map scale, and only it" }
        return Run(plan, clockOffsetNs, listener, scale).also { it.open() }
    }

    /** Runs [task] on the tracker thread; false, and nothing runs, once [close] has stopped it. */
    private fun onLifecycle(task: () -> Unit): Boolean =
        try {
            lifecycle.execute(task)
            true
        } catch (e: RejectedExecutionException) {
            false
        }

    /** Waits for the trackers already handed to the tracker thread to open and close, then stops it. */
    override fun close() {
        lifecycle.shutdown()
        try {
            while (!lifecycle.awaitTermination(CLOSE_WARNING_S, TimeUnit.SECONDS)) Log.w(TAG, "Still waiting for the tracker to close")
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    /**
     * One capture's tracking, from Start until [stop] (Stop or New capture): its tracker's
     * [TrackingPipeline] once open, and [poses], the poses its gate let in. They are this capture's
     * own, since a new tracker has a new world frame, and are looked up only at exact frame times: a
     * frame the gate kept out must not get a pose interpolated from its neighbours.
     *
     * When the glasses' clock jumps back by more than [CLOCK_JUMP_NS] (frame pts or IMU times; the glasses
     * rebooted, so their elapsedRealtimeNanos started again), the tracker and its IMU sync can't go on
     * (ORB-SLAM3 and the sync only take time forwards), so the pipeline is closed and a new tracker opened
     * in its place. If poses were fused before (camera-only: or the scale had settled, which fuses the kept
     * keyframes), the new tracker's world frame isn't the model's: its gate is PAUSED_NEW_MAP for the rest
     * of the capture (the new tracker's maps can't be merged into the old one's; the final fix wave's
     * ruling). Otherwise it starts again from WAITING_INIT. Once [close] has
     * stopped the tracker thread, the old tracker is closed where the jump was seen and none is opened.
     *
     * Camera-only ([scale] given): each tracker [MapScale.restart]s the capture's map scale, and the
     * frames it keeps for the keyframe selection are looked up with [trackAt].
     */
    inner class Run internal constructor(
        private val plan: Plan,
        private val clockOffsetNs: Long,
        private val listener: Listener,
        private val scale: MapScale?,
    ) {
        val poses = PoseBuffer(maxGapUs = 0)

        /** The tracker's pipeline, once it has opened, until [stop]. */
        @Volatile var pipeline: TrackingPipeline? = null
            private set

        // Guarded by this: false once stopped; the newest frame pts and IMU time handed to the current
        // tracker; the latest gate reported; the pipelines' counts, those of the ones replaced summed.
        private var wanted = true
        private var newestFrameUs: Long? = null
        private var newestImuNs: Long? = null
        private var lastGate = FusionGate.WAITING_INIT
        private var lastForGood = false
        private var latest: TrackingPipeline? = null
        private var replaced = TrackerCounts()

        /** Whether the gate has been OPEN: poses went into the model in the current world frame. */
        @Volatile private var fused = false

        /** How many times the tracker has been replaced (see [restart]). */
        @Volatile private var restarts = 0

        // Tracker worker threads (one at a time, but a restart hands over to another).
        @Volatile private var tracked = false
        @Volatile private var measuring = false

        // Decoder thread only: the frames waiting for the tracker's pose, oldest first, whether frames of
        // the wrong size have been reported, and the restarts [consider] has seen.
        private val awaitingPose = ArrayDeque<DecodedFrame>()
        private var sizeReported = false
        private var restartsSeen = 0

        /** What the run's trackers left out so far, for the run log. */
        val counts: TrackerCounts
            get() = synchronized(this) { replaced + (latest?.counts ?: TrackerCounts()) }

        /** Ends the tracking; the tracker closes on the tracker thread (or as soon as it has opened). */
        fun stop() {
            val p = synchronized(this) {
                wanted = false
                pipeline.also { pipeline = null }
            } ?: return
            if (!onLifecycle { p.close() }) p.close()
        }

        /** Camera-only: the frame at [ptsUs] as the current tracker kept it for the keyframe selection, if it did. */
        fun trackAt(ptsUs: Long): FrameTrack? = pipeline?.trackAt(ptsUs)

        /** The input's IMU, to the tracker if it is running. */
        fun onImu(batch: StreamMessage.ImuBatch) {
            if (pipeline == null || batch.samples.isEmpty()) return
            val oldest = batch.samples.minOf { it.timestampNs }
            val newest = batch.samples.maxOf { it.timestampNs }
            val jumped = synchronized(this) {
                val before = newestImuNs
                (before != null && oldest < before - CLOCK_JUMP_NS).also { if (!it) newestImuNs = maxOf(before ?: newest, newest) }
            }
            if (jumped) restart("IMU time went back to $oldest ns") else pipeline?.onImu(batch)
        }

        /**
         * Decoder thread: the frame to the tracker, if it is running and the frame is the calibration's size.
         * False if the frame will never get a pose: not tracked, or skipped by the schedule.
         */
        fun track(frame: DecodedFrame): Boolean {
            if (pipeline == null) return false
            val c = plan.calibration
            val image = frame.image
            if (image.width != c.width || image.height != c.height) {
                if (!sizeReported) {
                    sizeReported = true
                    Log.w(TAG, "Frames are ${image.width}x${image.height} but the calibration is ${c.width}x${c.height}: they aren't tracked")
                }
                return false
            }
            val pts = frame.presentationTimeUs
            val jumped = synchronized(this) {
                val before = newestFrameUs
                (before != null && pts < before - CLOCK_JUMP_NS / 1_000).also { if (!it) newestFrameUs = maxOf(before ?: pts, pts) }
            }
            if (jumped) {
                restart("frame pts went back to $pts us")
                return false
            }
            return pipeline?.onFrame(frame) == true
        }

        /**
         * The glasses' clock jumped back: closes the pipeline and opens a new tracker in its place (see the
         * class notes). Frames and IMU that come before it has opened are not tracked.
         */
        private fun restart(why: String) {
            val old = synchronized(this) {
                val p = pipeline ?: return
                if (!wanted) return
                pipeline = null
                newestFrameUs = null
                newestImuNs = null
                replaced += p.counts.copy(trackerRestarts = 1)
                latest = null
                restarts++
                p
            }
            val pausedForGood = fused || scale?.isLocked == true
            if (!onLifecycle { old.close() }) {
                // Closed already (the app is going): nothing more is tracked.
                Log.w(TAG, "The glasses' clock jumped back ($why) after tracking stopped; the tracker isn't reopened")
                old.close()
                return
            }
            Log.w(TAG, "The glasses' clock jumped back ($why): the tracker starts again${if (pausedForGood) "; fusion stays paused" else ""}")
            reportGate(if (pausedForGood) FusionGate.PAUSED_NEW_MAP else FusionGate.WAITING_INIT, forGood = pausedForGood)
            reportMeasuring(false)
            open(pausedForGood, restarted = true)
        }

        /**
         * Decoder thread: [frame] goes to [considerPosed] once the tracker has finished with it. Frames
         * wait (at most [MAX_AWAITING_POSE]) and are passed on as later frames arrive. After a restart the
         * frames from before it are passed on at once: the old tracker has posed all it ever will of them,
         * and the new one's frame times start again. A frame that was never [tracked] (see [track]) can't
         * get a pose and doesn't wait.
         */
        fun consider(frame: DecodedFrame, tracked: Boolean, considerPosed: (DecodedFrame) -> Unit) {
            val r = restarts
            if (r != restartsSeen) {
                restartsSeen = r
                while (awaitingPose.isNotEmpty()) considerPosed(awaitingPose.removeFirst())
            }
            if (tracked) awaitingPose.addLast(frame)
            while (awaitingPose.size > MAX_AWAITING_POSE) awaitingPose.removeFirst()
            val trackedUpToUs = pipeline?.trackedUpToUs ?: return
            while (awaitingPose.isNotEmpty() && awaitingPose.first().presentationTimeUs <= trackedUpToUs) {
                considerPosed(awaitingPose.removeFirst())
            }
        }

        /**
         * Opens a tracker on the tracker thread, unless the run has been stopped by then, and keeps it
         * unless the run was stopped meanwhile. [pausedForGood]: see [TrackingPipeline]. A tracker that
         * can't open at Start fails the Start ([Listener.onOpenFailed]); one [restarted] mid-capture that
         * can't leaves the capture going with fusion paused for good, so its model can still be saved.
         */
        internal fun open(pausedForGood: Boolean = false, restarted: Boolean = false) {
            val submitted = onLifecycle {
                if (!synchronized(this) { wanted }) return@onLifecycle
                val c = plan.calibration
                val tracker = try {
                    trackerFactory(c, plan.fps, plan.mode)
                } catch (e: Exception) {
                    openFailed(e, restarted)
                    return@onLifecycle
                } catch (e: LinkageError) { // the native library didn't load
                    openFailed(e, restarted)
                    return@onLifecycle
                }
                val generation = scale?.restart() ?: 0
                lateinit var p: TrackingPipeline
                p = TrackingPipeline(
                    tracker, ImuSync(timeOffsetNs = (c.timeOffsetS * NS_PER_S).roundToLong()),
                    onPose = { pts, r -> onTracked(p, pts, r) }, glassesNow = { nanoClock() + clockOffsetNs }, poses = poses,
                    onTrackStart = { stage(it, Stage.TRACKER_IN) }, onTrackEnd = { stage(it, Stage.POSE_OUT) },
                    streamFps = ::streamFps, pausedForGood = pausedForGood,
                    scale = scale, generation = generation, up = scale?.let { WorldUp(c.tImuCam) },
                )
                val kept = synchronized(this) {
                    wanted.also {
                        if (it) {
                            pipeline = p
                            latest = p
                        }
                    }
                }
                if (kept) {
                    Log.i(TAG, "Tracking (${plan.mode.logName}) with ${c.deviceId}'s ${c.width}x${c.height} calibration at ${plan.fps} fps")
                } else {
                    p.close()
                }
            }
            if (!submitted) Log.w(TAG, "Tracking has stopped; no tracker is opened")
        }

        private fun openFailed(e: Throwable, restarted: Boolean) {
            Log.e(TAG, "The tracker didn't open; nothing more will be fused", e)
            if (!synchronized(this) { wanted }) return
            if (restarted) reportGate(FusionGate.PAUSED_NEW_MAP, forGood = true) else listener.onOpenFailed(e.message ?: e.javaClass.simpleName)
        }

        /**
         * Tells the listener whether the scale is being measured, if that changed. A report from a pipeline
         * ([from]) that [restart] has replaced since it was checked is ignored.
         */
        private fun reportMeasuring(now: Boolean, from: TrackingPipeline? = null) {
            val changed = synchronized(this) {
                if (from != null && pipeline !== from) return
                (now != measuring).also { measuring = now }
            }
            if (changed) listener.onScaleMeasuring(now)
        }

        /**
         * Tells the listener about [gate], [forGood] or not, if either differs from the last one reported.
         * A report from a pipeline ([from]) that [restart] has replaced since the worker checked it is
         * ignored: its gate is stale (the restart reported the new one).
         */
        private fun reportGate(gate: FusionGate, forGood: Boolean = false, from: TrackingPipeline? = null) {
            val changed = synchronized(this) {
                if (from != null && pipeline !== from) return
                (gate != lastGate || forGood != lastForGood).also {
                    lastGate = gate
                    lastForGood = forGood
                }
            }
            if (changed) listener.onGate(gate, forGood)
        }

        /** [p]'s worker thread, after each frame; a pipeline that has been replaced or stopped only logs. */
        private fun onTracked(p: TrackingPipeline, ptsUs: Long, r: TrackResult) {
            if (pipeline === p) {
                r.merge?.let(listener::onMapMerged)
                val gate = p.gate
                if (gate == FusionGate.OPEN) fused = true
                reportGate(gate, p.pausedForGood, from = p)
                if (p.fusionResumed) listener.onFusionResumed(r.mapId)
                if (scale != null) reportMeasuring(p.measuringScale, from = p)
                // Camera-only, the map's up is known once its scale has settled and the gate opened.
                if (r.state == TrackState.TRACKING && (scale == null || gate == FusionGate.OPEN)) {
                    if (!tracked) {
                        tracked = true
                        listener.onFirstTracked(p.worldUp)
                    }
                    val pose = r.cameraToWorld
                    if (gate == FusionGate.OPEN && pose != null) listener.onPoseFused(pose)
                }
            }
            onTrackResult(ptsUs, r)
        }
    }

    private companion object {
        const val TAG = "CaptureTracking"
        const val NS_PER_S = 1e9
        const val US_PER_S = 1e6
        const val CLOSE_WARNING_S = 30L

        /**
         * How many frames may wait for the tracker's pose: the frames waiting for their IMU (up to the
         * sync's 200 ms: 6 at 30 fps), in the tracker's queue (3), and the one being tracked. Frames the
         * schedule skips never wait (see [Run.consider]).
         */
        const val MAX_AWAITING_POSE = 12

        /** The frame intervals the stream's frame rate is measured over, at least and at most. */
        const val MIN_FRAME_INTERVALS = 5
        const val FRAME_INTERVALS = 31

        /** A longer gap between frames is a stall, not the frame rate. */
        const val MAX_FRAME_INTERVAL_US = 1_000_000L

        /** After this many frames without a measurable rate, autostart goes ahead with the configured one. */
        const val RATE_FALLBACK_FRAMES = 30

        /** A jump back in the glasses' clock by more than this means it started again (they rebooted). */
        const val CLOCK_JUMP_NS = 1_000_000_000L
    }
}
