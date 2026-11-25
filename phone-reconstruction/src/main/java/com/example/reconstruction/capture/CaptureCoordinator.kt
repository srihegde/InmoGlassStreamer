package com.example.reconstruction.capture

import android.util.Log
import com.example.reconstruction.align.Undistorter
import com.example.reconstruction.calibration.Calibration
import com.example.reconstruction.depth.DEFAULT_FRAMING
import com.example.reconstruction.depth.DepthInput
import com.example.reconstruction.depth.DepthModel
import com.example.reconstruction.export.DepthDumper
import com.example.reconstruction.export.KeyframeRecord
import com.example.reconstruction.export.ModelFiles
import com.example.reconstruction.export.ModelSaver
import com.example.reconstruction.export.SaveResult
import com.example.reconstruction.export.SessionRecord
import com.example.reconstruction.fusion.Fusion
import com.example.reconstruction.fusion.FusionSettings
import com.example.reconstruction.fusion.NativeFusion
import com.example.reconstruction.fusion.blocksOneAtATime
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.glassesview.ModelOrientation
import com.example.reconstruction.glassesview.ModelSender
import com.example.reconstruction.glassesview.SendState
import com.example.reconstruction.glassesview.VoxelThinner
import com.example.reconstruction.glassesview.cameraForward
import com.example.reconstruction.input.Downlink
import com.example.reconstruction.input.InputInfo
import com.example.reconstruction.input.InputKind
import com.example.reconstruction.input.InputListener
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.input.PoseSource
import com.example.reconstruction.input.StreamSession
import com.example.reconstruction.link.ClockSample
import com.example.reconstruction.link.GlassesLink
import com.example.reconstruction.logging.CaptureLogging
import com.example.reconstruction.logging.Stage
import com.example.reconstruction.logging.ViewLogger
import com.example.reconstruction.logging.ViewRecorder
import com.example.reconstruction.pipeline.DepthStage
import com.example.reconstruction.pipeline.FusedKeyframe
import com.example.reconstruction.pipeline.Keyframe
import com.example.reconstruction.pipeline.KeyframeSelector
import com.example.reconstruction.pipeline.PipelineListener
import com.example.reconstruction.pipeline.PointCloudModel
import com.example.reconstruction.pipeline.ReconstructionPipeline
import com.example.reconstruction.pipeline.Sharpness
import com.example.reconstruction.pose.PoseBuffer
import com.example.reconstruction.pose.PoseLookup
import com.example.reconstruction.session.GlassesSession
import com.example.reconstruction.session.Phase
import com.example.reconstruction.session.SessionController
import com.example.reconstruction.session.SessionState
import com.example.reconstruction.session.TrackingMonitor
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.tracking.DepthScale
import com.example.reconstruction.tracking.DepthScaleHold
import com.example.reconstruction.tracking.FusionGate
import com.example.reconstruction.tracking.MapMerge
import com.example.reconstruction.tracking.MapScale
import com.example.reconstruction.tracking.TrackResult
import com.example.reconstruction.tracking.Tracker
import com.example.reconstruction.tracking.TrackerCounts
import com.example.reconstruction.tracking.TrackingMode
import com.example.reconstruction.tracking.TrackingPipeline
import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.reconstruction.viewer.PointSnapshot
import com.example.reconstruction.viewer.SceneSnapshot
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking
import com.example.streamcore.model.EncodedModel
import com.example.streamcore.model.PointCloudCodec
import java.io.Closeable
import java.io.File
import java.io.IOException
import java.time.LocalDateTime
import java.time.OffsetDateTime
import java.time.format.DateTimeFormatter
import java.time.temporal.ChronoUnit
import java.util.concurrent.Executor
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import kotlin.concurrent.thread

/**
 * Turns what the input sends into what the screen shows and what the reconstruction fuses: the camera
 * path and frustum for the 3D view, frames for the inset, the input's status for the banner and
 * [controller], and, while capturing, keyframes for a [ReconstructionPipeline] whose points grow the
 * model in the view. [clock] is in milliseconds.
 *
 * Each capture gets a fusion volume from [fusionFactory], sized by [settings] at Start, and a pipeline
 * running [depthModel], which must be open by then, with the depth stage (scale alignment) that
 * [alignmentFactory] makes for it, if any. Keyframes are undistorted before the pipeline gets them,
 * so the pipeline and the stage are given the intrinsics as a pinhole camera. With [autostart] the
 * first frame with a pose starts the capture, once the depth model is open and the intrinsics are
 * known, and every keyframe candidate is fused in order rather than the newest one first, so a
 * recording always gives the same keyframes.
 *
 * When Stop is pressed the capture stops taking keyframes, waits for the ones it has, and then, if the
 * settings ask for it, saves the model in [modelsDir] (see [SaveState]); otherwise [saveModel] saves it.
 * The files are named after [wallClock] at Start, and the JSON describes the input as it was then. With
 * [saveDepth] each keyframe's metric depth is saved too, for the evaluation tools. [appVersion] goes
 * into the model's JSON. Models are written by the saver [saverFactory] makes for the folder, and the
 * model stops growing when the fusion volume reaches [memoryBudgetBytes]; both are there for tests and
 * for the debug launch extras that simulate failures. On the Java heap, which runs out well before the
 * volume's budget, the model stops growing at [pointBudget] points (see [PointCloudModel.pointBudget]),
 * or when a keyframe runs out of memory; either way Stop still saves it. Keyframes that keep failing
 * are reported to [controller] until one works.
 *
 * The glasses' capture follows the phase through [glasses]: Start sends StartCapture with a new run ID,
 * Pause, Resume and Stop theirs, and going back to READY stops the run too. A CaptureStatus ERROR before
 * the run ever captured means the glasses' camera didn't start: [controller] goes back to READY with
 * the reason. One after the run has captured means the camera stopped: [controller] pauses, keeping the
 * model, and Resume starts the glasses again on the same run. [link] carries the connection's pings,
 * link figures and clock offset. [nanoClock] is the phone's elapsedRealtimeNanos. [calibrationAvailable]
 * says whether the phone has a calibration for the glasses with a device ID, at the chosen stream
 * resolution (see [StreamSession]).
 *
 * When the connection's poses come from the phone's tracker ([PoseSource.TRACKER]), Start plans its
 * tracking with [CaptureTracking]: the calibration (the stream's own for a replay, otherwise
 * [findCalibration]'s for the glasses at the configured stream resolution) and the frame rate. The depth
 * path takes its intrinsics from the calibration (keyframes are undistorted once, as above), and
 * [trackerFactory] opens a tracker for it off the main thread, for a [TrackingPipeline] that gets every
 * decoded frame (raw, never undistorted) and the IMU, also while paused. Its poses go into the capture's
 * own poses only while its [FusionGate] is open, and a frame is considered for a keyframe once the
 * tracker has posed it. The gate goes to [controller] for the banners, every result to [onTrackResult],
 * and once it tracks, the tracker's up direction replaces the stream's for the view and the saved model.
 * A tracker that can't open, or a Start with no calibration to track with (or one the depth path can't
 * use), sends [controller] back to READY with the reason; with autostart, autostarting then stops. Stop
 * and New capture close the tracker, off the main thread. Stream poses ([PoseSource.STREAM_POSES]) work
 * as in project 1.
 *
 * The tracker tracks as Settings' Tracking says ([ReconSettings.trackingMode]). With the camera only
 * (camera-only amendment, 2026-11-02) the map's metric scale comes from the depth model: keyframes are
 * chosen from the frames the tracker kept ([CaptureTracking.Run.trackAt]), with their tracked map points,
 * and the pipeline's [DepthScaleHold] measures the map's [MapScale] on them, keeping them back until it
 * has settled and then fusing them at scaled poses. Meanwhile the gate stays WAITING_INIT and
 * [controller] hears that the scale is being measured, for the banner. [alignmentFactory]'s scale
 * alignment isn't used then: the poses take their scale from the same depth.
 *
 * After tracking is lost and the tracker goes on in a new map, fusion stays paused until ORB-SLAM3 merges
 * that map into the model's (amendment addendum, 2026-11-13; see TrackingPolicy): then it resumes in the
 * model's frame and scale. Each merge and resume goes into the run log.
 *
 * With Logging on in [settings], each capture is a run whose log [logging] writes: the stream, the phone's
 * timing for each frame, the link, clock, poses, model updates and events (see [CaptureLogging]). A
 * record-only capture ([SessionState.recordOnly]) starts the glasses' capture and the log, and nothing
 * else: no tracker, depth, fusion or model. When the log stops for lack of space [tick] tells [controller].
 *
 * Done's model can be sent to the glasses ([sendModelToGlasses]) while they are connected: it is thinned to
 * Settings' Points sent to glasses and encoded off the main thread, then a [ModelSender] sends it over the
 * connection's downlink with a new transfer ID each time. The glasses' ModelStatus and ViewerStats go to
 * the sender, and so do [tick] (which fails a send the glasses stopped answering) and the connection
 * ending. Every call to the sender is made on the main thread, so its states reach [Listener.onSendState]
 * there and in order. Close on glasses ([closeOnGlasses]), New capture and Start close the viewer on the
 * glasses first, so it is never open while their camera is.
 *
 * With Logging on when a send starts, that send is logged in a folder of its own, `views/<transferId>/`
 * (see [ViewLogger]); the setting is read once, there, so turning it off mid-send doesn't cut the log
 * short. The log ends when the sender returns to Idle or fails, when another send starts, or in [close]; the
 * clock samples that arrive meanwhile go in it. With Logging off nothing is created for a send.
 *
 * The [InputListener] calls may come from any thread. [newSession] is called on the input's thread;
 * [tick] and [onPhaseChanged] on the main thread, the only thread that touches [controller]: calls to
 * it from other threads go through [mainThread]. Call [close] when done, off the main thread: it waits
 * until every capture's worker has stopped.
 */
class CaptureCoordinator(
    private val clock: () -> Long,
    private val controller: SessionController,
    private val listener: Listener,
    private val mainThread: Executor,
    private val depthModel: () -> DepthModel?,
    private val settings: () -> ReconSettings,
    private val autostart: Boolean,
    private val fusionFactory: (FusionSettings) -> Fusion = ::NativeFusion,
    private val alignmentFactory: (StreamMessage.CameraIntrinsics) -> DepthStage? = { null },
    private val modelsDir: () -> File? = { null },
    private val appVersion: String = "unknown",
    private val saveDepth: Boolean = false,
    private val wallClock: () -> LocalDateTime = LocalDateTime::now,
    private val memoryBudgetBytes: Long = ReconSettings.MEMORY_BUDGET_BYTES,
    private val saverFactory: (File) -> ModelSaver = ::ModelSaver,
    private val pointBudget: Int = PointCloudModel.pointBudget(Runtime.getRuntime().maxMemory()),
    private val nanoClock: () -> Long = System::nanoTime,
    private val calibrationAvailable: (deviceId: String, streamSize: Pair<Int, Int>?) -> Boolean = { _, _ -> false },
    private val trackerFactory: (calibration: Calibration, fps: Int, mode: TrackingMode) -> Tracker = { _, _, _ -> throw IllegalStateException("No tracker") },
    private val findCalibration: (deviceId: String, width: Int, height: Int) -> Calibration? = { _, _, _ -> null },
    private val onTrackResult: (ptsUs: Long, result: TrackResult) -> Unit = { _, _ -> },
    private val logging: CaptureLogging = CaptureLogging({ null }, nanoClock, OffsetDateTime::now, appVersion),
    private val depthScaleFactory: () -> DepthScale = ::DepthScale,
) : InputListener, Closeable {

    /** How saving the model has got to, for the Done screen. */
    sealed interface SaveState {
        /** Nothing to save: no capture, or it was discarded. */
        data object None : SaveState

        /** Waiting for the last keyframes, or writing the files. */
        data object Saving : SaveState

        /** The model is final and not saved: the settings say not to save each model, so [saveModel] is offered. */
        data object Unsaved : SaveState

        data class Saved(val fileName: String) : SaveState

        /** Saving didn't work; [saveModel] tries again. */
        data class Failed(val message: String) : SaveState
    }

    interface Listener {
        /** The 3D view has changed. Called on whichever thread changed it, one call at a time. */
        fun onScene(scene: SceneSnapshot)

        /** A frame for the inset, on the decoder's thread: hand it off and return quickly. */
        fun onInsetFrame(frame: I420Frame)

        /** The input's status, from [tick] on the main thread. */
        fun onInputStatus(status: InputStatus, noPosesForMs: Long)

        /** The capture's keyframes fused and points in the model so far, from any thread. */
        fun onStats(keyframes: Int, points: Int)

        /** The model's [SaveState] has changed. Called on whichever thread changed it, one call at a time. */
        fun onSaveState(state: SaveState)

        /** Where sending Done's model to the glasses has got to (see [sendModelToGlasses]); on the main thread. */
        fun onSendState(state: SendState) {}
    }

    /** Every pose from the current connection, for looking up the pose at a frame's time. */
    val poses = PoseBuffer()

    /** The current capture's points; empty in READY. */
    val pointCloud = PointCloudModel()

    /** The current capture's pipeline; null in READY, or if the capture started without a depth model. */
    val pipeline: ReconstructionPipeline? get() = capture?.pipeline

    /** The current capture's tracking, once its tracker has opened and until Stop; null without one. */
    val tracking: TrackingPipeline? get() = capture?.tracking?.pipeline

    /** What the current capture's tracking has left out so far (see [TrackerCounts]); null without a tracker. */
    val trackerCounts: TrackerCounts? get() = capture?.tracking?.counts

    /** What goes down to the glasses, and the run that is active. */
    val glasses = GlassesSession(nanoClock)

    /** The connection's pings, link figures and clock offset. */
    val link = GlassesLink(glasses, nanoClock, onSnapshot = { GlassesLink.logSnapshot(it); logging.onLinkSnapshot(it) })

    /** Sends Done's model to the glasses. Main thread only, the glasses' statuses included. */
    private val sender = ModelSender(nanoClock, SenderEvents())

    /** The log of the send under way, if it is logged. Written on the main thread, and by [close]. */
    @Volatile private var view: ViewRecorder? = null

    /** The send logs that may still be writing, so [close] can wait for them. Guarded by itself. */
    private val viewLoggers = ArrayList<ViewLogger>()

    /** What the Done screen's send line shows. Written on the main thread. */
    @Volatile private var sendState: SendState = SendState.Idle

    /** The model is being thinned and encoded for a send; meanwhile the sender's states (an earlier send's) aren't shown. */
    @Volatile private var preparing = false

    /** Goes up with each send and each cancel (and [close]), so a model prepared for a send that has been cancelled is dropped. */
    private val sendGeneration = AtomicInteger()

    /** Whether the glasses are connected: Bluetooth is the input and its connection is up. A replay's downlink doesn't count. */
    val glassesConnected: Boolean get() = settings().input == InputKind.GLASSES && link.connected

    /**
     * Whether Done's Send to glasses can go now: the glasses are connected, the capture's model is final
     * (unsaved, saved, or failed to save, but not still being finished or written), and no send is being
     * prepared or under way. A record-only capture has no model to send.
     */
    val canSendToGlasses: Boolean
        get() {
            // Asked at every tick, so in any other phase it answers without the lock.
            if (phase != Phase.DONE || !glassesConnected || preparing || sendState is SendState.Sending) return false
            return synchronized(lock) {
                val state = capture?.saveState
                phase == Phase.DONE && (state == SaveState.Unsaved || state is SaveState.Saved || state is SaveState.Failed)
            }
        }

    /** The connected glasses' device ID; null without a connection or before their DeviceInfo. */
    val deviceId: String? get() = session?.takeIf { it.status != InputStatus.DISCONNECTED }?.deviceId

    /** Where the current connection's poses come from. */
    val poseSource: PoseSource get() = session?.takeIf { it.status != InputStatus.DISCONNECTED }?.poseSource ?: PoseSource.NONE

    @Volatile private var session: StreamSession? = null
    @Volatile private var capture: Capture? = null
    @Volatile private var processingFrames = false
    @Volatile private var awaitingAutostart = autostart

    /** Set for good once a tracker failed to start with autostart, which would only fail again. */
    @Volatile private var autostartStopped = false

    /** Closes discarded captures, one after another, off the main thread. */
    private val teardown = Executors.newSingleThreadExecutor { Thread(it, "capture-teardown") }

    /** The phone's tracker, for captures whose poses come from it. */
    private val trackers = CaptureTracking(
        trackerFactory, findCalibration, nanoClock,
        onTrackResult = { pts, r -> onTrackResult(pts, r); logging.onTrackResult(pts, r) },
        stage = logging::stage,
    )

    // Guarded by lock, which is held while the scene is sent so scenes arrive in order.
    private val lock = Any()
    @Volatile private var phase = Phase.READY // written holding lock; canSendToGlasses reads it without
    private var pathPoints = FloatArray(INITIAL_PATH_FLOATS)
    private var pathFloats = 0
    private var path = FloatArray(0) // the copy in the latest scene
    private var lastPathPoint: Vec3? = null
    private var currentPose: Pose? = null
    private var points: PointSnapshot? = null // the latest snapshot of pointCloud
    private var config: StreamMessage.Config? = null
    @Volatile private var intrinsics: StreamMessage.CameraIntrinsics? = null // written holding lock; onFrame reads it without
    private var worldUp = SceneSnapshot.DEFAULT_WORLD_UP
    private var source = UNKNOWN_SOURCE

    /**
     * Makes the [StreamSession] for a new connection and watches its status from then on. Use it as
     * [com.example.reconstruction.input.TcpStreamInput]'s session factory.
     */
    fun newSession(
        decoderFactory: (StreamMessage.Config, StreamMessage.CodecConfig, (DecodedFrame) -> Unit) -> FrameSink,
    ): StreamSession =
        StreamSession(this, decoderFactory, clock, nanoClock, calibrationAvailable, glasses::onPong).also { session = it }

    /** Passes the input's status to [controller] and the listener; call it regularly so "no poses" can time out. */
    fun tick() {
        val current = session
        val status = current?.status ?: InputStatus.DISCONNECTED
        controller.inputChanged(status)
        listener.onInputStatus(status, current?.noPosesForMs ?: 0L)
        if (logging.stoppedForStorage) controller.loggingStopped()
        sender.tick()
    }

    /**
     * Call with every state the controller reports. Start makes a new capture (none for record only)
     * and starts its log; Stop lets it finish the keyframe in progress (with [autostart], every waiting
     * keyframe) and keeps its model, and the log ends once they are in; going back to READY (New capture)
     * discards the model, ends the log if it hasn't, and clears the path.
     */
    fun onPhaseChanged(state: SessionState) {
        synchronized(lock) {
            if (state.phase != phase) {
                val previous = phase
                phase = state.phase
                // A new run's log starts below, so its first phase is logged there.
                logging.event(CaptureLogging.PHASE, phase.name)
                when (phase) {
                    Phase.READY -> {
                        closeViewer()
                        // Back from a capture whose camera didn't start; after Stop the run is already over.
                        glasses.stop()
                        finishLog(capture = capture)
                        discardCapture()
                        pathFloats = 0
                        path = FloatArray(0)
                        lastPathPoint = null
                        currentPose = null
                    }
                    Phase.CAPTURING -> if (previous == Phase.READY) {
                        // Before StartCapture can go out (New capture has closed it already).
                        closeViewer()
                        val runId = GlassesSession.newRunId(wallClock())
                        val s = settings()
                        // The log opens before StartCapture goes out, so the glasses' first answers are in it,
                        // and it names the tracker's calibration, which is looked up first.
                        val tracked = !state.recordOnly && poseSource == PoseSource.TRACKER
                        val plan = if (tracked) trackers.plan(session, s) else null
                        if (tracked && plan == null) {
                            // Nothing to track with: the glasses aren't started, and Start fails with the reason.
                            trackingCantStart(trackers.noPlanReason(session, s))
                        } else {
                            logging.start(runId, s, state.recordOnly, plan?.calibration, session?.streamCalibration != null)
                            logging.event(CaptureLogging.PHASE, phase.name)
                            glasses.start(runId, s.stream)
                            if (!state.recordOnly) startCapture(s, plan)
                        }
                    } else {
                        glasses.resume()
                    }
                    Phase.DONE -> {
                        glasses.stop()
                        finishCapture(state)
                    }
                    Phase.PAUSED -> glasses.pause()
                }
                publishScene()
            }
            processingFrames = state.processingFrames
            awaitingAutostart = autostart && phase == Phase.READY && !autostartStopped
        }
    }

    /**
     * Ends the run being logged (only run [runId], if given) with the link's last part period and the
     * clock offset, [capture]'s tracker (its counts, mode and map scale) and its keyframes fused and skipped.
     */
    private fun finishLog(runId: String? = null, capture: Capture? = null) {
        if (logging.isLogging(runId)) link.snapshotNow()
        val t = capture?.tracking
        // After Stop the pipeline is idle and nothing is pending; when the log ends otherwise (New capture,
        // closing), the keyframes still waiting, in progress or held will never be fused either.
        val keyframes = capture?.pipeline?.let { CaptureLogging.KeyframeCounts(it.fusedCount, it.skippedCount + it.pendingCount) }
        logging.finish(link.clockOffset, runId, t?.counts, capture?.trackingMode, capture?.mapScale, keyframes)
    }

    /**
     * Start with the phone's tracker can't go on, for [reason]: [controller] goes back to READY with it.
     * With autostart, that stops autostarting, which would only fail again.
     */
    private fun trackingCantStart(reason: String) {
        Log.w(TAG, "Tracking can't start: $reason")
        logging.event(CaptureLogging.TRACKER_FAILED, reason)
        stopAutostart()
        mainThread.execute { controller.trackerFailed(reason) }
    }

    /** After a tracker failed to start, autostart stops for good: it would only fail again, in a loop. */
    private fun stopAutostart() {
        if (!autostart || autostartStopped) return
        autostartStopped = true
        awaitingAutostart = false
        Log.w(TAG, "Autostart stops: the tracker failed to start")
    }

    /**
     * Stops and closes the current capture, then blocks until every capture's worker has stopped, with
     * no deadline: once it returns, nothing uses the depth model. Don't call it on the main thread.
     */
    override fun close() {
        // A send being prepared is dropped when its model is ready.
        sendGeneration.incrementAndGet()
        val last = synchronized(lock) {
            if (teardown.isShutdown) return
            val last = capture
            discardCapture()
            // Under lock: a Start after this finds it shut down and makes no capture (see startCapture),
            // so nothing more can reach the tracker thread, which [trackers] shuts down below.
            teardown.shutdown()
            last
        }
        finishLog(capture = last)
        link.close()
        trackers.close()
        logging.close()
        closeViews()
        try {
            while (!teardown.awaitTermination(CLOSE_WARNING_S, TimeUnit.SECONDS)) {
                Log.w(TAG, "Still waiting for a capture's keyframe in progress")
            }
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    /** A new connection starts with no poses, and its frame rate is measured afresh; the path and the model carry on. */
    override fun onConnected(connection: String) {
        poses.clear()
        trackers.onConnected()
        logging.onConnected(connection)
    }

    override fun onDisconnected(reason: String) = logging.onDisconnected(reason)

    override fun onDecoderError(reason: String) = logging.event(CaptureLogging.DECODER_ERROR, reason)

    /**
     * The connection's downlink goes to [glasses] through [link], which resends an active run and starts
     * the pings. A send that failed because the last connection dropped is cleared on the main thread.
     */
    override fun onDownlinkOpened(downlink: Downlink) {
        link.onDownlinkOpened(downlink)
        mainThread.execute(::clearDisconnectFailure)
    }

    /**
     * Main thread: a new connection ends a send that failed because the last one dropped. The glasses
     * may still show its model or failure screen, so they are told to close it, and the send line clears.
     */
    private fun clearDisconnectFailure() {
        val failed = sendState as? SendState.Failed ?: return
        if (failed.reason != GLASSES_DISCONNECTED || preparing) return
        // CloseViewer for the old transfer, if the sender still holds it; its log has ended already.
        sender.close(link.downlink)
        // Also covers the Failed that startSend shows without the sender.
        showSendState(SendState.Idle)
    }

    /** The end of the current connection fails a send that is under way or shown. */
    override fun onDownlinkClosed(downlink: Downlink) {
        if (link.onDownlinkClosed(downlink)) mainThread.execute { sender.onDisconnected() }
    }

    override fun onModelStatus(s: StreamMessage.ModelStatus) = mainThread.execute { sender.onStatus(s) }

    override fun onViewerStats(s: StreamMessage.ViewerStats) = mainThread.execute { sender.onViewerStats(s) }

    override fun onRawMessage(m: StreamMessage, phoneRecvNs: Long) {
        link.onUplink(m)
        logging.onRawMessage(m, phoneRecvNs)
    }

    override fun onDeviceInfo(info: StreamMessage.DeviceInfo) {
        Log.i(TAG, "DeviceInfo: ${info.json}")
    }

    override fun onClockSample(s: ClockSample) {
        link.onClockSample(s)
        logging.onClockSample(s)
        view?.clockSample(s)
    }

    /**
     * An ERROR before the run ever captured sends the controller back to READY with the reason; one
     * after it has captured pauses the capture, with the reason.
     */
    override fun onCaptureStatus(s: StreamMessage.CaptureStatus) {
        Log.i(TAG, "Glasses capture ${s.runId}: ${s.state}${if (s.message.isEmpty()) "" else " (${s.message})"}")
        logging.event(CaptureLogging.CAPTURE_STATUS, "${s.state} ${s.runId} ${s.message}".trimEnd())
        when (glasses.onCaptureStatus(s)) {
            GlassesSession.CameraFailure.NONE -> Unit
            GlassesSession.CameraFailure.BEFORE_CAPTURING ->
                mainThread.execute { if (glasses.activeRunId == s.runId) controller.startFailed(s.message) }
            GlassesSession.CameraFailure.AFTER_CAPTURING ->
                mainThread.execute { if (glasses.activeRunId == s.runId) controller.cameraStopped(s.message) }
        }
    }

    override fun onCalibrationInfo(c: StreamMessage.CalibrationInfo) {
        Log.i(TAG, "The stream brings a calibration (${c.json.length} characters)")
    }

    /** On the input's thread: to the capture's tracker, if it has one running. */
    override fun onImu(batch: StreamMessage.ImuBatch) {
        capture?.tracking?.onImu(batch)
    }

    override fun onInfo(info: InputInfo) {
        synchronized(lock) {
            config = info.config
            // A new connection's first Config comes before its intrinsics and SessionInfo: keep the old
            // ones until then.
            info.intrinsics?.let { intrinsics = it }
            info.session?.let {
                // Once the capture's tracker has told the world's up direction, it is the one that counts.
                if (capture?.trackerWorldUp == null) worldUp = Vec3(it.upX.toDouble(), it.upY.toDouble(), it.upZ.toDouble()).normalized()
                source = it.description
            }
            publishScene()
        }
    }

    override fun onPose(pose: StreamMessage.CameraPose) {
        poses.add(pose)
        if (pose.tracking != Tracking.GOOD) return
        synchronized(lock) { showPose(Pose.from(pose)) }
    }

    /**
     * On the decoder's thread, which also runs the codec: anything slow is left to the pipelines. The
     * capture's tracker, if it has one running, gets every frame, even while paused (a gap of over a
     * second would make ORB-SLAM3 start a new map); keyframes are only taken while capturing. With
     * autostart, a tracker-capable input that is ready starts the capture at its first frame; a replay
     * with its own calibration a few frames in, once its frame rate is known.
     */
    override fun onFrame(frame: DecodedFrame) {
        logging.stage(frame.presentationTimeUs, Stage.DECODED)
        listener.onInsetFrame(frame.image)
        trackers.onFrameDecoded(frame.presentationTimeUs)
        val current = capture
        val tracked = current?.tracking?.track(frame) == true
        if (processingFrames && current != null) {
            current.consider(frame, tracked)
        } else if (awaitingAutostart && depthModel() != null && (posedForAutostart(frame) || trackerReady())) {
            mainThread.execute { controller.firstPosedFrame() }
        }
    }

    private fun posedForAutostart(frame: DecodedFrame) =
        intrinsics != null && poses.poseAt(frame.presentationTimeUs) is PoseLookup.Found

    /**
     * A ready tracker-capable input; a replay with its own calibration also once its frame rate is known
     * (or can't be measured, see [CaptureTracking.frameRateSettled]).
     */
    private fun trackerReady(): Boolean {
        val s = session ?: return false
        if (s.poseSource != PoseSource.TRACKER || s.status != InputStatus.READY) return false
        return s.streamCalibration == null || trackers.frameRateSettled()
    }

    /**
     * Holding lock: a capture with settings [s] and, with the phone's tracker, its [plan]. Without a
     * depth model or intrinsics there is nothing to fuse with, and no capture; nor after [close], when a
     * start can still arrive from work already posted to the main thread. With the phone's tracker, the
     * intrinsics come from the plan's calibration; one the depth path can't use fails the Start.
     */
    private fun startCapture(s: ReconSettings, plan: CaptureTracking.Plan?) {
        val depth = depthModel()
        val tracked = poseSource == PoseSource.TRACKER
        val calibration = plan?.calibration
        val k = if (tracked) calibration?.let(trackers::depthIntrinsics) else intrinsics
        if (teardown.isShutdown) {
            Log.w(TAG, "Started after close; nothing will be fused")
        } else if (tracked && calibration != null && k == null) {
            trackingCantStart("the depth path can't use the calibration's ${calibration.distortionModel} distortion")
        } else if (depth == null || k == null) {
            val missing = when {
                depth == null -> "a depth model"
                tracked && calibration == null -> "a calibration for the tracker"
                tracked -> "intrinsics the depth path can use"
                else -> "camera intrinsics"
            }
            Log.w(TAG, "Started without $missing; nothing will be fused")
        } else {
            val c = Capture(
                depth, k, s,
                FusionSettings(s.voxelSizeM, ReconSettings.MIN_DEPTH_M, s.maxDepthM, memoryBudgetBytes),
                // A tracked capture's intrinsics are the calibration's, at its size; the glasses send their
                // Config only once they capture.
                InputAtStart(source, worldUp, calibration?.width ?: config?.width ?: 0, calibration?.height ?: config?.height ?: 0),
                plan, link.clockOffset.offsetNs ?: 0L,
            )
            capture = c
            if (plan != null) {
                // The view draws the camera with them; the glasses send no intrinsics of their own.
                intrinsics = k
                mainThread.execute { if (capture === c) controller.fusionGateChanged(FusionGate.WAITING_INIT) }
            }
            Log.i(TAG, "Capture started; the model may hold up to $pointBudget points")
        }
        listener.onStats(0, 0)
    }

    /**
     * Holding lock. The model stays until New capture; the wait for the pipeline, and the saving, happen
     * off the main thread. Intake stops now, so a keyframe still being chosen on the decoder's thread
     * can't be fused after Stop and change the model that is saved. The run's log ends once the last
     * keyframes are fused, or now without a capture.
     */
    private fun finishCapture(state: SessionState) {
        val c = capture
        if (c == null) {
            finishLog()
            return
        }
        val run = logging.lastRunName
        c.tracking?.stop()
        c.pipeline.stopIntake()
        c.durationS = state.elapsedMs / 1000.0
        val autoSave = c.settings.saveEachModel
        if (autoSave) setSaveState(c, SaveState.Saving)
        thread(name = "capture-finish") {
            try {
                if (autostart) c.pipeline.drain() else c.pipeline.finishCurrent()
                // Camera-only: keyframes still held for a scale that never settled won't be fused.
                c.pipeline.dropHeld()
                Log.i(TAG, "Capture finished: ${c.pipeline.fusedCount} keyframes fused, ${c.pipeline.skippedCount} skipped")
                c.finishDepthDump()
            } catch (e: Throwable) {
                // The model is in the volume whatever went wrong here, so it is still saved or offered:
                // an error escaping this thread would end the app and lose it.
                Log.e(TAG, "Finishing the capture went wrong; the model is kept", e)
            }
            // Only this capture's log, if it had one: a newer capture's may have started meanwhile.
            run?.let { finishLog(it, c) }
            if (autoSave) saveAndReport(c) else setSaveState(c, SaveState.Unsaved)
        }
    }

    /**
     * Saves the finished model: the Save button (when the settings don't save each model) and Retry
     * (when saving failed). Call it on the main thread. Does nothing in any other state.
     */
    fun saveModel() {
        val c = synchronized(lock) {
            val c = capture ?: return
            val state = c.saveState
            if (phase != Phase.DONE || (state != SaveState.Unsaved && state !is SaveState.Failed)) return
            setSaveState(c, SaveState.Saving)
            c
        }
        thread(name = "model-save") { saveAndReport(c) }
    }

    private fun saveAndReport(c: Capture) {
        val result = c.save()
        Log.i(TAG, "Saving the model: $result")
        setSaveState(
            c,
            when (result) {
                is SaveResult.Saved -> SaveState.Saved(result.fileName)
                is SaveResult.Failed -> SaveState.Failed(result.message)
            },
        )
    }

    /**
     * Done's Send to glasses, on the main thread; does nothing unless [canSendToGlasses]. The send line
     * shows 0% at once, while the model is thinned and encoded off the main thread (up to a dozen passes
     * over the volume); then it goes out under a new transfer ID, replacing any model the glasses show.
     */
    fun sendModelToGlasses() {
        if (!canSendToGlasses) return
        val c = capture ?: return
        val generation = sendGeneration.incrementAndGet()
        // The tap, for the send's transfer time; and the settings this send is made with, logging included: read once.
        val tapNs = nanoClock()
        val used = settings()
        val maxPoints = used.pointsToGlasses
        showSendState(SendState.Sending(0, null))
        preparing = true
        thread(name = "model-prepare") {
            val prepared = runCatching { c.modelForGlasses(maxPoints) }
            if (generation == sendGeneration.get()) mainThread.execute { startSend(generation, prepared, used, tapNs) }
        }
    }

    /** Done's Close on glasses, on the main thread: the glasses drop the model. */
    fun closeOnGlasses() = closeViewer()

    /**
     * Main thread: sends the [prepared] model made with [used] after the tap at [tapNs], unless its send has
     * been cancelled since ([generation]).
     */
    private fun startSend(generation: Int, prepared: Result<GlassesModel>, used: ReconSettings, tapNs: Long) {
        if (generation != sendGeneration.get()) return
        preparing = false
        val m = prepared.getOrElse { e ->
            Log.e(TAG, "Couldn't prepare the model for the glasses", e)
            showSendState(SendState.Failed(if (e is OutOfMemoryError) ModelSaver.OUT_OF_MEMORY else e.message ?: e.javaClass.simpleName))
            return
        }
        val downlink = link.downlink
        if (downlink == null || !glassesConnected) {
            showSendState(SendState.Failed(GLASSES_DISCONNECTED))
            return
        }
        val transferId = GlassesSession.newRunId(wallClock())
        Log.i(TAG, "Sending ${m.model.pointCount} points (${m.model.payload.size} bytes) of ${m.sourceName} to the glasses as $transferId")
        // An earlier send's log ends here: the sender drops that transfer without a word.
        endView()
        view = if (used.logging) openView(transferId, m, used, tapNs) else null
        sender.start(transferId, m.model, m.up, m.front, m.sourceName, downlink)
    }

    /** Main thread: the log for the send [transferId] of [m], or null if the phone has nowhere to write it. */
    private fun openView(transferId: String, m: GlassesModel, used: ReconSettings, tapNs: Long): ViewRecorder? {
        val dir = logging.viewDir(transferId) ?: run {
            Log.w(TAG, "The phone's storage isn't available: send $transferId isn't logged")
            return null
        }
        val logger = ViewLogger(dir, nanoClock)
        synchronized(viewLoggers) {
            viewLoggers.removeAll { it.done }
            viewLoggers += logger
        }
        val settingsJson = CaptureLogging.settingsJson(used).put("pointsToGlasses", used.pointsToGlasses)
        return ViewRecorder(logger, transferId, m.sourceName, m.sourcePoints, m.model.pointCount, m.model.payload.size, settingsJson, tapNs, nanoClock)
    }

    /** Ends the log of the send under way, if it is logged and hasn't ended. */
    private fun endView() {
        val v = view ?: return
        view = null
        v.finish()
    }

    /** Ends the log of the send under way and waits for every send log to be written. Off the main thread. */
    private fun closeViews() {
        endView()
        val all = synchronized(viewLoggers) { viewLoggers.toList().also { viewLoggers.clear() } }
        all.forEach(ViewLogger::close)
    }

    /** What the sender reports goes to the send's log, if it has one; the log drops out once it has ended. */
    private inline fun toView(report: (ViewRecorder) -> Unit) {
        val v = view ?: return
        report(v)
        if (v.finished && view === v) view = null
    }

    /**
     * Main thread (or holding lock, from [onPhaseChanged] on it): cancels a send being prepared, and closes
     * the viewer on the glasses if a model was sent.
     */
    private fun closeViewer() {
        sendGeneration.incrementAndGet()
        preparing = false
        sender.close(link.downlink)
        showSendState(SendState.Idle)
    }

    /** Main thread. */
    private fun showSendState(state: SendState) {
        if (state == sendState) return
        sendState = state
        listener.onSendState(state)
    }

    /** The sender's states go to the listener (not while a new send is being prepared); its events and stats to the log. */
    private inner class SenderEvents : ModelSender.Listener {
        override fun onState(s: SendState) {
            toView { it.onState(s) }
            if (!preparing) showSendState(s)
        }

        override fun onEvent(name: String, detail: String) {
            Log.i(TAG, "Model send: $name $detail".trimEnd())
            toView { it.onEvent(name, detail) }
        }

        override fun onViewerStats(s: StreamMessage.ViewerStats) {
            Log.d(TAG, "Glasses viewer: ${s.renderFps} fps, ${s.pointsDrawn} points drawn")
            toView { it.onViewerStats(s) }
        }
    }

    /** A model ready for the glasses: encoded, with its up and front directions, and the name it was saved under. */
    private class GlassesModel(val model: EncodedModel, val up: Vec3, val front: Vec3, val sourceName: String, val sourcePoints: Int)

    /** Tells the listener, unless [c] has been discarded since, so a late result can't overwrite the new capture's state. */
    private fun setSaveState(c: Capture, state: SaveState) {
        synchronized(lock) {
            if (capture !== c) return
            c.saveState = state
            listener.onSaveState(state)
        }
    }

    /** Holding lock. */
    private fun discardCapture() {
        val old = capture ?: return
        capture = null
        old.tracking?.stop()
        points = null
        pointCloud.clear()
        teardown.execute { old.close() }
        listener.onSaveState(SaveState.None)
    }

    /** Holding lock: while capturing, the camera in the view moves to [p] and the path follows it. */
    private fun showPose(p: Pose) {
        if (phase != Phase.CAPTURING) return
        currentPose = p
        addToPath(p.position)
        publishScene()
    }

    /** Adds [position] if it is at least [PATH_STEP_M] from the last path point. Holding lock. */
    private fun addToPath(position: Vec3) {
        val last = lastPathPoint
        if (last != null && (position - last).norm() < PATH_STEP_M - FLOAT_SLACK_M) return
        lastPathPoint = position
        if (pathFloats + 3 > pathPoints.size) pathPoints = pathPoints.copyOf(pathPoints.size * 2)
        pathPoints[pathFloats++] = position.x.toFloat()
        pathPoints[pathFloats++] = position.y.toFloat()
        pathPoints[pathFloats++] = position.z.toFloat()
        path = pathPoints.copyOf(pathFloats)
    }

    /** Holding lock. In READY there are no points, no path and no current pose, so only the grid shows. */
    private fun publishScene() {
        listener.onScene(
            SceneSnapshot(
                points = points,
                path = path,
                currentPose = currentPose,
                intrinsics = intrinsics,
                imageWidth = config?.width ?: 0,
                imageHeight = config?.height ?: 0,
                worldUp = worldUp,
                dimmed = phase == Phase.PAUSED,
                rotationDegrees = config?.rotationDegrees ?: 0,
            ),
        )
    }

    /** What the saved JSON says about the input: as it was at Start, whatever connects later. */
    private class InputAtStart(val source: String, val worldUp: Vec3, val imageWidth: Int, val imageHeight: Int)

    /**
     * One capture's reconstruction, from Start until New capture: its fusion volume, its pipeline and
     * the keyframe selection feeding it, and with a tracker [plan], its tracking (the clock offset at
     * Start is [clockOffsetNs]). Results from a capture that has been discarded are ignored.
     */
    private inner class Capture(
        private val depth: DepthModel,
        private val intrinsics: StreamMessage.CameraIntrinsics,
        val settings: ReconSettings,
        fusionSettings: FusionSettings,
        private val atStart: InputAtStart,
        plan: CaptureTracking.Plan?,
        clockOffsetNs: Long,
    ) : PipelineListener, CaptureTracking.Listener, Closeable {

        /** What the tracker tracks with; null with stream poses. */
        val trackingMode: TrackingMode? = plan?.mode

        /** Camera-only: the map the model is built in, and its depth scale. */
        val mapScale: MapScale? = if (trackingMode == TrackingMode.CAMERA) MapScale(logging::onScaleSettled, logging::onCarryover, depthScaleFactory) else null

        /** The tracker's up direction, once it has tracked. */
        @Volatile var trackerWorldUp: Vec3? = null
            private set

        /** The up direction the model is saved and sent with: the tracker's, or else the input's at Start. */
        private val modelUp: Vec3 get() = trackerWorldUp ?: atStart.worldUp

        private val selector = KeyframeSelector()
        private val trackingMonitor = TrackingMonitor()
        private var trackingLost = false // decoder thread only
        private val fusion = fusionFactory(fusionSettings)

        /** Keyframes are undistorted before they are submitted, so everything after treats the camera as a pinhole. */
        private val undistorter = Undistorter(intrinsics)
        private val pinhole = intrinsics.copy(distortion = null)

        val pipeline = try {
            ReconstructionPipeline(
                depth, fusion, pinhole, DEFAULT_FRAMING,
                queueAll = autostart, listener = this,
                // Camera-only poses take their scale from the depth, so aligning the depth to them would be circular.
                alignment = if (mapScale == null) alignmentFactory(pinhole) else null,
                hold = mapScale?.let { DepthScaleHold(it, onSample = logging::onScaleSample) },
            )
        } catch (e: RuntimeException) {
            fusion.close()
            throw e
        }

        private val startedAt = wallClock().truncatedTo(ChronoUnit.SECONDS)

        // What the saved files need. The folder and the name are looked up when first needed: the name
        // avoids the models already saved by then, and the depth dumps and the model share it.
        private val folder: File? by lazy { modelsDir() }
        private val baseName: String by lazy { ModelFiles.baseName(startedAt, folder?.let(ModelFiles::existingIn).orEmpty()) }
        private val depthDumper: DepthDumper? by lazy { if (saveDepth) folder?.let { DepthDumper(it, baseName) } else null }

        /** Every fused keyframe, in order. Guarded by lock. */
        private val keyframes = ArrayList<KeyframeRecord>()

        /** Capture time, set at Stop. */
        @Volatile var durationS = 0.0

        /** Guarded by lock. */
        var saveState: SaveState = SaveState.None

        // Worker thread only.
        private var consecutiveFailures = 0
        private var pointBudgetReached = false

        /**
         * With the phone's tracker, this capture's tracking, whose tracker starts opening now; null with
         * stream poses. Last, since it calls this capture back.
         */
        val tracking: CaptureTracking.Run? = plan?.let { trackers.start(it, clockOffsetNs, this, mapScale) }

        /** Where frames' poses are looked up: the tracking's own, or the connection's poses from the stream. */
        private val poseLookup: PoseBuffer get() = tracking?.poses ?: poses

        init {
            if (saveDepth) pipeline.depthTap = ::dumpDepth
            pipeline.onStage = logging::onKeyframeStage
            // Motion is measured from the last keyframe actually fused. With autostart every candidate
            // will be, so consider() counts it as accepted straight away; otherwise a waiting
            // candidate may still be replaced, so it counts once the worker takes it.
            if (!autostart) pipeline.onAccepted = { selector.accepted(it.pose) }
        }

        /**
         * Decoder thread. With stream poses the frame is considered at once; with the tracker, once it
         * has posed the frame, if it [tracked] it (see [CaptureTracking.Run.consider]).
         */
        fun consider(frame: DecodedFrame, tracked: Boolean) {
            val t = tracking
            if (t == null) considerPosed(frame) else t.consider(frame, tracked, ::considerPosed)
        }

        override fun onGate(gate: FusionGate, forGood: Boolean) {
            logging.onFusionGate(gate)
            if (forGood) logging.event(CaptureLogging.FUSION_STOPPED)
            mainThread.execute { if (capture === this) controller.fusionGateChanged(gate, forGood) }
        }

        override fun onFirstTracked(worldUp: Vec3) {
            synchronized(lock) {
                if (capture !== this) return
                trackerWorldUp = worldUp
                this@CaptureCoordinator.worldUp = worldUp
                publishScene()
            }
        }

        override fun onScaleMeasuring(measuring: Boolean) {
            logging.event(CaptureLogging.SCALE_MEASURING, measuring.toString())
            mainThread.execute { if (capture === this) controller.scaleMeasuringChanged(measuring) }
        }

        override fun onMapMerged(merge: MapMerge) {
            Log.i(TAG, "ORB-SLAM3 merged map ${merge.fromMapId} into map ${merge.intoMapId}")
            logging.onMapMerged(merge)
        }

        override fun onFusionResumed(mapId: Int) {
            Log.i(TAG, "ORB-SLAM3 merged the new map into the model's map, which goes on as map $mapId: fusion resumes")
            logging.onFusionResumed(mapId)
        }

        override fun onPoseFused(pose: Pose) {
            synchronized(lock) { if (capture === this) showPose(pose) }
        }

        override fun onOpenFailed(reason: String) {
            logging.event(CaptureLogging.TRACKER_FAILED, reason)
            stopAutostart()
            mainThread.execute { if (capture === this) controller.trackerFailed(reason) }
        }

        /** Decoder thread: tracking, then a cheap keyframe decision, then a copy of the frame for the worker. */
        private fun considerPosed(frame: DecodedFrame) {
            val lookup = poseLookup.poseAt(frame.presentationTimeUs)
            // A frame with no pose near it says nothing about tracking either way.
            if (lookup != PoseLookup.Missing) {
                val lost = trackingMonitor.update(lookup is PoseLookup.TrackingLost, clock())
                if (lost != trackingLost) {
                    trackingLost = lost
                    mainThread.execute { controller.trackingChanged(lost) }
                }
            }
            // Camera-only: the frame as the tracker kept it, from before the scale settled too.
            val track = if (mapScale != null) tracking?.trackAt(frame.presentationTimeUs) ?: return else null
            val pose = track?.pose ?: (lookup as? PoseLookup.Found)?.pose ?: return
            val image = frame.image
            if (!selector.consider(pose, Sharpness.of(image.y, image.width, image.height))) return
            val keyframeImage = if (undistorter.active) undistorter.apply(image) else image.copy()
            val keyframe = Keyframe(keyframeImage, frame.presentationTimeUs, pose, track)
            if (autostart) selector.accepted(keyframe.pose)
            logging.stage(keyframe.timestampUs, Stage.KEYFRAME)
            pipeline.submit(keyframe)
        }

        override fun onKeyframeFused(r: FusedKeyframe) {
            if (consecutiveFailures >= FAILURES_TO_REPORT) {
                mainThread.execute { if (capture === this) controller.keyframesFailing(false) }
            }
            consecutiveFailures = 0
            synchronized(lock) {
                if (capture !== this) return
                keyframes += KeyframeRecord(
                    r.keyframe.timestampUs, r.keyframe.pose.position, r.keyframe.pose.rotation,
                    r.scaleApplied, r.perKeyframeScale, r.timings,
                )
                val before = pointCloud.pointCount
                pointCloud.apply(r.changedBlocks)
                logging.onModelUpdate(r.keyframe.timestampUs, pointCloud.pointCount - before, pointCloud.pointCount)
            }
            // The copy for the view takes long on a large model, and pointCloud guards itself, so it is
            // made without holding lock; it is shown unless the capture was discarded meanwhile.
            val snapshot = pointCloud.snapshot()
            synchronized(lock) {
                if (capture !== this) return
                points = snapshot
                publishScene()
            }
            logging.stage(r.keyframe.timestampUs, Stage.SHOWN)
            listener.onStats(pipeline.fusedCount, snapshot.count)
            if (snapshot.count >= pointBudget && !pointBudgetReached) {
                pointBudgetReached = true
                Log.w(TAG, "The model has ${snapshot.count} points, as many as the Java heap safely holds; it stops growing")
                pipeline.stopGrowing()
                onBudgetReached()
            }
        }

        override fun onBudgetReached() {
            mainThread.execute { if (capture === this) controller.modelFull() }
        }

        override fun onError(e: Throwable) {
            Log.w(TAG, "A keyframe failed", e)
            logging.event(CaptureLogging.KEYFRAME_FAILED, e.message ?: e.javaClass.simpleName)
            if (++consecutiveFailures == FAILURES_TO_REPORT) {
                mainThread.execute { if (capture === this) controller.keyframesFailing(true) }
            }
        }

        /** Worker thread. A depth that can't be saved is logged; the keyframe is still fused. */
        private fun dumpDepth(k: Keyframe, input: DepthInput, metricDepth: FloatArray, scaleApplied: Double) {
            try {
                depthDumper?.dump(k.timestampUs, metricDepth, input.framing, input.intrinsics, scaleApplied)
            } catch (e: IOException) {
                Log.w(TAG, "Couldn't save the depth of the keyframe at ${k.timestampUs} us", e)
            }
        }

        /** Once the pipeline is idle. */
        fun finishDepthDump() {
            try {
                depthDumper?.finish()
            } catch (e: IOException) {
                Log.w(TAG, "Couldn't save the depth index", e)
            }
        }

        /**
         * Once the pipeline is idle: writes the model, read out of the volume a block at a time, and its
         * record to the models folder. Never throws: running out of memory is a failure Retry may get past.
         */
        fun save(): SaveResult {
            return try {
                val dir = folder ?: return SaveResult.Failed("The phone's storage isn't available")
                saverFactory(dir).save(baseName, fusion.blocksOneAtATime(), record())
            } catch (e: OutOfMemoryError) {
                Log.e(TAG, "Out of memory while saving the model", e)
                SaveResult.Failed(ModelSaver.OUT_OF_MEMORY)
            } catch (e: Exception) {
                Log.e(TAG, "Couldn't save the model", e)
                SaveResult.Failed(e.message ?: e.javaClass.simpleName)
            }
        }

        /**
         * Once the model is final: the model thinned to at most [maxPoints] points and encoded for the
         * glasses, read out of the volume a block at a time on each of the thinner's passes, with the up
         * direction it is saved with and the front the first keyframe's camera looked along. Throws if the
         * model is empty, or the volume has been closed (a New capture meanwhile).
         */
        fun modelForGlasses(maxPoints: Int): GlassesModel {
            val thinned = VoxelThinner.thin({ fusion.blocksOneAtATime() }, maxPoints)
            check(thinned.count > 0) { "the model has no points" }
            Log.i(TAG, "Thinned the model to ${thinned.count} points for the glasses (voxel ${thinned.voxelM} m)")
            val encoded = PointCloudCodec.encode(thinned.positions, thinned.colors, thinned.count)
            return synchronized(lock) {
                val up = modelUp
                val front = ModelOrientation.front(up, keyframes.firstOrNull()?.cameraForward())
                GlassesModel(encoded, up, front, (saveState as? SaveState.Saved)?.fileName ?: UNSAVED_MODEL, thinned.sourcePoints)
            }
        }

        /** The saver fills in the number of points it writes. */
        private fun record(): SessionRecord = synchronized(lock) {
            SessionRecord(
                appVersion = appVersion,
                source = atStart.source,
                startedAt = startedAt.format(DateTimeFormatter.ISO_LOCAL_DATE_TIME),
                durationS = durationS,
                settings = settings,
                processor = depth.processor,
                framing = DEFAULT_FRAMING,
                intrinsics = intrinsics,
                imageWidth = atStart.imageWidth,
                imageHeight = atStart.imageHeight,
                worldUp = modelUp,
                keyframes = keyframes.toList(),
                skippedCandidates = pipeline.skippedCount,
                points = 0,
            )
        }

        override fun close() {
            pipeline.close()
            fusion.close()
        }
    }

    private companion object {
        const val TAG = "CaptureCoordinator"

        /** The model's source when the input didn't say. */
        const val UNKNOWN_SOURCE = "unknown"

        /** The source name sent with a model that isn't saved. */
        const val UNSAVED_MODEL = "unsaved model"

        const val GLASSES_DISCONNECTED = SendState.Failed.GLASSES_DISCONNECTED

        const val PATH_STEP_M = 0.02

        /** Poses arrive as floats, so a step of exactly 2 cm can come out a few nanometres short. */
        const val FLOAT_SLACK_M = 1e-6

        const val INITIAL_PATH_FLOATS = 3 * 1024

        /** How often [close] says it is still waiting. */
        const val CLOSE_WARNING_S = 30L

        /** How many keyframes in a row must fail before the screen says so. */
        const val FAILURES_TO_REPORT = 3

        fun I420Frame.copy() = I420Frame(width, height, y.copyOf(), u.copyOf(), v.copyOf())
    }
}
