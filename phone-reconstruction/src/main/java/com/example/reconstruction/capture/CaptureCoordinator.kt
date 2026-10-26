package com.example.reconstruction.capture

import android.util.Log
import com.example.reconstruction.align.Undistorter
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
import com.example.reconstruction.input.InputInfo
import com.example.reconstruction.input.InputListener
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.input.StreamSession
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
import com.example.reconstruction.session.Phase
import com.example.reconstruction.session.SessionController
import com.example.reconstruction.session.SessionState
import com.example.reconstruction.session.TrackingMonitor
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.reconstruction.viewer.PointSnapshot
import com.example.reconstruction.viewer.SceneSnapshot
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking
import java.io.Closeable
import java.io.File
import java.io.IOException
import java.time.LocalDateTime
import java.time.format.DateTimeFormatter
import java.time.temporal.ChronoUnit
import java.util.concurrent.Executor
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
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
    }

    /** Every pose from the current connection, for looking up the pose at a frame's time. */
    val poses = PoseBuffer()

    /** The current capture's points; empty in READY. */
    val pointCloud = PointCloudModel()

    /** The current capture's pipeline; null in READY, or if the capture started without a depth model. */
    val pipeline: ReconstructionPipeline? get() = capture?.pipeline

    @Volatile private var session: StreamSession? = null
    @Volatile private var capture: Capture? = null
    @Volatile private var processingFrames = false
    @Volatile private var awaitingAutostart = autostart

    /** Closes discarded captures, one after another, off the main thread. */
    private val teardown = Executors.newSingleThreadExecutor { Thread(it, "capture-teardown") }

    // Guarded by lock, which is held while the scene is sent so scenes arrive in order.
    private val lock = Any()
    private var phase = Phase.READY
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
    ): StreamSession = StreamSession(this, decoderFactory, clock).also { session = it }

    /** Passes the input's status to [controller] and the listener; call it regularly so "no poses" can time out. */
    fun tick() {
        val current = session
        val status = current?.status ?: InputStatus.DISCONNECTED
        controller.inputChanged(status)
        listener.onInputStatus(status, current?.noPosesForMs ?: 0L)
    }

    /**
     * Call with every state the controller reports. Start makes a new capture; Stop lets it finish
     * the keyframe in progress (with [autostart], every waiting keyframe) and keeps its model; going
     * back to READY (New capture) discards the model and clears the path.
     */
    fun onPhaseChanged(state: SessionState) {
        synchronized(lock) {
            if (state.phase != phase) {
                val previous = phase
                phase = state.phase
                when (phase) {
                    Phase.READY -> {
                        discardCapture()
                        pathFloats = 0
                        path = FloatArray(0)
                        lastPathPoint = null
                        currentPose = null
                    }
                    Phase.CAPTURING -> if (previous == Phase.READY) startCapture()
                    Phase.DONE -> finishCapture(state)
                    Phase.PAUSED -> Unit
                }
                publishScene()
            }
            processingFrames = state.processingFrames
            awaitingAutostart = autostart && phase == Phase.READY
        }
    }

    /**
     * Stops and closes the current capture, then blocks until every capture's worker has stopped, with
     * no deadline: once it returns, nothing uses the depth model. Don't call it on the main thread.
     */
    override fun close() {
        if (teardown.isShutdown) return
        synchronized(lock) { discardCapture() }
        teardown.shutdown()
        try {
            while (!teardown.awaitTermination(CLOSE_WARNING_S, TimeUnit.SECONDS)) {
                Log.w(TAG, "Still waiting for a capture's keyframe in progress")
            }
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    /** A new connection starts with no poses; the path and the model carry on. */
    override fun onConnected() = poses.clear()

    override fun onDisconnected() = Unit

    override fun onInfo(info: InputInfo) {
        synchronized(lock) {
            config = info.config
            // A new connection's first Config comes before its intrinsics and SessionInfo: keep the old
            // ones until then.
            info.intrinsics?.let { intrinsics = it }
            info.session?.let {
                worldUp = Vec3(it.upX.toDouble(), it.upY.toDouble(), it.upZ.toDouble()).normalized()
                source = it.description
            }
            publishScene()
        }
    }

    override fun onPose(pose: StreamMessage.CameraPose) {
        poses.add(pose)
        if (pose.tracking != Tracking.GOOD) return
        synchronized(lock) {
            if (phase != Phase.CAPTURING) return
            val p = Pose.from(pose)
            currentPose = p
            addToPath(p.position)
            publishScene()
        }
    }

    /** On the decoder's thread, which also runs the codec: anything slow is left to the pipeline. */
    override fun onFrame(frame: DecodedFrame) {
        listener.onInsetFrame(frame.image)
        val current = capture
        if (processingFrames && current != null) {
            current.consider(frame)
        } else if (awaitingAutostart && depthModel() != null && intrinsics != null &&
            poses.poseAt(frame.presentationTimeUs) is PoseLookup.Found
        ) {
            mainThread.execute { controller.firstPosedFrame() }
        }
    }

    /**
     * Holding lock. Without a depth model or intrinsics there is nothing to fuse with, and no capture;
     * nor after [close], when a start can still arrive from work already posted to the main thread.
     */
    private fun startCapture() {
        val depth = depthModel()
        val k = intrinsics
        if (teardown.isShutdown) {
            Log.w(TAG, "Started after close; nothing will be fused")
        } else if (depth == null || k == null) {
            Log.w(TAG, "Started without ${if (depth == null) "a depth model" else "camera intrinsics"}; nothing will be fused")
        } else {
            val s = settings()
            capture = Capture(
                depth, k, s,
                FusionSettings(s.voxelSizeM, ReconSettings.MIN_DEPTH_M, s.maxDepthM, memoryBudgetBytes),
                InputAtStart(source, worldUp, config?.width ?: 0, config?.height ?: 0),
            )
            Log.i(TAG, "Capture started; the model may hold up to $pointBudget points")
        }
        listener.onStats(0, 0)
    }

    /**
     * Holding lock. The model stays until New capture; the wait for the pipeline, and the saving, happen
     * off the main thread. Intake stops now, so a keyframe still being chosen on the decoder's thread
     * can't be fused after Stop and change the model that is saved.
     */
    private fun finishCapture(state: SessionState) {
        val c = capture ?: return
        c.pipeline.stopIntake()
        c.durationS = state.elapsedMs / 1000.0
        val autoSave = c.settings.saveEachModel
        if (autoSave) setSaveState(c, SaveState.Saving)
        thread(name = "capture-finish") {
            try {
                if (autostart) c.pipeline.drain() else c.pipeline.finishCurrent()
                Log.i(TAG, "Capture finished: ${c.pipeline.fusedCount} keyframes fused, ${c.pipeline.skippedCount} skipped")
                c.finishDepthDump()
            } catch (e: Throwable) {
                // The model is in the volume whatever went wrong here, so it is still saved or offered:
                // an error escaping this thread would end the app and lose it.
                Log.e(TAG, "Finishing the capture went wrong; the model is kept", e)
            }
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
        points = null
        pointCloud.clear()
        teardown.execute { old.close() }
        listener.onSaveState(SaveState.None)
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
     * the keyframe selection feeding it. Results from a capture that has been discarded are ignored.
     */
    private inner class Capture(
        private val depth: DepthModel,
        private val intrinsics: StreamMessage.CameraIntrinsics,
        val settings: ReconSettings,
        fusionSettings: FusionSettings,
        private val atStart: InputAtStart,
    ) : PipelineListener, Closeable {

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
                queueAll = autostart, listener = this, alignment = alignmentFactory(pinhole),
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

        init {
            if (saveDepth) pipeline.depthTap = ::dumpDepth
            // Motion is measured from the last keyframe actually fused. With autostart every candidate
            // will be, so consider() counts it as accepted straight away; otherwise a waiting
            // candidate may still be replaced, so it counts once the worker takes it.
            if (!autostart) pipeline.onAccepted = { selector.accepted(it.pose) }
        }

        /** Decoder thread: tracking, then a cheap keyframe decision, then a copy of the frame for the worker. */
        fun consider(frame: DecodedFrame) {
            val lookup = poses.poseAt(frame.presentationTimeUs)
            // A frame with no pose near it says nothing about tracking either way.
            if (lookup != PoseLookup.Missing) {
                val lost = trackingMonitor.update(lookup is PoseLookup.TrackingLost, clock())
                if (lost != trackingLost) {
                    trackingLost = lost
                    mainThread.execute { controller.trackingChanged(lost) }
                }
            }
            if (lookup !is PoseLookup.Found) return
            val image = frame.image
            if (!selector.consider(lookup.pose, Sharpness.of(image.y, image.width, image.height))) return
            val keyframeImage = if (undistorter.active) undistorter.apply(image) else image.copy()
            val keyframe = Keyframe(keyframeImage, frame.presentationTimeUs, lookup.pose)
            if (autostart) selector.accepted(keyframe.pose)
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
                pointCloud.apply(r.changedBlocks)
            }
            // The copy for the view takes long on a large model, and pointCloud guards itself, so it is
            // made without holding lock; it is shown unless the capture was discarded meanwhile.
            val snapshot = pointCloud.snapshot()
            synchronized(lock) {
                if (capture !== this) return
                points = snapshot
                publishScene()
            }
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
                worldUp = atStart.worldUp,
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
