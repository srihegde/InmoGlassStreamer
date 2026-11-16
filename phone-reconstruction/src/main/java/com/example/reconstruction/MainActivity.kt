package com.example.reconstruction

import android.Manifest
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothManager
import android.content.Intent
import android.content.pm.PackageManager
import android.content.res.ColorStateList
import android.graphics.Color
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.util.Log
import android.view.View
import android.widget.Button
import android.widget.ImageButton
import android.widget.TextView
import androidx.activity.SystemBarStyle
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.isVisible
import com.example.reconstruction.align.OrbFeatureMatcher
import com.example.reconstruction.align.ScaleAligner
import com.example.reconstruction.calibration.Calibration
import com.example.reconstruction.calibration.CalibrationCheck
import com.example.reconstruction.calibration.CalibrationStore
import com.example.reconstruction.capture.CaptureCoordinator
import com.example.reconstruction.depth.DepthEstimator
import com.example.reconstruction.depth.DepthModel
import com.example.reconstruction.depth.DepthModelUnavailable
import com.example.reconstruction.depth.ProcessorChoiceStore
import com.example.reconstruction.input.BluetoothStreamInput
import com.example.reconstruction.input.InputKind
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.input.StreamInput
import com.example.reconstruction.input.TcpStreamInput
import com.example.reconstruction.logging.CaptureLogging
import com.example.reconstruction.logging.UtilizationSampler
import com.example.reconstruction.pipeline.ReconstructionPipeline
import com.example.reconstruction.session.Banner
import com.example.reconstruction.session.CaptureBanner
import com.example.reconstruction.session.Phase
import com.example.reconstruction.session.SessionController
import com.example.reconstruction.session.SessionState
import com.example.reconstruction.session.StatusText
import com.example.reconstruction.export.ModelSaver
import com.example.reconstruction.glassesview.SendState
import com.example.reconstruction.settings.Processor
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.settings.SettingsSheet
import com.example.reconstruction.settings.SettingsStore
import com.example.reconstruction.settings.SharedPreferencesStore
import com.example.reconstruction.tracking.NativeSlam
import com.example.reconstruction.tracking.OrbVocabulary
import com.example.reconstruction.tracking.SlamSettingsWriter
import com.example.reconstruction.tracking.Tracker
import com.example.reconstruction.tracking.TrackingMode
import com.example.reconstruction.video.FrameDecoder
import com.example.reconstruction.viewer.ModelView
import com.example.reconstruction.viewer.SceneSnapshot
import com.example.streamcore.I420Frame
import org.opencv.android.OpenCVLoader
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.text.NumberFormat
import java.time.OffsetDateTime
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.concurrent.thread

/**
 * Layout C: the 3D view with the camera inset, the status chip, the input banner, the stats line and
 * the capture buttons. The input runs only while the screen is visible; leaving the screen pauses a
 * capture. The depth model opens in the background when the screen is created, and again when the
 * settings change the processor it runs on; Start waits for it. The gear opens the settings, while
 * no capture is running.
 *
 * The input is the one Settings chooses: the Mac's replay over USB (run tools/replay/replay.py on the
 * Mac with the phone connected) or the glasses over Bluetooth, which needs the Nearby devices
 * permission, asked for when that input starts. Start, Pause, Resume and Stop also drive the glasses'
 * capture (see [CaptureCoordinator]); with the glasses, Start needs their calibration at the chosen
 * resolution among the phone's calibrations (`calibration` in the app's external files). An input with
 * motion data and no poses of its own (the glasses, or an EuRoC or OpenLORIS replay) is tracked on the
 * phone by ORB-SLAM3, with the camera only or with the motion sensors too, as Settings' Tracking says.
 * During the capture the banner asks the user to walk a few steps slowly until tracking starts, then,
 * with the camera only, to keep moving while the depth model measures the map's scale, or says tracking
 * is lost: to look back at what was scanned, or, once the tracker has gone on in a new map, to go back to
 * a place already scanned, where ORB-SLAM3 merges the new map into the model's and fusion resumes. The launch
 * extra `--ez autostart true` starts capturing at the first frame with a pose and stops when the
 * input closes, fusing every keyframe candidate in order (for repeatable evaluation runs);
 * `--ez align_scale false` turns scale alignment off, to measure how much it helps, and
 * `--ez save_depth true` saves every keyframe's depth next to the model, for the evaluation tools.
 * Debug builds also take `--ei memory_budget_mb`, `--ez fail_save` and `--ez fail_depth`, which
 * exercise the error states (see [LaunchOptions]). The extras are read when the screen is created;
 * launching the running app again with different ones starts the screen afresh if no capture is open.
 *
 * Stop saves the model in the app's external files folder (`models`), unless the settings say not to:
 * then Done offers Save. If saving fails, Done says why and offers Retry. Once the model is final, Done's
 * Send to glasses sends it to the connected glasses, thinned to Settings' Points sent to glasses; the line
 * under the buttons follows the transfer and then what the glasses report, and Close on glasses (or New
 * capture) closes the model there.
 *
 * With Logging on, each capture also saves its run log in the app's external files (`runs/<runId>`), and
 * Record only, offered next to Start whenever an input is connected, makes a capture that only streams
 * and logs, for calibration recordings and link experiments: Done then names the log.
 */
class MainActivity : AppCompatActivity(), CaptureCoordinator.Listener, SettingsSheet.Listener {

    private val clock: () -> Long = SystemClock::elapsedRealtime
    private val mainHandler = Handler(Looper.getMainLooper())

    private lateinit var controller: SessionController
    private lateinit var coordinator: CaptureCoordinator
    private lateinit var logging: CaptureLogging
    /** The running input, while the screen is visible and the chosen input can run. Main thread only. */
    private var input: StreamInput? = null
    private var started = false

    /** The Bluetooth permission was refused; it is asked for again only when Glasses is chosen anew. Main thread only. */
    private var bluetoothRefused = false
    private lateinit var settings: ReconSettings
    private lateinit var options: LaunchOptions
    private lateinit var choiceStore: ProcessorChoiceStore

    // The depth model, once open. Guarded by depthLock, with depthModel also read by the capture's threads.
    private val depthLock = Any()
    @Volatile private var depthModel: DepthModel? = null
    private var destroyed = false

    /** Which request to open the depth model is the newest, so an older one that finishes late is dropped. Guarded by depthLock. */
    private var depthRequest = 0

    /** True from a request to open the depth model until the newest request has finished: Start waits. Main thread writes. */
    @Volatile private var depthOpening = false

    /** The processor the depth model failed to open on, if it did. Main thread only. */
    private var depthUnavailable: Processor? = null

    private lateinit var modelView: ModelView
    private lateinit var statusChip: View
    private lateinit var statusDot: View
    private lateinit var statusText: TextView
    private lateinit var settingsButton: ImageButton
    private lateinit var emptyState: TextView
    private lateinit var savedLine: TextView
    private lateinit var hint: TextView
    private lateinit var inputBanner: TextView
    private lateinit var statsLine: TextView
    private lateinit var startButton: Button
    private lateinit var recordOnlyButton: Button
    private lateinit var pauseButton: Button
    private lateinit var resumeButton: Button
    private lateinit var stopButton: Button
    private lateinit var sendButton: Button
    private lateinit var newCaptureButton: Button
    private lateinit var saveButton: Button
    private lateinit var retryButton: Button
    private lateinit var sendRow: View
    private lateinit var sendStatus: TextView
    private lateinit var closeOnGlassesButton: Button

    private var lastInputStatus: InputStatus? = null
    private var noPosesForMs = 0L
    private var keyframes = 0
    private var points = 0

    /** Main thread only. */
    private var saveState: CaptureCoordinator.SaveState = CaptureCoordinator.SaveState.None

    /** Main thread only. */
    private var sendState: SendState = SendState.Idle

    private val calibrations: CalibrationStore? by lazy {
        getExternalFilesDir(CalibrationStore.DIR_NAME)?.let(::CalibrationStore)
    }

    /** Asked at every status check; reads the store at most once a second for the same glasses and resolution. */
    private val calibrationCheck = CalibrationCheck(
        find = { id, w, h -> calibrations?.find(id, w, h) },
        // A replay is tracked at its own Config's size once that has come (see CaptureTracking.plan).
        resolution = { stream -> if (settings.input == InputKind.MAC && stream != null) stream else settings.stream.width to settings.stream.height },
        clock = clock,
    )

    private val bluetoothPermission = registerForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
        bluetoothRefused = !granted
        if (granted) {
            if (started) startInput()
        } else {
            Log.w(TAG, "Bluetooth permission refused; the glasses can't connect")
        }
        showBanner()
    }

    // The Bluetooth input keeps retrying, so it starts listening as soon as Bluetooth comes on.
    private val enableBluetooth = registerForActivityResult(ActivityResultContracts.StartActivityForResult()) {}

    private val ticker = object : Runnable {
        override fun run() {
            controller.tick()
            coordinator.tick()
            mainHandler.postDelayed(this, TICK_MS)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        // Light status and navigation bar icons over the dark 3D view.
        enableEdgeToEdge(SystemBarStyle.dark(Color.TRANSPARENT), SystemBarStyle.dark(Color.TRANSPARENT))
        setContentView(R.layout.activity_main)
        findViews()

        val overlay = findViewById<View>(R.id.overlay)
        ViewCompat.setOnApplyWindowInsetsListener(overlay) { view, insets ->
            val bars = insets.getInsets(WindowInsetsCompat.Type.systemBars() or WindowInsetsCompat.Type.displayCutout())
            view.setPadding(bars.left, bars.top, bars.right, bars.bottom)
            insets
        }

        options = LaunchOptions.from(intent)
        val autostart = options.autostart
        // OpenCV matches features for scale alignment and undistorts keyframes.
        val openCv = OpenCVLoader.initLocal()
        if (!openCv) Log.e(TAG, "OpenCV didn't load; scale alignment is off")
        val alignScale = options.alignScale && openCv
        Log.i(TAG, "Scale alignment is ${if (alignScale) "on" else "off"}")
        val prefs = SharedPreferencesStore(getSharedPreferences(SettingsStore.PREFS_FILE, MODE_PRIVATE))
        settings = SettingsStore(prefs).load()
        choiceStore = ProcessorChoiceStore(prefs)

        controller = SessionController(clock, autostart, logging = { settings.logging }) { state ->
            render(state)
            coordinator.onPhaseChanged(state)
        }
        val nanoClock: () -> Long = SystemClock::elapsedRealtimeNanos
        logging = CaptureLogging(
            root = { getExternalFilesDir(null) },
            nanoClock = nanoClock,
            wallClock = OffsetDateTime::now,
            appVersion = appVersion(),
            samplerFactory = { UtilizationSampler.forApp(applicationContext, nanoClock) },
        )
        coordinator = CaptureCoordinator(
            clock, controller, this,
            mainThread = { mainHandler.post(it) },
            // While the model is being swapped the old one is about to close.
            depthModel = { if (depthOpening) null else depthModel },
            settings = { settings },
            autostart = autostart,
            alignmentFactory = { k -> if (alignScale) ScaleAligner(OrbFeatureMatcher(), k) else null },
            modelsDir = { getExternalFilesDir(MODELS_DIR) },
            appVersion = appVersion(),
            saveDepth = options.saveDepth,
            memoryBudgetBytes = options.memoryBudgetBytes,
            saverFactory = saverFactory(options.failSave),
            nanoClock = nanoClock,
            calibrationAvailable = calibrationCheck::has,
            trackerFactory = ::openTracker,
            findCalibration = { id, w, h -> calibrations?.find(id, w, h) },
            logging = logging,
        )
        openDepthModel(settings.processor)

        startButton.setOnClickListener { controller.start() }
        recordOnlyButton.setOnClickListener { controller.startRecordOnly() }
        pauseButton.setOnClickListener { controller.pause() }
        resumeButton.setOnClickListener { controller.resume() }
        stopButton.setOnClickListener { controller.stop() }
        newCaptureButton.setOnClickListener { controller.newCapture() }
        saveButton.setOnClickListener { coordinator.saveModel() }
        retryButton.setOnClickListener { coordinator.saveModel() }
        sendButton.setOnClickListener { coordinator.sendModelToGlasses() }
        closeOnGlassesButton.setOnClickListener { coordinator.closeOnGlasses() }
        // render() enables the gear only while settings may change.
        settingsButton.setOnClickListener { showSettings() }

        // The controller reports changes only, so draw its starting state once.
        render(controller.state)
    }

    /**
     * The running app was launched again, which with `singleTask` reaches this screen instead of making
     * a second one that would compete for the input's port. The extras are only read in onCreate, so
     * different ones start the screen afresh, but not while a capture or its model is open.
     */
    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        if (LaunchOptions.from(intent) == options) return
        if (controller.state.phase == Phase.READY) {
            Log.i(TAG, "Launched again with different extras; starting the screen afresh")
            setIntent(intent)
            recreate()
        } else {
            Log.w(TAG, "Ignoring new launch extras while a capture is open; force-stop the app to apply them")
        }
    }

    override fun onStart() {
        super.onStart()
        started = true
        startInput()
        mainHandler.post(ticker)
    }

    override fun onResume() {
        super.onResume()
        modelView.onResume()
    }

    override fun onPause() {
        modelView.onPause()
        super.onPause()
    }

    override fun onStop() {
        mainHandler.removeCallbacks(ticker)
        controller.appBackgrounded()
        started = false
        stopInput()
        super.onStop()
    }

    override fun onDestroy() {
        val model = synchronized(depthLock) {
            destroyed = true
            depthModel.also { depthModel = null }
        }
        // Closing waits for every capture's worker to stop, which can take seconds on the CPU; the
        // depth model goes last, and under its monitor in case a worker is still running it.
        val coordinator = coordinator
        thread(name = "capture-close") {
            coordinator.close()
            model?.let(ReconstructionPipeline::closeDepthModel)
        }
        super.onDestroy()
    }

    override fun onScene(scene: SceneSnapshot) = modelView.setScene(scene)

    override fun onInsetFrame(frame: I420Frame) = modelView.setInsetFrame(frame)

    override fun onInputStatus(status: InputStatus, noPosesForMs: Long) {
        // Without an input, the last frame would be stale.
        if (status == InputStatus.DISCONNECTED && lastInputStatus != InputStatus.DISCONNECTED) {
            modelView.setInsetFrame(null)
        }
        lastInputStatus = status
        this.noPosesForMs = noPosesForMs
        showBanner()
        // Whether the glasses are connected isn't reported otherwise.
        showSendState(controller.state)
    }

    override fun onStats(keyframes: Int, points: Int) {
        mainHandler.post {
            this.keyframes = keyframes
            this.points = points
            showStats(controller.state)
        }
    }

    override fun onSaveState(state: CaptureCoordinator.SaveState) {
        mainHandler.post {
            saveState = state
            render(controller.state)
        }
    }

    override fun onSendState(state: SendState) {
        // Posted, since it can come while the controller is reporting a phase.
        mainHandler.post {
            sendState = state
            showSendState(controller.state)
        }
    }

    /**
     * Opens the depth model on [requested] in the background and swaps it in for the one that is open,
     * if any, which is then closed. Until the newest request has finished Start is disabled and, once
     * the input is fine, the banner says the model is being prepared; if the model can't open, the
     * banner says so and Start stays disabled. Call it on the main thread.
     */
    private fun openDepthModel(requested: Processor) {
        val request = synchronized(depthLock) { ++depthRequest }
        depthOpening = true
        depthUnavailable = null
        thread(name = "depth-open") {
            var failedOn: Processor? = null
            val model = try {
                openModel(requested)
            } catch (e: Exception) {
                failedOn = (e as? DepthModelUnavailable)?.processor ?: requested
                Log.e(TAG, "The depth model can't run on $failedOn", e)
                null
            }
            if (model != null) Log.i(TAG, "The depth model runs on ${model.processor}")
            // A model that isn't wanted any more (a newer request, or the screen is gone) is closed instead.
            // Either way the one to close goes last: it waits for a keyframe still using it.
            val current: Boolean
            val toClose: DepthModel?
            synchronized(depthLock) {
                current = !destroyed && request == depthRequest
                toClose = if (current) depthModel.also { depthModel = model } else model
            }
            if (current) {
                mainHandler.post {
                    // A newer request may have been made since; it will finish the job.
                    if (synchronized(depthLock) { request != depthRequest }) return@post
                    depthOpening = false
                    depthUnavailable = failedOn
                    showBanner()
                    render(controller.state)
                }
            }
            toClose?.let(ReconstructionPipeline::closeDepthModel)
        }
    }

    /**
     * ORB-SLAM3 for [calibration] at [fps] frames per second, tracking in [mode]. Its settings go to the
     * cache, and the vocabulary is copied out of the APK the first time. Slow: the coordinator calls it
     * off the main thread.
     */
    private fun openTracker(calibration: Calibration, fps: Int, mode: TrackingMode): Tracker {
        val settingsFile = File(cacheDir, SLAM_SETTINGS_FILE)
        settingsFile.writeText(SlamSettingsWriter.yaml(calibration, fps, mode))
        return NativeSlam(OrbVocabulary.install(applicationContext).path, settingsFile.path, mode)
    }

    /** [DepthEstimator.open], except that `fail_depth` makes an explicitly chosen processor fail. */
    private fun openModel(requested: Processor): DepthModel {
        if (options.failDepth && requested != Processor.AUTOMATIC) {
            throw DepthModelUnavailable(requested, IOException("Simulated depth model failure"))
        }
        return DepthEstimator.open(this, requested, choiceStore)
    }

    /** The saver for models; with [failFirst] (the `fail_save` extra) the first file it opens can't be written. */
    private fun saverFactory(failFirst: Boolean): (File) -> ModelSaver {
        if (!failFirst) return ::ModelSaver
        val failed = AtomicBoolean(false)
        return { dir ->
            ModelSaver(dir) { file ->
                if (failed.compareAndSet(false, true)) throw IOException("Simulated save failure")
                FileOutputStream(file)
            }
        }
    }

    /** Starts the input the settings choose, unless it is running. The glasses' needs the Bluetooth permission, asked for if need be. */
    private fun startInput() {
        if (input != null) return
        val newInput = when (settings.input) {
            InputKind.MAC -> TcpStreamInput(coordinator) { coordinator.newSession(::FrameDecoder) }
            InputKind.GLASSES -> bluetoothInput() ?: return
        }
        input = newInput
        newInput.start()
    }

    private fun stopInput() {
        input?.stop()
        input = null
    }

    /** The Bluetooth input, or null until the permission is granted or if the phone has no Bluetooth. Asks to turn Bluetooth on if it's off. */
    private fun bluetoothInput(): StreamInput? {
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED) {
            if (!bluetoothRefused) bluetoothPermission.launch(Manifest.permission.BLUETOOTH_CONNECT)
            return null
        }
        val adapter = getSystemService(BluetoothManager::class.java)?.adapter
        if (adapter == null) {
            Log.e(TAG, "This phone has no Bluetooth")
            return null
        }
        if (!adapter.isEnabled) enableBluetooth.launch(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE))
        return BluetoothStreamInput(adapter, coordinator) { coordinator.newSession(::FrameDecoder) }
    }

    private fun showSettings() {
        if (!controller.state.settingsEnabled || supportFragmentManager.findFragmentByTag(SETTINGS_TAG) != null) return
        SettingsSheet.newInstance(coordinator.deviceId).showNow(supportFragmentManager, SETTINGS_TAG)
    }

    /** The settings can't change once a capture has started, which autostart can do while the sheet is open. */
    private fun closeSettings() {
        (supportFragmentManager.findFragmentByTag(SETTINGS_TAG) as? SettingsSheet)?.dismissAllowingStateLoss()
    }

    /**
     * Settings apply at the next Start, except the processor, where a new one reopens the depth model
     * now, the input, which is switched now, and Logging, which shows or hides Record only.
     */
    override fun onSettingsChanged(settings: ReconSettings) {
        val processorChanged = settings.processor != this.settings.processor
        val inputChanged = settings.input != this.settings.input
        val loggingChanged = settings.logging != this.settings.logging
        this.settings = settings
        if (inputChanged) {
            bluetoothRefused = false
            stopInput()
            if (started) startInput()
        }
        if (processorChanged) openDepthModel(settings.processor)
        if (processorChanged || inputChanged || loggingChanged) {
            showBanner()
            render(controller.state)
        }
    }

    /**
     * In READY, which banner shows is decided by [StatusText.banner], and the words depend on the input
     * too; during a capture, by [captureBanner].
     */
    private fun showBanner() {
        val state = controller.state
        if (state.phase != Phase.READY) {
            captureBanner(state)?.let { inputBanner.text = it }
            return
        }
        val unavailable = depthUnavailable
        val cameraError = state.cameraError
        val glasses = settings.input == InputKind.GLASSES
        val stream = settings.stream
        val banner = StatusText.banner(
            lastInputStatus, noPosesForMs, depthOpening, unavailable != null, settings.input, cameraError, state.trackerError,
        )
        inputBanner.text = when (banner) {
            Banner.DEPTH_UNAVAILABLE -> getString(R.string.depth_unavailable, SettingsSheet.processorName(this, unavailable!!))
            Banner.CAMERA_FAILED -> getString(R.string.glasses_camera_failed, cameraError)
            Banner.TRACKER_FAILED -> getString(R.string.tracker_failed, state.trackerError)
            Banner.NEEDS_CALIBRATION ->
                getString(R.string.glasses_needs_calibration, getString(R.string.choice_resolution, stream.width, stream.height))
            Banner.NO_POSES -> getString(R.string.input_no_poses)
            Banner.NO_MOTION_DATA -> getString(R.string.glasses_no_motion_data)
            Banner.WAITING -> getString(
                when {
                    !glasses -> R.string.input_waiting
                    bluetoothRefused -> R.string.input_glasses_no_permission
                    else -> R.string.input_glasses_waiting
                },
            )
            Banner.DEPTH_PREPARING -> getString(R.string.depth_preparing)
            Banner.CONNECTED -> getString(if (glasses) R.string.input_glasses_connected else R.string.input_connected)
        }
    }

    /** The banner during a capture, if any (see [StatusText.captureBanner]). */
    private fun captureBanner(state: SessionState): String? = when (StatusText.captureBanner(state)) {
        CaptureBanner.CAMERA_STOPPED -> getString(R.string.glasses_camera_failed, state.cameraError)
        CaptureBanner.TRACKING_STARTING -> getString(R.string.tracking_starting)
        CaptureBanner.MEASURING_SCALE -> getString(R.string.measuring_scale)
        CaptureBanner.TRACKING_LOST -> getString(R.string.tracking_lost)
        CaptureBanner.TRACKING_NEW_MAP -> getString(R.string.tracking_new_map)
        CaptureBanner.TRACKING_STOPPED -> getString(R.string.tracking_stopped)
        CaptureBanner.LOGGING_STOPPED -> getString(R.string.logging_stopped)
        null -> null
    }

    /**
     * "86 keyframes · 412 k points", or, while the capture is still running, the model-full notice in its
     * place, or else the notice that keyframes keep failing.
     */
    private fun showStats(state: SessionState) {
        val full = state.modelFull && state.phase != Phase.DONE
        statsLine.text = when {
            full -> getString(R.string.model_full)
            state.keyframesFailing -> getString(R.string.keyframes_failing)
            else -> StatusText.stats(keyframes, points)
        }
    }

    private fun render(state: SessionState) {
        val phase = state.phase
        val chip = StatusText.chip(state)
        statusChip.isVisible = chip != null
        statusText.text = chip
        statusDot.backgroundTintList = ColorStateList.valueOf(ContextCompat.getColor(this, dotColor(phase)))
        settingsButton.isEnabled = state.settingsEnabled
        settingsButton.alpha = if (state.settingsEnabled) 1f else DISABLED_ALPHA
        if (!state.settingsEnabled) closeSettings()

        emptyState.isVisible = phase == Phase.READY
        // Also during a capture, to say why the glasses' camera stopped or what the tracker needs.
        inputBanner.isVisible = phase == Phase.READY || captureBanner(state) != null
        showBanner()
        // A record-only capture has no model to look at or count.
        hint.isVisible = phase != Phase.READY && !state.recordOnly
        statsLine.isVisible = phase != Phase.READY && !state.recordOnly
        showStats(state)

        startButton.isVisible = phase == Phase.READY
        startButton.isEnabled = state.canStart && depthModel != null && !depthOpening
        recordOnlyButton.isVisible = controller.canRecordOnly
        pauseButton.isVisible = phase == Phase.CAPTURING
        resumeButton.isVisible = phase == Phase.PAUSED
        stopButton.isVisible = phase == Phase.CAPTURING || phase == Phase.PAUSED
        sendButton.isVisible = phase == Phase.DONE && !state.recordOnly
        newCaptureButton.isVisible = phase == Phase.DONE
        showSaveState(state)
        showSendState(state)

        modelView.setInsetFrozen(phase == Phase.PAUSED)
    }

    /**
     * In Done: "Saving…", where the model was saved, or why it wasn't, with Save or Retry to match; after
     * Record only, where the log was saved. New capture waits while saving: it would throw the model away
     * before it is written.
     */
    private fun showSaveState(session: SessionState) {
        val done = session.phase == Phase.DONE
        val state = saveState
        val line = when (state) {
            CaptureCoordinator.SaveState.Saving -> getString(R.string.saving)
            is CaptureCoordinator.SaveState.Saved -> getString(R.string.saved_as, state.fileName)
            is CaptureCoordinator.SaveState.Failed -> getString(R.string.save_failed, state.message)
            CaptureCoordinator.SaveState.None, CaptureCoordinator.SaveState.Unsaved ->
                logging.lastRunName?.takeIf { session.recordOnly }?.let { getString(R.string.log_saved_as, it) }
        }
        savedLine.isVisible = done && line != null
        savedLine.text = line
        saveButton.isVisible = done && state == CaptureCoordinator.SaveState.Unsaved
        retryButton.isVisible = done && state is CaptureCoordinator.SaveState.Failed
        newCaptureButton.isEnabled = state != CaptureCoordinator.SaveState.Saving
    }

    /**
     * In Done: Send to glasses is enabled when [CaptureCoordinator.canSendToGlasses] says so, and reads
     * "Glasses not connected" while they aren't. The line under the buttons follows the send and then
     * what the glasses report, with Close on glasses while they show the model.
     */
    private fun showSendState(session: SessionState) {
        val connected = coordinator.glassesConnected
        sendButton.isEnabled = coordinator.canSendToGlasses
        sendButton.setText(if (connected) R.string.send_to_glasses else R.string.glasses_not_connected)
        val state = sendState
        val line = when (state) {
            SendState.Idle -> null
            is SendState.Sending -> state.etaS?.let { getString(R.string.sending_to_glasses, state.percent, it) }
                ?: getString(R.string.sending_to_glasses_no_eta, state.percent)
            is SendState.OnGlasses ->
                getString(R.string.on_glasses, NumberFormat.getIntegerInstance().format(state.points), state.transferMs / 1000.0)
            SendState.Placing -> getString(R.string.glasses_placing)
            SendState.Placed -> getString(R.string.glasses_placed)
            SendState.TrackingLost -> getString(R.string.glasses_tracking_lost)
            is SendState.Failed -> getString(R.string.glasses_failed, state.reason)
        }
        val shown = session.phase == Phase.DONE && !session.recordOnly
        sendStatus.text = line
        sendRow.isVisible = shown && line != null
        closeOnGlassesButton.isVisible = shown && (state is SendState.OnGlasses || state == SendState.Placing ||
            state == SendState.Placed || state == SendState.TrackingLost)
    }

    private fun appVersion(): String =
        try {
            packageManager.getPackageInfo(packageName, 0).versionName ?: "unknown"
        } catch (e: PackageManager.NameNotFoundException) {
            "unknown"
        }

    private fun dotColor(phase: Phase): Int = when (phase) {
        Phase.PAUSED -> R.color.status_paused
        Phase.DONE -> R.color.status_done
        Phase.READY, Phase.CAPTURING -> R.color.status_capturing
    }

    private fun findViews() {
        modelView = findViewById(R.id.model_view)
        statusChip = findViewById(R.id.status_chip)
        statusDot = findViewById(R.id.status_dot)
        statusText = findViewById(R.id.status_text)
        settingsButton = findViewById(R.id.settings_button)
        emptyState = findViewById(R.id.empty_state)
        savedLine = findViewById(R.id.saved_line)
        hint = findViewById(R.id.hint)
        inputBanner = findViewById(R.id.input_banner)
        statsLine = findViewById(R.id.stats)
        startButton = findViewById(R.id.start_button)
        recordOnlyButton = findViewById(R.id.record_only_button)
        pauseButton = findViewById(R.id.pause_button)
        resumeButton = findViewById(R.id.resume_button)
        stopButton = findViewById(R.id.stop_button)
        sendButton = findViewById(R.id.send_button)
        newCaptureButton = findViewById(R.id.new_capture_button)
        saveButton = findViewById(R.id.save_button)
        retryButton = findViewById(R.id.retry_button)
        sendRow = findViewById(R.id.send_row)
        sendStatus = findViewById(R.id.send_status)
        closeOnGlassesButton = findViewById(R.id.close_on_glasses_button)
    }

    private companion object {
        const val TAG = "MainActivity"
        const val MODELS_DIR = "models"
        const val SETTINGS_TAG = "settings"
        const val SLAM_SETTINGS_FILE = "orbslam3-settings.yaml"
        const val TICK_MS = 250L
        const val DISABLED_ALPHA = 0.35f
    }
}
