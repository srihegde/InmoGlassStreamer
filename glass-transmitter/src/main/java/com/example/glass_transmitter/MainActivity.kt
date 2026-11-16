package com.example.glass_transmitter

import android.Manifest
import android.annotation.SuppressLint
import android.content.Intent
import android.content.pm.ApplicationInfo
import android.content.pm.PackageManager
import android.hardware.SensorManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.provider.Settings
import android.text.SpannableString
import android.text.Spanned
import android.text.style.ForegroundColorSpan
import android.util.Log
import android.view.KeyEvent
import android.view.MotionEvent
import android.view.ViewGroup
import android.view.WindowManager
import android.widget.TextView
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.annotation.ColorRes
import androidx.annotation.StringRes
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import com.example.glass_transmitter.ar.InmoArSession
import com.example.glass_transmitter.ar.TrackingCheckLayer
import com.example.glass_transmitter.viewer.GestureMapper
import com.example.glass_transmitter.viewer.ModelReceiver
import com.example.glass_transmitter.viewer.ReceivedModel
import com.example.glass_transmitter.viewer.TrackingPermit
import com.example.glass_transmitter.viewer.ViewerLayer
import com.example.glass_transmitter.viewer.trackingPermit
import com.example.glass_transmitter.viewer.syntheticBoxModel
import com.example.streamcore.CaptureState
import com.example.streamcore.ModelState
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import java.util.Locale
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicLong

/**
 * Whether the display must stay on. The glasses stop this screen when the display sleeps, which drops
 * the link to the phone and ends any capture or viewer, so it stays on while connected, capturing or
 * showing the viewer.
 */
internal fun keepScreenOn(connected: Boolean, state: CaptureState, viewerOpen: Boolean): Boolean =
    connected || viewerOpen ||
        state == CaptureState.STARTING || state == CaptureState.CAPTURING || state == CaptureState.PAUSED

/**
 * The glasses' side of a capture. The phone connects over Bluetooth and starts, pauses and stops
 * captures of camera 0 and the IMU; between captures the link stays up for clock pings and stats.
 * Instead of a camera preview the screen says what is happening: "● Recording 0:42",
 * "● Paused 0:42", or the connection status. Everything runs only while this screen is showing,
 * and nothing is written to storage.
 *
 * To capture the bundled test images instead of the camera:
 * adb shell am start -n com.example.glass_transmitter/.MainActivity --ez test_frames true
 *
 * Debug builds only, to capture without a phone (frames are encoded, then dropped because nothing
 * is connected; stats, and counts of what reached the sender, go to logcat instead):
 * adb shell am start -S -n com.example.glass_transmitter/.MainActivity --ei debug_capture_seconds 120
 * with optional --es debug_capture_size 1280x720, --ei debug_capture_fps 30, --ei debug_capture_keyframe_ms 500,
 * and a pause: --ei debug_capture_pause_at_s 10 --ei debug_capture_pause_s 10.
 *
 * Debug builds only, to check Inmo's head tracking (a world-locked cube; stats under the
 * TrackingCheck tag, and while it is open key and touch events under TrackingInput):
 * adb shell am start -S -n com.example.glass_transmitter/.MainActivity --ez debug_tracking_check true
 * Sent again to a running app with --activity-single-top instead of -S, it starts a new tracking session.
 *
 * A model sent from the phone's Done screen opens the AR viewer ([ViewerLayer]) over the status text.
 * Debug builds only, to show a synthetic 2 m × 1 m × 2 m box of N points without the phone (stats under
 * the ArViewer tag; the right temple's gestures, or `adb shell input keyevent 66` etc., drive it), with
 * --ez debug_viewer_skip_gate true to draw it before tracking has settled (or without tracking at all):
 * adb shell am start -S -n com.example.glass_transmitter/.MainActivity --ei debug_viewer_points 100000
 */
class MainActivity : AppCompatActivity(), BluetoothSender.Listener {

    private lateinit var statusView: TextView
    private lateinit var source: StreamSource
    private lateinit var sender: BluetoothSender
    private lateinit var controller: CaptureController
    private lateinit var statsSampler: GlassesStatsSampler
    private val timing = FrameTimingTracker()
    private val handler = Handler(Looper.getMainLooper())
    private var isStarted = false
    private var permissionRequestPending = false

    // Main thread only.
    private var idleText: CharSequence = ""
    private var phoneName: String? = null
    private var shownText = ""
    private var keepingScreenOn = false
    private val debugCaptureSteps = mutableListOf<Runnable>()
    private var trackingCheck: TrackingCheckLayer? = null
    private lateinit var viewer: ViewerLayer
    private lateinit var receiver: ModelReceiver

    // Set on the Bluetooth thread while a StartCapture closes the viewer, so no session starts meanwhile.
    @Volatile private var captureStarting = false

    // Main thread: the transfer dropped by closing the viewer or by the link dropping; its queued callbacks are ignored.
    private var droppedTransferId: String? = null

    // Debug captures only: what has been handed to the sender, counted on any thread.
    @Volatile private var debugCapturing = false
    private val debugFramesSent = AtomicLong()
    private val debugImuBatchesSent = AtomicLong()

    private val useTestFrames: Boolean
        get() = intent?.getBooleanExtra(EXTRA_TEST_FRAMES, false) == true

    private val isDebuggable: Boolean
        get() = applicationInfo.flags and ApplicationInfo.FLAG_DEBUGGABLE != 0

    private val permissionLauncher =
        registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) {
            permissionRequestPending = false
            if (isStarted) startStreamingIfPermitted()
        }

    private val refreshDisplay = object : Runnable {
        override fun run() {
            render()
            handler.postDelayed(this, DISPLAY_REFRESH_MS)
        }
    }

    private val sendStats = object : Runnable {
        override fun run() {
            sampleStats()
            // A transfer the phone stopped sending, with the link still up, fails here.
            receiver.checkStall()?.let { Log.w(TAG, "Model transfer $it stalled") }
            handler.postDelayed(this, STATS_INTERVAL_MS)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContentView(R.layout.activity_main)
        ViewCompat.setOnApplyWindowInsetsListener(findViewById(R.id.main)) { v, insets ->
            val systemBars = insets.getInsets(WindowInsetsCompat.Type.systemBars())
            v.setPadding(systemBars.left, systemBars.top, systemBars.right, systemBars.bottom)
            insets
        }
        statusView = findViewById(R.id.status)
        idleText = getString(R.string.status_waiting)

        source = if (useTestFrames) TestFrameSource(applicationContext, timing) else Camera2Source(applicationContext, timing)
        sender = BluetoothSender(applicationContext, this, timing, onKeyframeNeeded = { source.requestKeyframe() })
        val imu = ImuSource(getSystemService(SensorManager::class.java))
        controller = CaptureController(SystemClock::elapsedRealtimeNanos, source, imu, ::send, identity())
        statsSampler = GlassesStatsSampler(applicationContext)
        viewer = ViewerLayer(
            findViewById(R.id.viewer), findViewById(R.id.hud_top), findViewById(R.id.hud_bottom), InmoArSession(this),
            trackingPermit = ::currentTrackingPermit, send = ::send, onOpenChanged = ::onViewerOpenChanged, debugLog = isDebuggable,
        )
        receiver = ModelReceiver(SystemClock::elapsedRealtimeNanos, ::send, modelListener)

        val missing = requestedPermissions().filterNot(::isGranted)
        if (missing.isNotEmpty()) {
            permissionRequestPending = true
            permissionLauncher.launch(missing.toTypedArray())
        }
        openTrackingCheckIfAsked()
        openDebugViewerIfAsked()
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        setIntent(intent)
        openTrackingCheckIfAsked()
        openDebugViewerIfAsked()
    }

    override fun onStart() {
        super.onStart()
        isStarted = true
        startStreamingIfPermitted()
        handler.post(refreshDisplay)
        handler.postDelayed(sendStats, STATS_INTERVAL_MS)
    }

    override fun onResume() {
        super.onResume()
        trackingCheck?.onResume()
        viewer.onResume()
    }

    override fun onPause() {
        super.onPause()
        trackingCheck?.onPause()
        viewer.onPause()
    }

    override fun onStop() {
        super.onStop()
        isStarted = false
        // Before the link stops, so the phone hears CLOSED. Also ends the tracking session.
        viewer.close()
        handler.removeCallbacks(refreshDisplay)
        handler.removeCallbacks(sendStats)
        debugCaptureSteps.forEach(handler::removeCallbacks)
        debugCaptureSteps.clear()
        debugCapturing = false
        sender.stop()
        controller.onDisconnected()
        // The sender no longer reports once stopped, so forget the phone here.
        phoneName = null
    }

    override fun onDestroy() {
        super.onDestroy()
        viewer.close()
        trackingCheck?.close()
        source.release()
    }

    /**
     * While the viewer is open, the right temple's gestures go to it, acted on at key up (each gesture
     * arrives as a down and an up together); their downs are consumed too. Back (the right double tap)
     * is always consumed while the viewer is open, so it can't finish this screen. Volume keys pass.
     * While the debug tracking check is open, every key is logged, to learn what the touchpads send.
     * On the glasses (Android 9) Back is a real key from the touchpad, not a system back gesture, so it is
     * handled here rather than through OnBackPressedDispatcher.
     */
    @SuppressLint("GestureBackNavigation")
    override fun dispatchKeyEvent(event: KeyEvent): Boolean {
        if (trackingCheck?.isOpen == true) {
            Log.i(
                INPUT_TAG,
                "key code=${event.keyCode} name=${KeyEvent.keyCodeToString(event.keyCode)} scan=${event.scanCode} " +
                    "action=${event.action} repeat=${event.repeatCount} device=${event.device?.name}",
            )
            // Back would close the check mid-session; the touchpads may send it.
            if (event.keyCode == KeyEvent.KEYCODE_BACK) return true
        }
        if (viewer.isOpen) {
            val gesture = GestureMapper.map(event, allowInjected = isDebuggable)
            if (gesture != null) {
                if (event.action == KeyEvent.ACTION_UP) viewer.onGesture(gesture)
                return true
            }
            if (event.keyCode == KeyEvent.KEYCODE_BACK) return true
        }
        return super.dispatchKeyEvent(event)
    }

    override fun dispatchTouchEvent(event: MotionEvent): Boolean {
        if (trackingCheck?.isOpen == true) logMotion("touch", event)
        return super.dispatchTouchEvent(event)
    }

    override fun dispatchGenericMotionEvent(event: MotionEvent): Boolean {
        if (trackingCheck?.isOpen == true) logMotion("motion", event)
        return super.dispatchGenericMotionEvent(event)
    }

    private fun logMotion(kind: String, event: MotionEvent) {
        Log.i(
            INPUT_TAG,
            String.format(
                Locale.ROOT, "%s action=%s pointers=%d x=%.1f y=%.1f source=0x%x device=%s",
                kind, MotionEvent.actionToString(event.action), event.pointerCount, event.x, event.y, event.source, event.device?.name,
            ),
        )
    }

    /**
     * Debug builds only: shows the tracking check if the launch intent asks, in a new session.
     * Never during a capture: Inmo's tracking service crashes if it starts while camera 0 is open.
     */
    private fun openTrackingCheckIfAsked() {
        if (intent?.getBooleanExtra(EXTRA_DEBUG_TRACKING_CHECK, false) != true || !isDebuggable) return
        intent.removeExtra(EXTRA_DEBUG_TRACKING_CHECK)
        if (!canTrack()) {
            Log.w(TAG, "Not starting the tracking check: ${currentTrackingPermit()} (${controller.state})")
            return
        }
        viewer.close()
        val layer = trackingCheck ?: TrackingCheckLayer(findViewById<ViewGroup>(R.id.main), InmoArSession(this)).also { trackingCheck = it }
        layer.close()
        layer.open()
    }

    override fun onStatus(status: BluetoothSender.Status) {
        phoneName = (status as? BluetoothSender.Status.Connected)?.phoneName
        idleText = when (status) {
            BluetoothSender.Status.LookingForPhone -> getString(R.string.status_waiting)
            BluetoothSender.Status.NoReceiverFound -> getString(R.string.status_no_receiver)
            BluetoothSender.Status.NoPairedDevices -> getString(R.string.status_no_paired)
            BluetoothSender.Status.BluetoothOff -> getString(R.string.status_bluetooth_off)
            is BluetoothSender.Status.Connected -> getString(R.string.status_connected, status.phoneName)
        }
        render()
    }

    override fun onConnected() = controller.onConnected()

    /**
     * Bluetooth thread. Model messages go to the receiver first; once it accepts a header the viewer opens
     * (see [modelListener]) and head tracking starts while the chunks arrive. A StartCapture closes the
     * viewer and ends its tracking session before the capture opens camera 0 (Inmo's service aborts if
     * both are open).
     */
    override fun onDownlink(message: StreamMessage) {
        if (receiver.onDownlink(message)) return
        when (message) {
            is StreamMessage.CloseViewer -> handler.post {
                Log.i(TAG, "Closing the viewer for ${message.transferId}, as the phone asked")
                viewer.close()
            }
            is StreamMessage.StartCapture -> {
                captureStarting = true
                try {
                    if (closeViewerAndWait()) {
                        controller.onDownlink(message)
                    } else {
                        Log.w(TAG, "Not starting ${message.runId}: the viewer didn't close in time")
                        send(StreamMessage.CaptureStatus(CaptureState.ERROR, message.runId, "Viewer did not close in time"))
                    }
                } finally {
                    captureStarting = false
                }
            }
            else -> controller.onDownlink(message)
        }
    }

    /**
     * Bluetooth thread. A transfer cut off by the link can't complete: the viewer shows the failure and
     * ends its tracking session. A model already shown stays up.
     */
    override fun onDisconnected() {
        controller.onDisconnected()
        val dropped = receiver.onDisconnected()
        handler.post {
            if (dropped != null) droppedTransferId = dropped
            if (isStarted && (dropped != null || viewer.isReceiving)) {
                Log.w(TAG, "The link dropped during model transfer $dropped")
                viewer.showFailed(getString(R.string.viewer_transfer_failed))
            }
        }
    }

    /**
     * Whether head tracking may start: no capture runs or is about to, and camera 0 has really closed,
     * which comes about 350 ms after the capture's state goes IDLE. Any thread.
     */
    private fun currentTrackingPermit(): TrackingPermit =
        trackingPermit(captureStarting, controller.state, source.isCameraClosed)

    private fun canTrack(): Boolean = currentTrackingPermit() == TrackingPermit.ALLOWED

    /**
     * The receiver's callbacks come on the Bluetooth thread; the viewer is shown on the main thread. The
     * first progress (0) means a header was accepted. Callbacks still queued for a dropped transfer are ignored.
     */
    private val modelListener = object : ModelReceiver.Listener {
        override fun onProgress(transferId: String, percent: Int) {
            handler.post { if (isLive(transferId)) openViewer(percent) }
        }

        override fun onModel(m: ReceivedModel) {
            handler.post { if (isLive(m.transferId)) viewer.show(m) }
        }

        override fun onFailed(transferId: String, reason: String) {
            Log.w(TAG, "Model $transferId failed: $reason")
            handler.post { if (isLive(transferId)) viewer.showFailed(getString(R.string.viewer_transfer_failed)) }
        }
    }

    private fun isLive(transferId: String) = isStarted && transferId != droppedTransferId

    private fun openViewer(percent: Int) {
        if (!viewer.isOpen) trackingCheck?.close()
        viewer.showReceiving(percent)
    }

    /**
     * The viewer opened or closed. Closed during a transfer (two-finger long press, CloseViewer, a capture,
     * this screen stopping), the transfer is discarded: the phone hears CLOSED and the rest is ignored.
     */
    private fun onViewerOpenChanged() {
        render()
        if (!viewer.isOpen) receiver.discard()?.let {
            Log.i(TAG, "Model transfer $it discarded: the viewer closed")
            droppedTransferId = it
        }
    }

    /** Bluetooth thread: closes the viewer (and the debug check) on the main thread; false if that timed out. */
    private fun closeViewerAndWait(): Boolean {
        val closed = CountDownLatch(1)
        handler.post {
            viewer.close()
            trackingCheck?.close()
            closed.countDown()
        }
        return closed.await(CLOSE_WAIT_MS, TimeUnit.MILLISECONDS)
    }

    /** Debug builds only: shows a synthetic box model from the launch intent's extras, with no phone. */
    private fun openDebugViewerIfAsked() {
        val points = intent?.getIntExtra(EXTRA_DEBUG_VIEWER_POINTS, 0) ?: 0
        if (points <= 0 || !isDebuggable) return
        intent.removeExtra(EXTRA_DEBUG_VIEWER_POINTS)
        val skipGate = intent.getBooleanExtra(EXTRA_DEBUG_VIEWER_SKIP_GATE, false)
        intent.removeExtra(EXTRA_DEBUG_VIEWER_SKIP_GATE)
        if (!canTrack()) {
            Log.w(TAG, "Not opening the debug viewer: ${currentTrackingPermit()} (${controller.state})")
            return
        }
        openViewer(0)
        viewer.show(syntheticBoxModel(points, "debug-${SystemClock.elapsedRealtime()}"), skipGate)
    }

    private fun send(message: StreamMessage) {
        if (message is StreamMessage.CaptureStatus || message is StreamMessage.DeviceInfo) Log.i(TAG, "Sending $message")
        if (message is StreamMessage.ModelStatus && message.state != ModelState.RECEIVING) Log.i(TAG, "Sending $message")
        if (message is StreamMessage.ViewerStats && isDebuggable) Log.i(TAG, "Sending $message")
        if (debugCapturing) {
            if (message is StreamMessage.Frame) debugFramesSent.incrementAndGet()
            if (message is StreamMessage.ImuBatch) debugImuBatchesSent.incrementAndGet()
        }
        sender.send(message)
    }

    /** Shows the capture state, or the connection status between captures. */
    private fun render() {
        val state = controller.state
        val keepOn = keepScreenOn(connected = phoneName != null, state = state, viewerOpen = viewer.isOpen)
        if (keepOn != keepingScreenOn) {
            keepingScreenOn = keepOn
            if (keepOn) {
                window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
            } else {
                window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
            }
        }
        val text = when (state) {
            CaptureState.STARTING, CaptureState.CAPTURING -> {
                val name = phoneName
                if (useTestFrames && name != null) {
                    withDot(getString(R.string.status_sending_test_images, name), R.color.recording)
                } else {
                    withDot(getString(R.string.status_recording, formatElapsed(controller.elapsedMs)), R.color.recording)
                }
            }
            CaptureState.PAUSED -> withDot(getString(R.string.status_paused, formatElapsed(controller.elapsedMs)), R.color.paused)
            CaptureState.IDLE, CaptureState.ERROR -> idleText
        }
        // Redrawn only on change: the refresh runs four times a second on a weak device.
        if (text.toString() == shownText) return
        shownText = text.toString()
        statusView.text = text
    }

    private fun sampleStats() {
        val link = sender.linkStats()
        val json = statsSampler.sample(link, controller.targetBitrate, controller.encodedBytes)
        if (link != null) sender.send(StreamMessage.GlassesStats(json))
        if (debugCapturing) {
            Log.i(TAG, "GlassesStats $json; ${controller.state}, sent so far: ${debugFramesSent.get()} frames, ${debugImuBatchesSent.get()} IMU batches")
        }
    }

    /** Starts looking for the phone once the permissions streaming needs are granted. */
    private fun startStreamingIfPermitted() {
        if (permissionRequestPending) return
        when {
            !useTestFrames && !isGranted(Manifest.permission.CAMERA) ->
                showStatus(R.string.status_camera_permission)
            needsConnectPermission() && !isGranted(Manifest.permission.BLUETOOTH_CONNECT) ->
                showStatus(R.string.status_bluetooth_permission)
            else -> {
                sender.start()
                startDebugCaptureIfAsked()
            }
        }
    }

    /** Debug builds only: runs a capture from the launch intent's extras, with no phone. */
    private fun startDebugCaptureIfAsked() {
        val seconds = intent?.getIntExtra(EXTRA_DEBUG_CAPTURE_SECONDS, 0) ?: 0
        if (seconds <= 0 || !isDebuggable) return
        intent.removeExtra(EXTRA_DEBUG_CAPTURE_SECONDS)
        if (trackingCheck?.isOpen == true || viewer.isOpen) {
            Log.w(TAG, "Not starting a debug capture while the tracking check or the viewer is open")
            return
        }
        val defaults = StreamSettings()
        val size = intent.getStringExtra(EXTRA_DEBUG_CAPTURE_SIZE)?.split('x')?.mapNotNull { it.toIntOrNull() }
        val settings = defaults.copy(
            width = size?.getOrNull(0) ?: defaults.width,
            height = size?.getOrNull(1) ?: defaults.height,
            fps = intent.getIntExtra(EXTRA_DEBUG_CAPTURE_FPS, defaults.fps),
            keyframeIntervalMs = intent.getIntExtra(EXTRA_DEBUG_CAPTURE_KEYFRAME_MS, defaults.keyframeIntervalMs),
        )
        val pauseAt = intent.getIntExtra(EXTRA_DEBUG_CAPTURE_PAUSE_AT_S, 0)
        val pauseFor = intent.getIntExtra(EXTRA_DEBUG_CAPTURE_PAUSE_S, 0)
        val runId = "debug-${SystemClock.elapsedRealtime()}"
        Log.i(TAG, "Debug capture $runId for $seconds s at $settings")
        debugFramesSent.set(0)
        debugImuBatchesSent.set(0)
        debugCapturing = true
        controller.onDownlink(StreamMessage.StartCapture(runId, settings))
        if (pauseFor > 0) {
            debugCaptureStep(pauseAt) { controller.onDownlink(StreamMessage.PauseCapture(runId)) }
            debugCaptureStep(pauseAt + pauseFor) { controller.onDownlink(StreamMessage.ResumeCapture(runId)) }
        }
        debugCaptureStep(seconds) {
            controller.onDownlink(StreamMessage.StopCapture(runId))
            debugCapturing = false
        }
    }

    private fun debugCaptureStep(afterSeconds: Int, action: () -> Unit) {
        val step = object : Runnable {
            override fun run() {
                debugCaptureSteps.remove(this)
                action()
            }
        }
        debugCaptureSteps += step
        handler.postDelayed(step, afterSeconds * 1_000L)
    }

    // The design asks for ANDROID_ID as the glasses' stable ID; it needs no permission.
    @SuppressLint("HardwareIds")
    private fun identity() = GlassesIdentity(
        model = Build.MODEL,
        deviceId = Settings.Secure.getString(contentResolver, Settings.Secure.ANDROID_ID) ?: "unknown",
        appVersion = packageManager.getPackageInfo(packageName, 0).versionName ?: "unknown",
        cameraId = if (useTestFrames) "test-frames" else Camera2Source.CAMERA_ID,
    )

    private fun requestedPermissions(): List<String> = buildList {
        if (!useTestFrames) add(Manifest.permission.CAMERA)
        add(Manifest.permission.RECORD_AUDIO)
        if (needsConnectPermission()) add(Manifest.permission.BLUETOOTH_CONNECT)
    }

    // Before Android 12 the Bluetooth permissions are granted at install time.
    private fun needsConnectPermission() = Build.VERSION.SDK_INT >= Build.VERSION_CODES.S

    private fun isGranted(permission: String) =
        ContextCompat.checkSelfPermission(this, permission) == PackageManager.PERMISSION_GRANTED

    private fun showStatus(@StringRes message: Int) {
        idleText = getString(message)
        render()
    }

    /** [text] with its leading dot in [color]; the rest keeps the view's colour. */
    private fun withDot(text: String, @ColorRes color: Int): CharSequence = SpannableString(text).apply {
        if (text.startsWith(DOT)) {
            setSpan(ForegroundColorSpan(ContextCompat.getColor(this@MainActivity, color)), 0, DOT.length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
        }
    }

    /** 0:42, or 1:02:03 from an hour. */
    private fun formatElapsed(ms: Long): String {
        val seconds = ms / 1_000
        return if (seconds < 3_600) {
            String.format(Locale.ROOT, "%d:%02d", seconds / 60, seconds % 60)
        } else {
            String.format(Locale.ROOT, "%d:%02d:%02d", seconds / 3_600, seconds / 60 % 60, seconds % 60)
        }
    }

    private companion object {
        const val TAG = "MainActivity"
        const val INPUT_TAG = "TrackingInput"
        const val EXTRA_TEST_FRAMES = "test_frames"
        const val EXTRA_DEBUG_CAPTURE_SECONDS = "debug_capture_seconds"
        const val EXTRA_DEBUG_CAPTURE_SIZE = "debug_capture_size"
        const val EXTRA_DEBUG_CAPTURE_FPS = "debug_capture_fps"
        const val EXTRA_DEBUG_CAPTURE_KEYFRAME_MS = "debug_capture_keyframe_ms"
        const val EXTRA_DEBUG_CAPTURE_PAUSE_AT_S = "debug_capture_pause_at_s"
        const val EXTRA_DEBUG_CAPTURE_PAUSE_S = "debug_capture_pause_s"
        const val EXTRA_DEBUG_TRACKING_CHECK = "debug_tracking_check"
        const val EXTRA_DEBUG_VIEWER_POINTS = "debug_viewer_points"
        const val EXTRA_DEBUG_VIEWER_SKIP_GATE = "debug_viewer_skip_gate"
        const val CLOSE_WAIT_MS = 3_000L
        const val DOT = "●"
        const val DISPLAY_REFRESH_MS = 250L
        const val STATS_INTERVAL_MS = 1_000L
    }
}
