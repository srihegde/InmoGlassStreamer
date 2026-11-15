package com.example.glass_transmitter

import android.Manifest
import android.annotation.SuppressLint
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
import com.example.streamcore.CaptureState
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import java.util.Locale
import java.util.concurrent.atomic.AtomicLong

/**
 * Whether the display must stay on. The glasses stop this screen when the display sleeps, which drops
 * the link to the phone and ends any capture, so it stays on while connected or capturing.
 */
internal fun keepScreenOn(connected: Boolean, state: CaptureState): Boolean =
    connected || state == CaptureState.STARTING || state == CaptureState.CAPTURING || state == CaptureState.PAUSED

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

    // Debug captures only: what has been handed to the sender, counted on any thread.
    @Volatile private var debugCapturing = false
    private val debugFramesSent = AtomicLong()
    private val debugImuBatchesSent = AtomicLong()

    private val useTestFrames: Boolean
        get() = intent?.getBooleanExtra(EXTRA_TEST_FRAMES, false) == true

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

        val missing = requestedPermissions().filterNot(::isGranted)
        if (missing.isNotEmpty()) {
            permissionRequestPending = true
            permissionLauncher.launch(missing.toTypedArray())
        }
    }

    override fun onStart() {
        super.onStart()
        isStarted = true
        startStreamingIfPermitted()
        handler.post(refreshDisplay)
        handler.postDelayed(sendStats, STATS_INTERVAL_MS)
    }

    override fun onStop() {
        super.onStop()
        isStarted = false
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
        source.release()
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

    override fun onDownlink(message: StreamMessage) = controller.onDownlink(message)

    override fun onDisconnected() = controller.onDisconnected()

    private fun send(message: StreamMessage) {
        if (message is StreamMessage.CaptureStatus || message is StreamMessage.DeviceInfo) Log.i(TAG, "Sending $message")
        if (debugCapturing) {
            if (message is StreamMessage.Frame) debugFramesSent.incrementAndGet()
            if (message is StreamMessage.ImuBatch) debugImuBatchesSent.incrementAndGet()
        }
        sender.send(message)
    }

    /** Shows the capture state, or the connection status between captures. */
    private fun render() {
        val state = controller.state
        val keepOn = keepScreenOn(connected = phoneName != null, state = state)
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
        if (seconds <= 0 || applicationInfo.flags and ApplicationInfo.FLAG_DEBUGGABLE == 0) return
        intent.removeExtra(EXTRA_DEBUG_CAPTURE_SECONDS)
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
        const val EXTRA_TEST_FRAMES = "test_frames"
        const val EXTRA_DEBUG_CAPTURE_SECONDS = "debug_capture_seconds"
        const val EXTRA_DEBUG_CAPTURE_SIZE = "debug_capture_size"
        const val EXTRA_DEBUG_CAPTURE_FPS = "debug_capture_fps"
        const val EXTRA_DEBUG_CAPTURE_KEYFRAME_MS = "debug_capture_keyframe_ms"
        const val EXTRA_DEBUG_CAPTURE_PAUSE_AT_S = "debug_capture_pause_at_s"
        const val EXTRA_DEBUG_CAPTURE_PAUSE_S = "debug_capture_pause_s"
        const val DOT = "●"
        const val DISPLAY_REFRESH_MS = 250L
        const val STATS_INTERVAL_MS = 1_000L
    }
}
