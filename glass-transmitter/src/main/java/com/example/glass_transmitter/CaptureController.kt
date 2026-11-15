package com.example.glass_transmitter

import android.util.Log
import com.example.streamcore.CaptureState
import com.example.streamcore.ImuKind
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.StreamSettings
import org.json.JSONObject

/** The video source as [CaptureController] drives it: camera 0, or the bundled test images. */
interface CameraPort {

    /**
     * Starts producing the stream at [settings] into [output]: a [StreamMessage.Config], codec
     * config, then frames. If the settings aren't offered, or the camera can't open or later fails,
     * [onError] says why. Both may be called on any thread, even after [stop]. Must not block.
     */
    fun start(settings: StreamSettings, output: (StreamMessage) -> Unit, onError: (String) -> Unit)

    /** Stops and releases everything. Safe to call when not started. */
    fun stop()
}

/** The motion sensors as [CaptureController] drives them. */
interface ImuPort {

    /** Whether the glasses have both an accelerometer and a gyroscope. */
    val available: Boolean

    /**
     * Starts both sensors at [rateHz], their batches going to [output] on any thread, even after
     * [stop]. Returns false, with nothing left running, if they couldn't be started.
     */
    fun start(rateHz: Int, output: (StreamMessage.ImuBatch) -> Unit): Boolean

    fun stop()
}

/** What every [StreamMessage.DeviceInfo] says about the glasses. */
data class GlassesIdentity(val model: String, val deviceId: String, val appVersion: String, val cameraId: String)

/**
 * Runs captures on the glasses as the phone asks. [StreamMessage.StartCapture] starts the camera and
 * IMU at the requested settings; Stop, or a lost connection, stops both. Pause and Resume change only
 * the state, the status and the elapsed clock: frames and IMU keep flowing exactly as while capturing,
 * because a gap would make the phone's tracker start a new map. Every state change is reported with
 * a [StreamMessage.CaptureStatus], and a [StreamMessage.ClockPing] is answered at once in any state.
 *
 * Everything the camera and IMU produce comes back through the callbacks each Start hands them,
 * tagged with that capture, so a late frame or batch from an earlier capture is dropped. The current
 * capture's output is forwarded from Start to Stop. Its first frame makes the state CAPTURING, unless
 * the phone has already paused, in which case it stays PAUSED until Resume.
 *
 * [StreamMessage.DeviceInfo] goes out on each connection with `model`, `deviceId`, `appVersion`,
 * `cameraId` and `imu` (whether there are motion sensors). Once per capture, when the first frame is
 * out and a second of IMU data has arrived, it is sent again with `runId`, the configured `width`,
 * `height` and `fps`, `imuRequestedHz`, and the rates achieved, `gyroHz` and `accelHz`. If the IMU
 * wouldn't start, that capture runs on video alone and its DeviceInfo says `imu` false, with null
 * rates, as soon as the first frame is out.
 *
 * Thread-safe: downlink messages arrive on the Bluetooth thread, frames on the encoder thread and IMU
 * on the sensor thread. [send] is called with the lock held, so messages leave in the order the state
 * changed; it must not block, except for the [StreamMessage.ClockPong] replies, sent without the lock.
 */
class CaptureController(
    private val clock: () -> Long,
    val camera: CameraPort,
    val imu: ImuPort,
    val send: (StreamMessage) -> Unit,
    private val identity: GlassesIdentity,
) {

    /** Counts one IMU sensor's samples to work out the rate it actually delivers. */
    private class RateMeter {
        private var count = 0L
        private var firstNs = 0L
        private var lastNs = 0L

        val spanNs get() = lastNs - firstNs

        fun add(timestampNs: Long) {
            if (count == 0L) firstNs = timestampNs
            lastNs = timestampNs
            count++
        }

        fun hz(): Double? = if (count < 2 || spanNs <= 0) null else (count - 1) * 1e9 / spanNs
    }

    private val lock = Any()

    @Volatile
    var state = CaptureState.IDLE
        private set

    @Volatile
    var runId: String? = null
        private set

    /** Running total of encoded frame bytes, over all captures. */
    @Volatile
    var encodedBytes = 0L
        private set

    // Guarded by lock.
    private var settings: StreamSettings? = null
    private var runToken = 0
    private var firstFrameSeen = false
    private var captureInfoSent = false
    private var imuStarted = false
    private var capturingSinceNs = 0L
    private var capturedBeforeNs = 0L
    private var imuRates = newRateMeters()

    /** Time spent capturing in the current run, not counting pauses or the camera starting up. */
    val elapsedMs: Long
        get() = synchronized(lock) {
            val current = if (state == CaptureState.CAPTURING) clock() - capturingSinceNs else 0L
            (capturedBeforeNs + current) / 1_000_000
        }

    /** The encoder bitrate asked for by the current run, or 0 between captures. */
    val targetBitrate: Int
        get() = synchronized(lock) { if (isActive()) settings?.bitrateBps ?: 0 else 0 }

    /** A phone has connected. */
    fun onConnected() = synchronized(lock) {
        send(deviceInfo(withCapture = isActive() && captureInfoSent))
    }

    /** A message from the phone: Start, Pause, Resume or Stop for a run, or a ClockPing. */
    fun onDownlink(m: StreamMessage) {
        when (m) {
            is StreamMessage.ClockPing -> {
                val receivedNs = clock()
                send(StreamMessage.ClockPong(m.pingId, m.phoneSendNs, receivedNs, clock()))
            }
            is StreamMessage.StartCapture -> start(m.runId, m.settings)
            is StreamMessage.PauseCapture -> pause(m.runId)
            is StreamMessage.ResumeCapture -> resume(m.runId)
            is StreamMessage.StopCapture -> stop(m.runId)
            else -> Log.w(TAG, "Ignoring a message the phone shouldn't send: $m")
        }
    }

    /** The phone went away, or this screen closed: stops the camera and IMU. */
    fun onDisconnected() = synchronized(lock) {
        if (isActive()) stopDevices()
        state = CaptureState.IDLE
        runId = null
        settings = null
    }

    /** The video source's output for capture [token]: [StreamMessage.Config], codec config and frames. */
    private fun onCameraOutput(token: Int, message: StreamMessage) = synchronized(lock) {
        if (token != runToken || !isActive()) return@synchronized
        if (message !is StreamMessage.Frame) {
            send(message)
            return@synchronized
        }
        encodedBytes += message.data.size
        if (!firstFrameSeen) {
            firstFrameSeen = true
            if (state == CaptureState.STARTING) enterCapturing()
        }
        send(message)
        sendCaptureInfoWhenReady()
    }

    /** A batch from the IMU for capture [token]. */
    private fun onImu(token: Int, batch: StreamMessage.ImuBatch) = synchronized(lock) {
        if (token != runToken || !isActive()) return@synchronized
        for (sample in batch.samples) imuRates.getValue(sample.kind).add(sample.timestampNs)
        send(batch)
        sendCaptureInfoWhenReady()
    }

    private fun start(newRunId: String, newSettings: StreamSettings) = synchronized(lock) {
        if (isActive()) {
            if (newRunId == runId) {
                Log.i(TAG, "Capture $newRunId is already running")
                sendStatus(state)
                return@synchronized
            }
            Log.i(TAG, "Capture $newRunId replaces $runId")
            stopDevices()
        }
        val token = ++runToken
        runId = newRunId
        settings = newSettings
        firstFrameSeen = false
        captureInfoSent = false
        capturedBeforeNs = 0L
        imuRates = newRateMeters()
        state = CaptureState.STARTING
        Log.i(TAG, "Starting capture $newRunId: $newSettings")
        sendStatus(CaptureState.STARTING)
        imuStarted = imu.start(newSettings.imuRateHz) { batch -> onImu(token, batch) }
        if (!imuStarted) Log.w(TAG, "The IMU didn't start: capture $newRunId has no motion data")
        // Last, so an error reported straight away finds the IMU already running and stops it too.
        camera.start(newSettings, { message -> onCameraOutput(token, message) }, { reason -> onCameraError(token, reason) })
    }

    private fun pause(id: String) = synchronized(lock) {
        if (id != runId || (state != CaptureState.STARTING && state != CaptureState.CAPTURING)) {
            Log.w(TAG, "Ignoring pause for $id: capture ${runId ?: "none"} is ${state.name}")
            return@synchronized
        }
        leaveCapturing()
        state = CaptureState.PAUSED
        sendStatus(CaptureState.PAUSED)
    }

    private fun resume(id: String) = synchronized(lock) {
        if (id != runId || state != CaptureState.PAUSED) {
            Log.w(TAG, "Ignoring resume for $id: capture ${runId ?: "none"} is ${state.name}")
            return@synchronized
        }
        if (firstFrameSeen) {
            enterCapturing()
        } else {
            // CAPTURING still means a frame is out; the first one will move the state on.
            state = CaptureState.STARTING
            sendStatus(CaptureState.STARTING)
        }
    }

    private fun stop(id: String) = synchronized(lock) {
        if (id != runId || state == CaptureState.IDLE) {
            Log.w(TAG, "Ignoring stop for $id: capture ${runId ?: "none"} is ${state.name}")
            return@synchronized
        }
        if (isActive()) stopDevices()
        state = CaptureState.IDLE
        sendStatus(CaptureState.IDLE)
        runId = null
        settings = null
        Log.i(TAG, "Capture $id stopped")
    }

    private fun onCameraError(token: Int, reason: String) = synchronized(lock) {
        if (token != runToken || !isActive()) return@synchronized
        Log.w(TAG, "Capture $runId failed: $reason")
        stopDevices()
        state = CaptureState.ERROR
        sendStatus(CaptureState.ERROR, reason)
    }

    private fun isActive() =
        state == CaptureState.STARTING || state == CaptureState.CAPTURING || state == CaptureState.PAUSED

    private fun enterCapturing() {
        state = CaptureState.CAPTURING
        capturingSinceNs = clock()
        sendStatus(CaptureState.CAPTURING)
    }

    private fun leaveCapturing() {
        if (state == CaptureState.CAPTURING) capturedBeforeNs += clock() - capturingSinceNs
    }

    private fun stopDevices() {
        leaveCapturing()
        camera.stop()
        imu.stop()
    }

    /** [message] is cut to what the wire takes (a camera error's text can be long), whole characters only. */
    private fun sendStatus(status: CaptureState, message: String = "") {
        send(StreamMessage.CaptureStatus(status, checkNotNull(runId), utf8Prefix(message, StreamProtocol.MAX_STATUS_MESSAGE_BYTES)))
    }

    /** Sends this capture's DeviceInfo once the first frame is out and the IMU rate is measured. */
    private fun sendCaptureInfoWhenReady() {
        if (captureInfoSent || !firstFrameSeen) return
        if (imuStarted && imuRates.values.none { it.spanNs >= IMU_RATE_WINDOW_NS }) return
        captureInfoSent = true
        send(deviceInfo(withCapture = true))
    }

    private fun deviceInfo(withCapture: Boolean): StreamMessage.DeviceInfo {
        val capture = settings?.takeIf { withCapture }
        val json = JSONObject()
            .put("model", identity.model)
            .put("deviceId", identity.deviceId)
            .put("appVersion", identity.appVersion)
            .put("cameraId", identity.cameraId)
            .put("imu", if (capture != null) imuStarted else imu.available)
        if (capture != null) {
            json.put("runId", runId)
                .put("width", capture.width)
                .put("height", capture.height)
                .put("fps", capture.fps)
                .put("imuRequestedHz", capture.imuRateHz)
                .put("gyroHz", roundedHz(ImuKind.GYRO))
                .put("accelHz", roundedHz(ImuKind.ACCEL))
        }
        return StreamMessage.DeviceInfo(json.toString())
    }

    private fun roundedHz(kind: ImuKind): Any =
        imuRates.getValue(kind).hz()?.takeIf { imuStarted }?.let { Math.round(it * 10) / 10.0 } ?: JSONObject.NULL

    private fun newRateMeters() = ImuKind.values().associateWith { RateMeter() }

    private companion object {
        const val TAG = "CaptureController"

        /** How much IMU data, by sensor time, the achieved rate is measured over. */
        const val IMU_RATE_WINDOW_NS = 1_000_000_000L
    }
}

/** The longest start of [text] that is at most [maxBytes] bytes of UTF-8, never splitting a character. */
internal fun utf8Prefix(text: String, maxBytes: Int): String {
    var bytes = 0
    var end = 0
    while (end < text.length) {
        val codePoint = text.codePointAt(end)
        val size = when {
            codePoint < 0x80 -> 1
            codePoint < 0x800 -> 2
            codePoint < 0x10000 -> 3
            else -> 4
        }
        if (bytes + size > maxBytes) break
        bytes += size
        end += Character.charCount(codePoint)
    }
    return text.substring(0, end)
}
