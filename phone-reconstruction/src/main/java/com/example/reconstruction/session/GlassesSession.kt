package com.example.reconstruction.session

import com.example.reconstruction.input.Downlink
import com.example.reconstruction.link.ClockSample
import com.example.streamcore.CaptureState
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import java.time.LocalDateTime
import java.time.format.DateTimeFormatter
import kotlin.random.Random

/**
 * The phone's side of the glasses' capture: what goes down the [Downlink] and when. Start, Pause,
 * Resume and Stop send their messages for the active run; a reconnect during a run (capturing or
 * paused) sends StartCapture again with the same run ID, then PauseCapture if paused, since the glasses
 * stop capturing when the link drops. If the glasses' camera stops during a run ([onCaptureStatus]
 * says [CameraFailure.AFTER_CAPTURING]), the next Resume sends StartCapture again with the same run ID
 * instead of ResumeCapture, since the glasses have stopped their camera and IMU.
 *
 * While connected, [tick] sends a ClockPing when one is due: the first [fastPings] 100 ms apart,
 * starting at the connection, then every [pingIntervalMs]. Each ping is stamped with [clock] (the
 * phone's elapsedRealtimeNanos) as the downlink writes it ([Downlink.sendStamped]), so time spent
 * queued isn't counted as time on the way to the glasses.
 *
 * A replay (TCP) gets the same messages and drops them. Thread-safe: commands come from the main
 * thread, the connection's comings and goings and the pongs from the input's thread, ticks from a
 * timer and the ping stamps from the downlink's writer.
 */
class GlassesSession(private val clock: () -> Long, val pingIntervalMs: Long = 1000, val fastPings: Int = 10) {

    /** What a CaptureStatus ERROR for the active run means. */
    enum class CameraFailure {
        NONE,

        /** The camera never started for this run: Start failed. */
        BEFORE_CAPTURING,

        /** The camera stopped after the run had captured (perhaps while restarting after a reconnect). */
        AFTER_CAPTURING,
    }

    private var downlink: Downlink? = null
    private var runId: String? = null
    private var settings: StreamSettings? = null
    private var paused = false

    /** Whether the glasses have reported CAPTURING for the active run, on any connection. */
    private var captured = false

    /** The glasses' camera stopped during the active run; the next Resume starts it again. */
    private var cameraFailed = false

    private var nextPingId = 0
    private var pingsThisConnection = 0
    private var nextPingAtNs = 0L

    /** This connection's pings as written and still unanswered: id to phone send time, oldest first, at most [MAX_OUTSTANDING_PINGS]. */
    private val outstanding = LinkedHashMap<Int, Long>()

    /** The run started and not yet stopped, whether or not the glasses are connected. */
    val activeRunId: String?
        @Synchronized get() = runId

    /** When the next ClockPing is due, on [clock]; null while disconnected. */
    val nextPingDueNs: Long?
        @Synchronized get() = if (downlink == null) null else nextPingAtNs

    @Synchronized
    fun onConnected(downlink: Downlink) {
        this.downlink = downlink
        pingsThisConnection = 0
        nextPingAtNs = clock()
        outstanding.clear()
        val id = runId ?: return
        downlink.send(StreamMessage.StartCapture(id, checkNotNull(settings)))
        cameraFailed = false
        if (paused) downlink.send(StreamMessage.PauseCapture(id))
    }

    @Synchronized
    fun onDisconnected() {
        downlink = null
        outstanding.clear()
    }

    @Synchronized
    fun start(runId: String, settings: StreamSettings) {
        this.runId = runId
        this.settings = settings
        paused = false
        captured = false
        cameraFailed = false
        downlink?.send(StreamMessage.StartCapture(runId, settings))
    }

    /** Pauses the active run. Nothing is sent if the glasses' camera has stopped: there is nothing to pause. */
    @Synchronized
    fun pause() {
        val id = runId ?: return
        if (paused) return
        paused = true
        if (!cameraFailed) downlink?.send(StreamMessage.PauseCapture(id))
    }

    /** Resumes the active run, or starts it again with the same run ID if the glasses' camera has stopped. */
    @Synchronized
    fun resume() {
        val id = runId ?: return
        if (!paused) return
        paused = false
        if (cameraFailed) {
            downlink?.send(StreamMessage.StartCapture(id, checkNotNull(settings)))
            cameraFailed = false
        } else {
            downlink?.send(StreamMessage.ResumeCapture(id))
        }
    }

    /** Ends the active run, if any. */
    @Synchronized
    fun stop() {
        val id = runId ?: return
        runId = null
        settings = null
        paused = false
        cameraFailed = false
        downlink?.send(StreamMessage.StopCapture(id))
    }

    /** Sends a ClockPing if one is due ([nextPingDueNs]). Does nothing while disconnected. */
    @Synchronized
    fun tick() {
        val link = downlink ?: return
        val now = clock()
        if (now < nextPingAtNs) return
        val id = nextPingId++
        link.sendStamped { StreamMessage.ClockPing(id, stampPing(id, link)) }
        pingsThisConnection++
        val intervalMs = if (pingsThisConnection < fastPings) FAST_PING_INTERVAL_MS else pingIntervalMs
        nextPingAtNs = now + intervalMs * NS_PER_MS
    }

    /**
     * On the downlink's writer, just before ping [id] is written on [link]: its send time, remembered for
     * the pong unless [link]'s connection has been replaced meanwhile.
     */
    @Synchronized
    private fun stampPing(id: Int, link: Downlink): Long {
        val now = clock()
        if (link !== downlink) return now
        outstanding[id] = now
        if (outstanding.size > MAX_OUTSTANDING_PINGS) outstanding.remove(outstanding.keys.first())
        return now
    }

    /**
     * The round trip [p] completes, received at [phoneRecvNs]; null if it doesn't answer a ping this
     * connection wrote and hasn't had answered yet, such as the pongs in a replayed glasses recording.
     */
    @Synchronized
    fun onPong(p: StreamMessage.ClockPong, phoneRecvNs: Long): ClockSample? {
        val sentNs = outstanding[p.pingId]
        if (sentNs == null || sentNs != p.phoneSendNs) return null
        outstanding.remove(p.pingId)
        return ClockSample(p.pingId, p.phoneSendNs, p.glassesRecvNs, p.glassesSendNs, phoneRecvNs)
    }

    /** Notes what the glasses report about capture, and what an ERROR for the active run means. */
    @Synchronized
    fun onCaptureStatus(s: StreamMessage.CaptureStatus): CameraFailure {
        if (s.runId != runId) return CameraFailure.NONE
        if (s.state == CaptureState.CAPTURING) captured = true
        if (s.state != CaptureState.ERROR) return CameraFailure.NONE
        if (!captured) return CameraFailure.BEFORE_CAPTURING
        cameraFailed = true
        return CameraFailure.AFTER_CAPTURING
    }

    companion object {
        const val FAST_PING_INTERVAL_MS = 100L

        /** Pings are forgotten beyond this many unanswered, for a sender that never answers (a replay). */
        const val MAX_OUTSTANDING_PINGS = 32

        private const val NS_PER_MS = 1_000_000L
        private val RUN_ID_TIME: DateTimeFormatter = DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss")

        /** A run ID: the time, then four random hex digits, e.g. "20261030-191500-a3f9". */
        fun newRunId(now: LocalDateTime, random: Random = Random.Default): String =
            "${now.format(RUN_ID_TIME)}-${"%04x".format(random.nextInt(0x10000))}"
    }
}
