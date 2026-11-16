package com.example.reconstruction.logging

import com.example.reconstruction.glassesview.ModelSender
import com.example.reconstruction.glassesview.SendState
import com.example.reconstruction.link.ClockSample
import com.example.streamcore.StreamMessage
import org.json.JSONObject

/**
 * One send's log: turns what [ModelSender] reports into a [ViewLogger]'s files, and works out the
 * [ViewSummary] when the send ends. Whoever owns the sender passes on its [onState], [onEvent] and
 * [onViewerStats] calls (and the clock samples). The log finishes by itself when the sender returns to
 * Idle or fails ([finished] says so), or when [finish] is called (the app closing, or another send
 * starting).
 *
 * The send's [outcome][ViewSummary.outcome] is `placed` if the glasses ever reported PLACED; otherwise
 * `disconnected` for a failure because the link went ([SendState.Failed.GLASSES_DISCONNECTED]), `failed`
 * for any other failure, and `closed` when it was closed or ended without having been placed. The
 * phone's send time is from the first chunk's event to the last's (their details are phone nanoseconds).
 *
 * Times: [tapNs] is when the person tapped Send (phone clock); the recorder is made just before the sender
 * starts, so `prepareMs` is the tap to then (thinning and encoding the model). The sender's own transfer
 * time (its start to RECEIVED) is the link part; `transferMs` is that plus `prepareMs`, the tap to RECEIVED,
 * and `throughputKbps` is the payload over the link part only. `glassesReceiveMs` is the glasses' RECEIVED
 * time minus their first RECEIVING time (both on the glasses' clock, so no clock sync is involved), from
 * the glasses_received event. [clock] is the phone's clock in nanoseconds, which stamps the viewer stats.
 * Thread-safe; calls after the end are ignored.
 */
class ViewRecorder(
    private val logger: ViewLogger,
    private val transferId: String,
    private val sourceModel: String,
    private val sourcePoints: Int,
    private val pointsSent: Int,
    private val payloadBytes: Int,
    private val settings: JSONObject,
    tapNs: Long,
    private val clock: () -> Long,
) {
    /** From the tap to the send starting, in ns. */
    private val prepareNs = (clock() - tapNs).coerceAtLeast(0L)

    /** The sender's transfer time: its start to RECEIVED, in ms. */
    private var linkMs: Long? = null
    private var glassesReceiveMs: Double? = null
    private var firstChunkNs: Long? = null
    private var lastChunkNs: Long? = null
    private var placed = false
    private var failure: String? = null

    /** Written holding this lock, read without it. */
    @Volatile private var over = false

    /** Whether the log has been finished, by the send's end or by [finish]. */
    val finished: Boolean get() = over

    /** The sender's state: Idle (after being closed) and Failed end the log. */
    @Synchronized
    fun onState(s: SendState) {
        if (over) return
        when (s) {
            is SendState.OnGlasses -> if (linkMs == null) linkMs = s.transferMs
            SendState.Placed -> placed = true
            is SendState.Failed -> {
                failure = s.reason
                end()
            }
            SendState.Idle -> end()
            else -> Unit
        }
    }

    /** One of the sender's events (see [ModelSender.Listener.onEvent]). */
    @Synchronized
    fun onEvent(name: String, detail: String) {
        if (over) return
        logger.event(name, detail)
        when (name) {
            "first_chunk" -> firstChunkNs = detail.toLongOrNull()
            "last_chunk" -> lastChunkNs = detail.toLongOrNull()
            "placed" -> placed = true
            "glasses_received" -> if (glassesReceiveMs == null) glassesReceiveMs = receiveMs(detail)
        }
    }

    /** The glasses' once-a-second render stats. */
    @Synchronized
    fun onViewerStats(s: StreamMessage.ViewerStats) {
        if (over) return
        logger.renderFps(clock(), s)
    }

    /** A clock-sync sample, taken while the send is logged. */
    fun clockSample(s: ClockSample) {
        // Reads the volatile flag, not taking this lock: the sample's thread must not wait for the main thread.
        if (!finished) logger.clockSample(s)
    }

    /** Ends the log with what is known now. Does nothing once it has ended. */
    @Synchronized
    fun finish() {
        if (!over) end()
    }

    /** Holding this. */
    private fun end() {
        over = true
        val ms = linkMs
        val first = firstChunkNs
        val last = lastChunkNs
        val reason = failure
        logger.finish(
            ViewSummary(
                transferId = transferId,
                sourceModel = sourceModel,
                sourcePoints = sourcePoints,
                pointsSent = pointsSent,
                payloadBytes = payloadBytes,
                prepareMs = prepareNs / NS_PER_MS_LONG,
                transferMs = ms?.let { (prepareNs + it * NS_PER_MS_LONG) / NS_PER_MS_LONG },
                glassesReceiveMs = glassesReceiveMs,
                phoneSendMs = if (first != null && last != null) (last - first) / NS_PER_MS else null,
                throughputKbps = if (ms != null && ms > 0) payloadBytes * BITS_PER_BYTE / ms else null,
                settings = settings,
                outcome = when {
                    placed -> "placed"
                    reason == SendState.Failed.GLASSES_DISCONNECTED -> "disconnected"
                    reason != null -> "failed"
                    else -> "closed"
                },
            ),
        )
    }

    /** The glasses' receiving time in ms from a glasses_received event's detail; null without both glasses times. */
    private fun receiveMs(detail: String): Double? {
        val received = GLASSES_NS.find(detail)?.groupValues?.get(1)?.toLongOrNull()
        val first = FIRST_RECEIVING_NS.find(detail)?.groupValues?.get(1)?.toLongOrNull()
        if (received == null || first == null || received < first) return null
        return (received - first) / NS_PER_MS
    }

    private companion object {
        const val NS_PER_MS = 1e6
        const val NS_PER_MS_LONG = 1_000_000L
        val GLASSES_NS = Regex("""(?:^| )glassesNs=(-?\d+)""")
        val FIRST_RECEIVING_NS = Regex("""firstReceivingGlassesNs=(-?\d+)""")

        /** Bits sent per millisecond is kilobits per second. */
        const val BITS_PER_BYTE = 8.0
    }
}
