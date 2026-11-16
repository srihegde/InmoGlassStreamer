package com.example.reconstruction.link

import android.util.Log
import com.example.reconstruction.input.Downlink
import com.example.reconstruction.session.GlassesSession
import com.example.streamcore.StreamMessage
import java.io.Closeable
import java.util.concurrent.Executors
import java.util.concurrent.RejectedExecutionException
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.ScheduledFuture
import java.util.concurrent.TimeUnit
import kotlin.math.min

/**
 * The link to the glasses, apart from what to capture. Each connection's downlink goes to [glasses],
 * metered into [meter], and while it is up a timer sends the clock pings ([GlassesSession.tick]) and
 * passes a [meter] snapshot to [onSnapshot] every [snapshotPeriodNs] (logged at debug level unless
 * told otherwise), and once more for the last part period when the connection ends or [snapshotNow] is
 * called (a run's log ending). The timer wakes only when a ping or a snapshot is due. [clock] is the
 * phone's elapsedRealtimeNanos.
 *
 * The round trips go into [clockOffset], which starts afresh with each connection: the glasses' clock
 * may have restarted in between (a reboot), and samples from before would mix two clocks.
 *
 * Connections are told apart by their downlink, so the end of one that has already been replaced
 * changes nothing. Thread-safe. [close] stops the timer for good.
 */
class GlassesLink(
    private val glasses: GlassesSession,
    private val clock: () -> Long,
    val snapshotPeriodNs: Long = 1_000_000_000L,
    private val onSnapshot: (LinkSnapshot) -> Unit = { logSnapshot(it) },
    private val timer: ScheduledExecutorService = Executors.newSingleThreadScheduledExecutor { Thread(it, "glasses-link") },
) : Closeable {

    /** What crosses the link, both ways. */
    val meter = LinkMeter(clock)

    /** The current connection's clock offset estimate (glasses = phone + offset); a new one with each connection. */
    @Volatile var clockOffset = ClockOffsetEstimator()
        private set

    // Guarded by this.
    private var current: Downlink? = null
    private var metered: Downlink? = null // current, metered
    private var wake: ScheduledFuture<*>? = null
    private var nextSnapshotNs = 0L
    private var lastFailureLoggedNs: Long? = null
    private var failuresNotLogged = 0

    /** Whether a connection is up. */
    val connected: Boolean
        @Synchronized get() = current != null

    /** The connection's downlink, metered into [meter]; null while no connection is up. */
    val downlink: Downlink?
        @Synchronized get() = metered

    /** Whether the timer is set to wake; false once the connection has ended. */
    internal val timerSet: Boolean
        @Synchronized get() = wake != null

    @Synchronized
    fun onDownlinkOpened(downlink: Downlink) {
        wake?.cancel(false)
        current = downlink
        val m = Metered(downlink)
        metered = m
        meter.snapshot() // the first period starts with the connection
        nextSnapshotNs = clock() + snapshotPeriodNs
        // The session forgets the old connection's pings first, so no pong of theirs reaches the new estimate.
        glasses.onConnected(m)
        clockOffset = ClockOffsetEstimator()
        schedule(0L)
    }

    /**
     * Takes the connection's last snapshot. Does nothing unless [downlink] is the current connection's;
     * returns whether it was.
     */
    fun onDownlinkClosed(downlink: Downlink): Boolean {
        val last = synchronized(this) {
            if (downlink !== current) return false
            current = null
            metered = null
            glasses.onDisconnected()
            wake?.cancel(false)
            wake = null
            meter.snapshot()
        }
        pass(last)
        return true
    }

    /**
     * Passes on a snapshot of what crossed the link since the last one, now, for a run's log that is about
     * to end; the periodic snapshots carry on. Does nothing without a connection: its end took the last one.
     */
    fun snapshotNow() {
        val s = synchronized(this) {
            if (current == null) return
            nextSnapshotNs = clock() + snapshotPeriodNs
            meter.snapshot()
        }
        pass(s)
    }

    /** A message arrived from the glasses. */
    fun onUplink(m: StreamMessage) {
        WireSize.of(m)?.let { meter.onUplink(it.type, it.bytes) }
        if (m is StreamMessage.Frame) meter.onFrameArrived(m.presentationTimeUs)
    }

    /** A round trip from this connection; logged at debug level. */
    fun onClockSample(s: ClockSample) {
        val estimator = clockOffset
        estimator.add(s)
        Log.d(
            TAG,
            "ClockSample ${s.pingId}: rtt ${s.rttNs / NS_PER_MS} ms, offset ${s.offsetNs} ns; " +
                "estimate ${estimator.offsetNs} ns, rtt ${estimator.rttNs?.let { it / NS_PER_MS }} ms",
        )
    }

    override fun close() {
        synchronized(this) {
            current = null
            metered = null
            wake?.cancel(false)
            wake = null
        }
        timer.shutdownNow()
    }

    /** Holding this: wakes in [delayNs] for the current connection. */
    private fun schedule(delayNs: Long) {
        val link = current ?: return
        if (timer.isShutdown) return
        wake = try {
            timer.schedule({ onWake(link) }, delayNs, TimeUnit.NANOSECONDS)
        } catch (e: RejectedExecutionException) {
            // close() shut the timer down after the check above.
            null
        }
    }

    private fun onWake(link: Downlink) {
        var snapshot: LinkSnapshot? = null
        synchronized(this) {
            // A wake for a connection that has ended or been replaced.
            if (link !== current) return
            try {
                glasses.tick()
                val now = clock()
                if (now >= nextSnapshotNs) {
                    nextSnapshotNs = now + snapshotPeriodNs
                    snapshot = meter.snapshot()
                }
            } catch (e: RuntimeException) {
                // The next wake must still come; a tick that keeps failing is logged once a second at most.
                logFailure(e)
            }
            val dueNs = min(glasses.nextPingDueNs ?: Long.MAX_VALUE, nextSnapshotNs)
            schedule((dueNs - clock()).coerceAtLeast(MIN_WAKE_NS))
        }
        snapshot?.let(::pass)
    }

    /** Holding this. */
    private fun logFailure(e: RuntimeException) {
        val now = clock()
        val last = lastFailureLoggedNs
        if (last != null && now - last < FAILURE_LOG_PERIOD_NS) {
            failuresNotLogged++
            return
        }
        val skipped = if (failuresNotLogged > 0) " ($failuresNotLogged more since the last report)" else ""
        Log.e(TAG, "The link timer failed$skipped", e)
        lastFailureLoggedNs = now
        failuresNotLogged = 0
    }

    private fun pass(s: LinkSnapshot) {
        try {
            onSnapshot(s)
        } catch (e: RuntimeException) {
            Log.e(TAG, "Couldn't pass on the link snapshot", e)
        }
    }

    /** Counts what goes down the link once it is written. */
    private inner class Metered(private val raw: Downlink) : Downlink {
        override fun send(message: StreamMessage): Boolean = raw.send(message).also { sent -> if (sent) count(message) }

        override fun sendStamped(make: () -> StreamMessage): Boolean = raw.sendStamped { make().also(::count) }

        private fun count(m: StreamMessage) {
            WireSize.of(m)?.let { meter.onDownlink(it.type, it.bytes) }
        }
    }

    companion object {
        private const val TAG = "GlassesLink"
        private const val NS_PER_MS = 1e6

        /** The shortest wait between wakes, so a failing tick can't spin. */
        private const val MIN_WAKE_NS = 1_000_000L

        /** A tick that keeps failing is logged at most this often. */
        private const val FAILURE_LOG_PERIOD_NS = 1_000_000_000L

        /** Logs [s] at debug level: what a link does with its snapshots unless told otherwise. */
        fun logSnapshot(s: LinkSnapshot) {
            Log.d(
                TAG,
                "Link over ${s.periodNs / NS_PER_MS} ms: ${s.frames} frames, up ${s.upBytes} B in ${s.upMessages}, " +
                    "down ${s.downBytes} B in ${s.downMessages}, longest frame gap ${s.maxGapMs} ms",
            )
        }
    }
}
