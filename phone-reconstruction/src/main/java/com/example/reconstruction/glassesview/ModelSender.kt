package com.example.reconstruction.glassesview

import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.input.Downlink
import com.example.streamcore.ModelState
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.model.EncodedModel

/** Where sending a model to the glasses, and showing it there, has got to. */
sealed interface SendState {
    object Idle : SendState {
        override fun toString() = "Idle"
    }

    /** [percent] of the payload is acknowledged by the glasses; [etaS] seconds are left, or null until the rate is known. */
    data class Sending(val percent: Int, val etaS: Int?) : SendState

    /** The glasses hold all [points] points, [transferMs] after the send started (phone clock). */
    data class OnGlasses(val points: Int, val transferMs: Long) : SendState

    object Placing : SendState {
        override fun toString() = "Placing"
    }

    object Placed : SendState {
        override fun toString() = "Placed"
    }

    object TrackingLost : SendState {
        override fun toString() = "TrackingLost"
    }

    data class Failed(val reason: String) : SendState {
        companion object {
            /** The reason when the link to the glasses went away (or a write to it failed). */
            const val GLASSES_DISCONNECTED = "Glasses disconnected"
        }
    }
}

/**
 * Sends one encoded model to the glasses: a header, the payload in [StreamProtocol.MODEL_CHUNK_BYTES]
 * chunks, then the end with the CRC. The [Downlink] queue drops messages when full, so no more than
 * [StreamProtocol.MODEL_WINDOW_CHUNKS] chunks are in flight: the glasses acknowledge every chunk with a
 * RECEIVING status that carries the bytes so far, and each acknowledgement lets more chunks go. The rest
 * of the glasses' statuses move [SendState] on. Times come from [clock] in nanoseconds.
 *
 * Every method takes one lock, and [listener] is called after it is released, so a listener may call back in.
 * A transfer's id is kept, even after it fails, until [close], a CLOSED status or the next [start], so the
 * viewer on the glasses can still be closed.
 */
class ModelSender(private val clock: () -> Long, private val listener: Listener) {

    interface Listener {
        fun onState(s: SendState)

        /**
         * A named moment, for the log: send_started, first_chunk, last_chunk, glasses_received, placed,
         * adjust_done, tracking_lost, failed or viewer_closed. For first_chunk and last_chunk the detail is
         * the phone clock in nanoseconds, so the time spent sending is the difference of the two. For
         * glasses_received it is `transferMs=<n> glassesNs=<n> firstReceivingGlassesNs=<n>`: the transfer
         * time since the send started, the glasses' clock in the RECEIVED status, and in the first RECEIVING
         * status (left out if there was none), so their difference is the glasses' own receiving time.
         */
        fun onEvent(name: String, detail: String)

        /** The glasses' once-a-second render stats for the current transfer. */
        fun onViewerStats(s: StreamMessage.ViewerStats)
    }

    private val lock = Any()

    private var id: String? = null
    private var model: EncodedModel? = null
    private var downlink: Downlink? = null
    private var state: SendState = SendState.Idle

    private var startNs = 0L
    private var sentBytes = 0
    private var ackedBytes = 0
    private var endSent = false
    private var lastProgressNs = 0L
    private var firstAckNs = 0L
    private var firstAckBytes = 0
    private var ackCount = 0
    private var placedSeen = false

    /** The glasses' clock in the first RECEIVING status of this transfer; null until one arrives. */
    private var firstReceivingGlassesNs: Long? = null

    /** The current transfer's id; null when idle. */
    val transferId: String? get() = synchronized(lock) { id }

    /**
     * Starts sending [model], dropping any transfer under way (its late statuses are ignored). [up] and
     * [front] are made unit length for the header. [sourceName] is the model's file name.
     */
    fun start(transferId: String, model: EncodedModel, up: Vec3, front: Vec3, sourceName: String, downlink: Downlink) {
        val calls = Calls()
        synchronized(lock) {
            id = transferId
            this.model = model
            this.downlink = downlink
            startNs = clock()
            lastProgressNs = startNs
            sentBytes = 0
            ackedBytes = 0
            endSent = false
            firstAckNs = 0L
            firstAckBytes = 0
            ackCount = 0
            placedSeen = false
            firstReceivingGlassesNs = null
            state = SendState.Idle
            setState(SendState.Sending(0, null), calls)
            calls.event("send_started", "points=${model.pointCount} bytes=${model.payload.size}")

            val header = StreamMessage.ModelHeader(
                transferId = transferId,
                pointCount = model.pointCount,
                payloadBytes = model.payload.size,
                boxMin = model.boxMin.copyOf(),
                boxMax = model.boxMax.copyOf(),
                up = unit(up),
                front = unit(front),
                encoding = StreamProtocol.MODEL_ENCODING_QUANTIZED,
                sourceName = sourceName,
            )
            if (!downlink.send(header)) fail(SendState.Failed.GLASSES_DISCONNECTED, calls) else pump(calls)
        }
        calls.run()
    }

    /** A status from the glasses; ones for another transfer are ignored. */
    fun onStatus(s: StreamMessage.ModelStatus) {
        val calls = Calls()
        synchronized(lock) {
            if (s.transferId != id || !isActive()) return
            when (s.state) {
                ModelState.RECEIVING -> {
                    if (firstReceivingGlassesNs == null) firstReceivingGlassesNs = s.glassesNs
                    onAck(s.bytes, calls)
                }
                ModelState.RECEIVED -> {
                    val ms = (clock() - startNs) / NS_PER_MS
                    setState(SendState.OnGlasses(model?.pointCount ?: 0, ms), calls)
                    val first = firstReceivingGlassesNs?.let { " firstReceivingGlassesNs=$it" } ?: ""
                    calls.event("glasses_received", "transferMs=$ms glassesNs=${s.glassesNs}$first")
                }
                ModelState.PLACING -> setState(SendState.Placing, calls)
                ModelState.PLACED -> {
                    // A later PLACED ends an adjustment (Locked → Adjust sends nothing, so it may follow
                    // PLACED), except the one re-sent when tracking recovers.
                    val recovered = state == SendState.TrackingLost
                    setState(SendState.Placed, calls)
                    if (!placedSeen) {
                        placedSeen = true
                        calls.event("placed", "")
                    } else if (!recovered) {
                        calls.event("adjust_done", "")
                    }
                }
                ModelState.TRACKING_LOST -> {
                    if (state != SendState.TrackingLost) calls.event("tracking_lost", "")
                    setState(SendState.TrackingLost, calls)
                }
                ModelState.FAILED -> fail(s.reason, calls)
                ModelState.CLOSED -> {
                    calls.event("viewer_closed", "")
                    reset()
                    setState(SendState.Idle, calls)
                }
            }
        }
        calls.run()
    }

    /** The glasses' render stats; passed on if they belong to the current transfer. */
    fun onViewerStats(s: StreamMessage.ViewerStats) {
        val mine = synchronized(lock) { s.transferId == id && isActive() }
        if (mine) listener.onViewerStats(s)
    }

    /**
     * Call regularly (about once a second): fails the transfer if the glasses have not acknowledged for
     * [ACK_TIMEOUT_NS], and tells them to close the viewer, so they don't wait on the rest of it.
     */
    fun tick() {
        val calls = Calls()
        synchronized(lock) {
            if (state is SendState.Sending && clock() - lastProgressNs >= ACK_TIMEOUT_NS) {
                id?.let { downlink?.send(StreamMessage.CloseViewer(it)) }
                fail("Glasses stopped answering", calls)
            }
        }
        calls.run()
    }

    /** Tells the glasses to close the viewer (if there is a transfer and a [downlink]) and returns to idle. */
    fun close(downlink: Downlink?) {
        val calls = Calls()
        synchronized(lock) {
            val current = id
            if (current != null) {
                downlink?.send(StreamMessage.CloseViewer(current))
                calls.event("viewer_closed", "")
            }
            reset()
            setState(SendState.Idle, calls)
        }
        calls.run()
    }

    /** The link to the glasses has gone: a transfer that is not finished or closed fails. */
    fun onDisconnected() {
        val calls = Calls()
        synchronized(lock) {
            if (isActive()) fail(SendState.Failed.GLASSES_DISCONNECTED, calls)
        }
        calls.run()
    }

    // Everything below is called with the lock held.

    private fun isActive() = id != null && state != SendState.Idle && state !is SendState.Failed

    private fun onAck(bytes: Int, calls: Calls) {
        if (state !is SendState.Sending) return
        val acked = bytes.coerceAtMost(sentBytes)
        if (acked <= ackedBytes) return
        val now = clock()
        if (ackCount == 0) {
            firstAckNs = now
            firstAckBytes = acked
        }
        ackCount++
        ackedBytes = acked
        lastProgressNs = now
        setState(SendState.Sending(percent(), eta(now)), calls)
        pump(calls)
    }

    private fun percent(): Int {
        val total = model?.payload?.size ?: return 0
        return if (total == 0) 100 else (ackedBytes.toLong() * 100 / total).toInt()
    }

    /** Seconds left at the rate since the first acknowledgement; null until two acknowledgements and a measurable rate. */
    private fun eta(now: Long): Int? {
        val total = model?.payload?.size ?: return null
        if (ackedBytes >= total) return 0
        val elapsed = now - firstAckNs
        val bytes = ackedBytes - firstAckBytes
        if (ackCount < 2 || elapsed <= 0 || bytes <= 0) return null
        val remainingNs = (total - ackedBytes).toDouble() * elapsed / bytes
        return Math.ceil(remainingNs / NS_PER_S).toInt()
    }

    /** Sends chunks while the window has room, then the end once the last chunk has gone. */
    private fun pump(calls: Calls) {
        val m = model ?: return
        val out = downlink ?: return
        val current = id ?: return
        val window = StreamProtocol.MODEL_WINDOW_CHUNKS * StreamProtocol.MODEL_CHUNK_BYTES
        val size = m.payload.size
        while (sentBytes < size && sentBytes - ackedBytes < window) {
            val end = minOf(sentBytes + StreamProtocol.MODEL_CHUNK_BYTES, size)
            if (!out.send(StreamMessage.ModelChunk(current, sentBytes, m.payload.copyOfRange(sentBytes, end)))) {
                fail(SendState.Failed.GLASSES_DISCONNECTED, calls)
                return
            }
            if (sentBytes == 0) calls.event("first_chunk", clock().toString())
            sentBytes = end
            if (sentBytes == size) calls.event("last_chunk", clock().toString())
        }
        if (sentBytes == size && !endSent) {
            endSent = true
            if (!out.send(StreamMessage.ModelEnd(current, m.crc32))) fail(SendState.Failed.GLASSES_DISCONNECTED, calls)
        }
    }

    private fun fail(reason: String, calls: Calls) {
        downlink = null
        model = null
        calls.event("failed", reason)
        setState(SendState.Failed(reason), calls)
    }

    /** Forgets the transfer; the state is set by the caller. */
    private fun reset() {
        id = null
        model = null
        downlink = null
    }

    private fun setState(new: SendState, calls: Calls) {
        if (new == state) return
        state = new
        calls.state(new)
    }

    private fun unit(v: Vec3): FloatArray {
        val n = v.normalized()
        return floatArrayOf(n.x.toFloat(), n.y.toFloat(), n.z.toFloat())
    }

    /** Listener calls collected under the lock and made after it is released. */
    private inner class Calls {
        private val pending = ArrayList<() -> Unit>()

        fun state(s: SendState) {
            pending += { listener.onState(s) }
        }

        fun event(name: String, detail: String) {
            pending += { listener.onEvent(name, detail) }
        }

        fun run() = pending.forEach { it() }
    }

    private companion object {
        const val NS_PER_MS = 1_000_000L
        const val NS_PER_S = 1_000_000_000.0
        const val ACK_TIMEOUT_NS = 10_000_000_000L
    }
}
