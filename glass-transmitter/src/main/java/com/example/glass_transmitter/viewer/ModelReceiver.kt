package com.example.glass_transmitter.viewer

import com.example.streamcore.ModelState
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.model.DecodedModel
import com.example.streamcore.model.PointCloudCodec

/** A model that arrived whole and checked out: the decoded points and what the viewer needs to place them. */
class ReceivedModel(
    val transferId: String,
    val model: DecodedModel,
    val boxMin: FloatArray,
    val boxMax: FloatArray,
    val up: FloatArray,
    val front: FloatArray,
    val sourceName: String,
)

/**
 * Assembles the point cloud the phone sends as a header, in-order chunks and an end message, entirely in
 * memory (nothing is written to storage). Every accepted chunk is acknowledged with the cumulative bytes
 * received in order, which is what lets the phone refill its send window. A duplicate or out-of-order
 * chunk is acknowledged with the current cumulative count too (its data is dropped), so the phone's
 * window can't stall on a lost ack. A chunk for an unknown transfer is ignored. An accepted header is
 * reported as progress 0, so the viewer opens only for a transfer that will be received.
 *
 * The transfer in flight can be dropped: [discard] when the viewer is closed during it (CLOSED goes to the
 * phone), [onDisconnected] when the link drops, and [checkStall] when nothing has arrived for it for
 * [STALL_NS] (the phone failed it with the link still up; FAILED goes to the phone). Later chunks and the
 * end for it are then ignored.
 *
 * Thread-safe: [onDownlink] runs on the link's read thread, [discard] and [checkStall] on the main thread. [send] and the
 * [listener] callbacks run on the calling thread, with the receiver's lock held; they must not block.
 */
class ModelReceiver(
    private val clock: () -> Long,
    private val send: (StreamMessage) -> Unit,
    private val listener: Listener,
) {

    interface Listener {
        fun onProgress(transferId: String, percent: Int)
        fun onModel(m: ReceivedModel)
        fun onFailed(transferId: String, reason: String)
    }

    private class Transfer(val header: StreamMessage.ModelHeader, var lastHeardNs: Long) {
        val payload = ByteArray(header.payloadBytes)
        var received = 0
    }

    private var current: Transfer? = null

    /** Handles [m] if it is a model header, chunk or end; returns true if it was consumed. */
    @Synchronized
    fun onDownlink(m: StreamMessage): Boolean {
        when (m) {
            is StreamMessage.ModelHeader -> onHeader(m)
            is StreamMessage.ModelChunk -> onChunk(m)
            is StreamMessage.ModelEnd -> onEnd(m)
            else -> return false
        }
        return true
    }

    /** Drops the transfer in flight, if any, and tells the phone it is CLOSED; returns its id. */
    @Synchronized
    fun discard(): String? {
        val t = current ?: return null
        current = null
        status(t.header.transferId, ModelState.CLOSED, t.received, "")
        return t.header.transferId
    }

    /**
     * Call regularly (about once a second): fails the transfer in flight if no chunk for it has arrived for
     * [STALL_NS]. The phone hears FAILED and the listener [Listener.onFailed]; returns its id, or null.
     */
    @Synchronized
    fun checkStall(): String? {
        val t = current ?: return null
        if (clock() - t.lastHeardNs < STALL_NS) return null
        current = null
        fail(t.header.transferId, t.received, FAILED_COPY)
        return t.header.transferId
    }

    /** The link dropped: forgets the transfer in flight, if any (nothing can be sent); returns its id. */
    @Synchronized
    fun onDisconnected(): String? {
        val t = current ?: return null
        current = null
        return t.header.transferId
    }

    private fun onHeader(h: StreamMessage.ModelHeader) {
        current = null
        val problem = when {
            h.pointCount !in 1..StreamProtocol.MAX_MODEL_POINTS -> "Unsupported model size"
            h.payloadBytes.toLong() != PointCloudCodec.BYTES_PER_POINT.toLong() * h.pointCount -> "Model size mismatch"
            h.encoding != StreamProtocol.MODEL_ENCODING_QUANTIZED -> "Unsupported model encoding"
            else -> null
        }
        if (problem != null) {
            fail(h.transferId, 0, problem)
            return
        }
        val nowNs = clock()
        current = Transfer(h, nowNs)
        status(h.transferId, ModelState.RECEIVING, 0, "", nowNs)
        listener.onProgress(h.transferId, 0)
    }

    private fun onChunk(c: StreamMessage.ModelChunk) {
        val t = current?.takeIf { it.header.transferId == c.transferId } ?: return
        val nowNs = clock()
        t.lastHeardNs = nowNs
        if (c.offset == t.received) {
            if (c.data.size > t.payload.size - t.received) {
                current = null
                fail(c.transferId, t.received, FAILED_COPY)
                return
            }
            System.arraycopy(c.data, 0, t.payload, t.received, c.data.size)
            t.received += c.data.size
            listener.onProgress(c.transferId, (t.received * 100L / t.payload.size).toInt())
        }
        // Accepted, duplicate or out of order: tell the phone how far the in-order bytes reach.
        status(c.transferId, ModelState.RECEIVING, t.received, "", nowNs)
    }

    private fun onEnd(e: StreamMessage.ModelEnd) {
        val t = current?.takeIf { it.header.transferId == e.transferId } ?: return
        current = null
        val h = t.header
        if (t.received != t.payload.size || PointCloudCodec.crc32(t.payload) != e.crc32) {
            fail(h.transferId, t.received, FAILED_COPY)
            return
        }
        val decoded = try {
            PointCloudCodec.decode(t.payload, h.pointCount, h.boxMin, h.boxMax)
        } catch (_: IllegalArgumentException) {
            fail(h.transferId, t.received, FAILED_COPY)
            return
        }
        status(h.transferId, ModelState.RECEIVED, t.received, "")
        listener.onModel(ReceivedModel(h.transferId, decoded, h.boxMin, h.boxMax, h.up, h.front, h.sourceName))
    }

    private fun fail(transferId: String, bytes: Int, reason: String) {
        status(transferId, ModelState.FAILED, bytes, reason)
        listener.onFailed(transferId, reason)
    }

    private fun status(transferId: String, state: ModelState, bytes: Int, reason: String, nowNs: Long = clock()) =
        send(StreamMessage.ModelStatus(transferId, state, bytes, nowNs, reason))

    companion object {
        /** How long a transfer in flight may go without a chunk before it fails. */
        const val STALL_NS = 15_000_000_000L

        private const val FAILED_COPY = "Model transfer failed. Send again from the phone."
    }
}
