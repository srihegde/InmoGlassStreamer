package com.example.streamcore

import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock

/**
 * Sits between the encoder and the Bluetooth writer on the glasses and keeps the stream live.
 *
 * At most [capacity] frames wait to be sent. When a frame arrives and the queue is already full,
 * the queued frames are dropped. If the arriving frame is a keyframe, sending resumes from it.
 * Otherwise it is dropped too, a keyframe is requested once, and frames are discarded until a
 * keyframe arrives. [StreamMessage.Config] and [StreamMessage.CodecConfig] are never dropped.
 *
 * The encoder thread calls [offer]; the writer thread calls [take].
 */
class FrameQueuePolicy(
    private val capacity: Int = StreamProtocol.MAX_QUEUED_FRAMES,
    private val requestKeyframe: () -> Unit,
) {

    private val lock = ReentrantLock()
    private val available = lock.newCondition()
    private val queue = ArrayDeque<StreamMessage>()
    private var queuedFrames = 0
    private var awaitingKeyframe = false
    private var closed = false
    private var droppedFrames = 0L

    /** Frames waiting to be sent. */
    val queuedFrameCount: Int get() = lock.withLock { queuedFrames }

    /** Frames dropped so far under the rules above. [close] discarding the queue doesn't count. */
    val droppedFrameCount: Long get() = lock.withLock { droppedFrames }

    fun offer(message: StreamMessage) {
        val shouldRequestKeyframe = lock.withLock {
            if (closed) return
            val request = if (message is StreamMessage.Frame) {
                enqueueFrame(message)
            } else {
                queue.addLast(message)
                false
            }
            available.signal()
            request
        }
        // Outside the lock, because the encoder may call straight back into this queue.
        if (shouldRequestKeyframe) requestKeyframe()
    }

    /** The next message, or null when nothing is queued. Does not wait. */
    fun poll(): StreamMessage? = lock.withLock { if (closed) null else dequeue() }

    /** Waits for the next message. Returns null once [close] has been called. */
    fun take(): StreamMessage? = lock.withLock {
        while (queue.isEmpty() && !closed) available.await()
        if (closed) null else dequeue()
    }

    /** Discards everything queued and wakes a waiting [take]. Later offers are ignored. */
    fun close() {
        lock.withLock {
            closed = true
            queue.clear()
            queuedFrames = 0
            available.signalAll()
        }
    }

    /** Queues [frame] under the drop rules. Returns true when a keyframe should be requested. */
    private fun enqueueFrame(frame: StreamMessage.Frame): Boolean {
        if (awaitingKeyframe) {
            if (!frame.isKeyframe) {
                droppedFrames++
                return false
            }
            awaitingKeyframe = false
        }
        if (queuedFrames >= capacity) {
            queue.removeAll { it is StreamMessage.Frame }
            droppedFrames += queuedFrames
            queuedFrames = 0
            if (!frame.isKeyframe) {
                droppedFrames++
                awaitingKeyframe = true
                return true
            }
        }
        queue.addLast(frame)
        queuedFrames++
        return false
    }

    private fun dequeue(): StreamMessage? {
        val message = queue.removeFirstOrNull() ?: return null
        if (message is StreamMessage.Frame) queuedFrames--
        return message
    }
}
