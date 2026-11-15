package com.example.reconstruction.input

import com.example.streamcore.StreamMessage

/**
 * The way back to whatever is sending the stream, on the same connection: the glasses, or the Mac's
 * replay, which reads and drops what it gets. Thread-safe, and never blocks on the connection.
 */
fun interface Downlink {
    /** Queues [message] for sending; false, and it is dropped, if the connection has ended. */
    fun send(message: StreamMessage): Boolean

    /**
     * Like [send], with the message made by [make] just before it is written, on the writing thread, so
     * a time it carries is the time it left (a ClockPing's phone send time). [make] must be quick and
     * must not call back into the downlink. Unless the downlink overrides this, [make] runs at once.
     */
    fun sendStamped(make: () -> StreamMessage): Boolean = send(make())
}
