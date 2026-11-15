package com.example.reconstruction.link

import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamWriter
import java.io.OutputStream

/**
 * A message's wire type and size on the wire, header included, for [LinkMeter]. Found by encoding the
 * message as [StreamWriter] does, into a sink that keeps only the first byte and the count, so the
 * figures can't drift from the format. Thread-safe.
 */
object WireSize {
    data class Measure(val type: Int, val bytes: Int)

    private class Counter : OutputStream() {
        var type = -1
        var bytes = 0

        override fun write(b: Int) {
            if (bytes == 0) type = b and 0xFF
            bytes++
        }

        override fun write(b: ByteArray, off: Int, len: Int) {
            if (len > 0 && bytes == 0) type = b[off].toInt() and 0xFF
            bytes += len
        }
    }

    private val counter = Counter()
    private val writer = StreamWriter(counter)

    /** [m]'s type and framed size, or null for a message the writer refuses. */
    @Synchronized
    fun of(m: StreamMessage): Measure? {
        counter.type = -1
        counter.bytes = 0
        try {
            writer.write(m)
        } catch (e: IllegalArgumentException) {
            return null
        }
        return Measure(counter.type, counter.bytes)
    }
}
