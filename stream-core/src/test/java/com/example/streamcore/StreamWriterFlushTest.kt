package com.example.streamcore

import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import org.junit.Assert.assertEquals
import org.junit.Test

/** When [StreamWriter] pushes bytes to its stream: after every message by default, or when told to. */
class StreamWriterFlushTest {

    /** Records flushes and holds the bytes written to it. */
    private class FlushCountingStream : ByteArrayOutputStream() {
        var flushes = 0

        override fun flush() {
            flushes++
        }
    }

    private val messages = listOf(
        StreamMessage.Config(640, 480, 0),
        StreamMessage.Frame(true, 33_333L, byteArrayOf(1, 2, 3)),
        StreamMessage.GlassesStats("""{"cpuApp":0.2}"""),
    )

    @Test
    fun writeFlushesEachMessageByDefault() {
        val stream = FlushCountingStream()
        val writer = StreamWriter(stream)

        messages.forEach { writer.write(it) }

        assertEquals(messages.size, stream.flushes)
        assertEquals(messages, readAll(stream))
    }

    @Test
    fun unflushedWritesGoOutTogetherOnFlush() {
        val stream = FlushCountingStream()
        val writer = StreamWriter(stream)

        messages.forEach { writer.write(it, flush = false) }
        assertEquals("nothing reaches the stream before the flush", 0, stream.size())

        writer.flush()

        assertEquals(1, stream.flushes)
        assertEquals("same bytes, same order", messages, readAll(stream))
    }

    private fun readAll(stream: ByteArrayOutputStream): List<StreamMessage> {
        val reader = StreamReader(ByteArrayInputStream(stream.toByteArray()))
        return generateSequence { reader.read() }.toList()
    }
}
