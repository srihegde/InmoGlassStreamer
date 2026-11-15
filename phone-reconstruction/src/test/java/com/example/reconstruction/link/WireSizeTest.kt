package com.example.reconstruction.link

import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamWriter
import java.io.ByteArrayOutputStream
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class WireSizeTest {
    private fun encoded(m: StreamMessage): ByteArray = ByteArrayOutputStream().also { StreamWriter(it).write(m) }.toByteArray()

    @Test
    fun typeAndFramedSizeAreWhatTheWriterWrites() {
        val messages = listOf(
            StreamMessage.Config(640, 480, 0),
            StreamMessage.Frame(true, 33_333, ByteArray(20_000)),
            StreamMessage.ImuBatch(List(3) { ImuSample(ImuKind.ACCEL, it.toLong(), 0f, 9.8f, 0f) }),
            StreamMessage.ClockPing(1, 2),
            StreamMessage.DeviceInfo("{\"imu\":true}"),
        )
        for (m in messages) {
            val bytes = encoded(m)
            assertEquals(m.toString(), WireSize.Measure(bytes[0].toInt() and 0xFF, bytes.size), WireSize.of(m))
        }
        assertEquals(1, WireSize.of(messages[0])!!.type)
        assertEquals(18, WireSize.of(messages[0])!!.bytes)
    }

    @Test
    fun aMessageTheWriterRefusesHasNoSize() {
        assertNull(WireSize.of(StreamMessage.ImuBatch(emptyList())))
    }
}
