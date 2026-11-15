package com.example.reconstruction.input

import com.example.reconstruction.video.DecodedFrame
import com.example.reconstruction.video.FrameSink
import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class StreamSessionTest {
    private class FakeSink : FrameSink {
        var decoded = 0
        var closed = false
        override fun decode(frame: StreamMessage.Frame): Boolean {
            decoded++
            return true
        }
        override fun close() {
            closed = true
        }
    }

    private class Listener : InputListener {
        val infos = mutableListOf<InputInfo>()
        override fun onConnected(connection: String) = Unit
        override fun onDisconnected(reason: String) = Unit
        override fun onInfo(info: InputInfo) {
            infos += info
        }
        override fun onPose(pose: StreamMessage.CameraPose) = Unit
        override fun onFrame(frame: DecodedFrame) = Unit
    }

    private val sinks = mutableListOf<FakeSink>()
    private var nowMs = 10_000L
    private val listener = Listener()
    private val session = StreamSession(listener, { _, _, _ -> FakeSink().also { sinks += it } }, { nowMs })

    private val config = StreamMessage.Config(640, 480, 0)
    private val codecConfig = StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67, 0, 0, 0, 1, 0x68))
    private val intrinsics = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)
    private val pose = StreamMessage.CameraPose(0L, 0f, 0f, 0f, 1f, 0f, 0f, 0f, Tracking.GOOD)
    private fun keyframe(t: Long = 0L) = StreamMessage.Frame(true, t, byteArrayOf(0, 0, 1, 0x65))

    @Test
    fun statusNoPosesAfterConfigOnly() {
        session.handle(config)
        assertEquals(InputStatus.NO_POSES, session.status)
    }

    @Test
    fun statusReadyAfterIntrinsicsAndPose() {
        session.handle(config)
        session.handle(intrinsics)
        assertEquals(InputStatus.NO_POSES, session.status)
        session.handle(pose)
        assertEquals(InputStatus.READY, session.status)
        assertEquals(intrinsics, listener.infos.last().intrinsics)
    }

    @Test
    fun posesWithoutIntrinsicsAreStillNoPoses() {
        session.handle(config)
        session.handle(pose)
        assertEquals(InputStatus.NO_POSES, session.status)
        session.handle(intrinsics)
        assertEquals(InputStatus.READY, session.status)
    }

    @Test
    fun framesBeforeCodecConfigAreDropped() {
        session.handle(config)
        session.handle(keyframe())
        assertTrue(sinks.isEmpty())
        session.handle(codecConfig)
        session.handle(keyframe(33_333))
        assertEquals(1, sinks.size)
        assertEquals(1, sinks[0].decoded)
    }

    @Test
    fun newConfigRecreatesDecoder() {
        session.handle(config)
        session.handle(codecConfig)
        session.handle(keyframe())
        session.handle(StreamMessage.Config(320, 240, 0))
        session.handle(codecConfig)
        session.handle(keyframe(33_333))
        assertEquals(2, sinks.size)
        assertTrue("the old decoder is closed", sinks[0].closed)
        assertEquals(1, sinks[1].decoded)
    }

    @Test
    fun noPosesForMsCountsFromConfig() {
        session.handle(config)
        nowMs += 2_500
        assertEquals(2_500L, session.noPosesForMs)
        session.handle(intrinsics)
        session.handle(pose)
        assertEquals(0L, session.noPosesForMs)
    }

    @Test
    fun closeReleasesDecoderAndDisconnects() {
        session.handle(config)
        session.handle(codecConfig)
        session.handle(keyframe())
        session.close()
        assertTrue(sinks.single().closed)
        assertEquals(InputStatus.DISCONNECTED, session.status)
    }
}
