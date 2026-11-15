package com.example.streamcore

import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference
import kotlin.concurrent.thread
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class FrameQueuePolicyTest {

    private var keyframeRequests = 0
    private val policy = FrameQueuePolicy(capacity = 3) { keyframeRequests++ }

    private val config = StreamMessage.Config(width = 320, height = 240, rotationDegrees = 0)
    private val codecConfig = StreamMessage.CodecConfig(byteArrayOf(1, 2, 3))

    @Test
    fun deliversMessagesInOrder() {
        val messages = listOf(config, codecConfig, keyframe(1), frame(2))
        messages.forEach(policy::offer)

        assertEquals(messages, drain())
        assertEquals(0, keyframeRequests)
    }

    @Test
    fun overflowWithNonKeyframeDropsBacklogAndRequestsKeyframe() {
        fillQueue()
        policy.offer(frame(4))

        assertEquals(emptyList<StreamMessage>(), drain())
        assertEquals(1, keyframeRequests)
    }

    @Test
    fun dropsFramesUntilKeyframeAfterOverflow() {
        fillQueue()
        policy.offer(frame(4))
        policy.offer(frame(5))
        policy.offer(frame(6))
        policy.offer(keyframe(7))
        policy.offer(frame(8))

        assertEquals(listOf(keyframe(7), frame(8)), drain())
        assertEquals("keyframe requested once, not per dropped frame", 1, keyframeRequests)
    }

    @Test
    fun overflowWithKeyframeKeepsItWithoutRequest() {
        fillQueue()
        policy.offer(keyframe(4))

        assertEquals(listOf(keyframe(4)), drain())
        assertEquals(0, keyframeRequests)
    }

    @Test
    fun configMessagesSurviveOverflow() {
        policy.offer(config)
        policy.offer(codecConfig)
        fillQueue()
        policy.offer(frame(4))

        assertEquals(listOf(config, codecConfig), drain())
    }

    @Test
    fun countsQueuedAndDroppedFrames() {
        policy.offer(config)
        fillQueue()
        assertEquals(3, policy.queuedFrameCount)
        assertEquals(0L, policy.droppedFrameCount)

        policy.offer(frame(4))
        policy.offer(frame(5))
        assertEquals(0, policy.queuedFrameCount)
        assertEquals("three queued, the arriving one, then one while awaiting a keyframe", 5L, policy.droppedFrameCount)

        policy.offer(keyframe(6))
        assertEquals(config, policy.poll())
        assertEquals(1, policy.queuedFrameCount)
        policy.poll()
        assertEquals(0, policy.queuedFrameCount)
        assertEquals(5L, policy.droppedFrameCount)
    }

    @Test
    fun takeReturnsQueuedMessage() {
        policy.offer(keyframe(1))

        assertEquals(keyframe(1), policy.take())
    }

    @Test
    fun closeReleasesBlockedTake() {
        val taken = AtomicReference<StreamMessage?>(keyframe(0))
        val finished = CountDownLatch(1)
        thread {
            taken.set(policy.take())
            finished.countDown()
        }

        policy.close()

        assertTrue("take() should return after close()", finished.await(2, TimeUnit.SECONDS))
        assertNull(taken.get())
    }

    @Test
    fun offersAfterCloseAreIgnored() {
        policy.close()
        policy.offer(keyframe(1))

        assertNull(policy.poll())
    }

    private fun fillQueue() {
        policy.offer(keyframe(1))
        policy.offer(frame(2))
        policy.offer(frame(3))
    }

    private fun drain(): List<StreamMessage> = generateSequence { policy.poll() }.toList()

    private fun keyframe(pts: Long) = StreamMessage.Frame(true, pts, byteArrayOf(pts.toByte()))

    private fun frame(pts: Long) = StreamMessage.Frame(false, pts, byteArrayOf(pts.toByte()))
}
