package com.example.reconstruction.link

import com.example.reconstruction.input.Downlink
import com.example.reconstruction.session.GlassesSession
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import java.util.concurrent.ScheduledFuture
import java.util.concurrent.ScheduledThreadPoolExecutor
import java.util.concurrent.TimeUnit
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class GlassesLinkTest {
    /** Keeps what it is given. */
    private class FakeDownlink : Downlink {
        val sent = mutableListOf<StreamMessage>()
        override fun send(message: StreamMessage): Boolean {
            sent += message
            return true
        }
        val pings: List<StreamMessage.ClockPing> get() = sent.filterIsInstance<StreamMessage.ClockPing>()
    }

    /** Keeps the wakes asked for, to be run by hand on the test's clock; the futures it returns never fire. */
    private class ManualTimer : ScheduledThreadPoolExecutor(1) {
        val pending = ArrayDeque<Pair<Long, Runnable>>()
        val delaysMs = mutableListOf<Long>()

        /** Refuses every wake, as a timer shut down after the link checked it does. */
        @Volatile var rejecting = false

        override fun isShutdown(): Boolean = if (rejecting) false else super.isShutdown()

        override fun schedule(command: Runnable, delay: Long, unit: TimeUnit): ScheduledFuture<*> {
            if (rejecting) throw java.util.concurrent.RejectedExecutionException("shut down")
            pending.addLast(unit.toNanos(delay) to command)
            delaysMs += unit.toMillis(delay)
            return super.schedule({}, 1, TimeUnit.DAYS)
        }
    }

    private var nowNs = 3_000_000_000L
    private val timer = ManualTimer()
    private val snapshots = mutableListOf<LinkSnapshot>()
    private val glasses = GlassesSession({ nowNs })
    private val link = GlassesLink(glasses, { nowNs }, onSnapshot = { snapshots += it }, timer = timer)

    @After
    fun close() = link.close()

    /** Runs the next wake at its time. */
    private fun wake() {
        val (delayNs, task) = timer.pending.removeFirst()
        nowNs += delayNs
        task.run()
    }

    private fun sample(pingId: Int, offsetNs: Long, rttNs: Long = 2_000_000L) =
        ClockSample(pingId, 0L, offsetNs + rttNs / 2, offsetNs + rttNs / 2, rttNs)

    @Test
    fun aNewConnectionStartsAFreshClockEstimate() {
        val first = FakeDownlink()
        link.onDownlinkOpened(first)
        repeat(5) { addSample(it, 900_000_000_000L) }
        assertEquals(900_000_000_000L, link.clockOffset.offsetNs)

        // The glasses rebooted: their clock restarted.
        link.onDownlinkClosed(first)
        link.onDownlinkOpened(FakeDownlink())
        assertNull("nothing from the last connection", link.clockOffset.offsetNs)
        addSample(10, 5_000_000_000L)
        addSample(11, 5_000_000_000L)
        assertNull("not until three samples of this connection", link.clockOffset.offsetNs)
        addSample(12, 5_000_000_000L)
        assertEquals(5_000_000_000L, link.clockOffset.offsetNs)
    }

    private fun addSample(pingId: Int, offsetNs: Long) = link.onClockSample(sample(pingId, offsetNs))

    @Test
    fun theTimerWakesOnlyWhenAPingOrASnapshotIsDue() {
        link.onDownlinkOpened(FakeDownlink())
        repeat(14) { wake() }
        // Ten pings 100 ms apart, then one a second, with a snapshot every second between them.
        assertEquals(listOf(0L) + List(10) { 100L } + listOf(900L, 100L, 900L, 100L), timer.delaysMs)
        assertEquals(2, snapshots.size)
        assertEquals(1_000L, snapshots[0].periodNs / 1_000_000)
    }

    @Test
    fun closingTheConnectionStopsTheTimer() {
        val downlink = FakeDownlink()
        link.onDownlinkOpened(downlink)
        wake()
        wake()
        assertEquals(2, downlink.pings.size)
        assertTrue(link.timerSet)
        link.onDownlinkClosed(downlink)
        assertFalse(link.timerSet)
        assertFalse(link.connected)
        // A wake that was already due finds the connection gone and neither pings nor sets another.
        val pendingBefore = timer.pending.size
        wake()
        assertEquals(2, downlink.pings.size)
        assertEquals(pendingBefore - 1, timer.pending.size)
    }

    @Test
    fun theEndOfAReplacedConnectionChangesNothing() {
        val first = FakeDownlink()
        val second = FakeDownlink()
        link.onDownlinkOpened(first)
        link.onDownlinkOpened(second) // the input was switched while the first was still closing
        link.onDownlinkClosed(first)
        assertTrue(link.connected)
        assertTrue(link.timerSet)
        glasses.start("run-1", StreamSettings())
        assertEquals(StreamMessage.StartCapture("run-1", StreamSettings()), second.sent.last())
        assertTrue("nothing more for the first", first.sent.none { it is StreamMessage.StartCapture })
        // The first connection's wake is stale; the second's keeps pinging.
        while (timer.pending.isNotEmpty() && second.pings.size < 3) wake()
        assertEquals(3, second.pings.size)
    }

    @Test
    fun theDownlinkIsTheCurrentConnectionsMetered() {
        assertNull("no connection", link.downlink)
        val first = FakeDownlink()
        val second = FakeDownlink()
        link.onDownlinkOpened(first)
        link.onDownlinkOpened(second)
        val current = link.downlink!!
        assertTrue(current.send(StreamMessage.CloseViewer("t-1")))
        assertEquals(listOf<StreamMessage>(StreamMessage.CloseViewer("t-1")), second.sent)
        assertTrue("it is counted", link.meter.snapshot().downBytes > 0)

        assertFalse("the end of a replaced connection is stale", link.onDownlinkClosed(first))
        assertTrue(link.downlink === current)
        assertTrue(link.onDownlinkClosed(second))
        assertNull(link.downlink)
        assertFalse("already ended", link.onDownlinkClosed(second))
    }

    @Test
    fun whatGoesDownIsMeteredWhenItIsSent() {
        val downlink = FakeDownlink()
        link.onDownlinkOpened(downlink)
        wake() // one ping
        glasses.start("run-1", StreamSettings())
        link.onUplink(StreamMessage.Frame(true, 0, ByteArray(100)))
        link.onUplink(StreamMessage.Frame(false, 33_333, ByteArray(50)))
        val s = link.meter.snapshot()
        val ping = WireSize.of(downlink.sent[0])!!
        val start = WireSize.of(downlink.sent[1])!!
        assertEquals(ping.bytes.toLong() + start.bytes, s.downBytes)
        assertEquals(mapOf(ping.type to 1, start.type to 1), s.downMessages)
        assertEquals(2, s.frames)
        assertEquals((5 + 9 + 100) + (5 + 9 + 50).toLong(), s.upBytes)
    }

    @Test
    fun theEndOfAConnectionTakesAFinalSnapshot() {
        val downlink = FakeDownlink()
        link.onDownlinkOpened(downlink)
        wake() // the first ping
        nowNs += 400_000_000L
        link.onUplink(StreamMessage.Frame(true, 0, ByteArray(100)))
        link.onDownlinkClosed(downlink)

        val last = snapshots.single()
        assertEquals("the part period up to the end", 400L, last.periodNs / 1_000_000)
        assertEquals(1, last.frames)
        link.onDownlinkClosed(downlink)
        assertEquals("only once", 1, snapshots.size)
    }

    @Test
    fun aSnapshotCanBeTakenNowForTheEndOfARun() {
        val downlink = FakeDownlink()
        link.onDownlinkOpened(downlink)
        nowNs += 250_000_000L
        link.onUplink(StreamMessage.Frame(true, 0, ByteArray(10)))
        link.snapshotNow()
        assertEquals(250L, snapshots.single().periodNs / 1_000_000)

        // Without a connection there is nothing new to tell.
        link.onDownlinkClosed(downlink)
        val count = snapshots.size
        link.snapshotNow()
        assertEquals(count, snapshots.size)
    }

    @Test
    fun aWakeScheduledAsTheTimerShutsDownIsDropped() {
        val downlink = FakeDownlink()
        link.onDownlinkOpened(downlink)
        timer.shutdownNow()
        // The timer's own close raced the wake: scheduling now throws inside, and must not escape.
        timer.rejecting = true
        wake()
        assertFalse(link.timerSet)
    }

    @Test
    fun aPongForTheOldConnectionDoesNotReachTheNewEstimate() {
        val first = FakeDownlink()
        link.onDownlinkOpened(first)
        val estimators = mutableListOf<ClockOffsetEstimator>()
        // The new connection's estimator is made after the session forgot the old pings, so nothing of
        // the old connection can be counted in it.
        val second = object : Downlink {
            override fun send(message: StreamMessage): Boolean {
                estimators += link.clockOffset
                return true
            }
        }
        glasses.start("run-1", StreamSettings())
        link.onDownlinkOpened(second)
        assertTrue("the session resent the run on connecting", estimators.isNotEmpty())
        assertTrue("still the old estimator while the session connects", estimators.all { it !== link.clockOffset })
    }
}
