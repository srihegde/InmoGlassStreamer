package com.example.reconstruction.link

import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ImuSyncTest {
    private val ms = 1_000_000L

    /** A gyro reading at [tMs] whose x and z carry the time, so a test can see which sample it is looking at. */
    private fun gyro(tMs: Long) = ImuSample(ImuKind.GYRO, tMs * ms, tMs.toFloat(), 0.25f, -tMs.toFloat())

    /** An accelerometer reading at [tMs]; x, y and z all follow [ax], and x defaults to the time. */
    private fun accel(tMs: Long, ax: Float = tMs.toFloat()) = ImuSample(ImuKind.ACCEL, tMs * ms, ax, 2 * ax, -ax)

    /** Gyro every 10 ms from [fromMs] to [toMs], and accel on the same grid shifted by [accelPhaseMs]. */
    private fun imu(fromMs: Long, toMs: Long, accelPhaseMs: Long = 0): List<ImuSample> =
        (fromMs..toMs step 10).flatMap { listOf(gyro(it), accel(it + accelPhaseMs)) }

    private fun frameUs(tMs: Long) = tMs * 1_000

    /** The times of the frame's IMU samples, in whole milliseconds. */
    private fun times(f: SyncedFrame) = f.imu.map { Math.round(it.tSec * 1_000) }

    private fun range(fromMs: Long, toMs: Long) = (fromMs..toMs step 10).toList()

    @Test
    fun frameWaitsForImu() {
        val s = ImuSync()
        s.addImu(imu(0, 90))
        s.addFrame(frameUs(100))
        assertTrue(s.poll(0).isEmpty())
        assertEquals(0, s.droppedFrames)

        s.addImu(imu(100, 100)) // a gyro sample at exactly the frame's time is enough
        val out = s.poll(0)
        assertEquals(1, out.size)
        assertEquals(frameUs(100), out[0].ptsUs)
        assertFalse(out[0].dropped)
        assertEquals(range(10, 100), times(out[0]))
        assertTrue("a frame is only emitted once", s.poll(0).isEmpty())
    }

    @Test
    fun firstFrameGetsOneHundredMillisecondsOfHistory() {
        val s = ImuSync()
        s.addImu(imu(0, 500))
        s.addFrame(frameUs(400))
        assertEquals(range(310, 400), times(s.poll(0).single()))

        // With less history than that, it gets what there is.
        val early = ImuSync()
        early.addImu(imu(0, 60))
        early.addFrame(frameUs(50))
        assertEquals(range(0, 50), times(early.poll(0).single()))
    }

    @Test
    fun imuBetweenFramesGoesToNextFrame() {
        val s = ImuSync()
        s.addFrame(frameUs(105))
        s.addFrame(frameUs(135))
        s.addImu(imu(0, 110, accelPhaseMs = 3))
        val first = s.poll(0)
        assertEquals("the second frame has no gyro at or after its time yet", listOf(frameUs(105)), first.map { it.ptsUs })
        // The first frame takes everything up to and including the first gyro sample at or after it.
        assertEquals(range(10, 110), times(first[0]))

        s.addImu(imu(120, 150, accelPhaseMs = 3))
        val second = s.poll(0).single()
        assertEquals(frameUs(135), second.ptsUs)
        // 110 already went out with the first frame, so this one starts after it.
        assertEquals(range(120, 140), times(second))
        // The accelerometer is on a different grid, so 120 is interpolated between 113 and 123 and the
        // accelerometer sample at 113, from the earlier batch, must still be there for that.
        for (m in second.imu) assertEquals(Math.round(m.tSec * 1_000).toFloat(), m.ax, 1e-3f)
    }

    @Test
    fun accelInterpolatedAtGyroTimes() {
        val s = ImuSync()
        s.addImu(listOf(gyro(5), gyro(15), gyro(25), gyro(35)))
        s.addImu(listOf(accel(0, ax = 0f), accel(20, ax = 40f), accel(40, ax = 40f)))
        s.addFrame(frameUs(30))
        val frame = s.poll(0).single()
        assertFalse(frame.dropped)
        assertEquals(listOf(5L, 15L, 25L, 35L), times(frame))

        val m = frame.imu
        assertEquals(0.005, m[0].tSec, 1e-9)
        assertEquals(5f, m[0].gx, 0f)
        assertEquals(0.25f, m[0].gy, 0f)
        assertEquals(-5f, m[0].gz, 0f)
        // Between ax = 0 at 0 ms and ax = 40 at 20 ms.
        assertEquals(10f, m[0].ax, 1e-4f)
        assertEquals(20f, m[0].ay, 1e-4f)
        assertEquals(-10f, m[0].az, 1e-4f)
        assertEquals(30f, m[1].ax, 1e-4f)
        // Between two equal readings.
        assertEquals(40f, m[2].ax, 1e-4f)
        assertEquals(40f, m[3].ax, 1e-4f)
        assertEquals(15f, m[1].gx, 0f)
    }

    @Test
    fun accelWithinTenMillisecondsOutsideItsRangeUsesTheNearest() {
        val s = ImuSync()
        s.addImu(listOf(gyro(5), gyro(20), gyro(35)))
        s.addImu(listOf(accel(12, ax = 7f), accel(28, ax = 9f)))
        s.addFrame(frameUs(30))
        val frame = s.poll(0).single()
        assertFalse(frame.dropped)
        assertEquals(7f, frame.imu[0].ax, 0f) // 7 ms before the first accel sample
        assertEquals(8f, frame.imu[1].ax, 1e-4f)
        assertEquals(9f, frame.imu[2].ax, 0f) // 7 ms after the last
    }

    @Test
    fun accelMoreThanTenMillisecondsBeforeItsRangeDropsTheFrameAtOnce() {
        // Exactly ten milliseconds is still fine.
        val ok = ImuSync()
        ok.addImu(listOf(gyro(6), gyro(30)))
        ok.addImu(listOf(accel(16), accel(30)))
        ok.addFrame(frameUs(30))
        assertFalse(ok.poll(0).single().dropped)

        val bad = ImuSync()
        bad.addImu(listOf(gyro(5), gyro(30)))
        bad.addImu(listOf(accel(16), accel(30)))
        bad.addFrame(frameUs(30))
        val out = bad.poll(0).single()
        assertTrue(out.dropped)
        assertEquals("the sample at 5 ms is skipped; the one at 30 ms is handed out for the next frame", listOf(30L), times(out))
        assertEquals(1, bad.droppedFrames)

        val noAccel = ImuSync()
        noAccel.addImu(listOf(gyro(10), gyro(31)))
        noAccel.addFrame(frameUs(30))
        val none = noAccel.poll(0).single()
        assertTrue(none.dropped)
        assertTrue(none.imu.isEmpty())
    }

    @Test
    fun accelLagWaitsInsteadOfDropping() {
        val s = ImuSync(waitLimitNs = 200 * ms)
        // The newest gyro sample is 11 ms past the newest accel sample, which is probably only late.
        s.addImu(listOf(gyro(10), gyro(31)))
        s.addImu(listOf(accel(0), accel(20)))
        s.addFrame(frameUs(30))
        assertTrue(s.poll(0).isEmpty())
        assertEquals(0, s.droppedFrames)

        s.addImu(listOf(accel(40, ax = 60f)))
        val frame = s.poll(10 * ms).single()
        assertFalse(frame.dropped)
        assertEquals(listOf(10L, 31L), times(frame))
        assertEquals(20f + 40f * 11 / 20, frame.imu[1].ax, 1e-3f) // interpolated between 20 ms (ax 20) and 40 ms (ax 60)

        // If the accelerometer never catches up, the wait limit drops the frame.
        val never = ImuSync(waitLimitNs = 200 * ms)
        never.addImu(listOf(gyro(10), gyro(31)))
        never.addImu(listOf(accel(0), accel(20)))
        never.addFrame(frameUs(30))
        assertTrue(never.poll(0).isEmpty())
        assertTrue(never.poll(199 * ms).isEmpty())
        val dropped = never.poll(200 * ms).single()
        assertTrue(dropped.dropped)
        assertEquals("what could be built, up to the reading still waiting", listOf(10L), times(dropped))
        assertEquals(1, never.droppedFrames)

        // When the accelerometer does catch up, the waiting reading goes to the next frame.
        never.addImu(listOf(accel(40), gyro(50), accel(60)))
        never.addFrame(frameUs(45))
        val next = never.poll(210 * ms).single()
        assertFalse(next.dropped)
        assertEquals(listOf(31L, 50L), times(next))
    }

    @Test
    fun accelHoleOver20msDropsFrame() {
        // 25 ms between the accel samples either side of the gyro sample at 10 ms.
        val hole = ImuSync()
        hole.addImu(listOf(gyro(10), gyro(30)))
        hole.addImu(listOf(accel(0), accel(25), accel(35)))
        hole.addFrame(frameUs(30))
        val out = hole.poll(0).single()
        assertTrue(out.dropped)
        assertEquals("the sample in the hole is skipped, the rest handed out", listOf(30L), times(out))
        assertEquals(1, hole.droppedFrames)

        // The hole is passed over: the next frame starts after it and is tracked.
        hole.addImu(listOf(gyro(40), gyro(50), accel(45), accel(55)))
        hole.addFrame(frameUs(50))
        val next = hole.poll(0).single()
        assertFalse(next.dropped)
        assertEquals(listOf(40L, 50L), times(next))
        assertEquals(1, hole.droppedFrames)

        // Exactly 20 ms is still interpolated.
        val edge = ImuSync()
        edge.addImu(listOf(gyro(10), gyro(30)))
        edge.addImu(listOf(accel(0), accel(20), accel(40)))
        edge.addFrame(frameUs(30))
        assertFalse(edge.poll(0).single().dropped)
    }

    @Test
    fun duplicateSamplesIgnored() {
        val s = ImuSync()
        val batch = imu(0, 100)
        s.addImu(batch)
        s.addImu(batch)
        s.addImu(listOf(gyro(50), accel(50)))
        // Same kind and time with other values: the first one stays.
        s.addImu(listOf(ImuSample(ImuKind.GYRO, 50 * ms, 999f, 999f, 999f), ImuSample(ImuKind.ACCEL, 50 * ms, 999f, 999f, 999f)))
        s.addFrame(frameUs(100))
        val frame = s.poll(0).single()
        assertEquals(range(10, 100), times(frame))
        val at50 = frame.imu.single { Math.round(it.tSec * 1_000) == 50L }
        assertEquals(50f, at50.gx, 0f)
        assertEquals(50f, at50.ax, 0f)
    }

    @Test
    fun outOfOrderBatchesSorted() {
        val s = ImuSync()
        s.addImu(imu(60, 100).reversed()) // later batch first, and itself backwards
        s.addImu(imu(0, 50))
        s.addFrame(frameUs(100))
        val frame = s.poll(0).single()
        assertFalse(frame.dropped)
        assertEquals(range(10, 100), times(frame))
    }

    @Test
    fun frameDroppedAfterWaitLimit() {
        val s = ImuSync(waitLimitNs = 200 * ms)
        s.addImu(imu(900, 990))
        s.addFrame(frameUs(1_000))
        // The wait runs from the first poll that sees the frame: the caller's clock only has to run forwards.
        val t0 = 5_000 * ms
        assertTrue(s.poll(t0).isEmpty())
        assertTrue(s.poll(t0 + 199 * ms).isEmpty())
        assertEquals(0, s.droppedFrames)

        val dropped = s.poll(t0 + 200 * ms).single()
        assertEquals(frameUs(1_000), dropped.ptsUs)
        assertTrue(dropped.dropped)
        assertEquals("the readings it had, for the next frame", range(910, 990), times(dropped))
        assertEquals(1, s.droppedFrames)

        // Later frames still come out, in order. The IMU that arrives late, from 1000 ms on, goes to them:
        // the next frame starts right after the last sample handed out (990 ms).
        s.addFrame(frameUs(1_033))
        s.addFrame(frameUs(1_066))
        s.addImu(imu(1_000, 1_100))
        val out = s.poll(t0 + 210 * ms)
        assertEquals(listOf(frameUs(1_033), frameUs(1_066)), out.map { it.ptsUs })
        assertFalse(out[0].dropped)
        assertFalse(out[1].dropped)
        assertEquals(range(1_000, 1_040), times(out[0]))
        assertEquals(range(1_050, 1_070), times(out[1]))
        assertEquals(1, s.droppedFrames)
    }

    @Test
    fun aFrameTimedOutWithoutImuLeavesTheBoundaryAtTheLastFrameTracked() {
        val s = ImuSync(waitLimitNs = 200 * ms)
        s.addImu(imu(0, 100))
        s.addFrame(frameUs(100))
        assertEquals(range(10, 100), times(s.poll(0).single()))

        // No IMU comes for the frame at 150 ms within the wait limit.
        s.addFrame(frameUs(150))
        assertTrue(s.poll(0).isEmpty())
        val dropped = s.poll(200 * ms).single()
        assertTrue(dropped.dropped)
        assertTrue(dropped.imu.isEmpty())

        // It arrives late: the next frame gets all of it, starting right after the last frame's 100 ms.
        s.addImu(imu(110, 210))
        s.addFrame(frameUs(200))
        val next = s.poll(210 * ms).single()
        assertFalse(next.dropped)
        assertEquals(range(110, 200), times(next))
    }

    @Test
    fun framesAreEmittedInPtsOrder() {
        val s = ImuSync()
        s.addFrame(frameUs(135))
        s.addFrame(frameUs(105)) // added later, but earlier in time
        s.addImu(imu(0, 150))
        val out = s.poll(0)
        assertEquals(listOf(frameUs(105), frameUs(135)), out.map { it.ptsUs })
        assertEquals(range(10, 110), times(out[0]))
        assertEquals(range(120, 140), times(out[1]))
    }

    @Test
    fun frameNotAfterTheLastEmittedOneIsIgnored() {
        val s = ImuSync()
        s.addImu(imu(0, 200))
        s.addFrame(frameUs(100))
        assertEquals(1, s.poll(0).size)
        s.addFrame(frameUs(90)) // too late to be emitted in order
        s.addFrame(frameUs(100)) // already emitted
        assertTrue(s.poll(0).isEmpty())
        assertEquals(0, s.droppedFrames)
        s.addFrame(frameUs(150))
        assertEquals(listOf(frameUs(150)), s.poll(0).map { it.ptsUs })
    }

    @Test
    fun timeOffsetApplied() {
        val plain = ImuSync()
        val shifted = ImuSync(timeOffsetNs = 5 * ms) // IMU time = camera time + 5 ms
        for (s in listOf(plain, shifted)) {
            s.addImu(imu(0, 100))
            s.addFrame(frameUs(100))
            s.addFrame(frameUs(130))
        }
        // Gyro at 100 ms is at the first frame's time but 5 ms before the shifted one's.
        assertEquals(listOf(frameUs(100)), plain.poll(0).map { it.ptsUs })
        assertTrue(shifted.poll(0).isEmpty())

        for (s in listOf(plain, shifted)) s.addImu(imu(110, 150))
        val plainOut = plain.poll(0)
        assertEquals(listOf(frameUs(130)), plainOut.map { it.ptsUs })
        assertEquals(range(110, 130), times(plainOut[0]))

        val shiftedOut = shifted.poll(0)
        assertEquals(listOf(frameUs(100), frameUs(130)), shiftedOut.map { it.ptsUs })
        assertEquals("the 110 ms sample moves to the first frame", range(10, 110), times(shiftedOut[0]))
        assertEquals(range(120, 140), times(shiftedOut[1]))
    }

    @Test
    fun frameWithNoNewImuIsDropped() {
        val s = ImuSync()
        s.addImu(imu(0, 150))
        // Both frames end at the gyro sample at 110 ms, and the first one took it.
        s.addFrame(frameUs(105))
        s.addFrame(frameUs(107))
        s.addFrame(frameUs(135))
        val out = s.poll(0)
        assertEquals(listOf(frameUs(105), frameUs(107), frameUs(135)), out.map { it.ptsUs })
        assertFalse(out[0].dropped)
        assertEquals(range(10, 110), times(out[0]))
        assertTrue(out[1].dropped)
        assertTrue(out[1].imu.isEmpty())
        assertFalse(out[2].dropped)
        assertEquals(range(120, 140), times(out[2]))
        assertEquals(1, s.droppedFrames)
    }

    @Test
    fun noSampleHandedOutTwice() {
        val s = ImuSync()
        val gyroPeriodNs = 2_500_000L // 400 Hz
        val samples = (0 until 800).flatMap { i ->
            val t = i * gyroPeriodNs
            // The accelerometer runs 1 ms behind the gyro, so every gyro sample needs interpolating.
            listOf(
                ImuSample(ImuKind.GYRO, t, i.toFloat(), 0f, 0f),
                ImuSample(ImuKind.ACCEL, t + ms, 0f, i.toFloat(), 0f),
            )
        }
        // 30 fps from 100 ms to just under 1.9 s. Each frame is added shortly before its IMU arrives.
        val frames = (3..56).map { it * 33_333L }
        var nextFrame = 0

        // The stream arrives in batches of 12 samples (about 15 ms).
        val emitted = ArrayList<SyncedFrame>()
        for ((n, batch) in samples.chunked(12).withIndex()) {
            s.addImu(batch)
            val newestNs = batch.last().timestampNs
            while (nextFrame < frames.size && frames[nextFrame] * 1_000 <= newestNs + 20 * ms) s.addFrame(frames[nextFrame++])
            emitted += s.poll(n * 15 * ms)
        }

        assertEquals(frames, emitted.map { it.ptsUs })
        assertTrue(emitted.none { it.dropped })
        val gyroTimesNs = emitted.flatMap { f -> f.imu.map { Math.round(it.tSec * 1e9) } }
        assertTrue(gyroTimesNs.size > 600)
        // Every gyro sample from the first frame's history to the last frame's end exactly once, in order.
        for ((a, b) in gyroTimesNs.zipWithNext()) assertEquals(gyroPeriodNs, b - a)
    }

    @Test
    fun consumedImuIsDiscarded() {
        val s = ImuSync()
        s.addImu(imu(0, 100))
        assertEquals(22, s.bufferedSamples)
        s.addFrame(frameUs(100))
        assertEquals(1, s.poll(0).size)
        // Only the gyro sample that ended the frame and the accel sample at its time stay.
        assertEquals(2, s.bufferedSamples)
    }

    @Test
    fun oldImuWithoutFramesIsDiscarded() {
        val s = ImuSync()
        // 30 s of 100 Hz gyro and accel and not a single frame.
        for (start in 0L until 30_000L step 1_000L) s.addImu(imu(start, start + 990))
        assertTrue("buffered ${s.bufferedSamples}", s.bufferedSamples <= 2 * (10_000 / 10 + 1))
    }
}
