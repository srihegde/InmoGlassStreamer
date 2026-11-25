package com.example.reconstruction.logging

import com.example.reconstruction.calibration.CalibrationFixtures
import com.example.reconstruction.geometry.Pose
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.input.InputKind
import com.example.reconstruction.link.ClockOffsetEstimator
import com.example.reconstruction.link.ClockSample
import com.example.reconstruction.link.LinkSnapshot
import com.example.reconstruction.pipeline.Keyframe
import com.example.reconstruction.pipeline.KeyframeStage
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.tracking.FrameTrack
import com.example.reconstruction.tracking.FusionGate
import com.example.reconstruction.tracking.MapMerge
import com.example.reconstruction.tracking.MapScale
import com.example.reconstruction.tracking.quickDepthScale
import com.example.reconstruction.tracking.FAR_ENOUGH
import com.example.reconstruction.tracking.ScaleOutcome
import com.example.reconstruction.tracking.ScaleSampleRecord
import com.example.reconstruction.tracking.TrackResult
import com.example.reconstruction.tracking.TrackState
import com.example.reconstruction.tracking.TrackerCounts
import com.example.reconstruction.tracking.TrackingMode
import com.example.streamcore.CaptureState
import com.example.streamcore.I420Frame
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamReader
import com.example.streamcore.StreamSettings
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.time.OffsetDateTime
import java.time.ZoneOffset
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicLong

/**
 * [CaptureLogging] over a synthetic run. With the environment variable [SAMPLE_DIR] set, the synthetic runs
 * are copied there too, for tools/replay/validate_run.py to check.
 */
class CaptureLoggingTest {
    private companion object {
        const val SAMPLE_DIR = "RUN_LOGGER_SAMPLE_DIR"
    }

    @get:Rule val folder = TemporaryFolder()

    private val now = AtomicLong(50_000_000_000L)
    private val startedAt = OffsetDateTime.of(2026, 10, 30, 19, 15, 0, 0, ZoneOffset.ofHours(-4))
    private val runId = "20261030-191500-a3f9"
    private val loggings = mutableListOf<CaptureLogging>()

    private fun logging(
        root: File? = folder.root,
        sampler: (() -> UtilizationSampler?) = { null },
        samplePeriodMs: Long = 1_000L,
    ) = CaptureLogging(
        root = { root },
        nanoClock = { now.addAndGet(1_000) },
        wallClock = { startedAt },
        appVersion = "test-1.0",
        samplerFactory = sampler,
        samplePeriodMs = samplePeriodMs,
    ).also { loggings += it }

    @After
    fun closeAll() = loggings.forEach(CaptureLogging::close)

    private val on = ReconSettings(logging = true, stream = StreamSettings(width = 640, height = 480, fps = 24))
    private val runDir: File get() = File(folder.root, "runs/$runId")

    private fun lines(name: String) = File(runDir, name).readLines()

    private fun rows(name: String): List<List<String>> = lines(name).drop(1).map(::cells)

    /** A CSV line's cells, honouring quotes. */
    private fun cells(line: String): List<String> {
        val out = ArrayList<String>()
        val cell = StringBuilder()
        var quoted = false
        var i = 0
        while (i < line.length) {
            val c = line[i]
            when {
                quoted && c == '"' && i + 1 < line.length && line[i + 1] == '"' -> { cell.append('"'); i++ }
                c == '"' -> quoted = !quoted
                c == ',' && !quoted -> { out += cell.toString(); cell.clear() }
                else -> cell.append(c)
            }
            i++
        }
        out += cell.toString()
        return out
    }

    private fun runJson() = JSONObject(File(runDir, RunFiles.RUN_JSON).readText())

    private fun threadsNamed(vararg names: String) = Thread.getAllStackTraces().keys.filter { it.isAlive && it.name in names }

    private fun ms(i: Int) = 1_000_000L + 33_333L * i

    private val image = I420Frame(4, 2, ByteArray(8), ByteArray(2), ByteArray(2))

    private fun estimator() = ClockOffsetEstimator().apply {
        for (id in 0 until 3) add(ClockSample(id, 1_000L * id, 5_000L * id + 500, 5_000L * id + 600, 1_000L * id + 900))
    }

    /**
     * A glasses capture of 9 frames as the coordinator reports it: the set-up before Start, then per frame
     * its arrival, decoding, tracking and pose, every third one a keyframe through to the view, the IMU
     * and the glasses' FrameTiming after the frame, clock round trips and link snapshots.
     */
    private fun syntheticRun(l: CaptureLogging, recordOnly: Boolean = false) {
        l.onConnected()
        l.onRawMessage(StreamMessage.DeviceInfo("""{"model":"Inmo Air2","deviceId":"glasses-1","imu":true}"""), now.addAndGet(10))
        l.onRawMessage(StreamMessage.Config(640, 480, 0), now.addAndGet(10))
        l.onRawMessage(StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67, 9)), now.addAndGet(10))
        l.onRawMessage(StreamMessage.ClockPong(7, 1, 2, 3), now.addAndGet(10)) // not set-up: before Start, not logged
        assertTrue(l.start(runId, on, recordOnly, CalibrationFixtures.calibration().takeUnless { recordOnly }))
        l.onRawMessage(StreamMessage.CaptureStatus(CaptureState.CAPTURING, runId, ""), now.addAndGet(10))
        for (i in 0 until 9) {
            val pts = ms(i)
            l.onRawMessage(StreamMessage.Frame(i == 0, pts, ByteArray(100 + i) { 1 }), now.addAndGet(10))
            l.stage(pts, Stage.DECODED)
            if (!recordOnly) {
                l.stage(pts, Stage.TRACKER_IN)
                l.stage(pts, Stage.POSE_OUT)
                val pose = Pose(Vec3(0.1 * i, 0.0, -0.5), Quat(1.0, 0.0, 0.0, 0.0)).takeIf { i > 1 }
                // From frame 6 on, ORB-SLAM3 has merged map 1 into map 0, and fusion resumed in it.
                val merge = MapMerge(1, 0).takeIf { i == 6 }
                l.onTrackResult(pts, TrackResult(if (i > 1) TrackState.TRACKING else TrackState.NOT_INITIALISED, pose, if (i < 6) 0 else 1, 21.5, merge = merge))
                if (i == 2) l.onFusionGate(FusionGate.OPEN)
                if (merge != null) {
                    l.onMapMerged(merge)
                    l.onFusionResumed(1)
                }
                if (i % 3 == 2) {
                    val k = Keyframe(image, pts, pose!!)
                    l.stage(pts, Stage.KEYFRAME)
                    for (s in KeyframeStage.values()) l.onKeyframeStage(k, s)
                    l.onModelUpdate(pts, 1_000 * i, 10_000 * i)
                    l.stage(pts, Stage.SHOWN)
                }
            }
            l.onRawMessage(
                StreamMessage.ImuBatch(listOf(ImuSample(ImuKind.GYRO, pts * 1_000, 0f, 0f, 0f), ImuSample(ImuKind.ACCEL, pts * 1_000 + 1, 0f, 9.8f, 0f))),
                now.addAndGet(10),
            )
            l.onRawMessage(StreamMessage.FrameTiming(pts, 1, 2, 3, 4, 5, 6, 7, 100 + i, i == 0), now.addAndGet(10))
            if (i < 3) l.onClockSample(estimatorSample(i))
        }
        l.onLinkSnapshot(LinkSnapshot(1_000_000_000L, 120_000, 300, mapOf(3 to 9, 8 to 9), mapOf(24 to 3), 9, 34.5, listOf(33.25, 34.5)))
        l.event("capture_status", "ERROR camera busy, retrying")
        l.finish(estimator(), tracker = TrackerCounts().takeUnless { recordOnly }, keyframes = CaptureLogging.KeyframeCounts(3, 1).takeUnless { recordOnly })
        l.close()
    }

    private fun estimatorSample(id: Int) = ClockSample(id, 1_000L * id, 5_000L * id + 500, 5_000L * id + 600, 1_000L * id + 900)

    @Test
    fun aSyntheticRunMeetsTheValidatorsRules() {
        syntheticRun(logging())
        System.getenv(SAMPLE_DIR)?.let { runDir.copyRecursively(File(it, runId), overwrite = true) }

        // Every file, each with its header.
        assertEquals(listOf("seq,type,phoneRecvNs,bytes"), lines(RunFiles.STREAM_INDEX).take(1))
        for (kind in LogKind.values()) assertEquals(kind.header, lines(kind.file).first())

        // stream.bin parses; the set-up messages come first, in the order they arrived; the index matches it.
        val messages = File(runDir, RunFiles.STREAM_BIN).inputStream().use { input ->
            val reader = StreamReader(input)
            generateSequence { reader.read() }.toList()
        }
        assertEquals(listOf("DeviceInfo", "Config", "CodecConfig", "CaptureStatus"), messages.take(4).map { it.javaClass.simpleName })
        val bytes = File(runDir, RunFiles.STREAM_BIN).readBytes()
        val index = rows(RunFiles.STREAM_INDEX).map { r -> r.map(String::toLong) }
        assertEquals(messages.size, index.size)
        var offset = 0
        var lastSeq = -1L
        for ((seq, type, _, size) in index) {
            assertTrue("seq strictly increases", seq > lastSeq)
            lastSeq = seq
            assertEquals(bytes[offset].toLong() and 0xFF, type)
            assertEquals(5L + java.nio.ByteBuffer.wrap(bytes, offset + 1, 4).int, size)
            offset += size.toInt()
        }
        assertEquals(bytes.size, offset)

        // Frame pts strictly increase and every FrameTiming has its frame.
        val pts = messages.filterIsInstance<StreamMessage.Frame>().map { it.presentationTimeUs }
        assertEquals(pts.sorted().distinct(), pts)
        assertTrue(messages.filterIsInstance<StreamMessage.FrameTiming>().all { it.ptsUs in pts })

        // Row shapes: phone timing, model updates and clock all integers (but the stage); poses 11 cells.
        val timing = rows(LogKind.PHONE_TIMING.file)
        for (r in timing) {
            assertEquals(3, r.size)
            r[0].toLong(); r[2].toLong()
            assertTrue(r[1], Stage.values().any { it.csv == r[1] })
        }
        rows(LogKind.MODEL.file).forEach { r -> assertEquals(4, r.size); r.forEach(String::toLong) }
        val clock = rows(LogKind.CLOCK.file)
        assertTrue(clock.size >= 3)
        clock.forEach { r -> assertEquals(7, r.size); r.forEach(String::toLong) }
        val poses = rows(LogKind.POSES.file)
        assertEquals(9, poses.size)
        poses.forEach { r -> assertEquals(12, r.size); r[0].toLong() }

        // Each keyframe's stages are all there, in time order.
        val byPts = timing.groupBy({ it[0].toLong() }, { it[1] to it[2].toLong() })
        val keyframes = byPts.filterValues { s -> s.any { it.first == "keyframe" } }
        assertEquals(3, keyframes.size)
        for ((_, stages) in keyframes) {
            assertEquals(Stage.values().map { it.csv }, stages.map { it.first })
            assertEquals(stages.map { it.second }.sorted(), stages.map { it.second })
        }

        val json = runJson()
        assertFalse(json.getBoolean("recordOnly"))
        assertEquals(0, json.getInt("droppedEntries"))
        assertFalse(json.getBoolean("stoppedForStorage"))
        assertTrue(json.getJSONObject("clock").get("finalOffsetNs") is Number)
    }

    @Test
    fun theRowsSayWhatHappened() {
        syntheticRun(logging())

        val pose = rows(LogKind.POSES.file)
        assertEquals(listOf(ms(0).toString(), "NOT_INITIALISED", "0", "", "", "", "", "", "", "", "21.5", ""), pose[0])
        assertEquals(listOf(ms(2).toString(), "TRACKING", "0", "0.2", "0.0", "-0.5", "0.0", "0.0", "0.0", "1.0", "21.5", ""), pose[2])

        val clock = rows(LogKind.CLOCK.file)[1]
        val s = estimatorSample(1)
        assertEquals(listOf(1L, s.phoneSendNs, s.glassesRecvNs, s.glassesSendNs, s.phoneRecvNs, s.rttNs, s.offsetNs), clock.map(String::toLong))

        val link = rows(LogKind.LINK.file).single()
        assertEquals(listOf("1000000000", "120000", "300", "9", "34.500", "33.250;34.500", "3:9;8:9", "24:3"), link.drop(1))

        val model = rows(LogKind.MODEL.file).map { it.drop(1) }
        assertEquals(listOf(listOf(ms(2), 2_000L, 20_000L), listOf(ms(5), 5_000L, 50_000L), listOf(ms(8), 8_000L, 80_000L)), model.map { r -> r.map(String::toLong) })

        // The frame (wire type 3) arrived when its message did.
        val frameRecvNs = rows(RunFiles.STREAM_INDEX).first { it[1] == "3" }[2]
        assertEquals(listOf(ms(0).toString(), "received", frameRecvNs), rows(LogKind.PHONE_TIMING.file).first())

        val events = rows(LogKind.EVENTS.file).map { it.drop(1) }
        assertTrue(events.toString(), listOf("capture_status", "ERROR camera busy, retrying") in events)
    }

    @Test
    fun runJsonDescribesTheRun() {
        syntheticRun(logging())

        val json = runJson()
        assertEquals(runId, json.getString("runId"))
        assertFalse(json.getBoolean("recordOnly"))
        assertEquals("mac", json.getString("input"))
        assertEquals("with its offset, seconds and milliseconds", "2026-10-30T19:15:00.000-04:00", json.getJSONObject("start").getString("wallClock"))
        assertTrue(json.getJSONObject("start").getLong("phoneNs") > 50_000_000_000L)
        assertTrue(json.getJSONObject("end").getLong("phoneNs") > json.getJSONObject("start").getLong("phoneNs"))
        val settings = json.getJSONObject("settings")
        assertTrue(settings.getBoolean("logging"))
        assertEquals(0.02, settings.getDouble("voxelSizeM"), 0.0)
        assertEquals(24, settings.getJSONObject("stream").getInt("fps"))
        assertEquals(1_000_000, settings.getJSONObject("stream").getInt("bitrateBps"))
        assertEquals("glasses-1", json.getJSONObject("deviceInfo").getString("deviceId"))
        val calibration = json.getJSONObject("calibration")
        assertEquals("glasses-1", calibration.getString("deviceId"))
        assertEquals(640, calibration.getInt("width"))
        assertEquals(458.654, calibration.getDouble("fx"), 1e-9)
        assertEquals("radtan", calibration.getJSONObject("distortion").getString("model"))
        assertEquals(4, calibration.getJSONArray("T_imu_cam").length())
        assertEquals("test-1.0", json.getString("appVersion"))
        assertEquals(CaptureLogging.ORB_SLAM3_COMMIT, json.getString("orbSlam3Commit"))
        val clock = json.getJSONObject("clock")
        assertEquals(estimator().offsetNs, clock.getLong("finalOffsetNs"))
        assertEquals(estimator().rttNs, clock.getLong("rttNs"))
        assertEquals(3, clock.getInt("samples"))
        assertTrue(json.getJSONObject("utilization").has("memAppBytes"))
    }

    @Test
    fun aReplaysOwnCalibrationIsNamedAsTheStreams() {
        val l = logging()
        l.onConnected()
        assertTrue(l.start(runId, on, recordOnly = false, calibration = CalibrationFixtures.calibration(), calibrationFromStream = true))
        l.finish(null)
        l.close()

        assertEquals("stream", runJson().getString("calibration"))
        val clock = runJson().getJSONObject("clock")
        assertTrue("no round trips, no offset", clock.isNull("finalOffsetNs"))
        assertEquals(0, clock.getInt("samples"))
    }

    @Test
    fun aRecordOnlyRunHasEveryFileAndNoCalibration() {
        syntheticRun(logging(), recordOnly = true)
        System.getenv(SAMPLE_DIR)?.let { runDir.copyRecursively(File(it, "$runId-record-only"), overwrite = true) }

        val json = runJson()
        assertTrue(json.getBoolean("recordOnly"))
        assertTrue(json.isNull("calibration"))
        for (kind in LogKind.values()) assertEquals(kind.header, lines(kind.file).first())
        assertEquals(emptyList<List<String>>(), rows(LogKind.POSES.file))
        assertEquals(setOf("received", "decoded"), rows(LogKind.PHONE_TIMING.file).map { it[1] }.toSet())
    }

    @Test
    fun loggingOffStartsNothing() {
        val l = logging(sampler = { UtilizationSampler({ 0 }, { 0 }, { 0 }, { 0 to null }) }, samplePeriodMs = 5)
        l.onConnected()
        l.onRawMessage(StreamMessage.Config(640, 480, 0), 1)
        assertFalse(l.start(runId, ReconSettings(logging = false), recordOnly = false))
        l.onRawMessage(StreamMessage.Frame(true, 1, ByteArray(10)), 2)
        l.stage(1, Stage.DECODED)
        l.onClockSample(estimatorSample(0))
        l.event("phase", "DONE")
        assertFalse(l.active)
        assertTrue(threadsNamed("run-logger", "run-utilization").isEmpty())
        l.finish(estimator())
        l.close()

        assertFalse(File(folder.root, "runs").exists())
        assertNull(l.lastRunName)
    }

    @Test
    fun withoutStorageThereIsNoLog() {
        var root: File? = folder.root
        val l = CaptureLogging({ root }, { now.get() }, { startedAt }, "test-1.0").also { loggings += it }
        assertTrue(l.start("20261030-180000-0000", on, recordOnly = true))
        l.finish(null)

        root = null
        assertFalse(l.start(runId, on, recordOnly = true))
        assertFalse(l.active)
        assertNull("not the previous run's name", l.lastRunName)
    }

    @Test
    fun theLatestRunIsNamedAfterItsId() {
        val l = logging()
        assertTrue(l.start(runId, on, recordOnly = true))
        assertTrue(l.active)
        assertEquals(runId, l.lastRunName)
        l.finish(null)
        assertFalse(l.active)
        assertEquals("the name stays for the Done screen", runId, l.lastRunName)
    }

    @Test
    fun aNewConnectionForgetsTheOldSetUp() {
        val l = logging()
        l.onConnected()
        l.onRawMessage(StreamMessage.Config(320, 240, 0), 1)
        l.onConnected()
        l.onRawMessage(StreamMessage.Config(640, 480, 0), 2)
        assertTrue(l.start(runId, on, recordOnly = true))
        l.finish(null)
        l.close()

        val messages = File(runDir, RunFiles.STREAM_BIN).inputStream().use { input ->
            val reader = StreamReader(input)
            generateSequence { reader.read() }.toList()
        }
        assertEquals(listOf(StreamMessage.Config(640, 480, 0)), messages)
    }

    @Test
    fun utilizationIsSampledWhileLogging() {
        var cpu = 0L
        val l = logging(sampler = { UtilizationSampler({ now.get() }, { cpu += 1_000; cpu }, { 42 }, { 0 to 0.1f }) }, samplePeriodMs = 5)
        assertTrue(l.start(runId, on, recordOnly = true))
        val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5)
        while (threadsNamed("run-utilization").isEmpty()) {
            assertTrue("the sampler started", System.nanoTime() < deadline)
            Thread.sleep(2)
        }
        Thread.sleep(50)
        l.finish(null)
        l.close()

        assertTrue("the sampler stopped with the run", threadsNamed("run-utilization").isEmpty())
        val samples = rows(LogKind.UTILIZATION.file)
        assertTrue("sampled more than once: $samples", samples.size >= 2)
        samples.forEach { assertEquals(listOf("42", "0", "0.100", "unavailable"), it.drop(2)) }
    }

    @Test
    fun aCsvDetailWithCommasStaysOneCell() {
        val l = logging()
        assertTrue(l.start(runId, on, recordOnly = true))
        l.event("tracker_failed", "No \"vocabulary\", sorry")
        l.finish(null)
        l.close()

        val row = rows(LogKind.EVENTS.file).last()
        assertEquals(listOf("tracker_failed", "No \"vocabulary\", sorry"), row.drop(1))
    }

    @Test
    fun aFrameTimingForAFrameFromBeforeTheRunIsLeftOut() {
        val l = logging()
        assertTrue(l.start(runId, on, recordOnly = true))
        // A replayed glasses recording, started partway: frame 1 came before Start, its timing after.
        l.onRawMessage(StreamMessage.FrameTiming(ms(1), 1, 2, 3, 4, 5, 6, 7, 100, false), 1)
        l.onRawMessage(StreamMessage.Frame(false, ms(2), ByteArray(10)), 2)
        l.onRawMessage(StreamMessage.FrameTiming(ms(1), 1, 2, 3, 4, 5, 6, 7, 100, false), 3)
        l.onRawMessage(StreamMessage.FrameTiming(ms(2), 1, 2, 3, 4, 5, 6, 7, 100, false), 4)
        l.finish(null)
        l.close()

        val messages = File(runDir, RunFiles.STREAM_BIN).inputStream().use { input ->
            val reader = StreamReader(input)
            generateSequence { reader.read() }.toList()
        }
        assertEquals(listOf(ms(2), ms(2)), messages.map { (it as? StreamMessage.Frame)?.presentationTimeUs ?: (it as StreamMessage.FrameTiming).ptsUs })
    }

    @Test
    fun finishingAnotherRunChangesNothing() {
        val l = logging()
        assertTrue(l.start(runId, on, recordOnly = true))
        l.finish(null, runId = "20261030-180000-0000")
        assertTrue(l.active)
        l.finish(null, runId = runId)
        assertFalse(l.active)
    }

    private fun streamOf(name: String): List<StreamMessage> =
        File(File(folder.root, "runs/$name"), RunFiles.STREAM_BIN).inputStream().use { input ->
            val reader = StreamReader(input)
            generateSequence { reader.read() }.toList()
        }

    @Test
    fun aGlassesRunStartsWithItsOwnConfig() {
        val l = logging()
        val glasses = on.copy(input = InputKind.GLASSES)
        val device = StreamMessage.DeviceInfo("""{"deviceId":"glasses-1","imu":true}""")
        l.onConnected()
        l.onRawMessage(device, 1)
        assertTrue(l.start("20261030-180000-0000", glasses, recordOnly = true))
        l.onRawMessage(StreamMessage.Config(640, 480, 0), 2)
        l.onRawMessage(StreamMessage.CodecConfig(byteArrayOf(1)), 3)
        l.finish(null)

        // The same connection's next run: the glasses send a new Config and CodecConfig after StartCapture.
        assertTrue(l.start(runId, glasses, recordOnly = true))
        l.onRawMessage(StreamMessage.Config(1280, 720, 0), 4)
        l.onRawMessage(StreamMessage.CodecConfig(byteArrayOf(2)), 5)
        l.finish(null)
        l.close()

        assertEquals(
            "the earlier run's Config and CodecConfig don't lead it",
            listOf(device, StreamMessage.Config(1280, 720, 0), StreamMessage.CodecConfig(byteArrayOf(2))), streamOf(runId),
        )
        assertEquals("the validator's name for a glasses run", "glasses", runJson().getString("input"))
    }

    @Test
    fun aSecondReplayRunStartsWithTheReplaysSetUp() {
        val l = logging()
        l.onConnected()
        l.onRawMessage(StreamMessage.Config(640, 480, 0), 1)
        l.onRawMessage(StreamMessage.CodecConfig(byteArrayOf(1)), 2)
        assertTrue(l.start("20261030-180000-0000", on, recordOnly = true))
        l.finish(null)
        // A replay sends its set-up once, so the next run on the connection starts with it too.
        assertTrue(l.start(runId, on, recordOnly = true))
        l.finish(null)
        l.close()

        assertEquals(listOf(StreamMessage.Config(640, 480, 0), StreamMessage.CodecConfig(byteArrayOf(1))), streamOf(runId))
    }

    @Test
    fun runJsonHasTheRunsOwnLatestDeviceInfo() {
        val l = logging()
        l.onConnected()
        l.onRawMessage(StreamMessage.DeviceInfo("""{"deviceId":"glasses-1","runId":"20261030-180000-0000","fps":24}"""), 1)
        assertTrue(l.start(runId, on.copy(input = InputKind.GLASSES), recordOnly = true))
        // The glasses describe themselves again for this run's capture.
        l.onRawMessage(StreamMessage.DeviceInfo("""{"deviceId":"glasses-1","runId":"$runId","fps":30}"""), 2)
        l.finish(null)
        l.close()

        val device = runJson().getJSONObject("deviceInfo")
        assertEquals(runId, device.getString("runId"))
        assertEquals(30, device.getInt("fps"))
    }

    @Test
    fun runJsonCountsWhatTheTrackerLeftOut() {
        val l = logging()
        l.onConnected()
        assertTrue(l.start(runId, on, recordOnly = false, calibration = CalibrationFixtures.calibration()))
        l.onFusionGate(FusionGate.WAITING_INIT)
        l.onTrackResult(ms(0), TrackResult(TrackState.NEW_MAP, null, 1, 20.0))
        l.onTrackResult(ms(1), TrackResult(TrackState.INITIALISING, null, 1, 20.0))
        l.onTrackResult(ms(2), TrackResult(TrackState.NEW_MAP, null, 2, 20.0))
        now.addAndGet(2_500_000_000L)
        l.onFusionGate(FusionGate.OPEN)
        l.onFusionGate(FusionGate.PAUSED_LOST)
        l.onFusionGate(FusionGate.OPEN)
        l.finish(null, tracker = TrackerCounts(framesSkippedBySchedule = 40, framesDroppedNoImu = 2, framesDroppedByQueue = 3, imuReadingsTrimmed = 12, trackerRestarts = 1))
        l.close()

        val tracker = runJson().getJSONObject("tracker")
        assertEquals(40, tracker.getInt("framesSkippedBySchedule"))
        assertEquals(2, tracker.getInt("framesDroppedNoImu"))
        assertEquals(3, tracker.getInt("framesDroppedByQueue"))
        assertEquals(12, tracker.getInt("imuReadingsTrimmed"))
        assertEquals(2, tracker.getInt("newMaps"))
        assertEquals(1, tracker.getInt("trackerRestarts"))
        // From run.json's start to the first OPEN: the 2.5 s jump and a few clock ticks of 1 us.
        assertEquals(2.5, tracker.getDouble("timeToFirstOpenS"), 1e-4)
        val gates = rows(LogKind.EVENTS.file).filter { it[1] == "fusion_gate" }.map { it[2] }
        assertEquals(listOf("WAITING_INIT", "OPEN", "PAUSED_LOST", "OPEN"), gates)
    }

    @Test
    fun aCameraOnlyRunLogsEveryScaleSample() {
        val l = logging()
        l.onConnected()
        assertTrue(l.start(runId, on.copy(trackingMode = TrackingMode.CAMERA), recordOnly = false, calibration = CalibrationFixtures.calibration()))
        l.onScaleSample(ScaleSampleRecord(ms(0), 3, 120, 2.5, 0.04, 0.6, ScaleOutcome.SETTLED, 2.5))
        l.onScaleSample(ScaleSampleRecord(ms(1), 3, 12, null, null, 0.7, ScaleOutcome.NO_SAMPLE, 2.5))
        l.onScaleSample(ScaleSampleRecord(ms(2), 3, 190, 6.0, 0.2, 0.8, ScaleOutcome.UNCERTAIN, 2.5))
        l.onScaleSample(ScaleSampleRecord(ms(3), 3, 195, 2.6, 0.05, 0.9, ScaleOutcome.RESTORED, 2.55))
        l.onScaleSample(ScaleSampleRecord(ms(4), null, 80, 2.0, 0.1, 0.3, ScaleOutcome.IGNORED, null))
        l.finish(null)
        l.close()

        assertEquals(
            listOf(
                listOf(ms(0).toString(), "3", "120", "2.5", "0.04", "0.6", "settled", "2.5"),
                listOf(ms(1).toString(), "3", "12", "", "", "0.7", "no_sample", "2.5"),
                listOf(ms(2).toString(), "3", "190", "6.0", "0.2", "0.8", "uncertain", "2.5"),
                listOf(ms(3).toString(), "3", "195", "2.6", "0.05", "0.9", "restored", "2.55"),
                listOf(ms(4).toString(), "", "80", "2.0", "0.1", "0.3", "ignored", ""),
            ),
            rows(LogKind.SCALE_SAMPLES.file).map { it.drop(1) },
        )
        rows(LogKind.SCALE_SAMPLES.file).forEach { it[0].toLong() }
        val events = rows(LogKind.EVENTS.file).map { it.drop(1) }.filter { it[0].startsWith("scale_") }
        assertEquals(
            listOf(listOf(CaptureLogging.SCALE_UNCERTAIN, "sample 6.0, scale 2.5"), listOf(CaptureLogging.SCALE_RESTORED, "scale 2.55")),
            events,
        )
        assertEquals(5, runJson().getJSONObject("counts").getInt(LogKind.SCALE_SAMPLES.file))
    }

    @Test
    fun aCameraOnlyRunLogsItsScale() {
        val l = logging()
        l.onConnected()
        assertTrue(l.start(runId, on.copy(trackingMode = TrackingMode.CAMERA), recordOnly = false, calibration = CalibrationFixtures.calibration()))
        val raw = Pose(Vec3(0.1, 0.0, -0.5), Quat(1.0, 0.0, 0.0, 0.0))
        l.onTrackResult(ms(0), TrackResult(TrackState.TRACKING, raw, 3, 20.0))
        val scale = MapScale(l::onScaleSettled, newDepthScale = ::quickDepthScale)
        val generation = scale.restart()
        // A first map that never settled, then the one that did.
        scale.addSample(scale.follow(generation, 2)!!, 1.0, FAR_ENOUGH)
        val token = scale.follow(generation, 3)!!
        now.addAndGet(4_000_000_000L)
        repeat(5) { scale.addSample(token, 2.5, FAR_ENOUGH) }
        l.onTrackResult(ms(1), TrackResult(TrackState.TRACKING, FrameTrack.scaled(raw, 2.5), 3, 20.0, scale = 2.5))
        scale.addSample(token, 2.5, FAR_ENOUGH)
        l.finish(null, tracker = TrackerCounts(), mode = TrackingMode.CAMERA, scale = scale)
        l.close()

        val poses = rows(LogKind.POSES.file)
        assertEquals("before the scale settled: map units, no scale", "", poses[0][11])
        assertEquals("0.1", poses[0][3])
        assertEquals("2.5", poses[1][11])
        assertEquals(0.25, poses[1][3].toDouble(), 1e-12)

        val json = runJson()
        assertEquals("CAMERA", json.getJSONObject("settings").getString("trackingMode"))
        val tracker = json.getJSONObject("tracker")
        assertEquals("camera", tracker.getString("mode"))
        assertEquals(7, tracker.getInt("scaleSamples"))
        assertEquals(4.0, tracker.getDouble("scaleSettledS"), 1e-3)
        val maps = tracker.getJSONArray("finalScalePerMap")
        assertEquals(2, maps.length())
        assertEquals(2, maps.getJSONObject(0).getInt("mapId"))
        assertEquals(1, maps.getJSONObject(0).getInt("samples"))
        assertTrue("map 2 never settled", maps.getJSONObject(0).isNull("finalScale"))
        assertEquals(3, maps.getJSONObject(1).getInt("mapId"))
        assertEquals(6, maps.getJSONObject(1).getInt("samples"))
        assertEquals(2.5, maps.getJSONObject(1).getDouble("finalScale"), 1e-12)
        val settled = rows(LogKind.EVENTS.file).single { it[1] == CaptureLogging.SCALE_SETTLED }
        assertEquals("2.5 after 5 samples", settled[2])
    }

    @Test
    fun mergesAndFusionResumesAreLoggedAndCounted() {
        val l = logging()
        l.onConnected()
        assertTrue(l.start(runId, on.copy(trackingMode = TrackingMode.CAMERA), recordOnly = false, calibration = CalibrationFixtures.calibration()))
        val pose = Pose(Vec3(0.1, 0.0, -0.5), Quat(1.0, 0.0, 0.0, 0.0))
        l.onTrackResult(ms(0), TrackResult(TrackState.NEW_MAP, null, 1, 20.0))
        l.onTrackResult(ms(1), TrackResult(TrackState.INITIALISING, pose, 1, 20.0))
        l.onTrackResult(ms(2), TrackResult(TrackState.TRACKING, pose, 1, 20.0, merge = MapMerge(1, 0)))
        l.onMapMerged(MapMerge(1, 0))
        l.onFusionResumed(1)
        l.onTrackResult(ms(3), TrackResult(TrackState.TRACKING, pose, 4, 20.0, merge = MapMerge(4, 2)))
        l.onMapMerged(MapMerge(4, 2))
        l.onCarryover(1.04, accepted = true)
        l.onCarryover(0.5, accepted = false)
        l.finish(null, tracker = TrackerCounts(), mode = TrackingMode.CAMERA, keyframes = CaptureLogging.KeyframeCounts(fused = 12, skipped = 5))
        l.close()

        val events = rows(LogKind.EVENTS.file)
        assertEquals(listOf(listOf("1", "0"), listOf("4", "2")), events.filter { it[1] == "map_merged" }.map { it[2].split(",") })
        assertEquals(listOf("1"), events.filter { it[1] == "fusion_resumed" }.map { it[2] })
        assertTrue("the detail is one quoted cell", lines(LogKind.EVENTS.file).any { it.endsWith(",map_merged,\"1,0\"") })
        val json = runJson()
        val tracker = json.getJSONObject("tracker")
        assertEquals(2, tracker.getInt("mapMerges"))
        assertEquals(1, tracker.getInt("fusionResumes"))
        assertEquals("only the rejected one", 1, tracker.getInt("carryoversRejected"))
        assertEquals(listOf("1.04"), events.filter { it[1] == "carryover_checked" }.map { it[2] })
        assertEquals(listOf("0.5"), events.filter { it[1] == "carryover_rejected" }.map { it[2] })
        assertEquals(1, tracker.getInt("newMaps"))
        val keyframes = json.getJSONObject("keyframes")
        assertEquals(12, keyframes.getInt("fused"))
        assertEquals(5, keyframes.getInt("skippedCandidates"))
    }

    @Test
    fun anImuRunHasNoScale() {
        val l = logging()
        l.onConnected()
        assertTrue(l.start(runId, on, recordOnly = false, calibration = CalibrationFixtures.calibration()))
        l.finish(null, tracker = TrackerCounts(), mode = TrackingMode.CAMERA_IMU)
        l.close()

        val tracker = runJson().getJSONObject("tracker")
        assertEquals("camera+imu", tracker.getString("mode"))
        assertTrue(tracker.isNull("scaleSamples"))
        assertTrue(tracker.isNull("scaleSettledS"))
        assertTrue(tracker.isNull("finalScalePerMap"))
    }

    @Test
    fun aRunWhoseFusionNeverOpenedHasNoTimeToIt() {
        val l = logging()
        l.onConnected()
        assertTrue(l.start(runId, on, recordOnly = false, calibration = CalibrationFixtures.calibration()))
        l.onFusionGate(FusionGate.WAITING_INIT)
        l.finish(null, tracker = TrackerCounts())
        l.close()

        val tracker = runJson().getJSONObject("tracker")
        assertTrue(tracker.isNull("timeToFirstOpenS"))
        assertEquals(0, tracker.getInt("newMaps"))
    }

    @Test
    fun aRunWithoutATrackerHasNoTrackerCounts() {
        syntheticRun(logging(), recordOnly = true)
        assertTrue(runJson().has("tracker"))
        assertTrue(runJson().isNull("tracker"))
        assertTrue("nor a model's keyframes", runJson().isNull("keyframes"))
    }

    @Test
    fun connectionsAndTheirEndsSayWhatAndWhy() {
        val l = logging()
        l.onConnected("old glasses")
        assertTrue(l.start(runId, on, recordOnly = true))
        l.onDisconnected("ProtocolException: Unknown message type 99")
        l.onConnected("Inmo Air2")
        l.event(CaptureLogging.DECODER_ERROR, "IllegalStateException: codec died")
        l.onDisconnected("decoder failed: IllegalStateException: codec died")
        l.finish(null)
        l.close()

        val events = rows(LogKind.EVENTS.file).map { it.drop(1) }.filter { it[0] != "phase" }
        assertEquals(
            listOf(
                listOf("disconnected", "ProtocolException: Unknown message type 99"),
                listOf("connected", "Inmo Air2"),
                listOf("decoder_error", "IllegalStateException: codec died"),
                listOf("disconnected", "decoder failed: IllegalStateException: codec died"),
            ),
            events,
        )
    }
}
