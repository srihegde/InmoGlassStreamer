package com.example.reconstruction.logging

import com.example.streamcore.CaptureState
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamReader
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.io.FileNotFoundException
import java.io.FileOutputStream
import java.io.FilterOutputStream
import java.io.IOException
import java.io.OutputStream
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

class RunLoggerTest {
    @get:Rule val folder = TemporaryFolder()

    private val dir: File by lazy { File(folder.root, "runs/20261030-191500-a3f9") }

    @Volatile private var nowNs = 1_000_000_000L
    @Volatile private var free = 10L shl 30

    private fun logger(
        queueCapacity: Int = 65_536,
        freeBytes: (File) -> Long = { free },
    ) = RunLogger(dir, queueCapacity = queueCapacity, freeBytes = freeBytes, clock = { nowNs })

    private val messages = listOf(
        StreamMessage.DeviceInfo("""{"model":"Inmo Air2","deviceId":"glasses-1","imu":true}"""),
        StreamMessage.CaptureStatus(CaptureState.STARTING, "20261030-191500-a3f9", ""),
        StreamMessage.Config(640, 480, 0),
        StreamMessage.CodecConfig(byteArrayOf(0, 0, 0, 1, 0x67, 1, 2, 0, 0, 0, 1, 0x68, 3)),
        StreamMessage.Frame(true, 1_000_000L, ByteArray(9_000) { it.toByte() }),
        StreamMessage.ImuBatch(listOf(ImuSample(ImuKind.GYRO, 1_000_000_000L, 0.1f, 0.2f, 0.3f), ImuSample(ImuKind.ACCEL, 1_001_000_000L, 0f, 9.8f, 0f))),
        StreamMessage.FrameTiming(1_000_000L, 1, 2, 3, 4, 5, 6, 7, 9_000, true),
        StreamMessage.ClockPong(0, 10, 20, 30),
        StreamMessage.GlassesStats("""{"cpu":0.5}"""),
        StreamMessage.Frame(false, 1_033_333L, ByteArray(700) { 7 }),
    )

    private fun lines(name: String): List<String> = File(dir, name).readLines()

    private fun runJson(): JSONObject = JSONObject(File(dir, RunFiles.RUN_JSON).readText())

    private fun loggerThreads() = Thread.getAllStackTraces().keys.filter { it.name == "run-logger" && it.isAlive }

    private fun awaitTrue(what: String, condition: () -> Boolean) {
        val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5)
        while (!condition()) {
            if (System.nanoTime() > deadline) throw AssertionError("Timed out waiting until $what")
            Thread.sleep(2)
        }
    }

    @Test
    fun writesAllFilesWithHeaders() {
        val log = logger()
        log.start("""{"runId":"20261030-191500-a3f9"}""")
        log.finish("{}")
        log.close()

        assertEquals(
            (listOf("run.json", "stream.bin", "stream-index.csv") + LogKind.values().map { it.file }).sorted(),
            dir.list()!!.sorted(),
        )
        assertEquals(listOf("seq,type,phoneRecvNs,bytes"), lines(RunFiles.STREAM_INDEX))
        for (kind in LogKind.values()) assertEquals(kind.file, listOf(kind.header), lines(kind.file))
        assertEquals(0L, File(dir, RunFiles.STREAM_BIN).length())
    }

    @Test
    fun linesGoToTheirKindsFile() {
        val log = logger()
        log.start("{}")
        log.event(LogKind.PHONE_TIMING, "1000000,received,5")
        log.event(LogKind.EVENTS, "6,phase,PAUSED")
        log.event(LogKind.PHONE_TIMING, "1000000,decoded,7")
        log.finish("{}")
        log.close()

        assertEquals(listOf("ptsUs,stage,phoneNs", "1000000,received,5", "1000000,decoded,7"), lines(LogKind.PHONE_TIMING.file))
        assertEquals(listOf("phoneNs,event,detail", "6,phase,PAUSED"), lines(LogKind.EVENTS.file))
    }

    @Test
    fun streamBinReplaysToSameMessages() {
        val log = logger()
        log.start("{}")
        messages.forEachIndexed { i, m -> log.raw(m, 5_000L + i) }
        log.finish("{}")
        log.close()

        val read = File(dir, RunFiles.STREAM_BIN).inputStream().use { input ->
            val reader = StreamReader(input)
            generateSequence { reader.read() }.toList()
        }
        assertEquals(messages, read)

        // One index row per message, in file order: its type byte and its size with the 5-byte header.
        val bytes = File(dir, RunFiles.STREAM_BIN).readBytes()
        val index = lines(RunFiles.STREAM_INDEX).drop(1).map { it.split(",").map(String::toLong) }
        assertEquals(messages.size, index.size)
        var offset = 0
        index.forEachIndexed { i, (seq, type, recvNs, size) ->
            assertEquals(i.toLong(), seq)
            assertEquals(bytes[offset].toLong() and 0xFF, type)
            val payload = java.nio.ByteBuffer.wrap(bytes, offset + 1, 4).int
            assertEquals(5L + payload, size)
            assertEquals(5_000L + i, recvNs)
            offset += size.toInt()
        }
        assertEquals(bytes.size, offset)
        assertEquals("a Frame is wire type 3", 3L, index[4][1])
    }

    @Test
    fun fullQueueDropsAndCounts() {
        val release = CountDownLatch(1)
        // The writer checks the free space once its files are open: hold it there while the queue fills.
        val log = logger(queueCapacity = 4, freeBytes = {
            assertTrue(release.await(5, TimeUnit.SECONDS))
            free
        })
        log.start("{}")
        messages.forEachIndexed { i, m -> log.raw(m, i.toLong()) }
        log.event(LogKind.EVENTS, "1,phase,PAUSED")
        assertEquals(7L, log.droppedEntries)
        release.countDown()
        log.finish("{}")
        log.close()

        val index = lines(RunFiles.STREAM_INDEX).drop(1).map { it.split(",") }
        assertEquals("the first four were kept", listOf("0", "1", "2", "3"), index.map { it[0] })
        assertEquals(listOf("phoneNs,event,detail"), lines(LogKind.EVENTS.file))
        assertEquals(7, runJson().getInt("droppedEntries"))
    }

    @Test
    fun lowStorageStopsLoggingCaptureContinues() {
        val log = logger()
        log.start("{}")
        log.raw(messages[0], 1)
        log.event(LogKind.PHONE_TIMING, "1,received,1")
        awaitTrue("the first entries were written") { log.writtenEntries == 2L }
        assertFalse(log.stoppedForStorage)

        free = 100L shl 20
        nowNs += 2_000_000_000L // the next check is due
        log.raw(messages[2], 2)
        awaitTrue("logging stopped") { log.stoppedForStorage }

        // Whatever comes next is ignored without a fuss, and isn't counted as dropped.
        repeat(100) { log.raw(messages[4], 3L + it) }
        log.event(LogKind.PHONE_TIMING, "2,received,3")
        log.finish("""{"end":{"phoneNs":99}}""")
        log.close()

        assertTrue(loggerThreads().isEmpty())
        assertEquals(0L, log.droppedEntries)
        val index = lines(RunFiles.STREAM_INDEX).drop(1)
        assertTrue("no more than the entries before the check, got ${index.size}", index.size <= 2)
        assertEquals(listOf("ptsUs,stage,phoneNs", "1,received,1"), lines(LogKind.PHONE_TIMING.file))
        val stop = lines(LogKind.EVENTS.file).drop(1).single().split(",")
        assertEquals("logging_stopped", stop[1])
        assertEquals(nowNs.toString(), stop[0])
        val json = runJson()
        assertTrue(json.getBoolean("stoppedForStorage"))
        assertEquals(99, json.getJSONObject("end").getInt("phoneNs"))
    }

    @Test
    fun startingWithLowStorageStillWritesTheRunsDescription() {
        free = 0
        val log = logger()
        log.start("""{"runId":"r"}""")
        awaitTrue("logging stopped") { log.stoppedForStorage }
        log.raw(messages[0], 1)
        log.finish("{}")
        log.close()

        assertEquals(listOf("seq,type,phoneRecvNs,bytes"), lines(RunFiles.STREAM_INDEX))
        assertTrue(runJson().getBoolean("stoppedForStorage"))
        assertEquals("r", runJson().getString("runId"))
    }

    @Test
    fun finishRecordsSummary() {
        val log = logger()
        log.start("""{"runId":"20261030-191500-a3f9","recordOnly":true,"start":{"phoneNs":1}}""")
        // The start's description is on disk while the run goes on.
        awaitTrue("run.json was written") { File(dir, RunFiles.RUN_JSON).isFile }
        assertEquals("20261030-191500-a3f9", JSONObject(File(dir, RunFiles.RUN_JSON).readText()).getString("runId"))

        messages.take(3).forEach { log.raw(it, 1) }
        log.event(LogKind.CLOCK, "0,1,2,3,4,5,6")
        log.finish("""{"end":{"phoneNs":2},"clock":{"finalOffsetNs":-12,"rttNs":3000,"samples":1}}""")
        log.close()

        val json = runJson()
        assertEquals("20261030-191500-a3f9", json.getString("runId"))
        assertTrue(json.getBoolean("recordOnly"))
        assertEquals(1, json.getJSONObject("start").getInt("phoneNs"))
        assertEquals(2, json.getJSONObject("end").getInt("phoneNs"))
        assertEquals(-12, json.getJSONObject("clock").getInt("finalOffsetNs"))
        assertEquals(0, json.getInt("droppedEntries"))
        assertFalse(json.getBoolean("stoppedForStorage"))
        assertTrue("all was written", json.isNull("loggingError"))
        val counts = json.getJSONObject("counts")
        assertEquals(3, counts.getInt("stream-index.csv"))
        assertEquals(1, counts.getInt("clock.csv"))
        assertEquals(0, counts.getInt("poses.csv"))
    }

    @Test
    fun entriesAfterFinishAreIgnored() {
        val log = logger()
        log.start("{}")
        log.raw(messages[0], 1)
        log.finish("{}")
        log.raw(messages[2], 2)
        log.event(LogKind.EVENTS, "3,phase,DONE")
        log.close()

        assertEquals(2, lines(RunFiles.STREAM_INDEX).size)
        assertEquals(1, lines(LogKind.EVENTS.file).size)
        assertEquals(0L, log.droppedEntries)
    }

    @Test
    fun doneOnceTheWriterHasFinished() {
        val log = logger()
        assertFalse("not started", log.done)
        log.start("{}")
        assertFalse(log.done)
        log.close()
        assertTrue(log.done)
    }

    @Test
    fun nothingCreatedWhenNotStarted() {
        val log = logger()
        log.raw(messages[0], 1)
        log.event(LogKind.EVENTS, "1,phase,CAPTURING")
        log.finish("{}")
        log.close()

        assertFalse(dir.exists())
        assertFalse(File(folder.root, "runs").exists())
        assertTrue(loggerThreads().isEmpty())
        assertEquals(0L, log.droppedEntries)
    }

    @Test
    fun closeFinishesARunThatWasntFinished() {
        val log = logger()
        log.start("""{"runId":"r"}""")
        log.raw(messages[0], 1)
        log.close()

        assertTrue(loggerThreads().isEmpty())
        assertEquals(2, lines(RunFiles.STREAM_INDEX).size)
        assertEquals(0, runJson().getInt("droppedEntries"))
    }

    @Test
    fun aFileThatCantBeWrittenStopsTheLogAndSaysWhy() {
        val failing = object : OutputStream() {
            override fun write(b: Int) = throw IOException("disk said no")
            override fun write(b: ByteArray, off: Int, len: Int) = throw IOException("disk said no")
        }
        val log = RunLogger(dir, freeBytes = { free }, clock = { nowNs }, openFile = { f ->
            if (f.name == RunFiles.STREAM_BIN) failing else FileOutputStream(f)
        })
        log.start("{}")
        log.raw(messages[0], 1) // buffered: the failure shows at the next flush
        log.event(LogKind.EVENTS, "5,phase,PAUSED")
        awaitTrue("the first entries were written") { log.writtenEntries == 2L }
        nowNs += 2_000_000_000L
        log.event(LogKind.PHONE_TIMING, "1,received,1")
        awaitTrue("logging stopped") { log.loggingError != null }
        log.raw(messages[2], 2)
        log.finish("{}")
        log.close()

        assertEquals("disk said no", log.loggingError)
        assertFalse("not for lack of space", log.stoppedForStorage)
        assertEquals(listOf("5,phase,PAUSED", "$nowNs,logging_error,disk said no"), lines(LogKind.EVENTS.file).drop(1))
        val json = runJson()
        assertEquals("disk said no", json.getString("loggingError"))
        assertFalse(json.getBoolean("stoppedForStorage"))
    }

    @Test
    fun aFileThatCantBeOpenedClosesTheOnesOpenedBefore() {
        class Tracked(out: OutputStream) : FilterOutputStream(out) {
            @Volatile var closed = false

            override fun close() {
                closed = true
                super.close()
            }
        }
        val opened = java.util.Collections.synchronizedList(mutableListOf<Tracked>())
        val log = RunLogger(dir, freeBytes = { free }, clock = { nowNs }, openFile = { f ->
            if (f.name == LogKind.MODEL.file) throw FileNotFoundException("no room for ${f.name}")
            Tracked(FileOutputStream(f)).also { opened += it }
        })
        log.start("""{"runId":"r"}""")
        awaitTrue("the open failed") { log.loggingError != null }
        log.raw(messages[0], 1)
        log.close()

        assertEquals("stream.bin, the index and the four logs before model-updates.csv", 6, opened.size)
        assertTrue("every one opened is closed", opened.all { it.closed })
        assertEquals("no room for model-updates.csv", runJson().getString("loggingError"))
        assertEquals("r", runJson().getString("runId"))
    }
}
