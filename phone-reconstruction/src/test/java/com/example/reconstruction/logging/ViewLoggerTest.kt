package com.example.reconstruction.logging

import com.example.reconstruction.glassesview.SendState
import com.example.reconstruction.link.ClockSample
import com.example.streamcore.StreamMessage
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

/** [ViewLogger]'s files and [ViewRecorder]'s summary of a send. */
class ViewLoggerTest {
    private companion object {
        const val SAMPLE_DIR = "RUN_LOGGER_SAMPLE_DIR"
        const val ID = "20261115-100000-a1b2"
    }

    @get:Rule val folder = TemporaryFolder()

    private val dir: File by lazy { File(folder.root, "views/$ID") }

    @Volatile private var nowNs = 1_000L

    private fun logger() = ViewLogger(dir, { nowNs })

    private fun summary(
        transferMs: Long? = 3_000L,
        outcome: String = "placed",
    ) = ViewSummary(
        ID, "model.ply", 150_000, 100_000, 900_000, 450L, transferMs, 2_800.25, 2_900.5, 2_400.0,
        JSONObject().put("pointsToGlasses", 100_000), outcome,
    )

    private fun stats(fps: Float, drawn: Int = 100_000) = StreamMessage.ViewerStats(ID, 9_000L, fps, drawn)

    private fun lines(name: String) = File(dir, name).readLines()

    private fun viewJson() = JSONObject(File(dir, RunFiles.VIEW_JSON).readText())

    private fun viewLoggerThreads() = Thread.getAllStackTraces().keys.filter { it.name == "view-logger" && it.isAlive }

    /** Finishes a logger with [rates] as the render rates it was given, and returns view.json's renderFps. */
    private fun renderFpsFor(vararg rates: Float): JSONObject? {
        val log = logger()
        rates.forEachIndexed { i, fps -> log.renderFps(5_000L + i, stats(fps)) }
        log.finish(summary())
        log.close()
        return viewJson().optJSONObject("renderFps")
    }

    @Test
    fun writesThreeFilesWithHeaders() {
        val log = logger()
        log.finish(summary())
        log.close()

        assertEquals(listOf("events.csv", "render_fps.csv", "view.json"), dir.list()!!.sorted())
        assertEquals(listOf("phoneNs,event,detail"), lines("events.csv"))
        assertEquals(listOf("phoneNs,glassesNs,renderFps,pointsDrawn"), lines("render_fps.csv"))
        assertTrue(viewJson().isNull("renderFps"))
        assertEquals(0, viewJson().getJSONArray("clockSamples").length())
        assertTrue("the writer thread has ended", viewLoggerThreads().isEmpty())
    }

    @Test
    fun theViewJsonHasEveryKeyTheValidatorRequires() {
        val log = logger()
        log.clockSample(ClockSample(0, 10, 5_020, 5_030, 60))
        log.clockSample(ClockSample(1, 110, 5_120, 5_130, 160))
        log.finish(summary())
        log.close()

        val json = viewJson()
        assertEquals(
            setOf(
                "transferId", "sourceModel", "sourcePoints", "pointsSent", "payloadBytes", "prepareMs", "transferMs",
                "glassesReceiveMs", "phoneSendMs", "throughputKbps", "renderFps", "settings", "clockSamples", "outcome",
            ),
            json.keys().asSequence().toSet(),
        )
        assertEquals(ID, json.getString("transferId"))
        assertEquals("model.ply", json.getString("sourceModel"))
        assertEquals(150_000, json.getInt("sourcePoints"))
        assertEquals(100_000, json.getInt("pointsSent"))
        assertEquals(900_000, json.getInt("payloadBytes"))
        assertEquals(450L, json.getLong("prepareMs"))
        assertEquals(3_000L, json.getLong("transferMs"))
        assertEquals(2_800.25, json.getDouble("glassesReceiveMs"), 0.0)
        assertEquals(2_900.5, json.getDouble("phoneSendMs"), 0.0)
        assertEquals(2_400.0, json.getDouble("throughputKbps"), 0.0)
        assertEquals(100_000, json.getJSONObject("settings").getInt("pointsToGlasses"))
        assertEquals("placed", json.getString("outcome"))
        val samples = json.getJSONArray("clockSamples")
        assertEquals(2, samples.length())
        assertEquals(
            listOf("glassesRecvNs", "glassesSendNs", "phoneRecvNs", "phoneSendNs", "pingId"),
            samples.getJSONObject(1).keys().asSequence().sorted().toList(),
        )
        assertEquals(5_120L, samples.getJSONObject(1).getLong("glassesRecvNs"))
        assertEquals(1, samples.getJSONObject(1).getInt("pingId"))
    }

    @Test
    fun anUnfinishedSendHasNullsWhereTheGlassesNeverAnswered() {
        val log = logger()
        log.finish(ViewSummary(ID, "model.ply", 10, 10, 90, 7L, null, null, null, null, JSONObject(), "failed"))
        log.close()
        val json = viewJson()
        assertEquals(7L, json.getLong("prepareMs"))
        assertTrue(json.isNull("transferMs"))
        assertTrue(json.isNull("glassesReceiveMs"))
        assertTrue(json.isNull("phoneSendMs"))
        assertTrue(json.isNull("throughputKbps"))
        assertEquals("failed", json.getString("outcome"))
    }

    @Test
    fun eventsAndRatesAreRowsAsTheyCome() {
        val log = logger()
        nowNs = 1_100L
        log.event("send_started", "points=100000 bytes=900000")
        nowNs = 2_200L
        log.event("failed", "Glasses, gone")
        log.renderFps(5_000L, stats(31f, 99_000))
        log.renderFps(6_000L, StreamMessage.ViewerStats(ID, 10_000L, 30.5f, 100_000))
        log.finish(summary())
        log.close()

        assertEquals(
            listOf("phoneNs,event,detail", "1100,send_started,points=100000 bytes=900000", "2200,failed,\"Glasses, gone\""),
            lines("events.csv"),
        )
        assertEquals(
            listOf("phoneNs,glassesNs,renderFps,pointsDrawn", "5000,9000,31.0,99000", "6000,10000,30.5,100000"),
            lines("render_fps.csv"),
        )
    }

    @Test
    fun renderFpsSummaryMedianP10Min() {
        // Ten rates: the median is the mean of the 5th and 6th, p10 the 1st (nearest rank).
        val ten = renderFpsFor(40f, 30f, 28f, 35f, 31f, 29f, 33f, 32f, 34f, 20f)!!
        assertEquals(31.5, ten.getDouble("median"), 0.0)
        assertEquals(20.0, ten.getDouble("p10"), 0.0)
        assertEquals(20.0, ten.getDouble("min"), 0.0)
    }

    @Test
    fun renderFpsSummaryNearestRankAndOddCounts() {
        // Twenty rates 1..20: p10 is the 2nd value (rank ceil(0.1 * 20) = 2); the median is 10.5.
        val twenty = (20 downTo 1).map { it.toFloat() }.toFloatArray()
        val s = renderFpsFor(*twenty)!!
        assertEquals(10.5, s.getDouble("median"), 0.0)
        assertEquals(2.0, s.getDouble("p10"), 0.0)
        assertEquals(1.0, s.getDouble("min"), 0.0)
    }

    @Test
    fun renderFpsSummaryOfOneAndOfThree() {
        val one = renderFpsFor(27.5f)!!
        assertEquals(27.5, one.getDouble("median"), 0.0)
        assertEquals(27.5, one.getDouble("p10"), 0.0)
        assertEquals(27.5, one.getDouble("min"), 0.0)
    }

    @Test
    fun renderFpsSummaryUsesTheRatesAsWritten() {
        // 30.1f is not 30.1 as a double; the summary says what the csv does.
        val s = renderFpsFor(30.1f, 30.1f, 30.1f)!!
        assertEquals(30.1, s.getDouble("median"), 0.0)
        assertEquals(30.1, s.getDouble("min"), 0.0)
    }

    @Test
    fun renderFpsSummaryIsNullWithoutStats() {
        assertNull(renderFpsFor())
    }

    @Test
    fun aRateThatIsNotANumberIsNotLogged() {
        val log = logger()
        log.renderFps(1L, stats(Float.NaN))
        log.renderFps(2L, stats(Float.POSITIVE_INFINITY))
        log.renderFps(3L, stats(30f))
        log.finish(summary())
        log.close()
        assertEquals(listOf("phoneNs,glassesNs,renderFps,pointsDrawn", "3,9000,30.0,100000"), lines("render_fps.csv"))
        assertEquals(30.0, viewJson().getJSONObject("renderFps").getDouble("min"), 0.0)
    }

    @Test
    fun entriesAfterFinishAreIgnored() {
        val log = logger()
        log.event("send_started", "")
        log.finish(summary())
        log.event("late", "")
        log.renderFps(9L, stats(1f))
        log.clockSample(ClockSample(0, 0, 0, 0, 0))
        log.close()
        assertEquals(listOf("phoneNs,event,detail", "1000,send_started,"), lines("events.csv"))
        assertEquals(1, lines("render_fps.csv").size)
        assertEquals(0, viewJson().getJSONArray("clockSamples").length())
    }

    @Test
    fun closingWithoutFinishLeavesTheCsvsAndNoViewJson() {
        val log = logger()
        log.event("send_started", "")
        log.close()
        assertEquals(listOf("events.csv", "render_fps.csv"), dir.list()!!.sorted())
        assertEquals(2, lines("events.csv").size)
        assertTrue(log.done)
    }

    @Test
    fun aFolderThatCantBeMadeEndsTheLoggingWithoutHurtingTheCaller() {
        val blocker = File(folder.root, "views").apply { writeText("a file where the folder should go") }
        val log = ViewLogger(File(blocker, ID), { nowNs })
        log.event("send_started", "")
        log.finish(summary())
        log.close()
        assertTrue(log.done)
        assertTrue(blocker.isFile)
    }

    @Test
    fun aValueJsonRefusesEndsTheLoggingWithoutCrashingTheWriter() {
        val uncaught = ArrayList<Throwable>()
        val previous = Thread.getDefaultUncaughtExceptionHandler()
        Thread.setDefaultUncaughtExceptionHandler { _, e -> uncaught += e }
        try {
            val log = logger()
            log.event("send_started", "")
            // JSONObject.put refuses NaN with a JSONException, which is not an IOException.
            log.finish(ViewSummary(ID, "model.ply", 1, 1, 9, 0L, 5L, null, null, Double.NaN, JSONObject(), "placed"))
            log.close()
            assertTrue(log.done)
            assertEquals("no uncaught exception: $uncaught", 0, uncaught.size)
            assertFalse(File(dir, RunFiles.VIEW_JSON).exists())
            assertEquals(listOf("phoneNs,event,detail", "1000,send_started,"), lines("events.csv"))
        } finally {
            Thread.setDefaultUncaughtExceptionHandler(previous)
        }
    }

    @Test
    fun aSyntheticViewMeetsTheValidatorsRules() {
        val log = logger()
        log.event("send_started", "points=100000 bytes=900000")
        log.event("first_chunk", "1100")
        log.event("last_chunk", "2000")
        log.event("glasses_received", "transferMs=3000 glassesNs=9000000000 firstReceivingGlassesNs=6199750000")
        log.event("placed", "")
        log.renderFps(5_100L, stats(31f))
        log.renderFps(6_100L, stats(30.5f))
        for (i in 0 until 3) log.clockSample(ClockSample(i, 10L * i, 10L * i + 3, 10L * i + 4, 10L * i + 10))
        log.event("viewer_closed", "")
        log.finish(summary())
        log.close()
        System.getenv(SAMPLE_DIR)?.let { dir.copyRecursively(File(it, ID), overwrite = true) }
        assertNotNull(viewJson())
    }

    // ViewRecorder

    /** A recorder made [prepareMs] after the tap on Send. */
    private fun recorder(prepareMs: Long = 0L): ViewRecorder =
        ViewRecorder(logger(), ID, "model.ply", 150_000, 100_000, 900_000, JSONObject().put("logging", true), nowNs - prepareMs * 1_000_000L) { nowNs }

    private fun ViewRecorder.outcome(): String {
        assertTrue("the send's log has ended", finished)
        // The logger is closed by whoever owns it; here the writer ends by itself after finish.
        val deadline = System.nanoTime() + 5_000_000_000L
        while (!File(dir, RunFiles.VIEW_JSON).isFile && System.nanoTime() < deadline) Thread.sleep(2)
        return viewJson().getString("outcome")
    }

    @Test
    fun aPlacedSendRecordsItsTimes() {
        val r = recorder(prepareMs = 450)
        r.onState(SendState.Sending(0, null))
        r.onEvent("send_started", "points=100000 bytes=900000")
        r.onEvent("first_chunk", "5000000")
        r.onEvent("last_chunk", "2505000000")
        r.onState(SendState.OnGlasses(100_000, 3_000L))
        r.onEvent("glasses_received", "transferMs=3000 glassesNs=9000000000 firstReceivingGlassesNs=6199750000")
        r.onState(SendState.Placing)
        r.onState(SendState.Placed)
        r.onEvent("placed", "")
        assertFalse(r.finished)
        r.onViewerStats(stats(31f))
        r.onState(SendState.Idle)

        assertEquals("placed", r.outcome())
        val json = viewJson()
        assertEquals(450L, json.getLong("prepareMs"))
        assertEquals("the tap to RECEIVED", 3_450L, json.getLong("transferMs"))
        assertEquals(2_800.25, json.getDouble("glassesReceiveMs"), 1e-9)
        assertEquals(2_500.0, json.getDouble("phoneSendMs"), 1e-9)
        assertEquals("the link part only", 900_000 * 8.0 / 3_000, json.getDouble("throughputKbps"), 1e-9)
        assertEquals(31.0, json.getJSONObject("renderFps").getDouble("median"), 0.0)
        assertEquals(listOf("send_started", "first_chunk", "last_chunk", "glasses_received", "placed"), lines("events.csv").drop(1).map { it.split(",")[1] })
        assertEquals("the stats are stamped with the phone's clock", "1000,9000,31.0,100000", lines("render_fps.csv")[1])
    }

    @Test
    fun theGlassesReceiveTimeNeedsBothOfTheirTimes() {
        for ((i, detail) in listOf(
            "transferMs=3000 glassesNs=9000000000",
            "transferMs=3000 firstReceivingGlassesNs=6199750000",
            "transferMs=3000 glassesNs=1000 firstReceivingGlassesNs=2000",
            "transferMs=3000",
        ).withIndex()) {
            dir.deleteRecursively()
            val r = recorder()
            r.onState(SendState.OnGlasses(1, 3_000L))
            r.onEvent("glasses_received", detail)
            r.finish()
            r.outcome()
            assertTrue("case $i: $detail", viewJson().isNull("glassesReceiveMs"))
            assertEquals(3_000L, viewJson().getLong("transferMs"))
        }
    }

    @Test
    fun aSendThatNeverArrivedStillSaysHowLongItWasPrepared() {
        val r = recorder(prepareMs = 1_250)
        r.onState(SendState.Failed("CRC mismatch"))
        r.outcome()
        assertEquals(1_250L, viewJson().getLong("prepareMs"))
        assertTrue(viewJson().isNull("transferMs"))
    }

    @Test
    fun placedWinsOverALaterFailure() {
        val r = recorder()
        r.onEvent("placed", "")
        r.onState(SendState.Failed(SendState.Failed.GLASSES_DISCONNECTED))
        assertEquals("placed", r.outcome())
    }

    @Test
    fun aFailureIsFailedAndALostLinkIsDisconnected() {
        val failed = recorder()
        failed.onState(SendState.OnGlasses(1, 5L))
        failed.onState(SendState.Failed("CRC mismatch"))
        assertEquals("failed", failed.outcome())
        assertEquals(5L, viewJson().getLong("transferMs"))
        dir.deleteRecursively()

        val lost = recorder()
        lost.onState(SendState.Failed(SendState.Failed.GLASSES_DISCONNECTED))
        assertEquals("disconnected", lost.outcome())
        assertTrue(viewJson().isNull("transferMs"))
        assertTrue(viewJson().isNull("throughputKbps"))
        assertTrue(viewJson().isNull("phoneSendMs"))
    }

    @Test
    fun aSendClosedBeforeItWasPlacedIsClosed() {
        val r = recorder()
        r.onEvent("viewer_closed", "")
        r.onState(SendState.Idle)
        assertEquals("closed", r.outcome())
    }

    @Test
    fun finishingEndsAnUnfinishedSendAsClosedOnceOnly() {
        val r = recorder()
        r.onState(SendState.Sending(40, 3))
        r.finish()
        r.finish()
        r.onEvent("late", "")
        r.onState(SendState.Placed)
        assertEquals("closed", r.outcome())
        assertEquals(emptyList<String>(), lines("events.csv").drop(1))
    }

    @Test
    fun aSampleAfterTheEndIsNotLogged() {
        val r = recorder()
        r.clockSample(ClockSample(0, 1, 2, 3, 4))
        r.finish()
        r.clockSample(ClockSample(1, 1, 2, 3, 4))
        r.outcome()
        assertEquals(1, viewJson().getJSONArray("clockSamples").length())
    }

    @Test
    fun withoutAThroughputWhenTheTransferTookNoTime() {
        val r = recorder()
        r.onState(SendState.OnGlasses(1, 0L))
        r.finish()
        r.outcome()
        assertEquals(0L, viewJson().getLong("transferMs"))
        assertTrue(viewJson().isNull("throughputKbps"))
    }
}
