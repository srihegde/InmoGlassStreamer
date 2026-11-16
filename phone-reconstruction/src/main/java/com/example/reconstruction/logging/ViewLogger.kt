package com.example.reconstruction.logging

import android.util.Log
import com.example.reconstruction.link.ClockSample
import com.example.streamcore.StreamMessage
import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedWriter
import java.io.Closeable
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.io.OutputStreamWriter
import java.util.concurrent.LinkedBlockingQueue
import kotlin.concurrent.thread
import kotlin.math.ceil

/**
 * What a send to the glasses was, for `view.json` (see [RunFiles.VIEW_JSON]). The render-fps summary and the
 * clock samples are not here: [ViewLogger] has them from [ViewLogger.renderFps] and [ViewLogger.clockSample].
 * [transferMs] (the send's start to the glasses' RECEIVED, phone clock), [phoneSendMs] (the first chunk to
 * the last, written) and [throughputKbps] are null for a send that never finished or never got that far.
 * [prepareMs] is the tap on Send to the sender's start (the model thinned and encoded), and [transferMs] the
 * tap to RECEIVED, so it includes it; [throughputKbps] is the payload over the link part only
 * ([transferMs] minus [prepareMs], as the sender measured it). [glassesReceiveMs] is the glasses' RECEIVED
 * time less their first RECEIVING time, both on the glasses' clock; null if either is unknown.
 */
data class ViewSummary(
    val transferId: String,
    val sourceModel: String,
    val sourcePoints: Int,
    val pointsSent: Int,
    val payloadBytes: Int,
    val prepareMs: Long,
    val transferMs: Long?,
    val glassesReceiveMs: Double?,
    val phoneSendMs: Double?,
    val throughputKbps: Double?,
    /** The settings in force when the send started. */
    val settings: JSONObject,
    /** `placed`, `failed`, `closed` or `disconnected`. */
    val outcome: String,
)

/**
 * Writes one send's files into [dir] (`views/<transferId>/`, see [RunFiles]) on a thread of its own
 * ("view-logger"), so the caller never waits for the disk: [event], [renderFps] and [clockSample] queue the
 * entry and return. The thread makes the folder and opens `events.csv` and `render_fps.csv` with their
 * headers, writes each row as it comes (a send logs about one row a second) and, on [finish], `view.json`
 * (with the summary of the render fps seen and the clock samples given) after the rest. [clock] is the
 * phone's clock in nanoseconds, which stamps [event].
 *
 * The render-fps summary is over the finite rates given: `median` (the mean of the middle two for an even
 * count), `p10` (nearest rank: the value 10% of the rates are at or below) and `min`; null with none.
 *
 * Entries after [finish] or [close] are ignored. [finish] returns at once; [close] ends a send that wasn't
 * finished (no view.json is written then) and waits for the writer, so call it off the main thread.
 * A file that can't be written ends the logging with a log line. Thread-safe.
 */
class ViewLogger(private val dir: File, private val clock: () -> Long) : Closeable {

    private sealed interface Entry

    private class Event(val phoneNs: Long, val name: String, val detail: String) : Entry

    private class Fps(val phoneNs: Long, val glassesNs: Long, val renderFps: Float, val pointsDrawn: Int) : Entry

    private class Clock(val sample: ClockSample) : Entry

    private class Finish(val summary: ViewSummary) : Entry

    private object Stop : Entry

    // Volume is a row a second, so the queue is unbounded rather than dropping entries.
    private val queue = LinkedBlockingQueue<Entry>()
    @Volatile private var ended = false

    // The writer's own, set before it starts.
    private val rates = ArrayList<Float>()
    private val samples = ArrayList<ClockSample>()

    private val writer: Thread = thread(name = "view-logger") { write() }

    /** Whether the writer has finished: [finish] or [close] was called and everything queued is written. */
    val done: Boolean get() = !writer.isAlive

    /** Something that happened to the send, now, for events.csv. */
    fun event(name: String, detail: String) = offer(Event(clock(), name, detail))

    /** The glasses' [s], which reached the phone at [phoneNs], for render_fps.csv. A non-finite rate is not logged. */
    fun renderFps(phoneNs: Long, s: StreamMessage.ViewerStats) {
        if (!s.renderFps.isFinite()) {
            Log.w(TAG, "Not logging a render rate of ${s.renderFps}")
            return
        }
        offer(Fps(phoneNs, s.glassesNs, s.renderFps, s.pointsDrawn))
    }

    /** A clock-sync sample taken during the send, for view.json. */
    fun clockSample(s: ClockSample) = offer(Clock(s))

    /** Ends the send: view.json is written once everything queued is, and the files are closed. Returns at once. */
    fun finish(summary: ViewSummary) = offer(Finish(summary), ending = true)

    /** Ends a send that wasn't finished, and waits for the writer. */
    override fun close() {
        offer(Stop, ending = true)
        try {
            writer.join(CLOSE_TIMEOUT_MS)
            if (writer.isAlive) Log.w(TAG, "The view log in $dir is still being written")
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    @Synchronized
    private fun offer(e: Entry, ending: Boolean = false) {
        if (ended) return
        if (ending) ended = true
        queue.add(e)
    }

    // The writer thread from here on.

    private fun write() {
        val opened = ArrayList<BufferedWriter>()
        try {
            if (!dir.isDirectory && !dir.mkdirs()) throw IOException("Can't make the folder $dir")
            val events = csv(LogKind.EVENTS.file, LogKind.EVENTS.header, opened)
            val fps = csv(RunFiles.RENDER_FPS_CSV, RunFiles.RENDER_FPS_HEADER, opened)
            Log.i(TAG, "Logging the send in $dir")
            while (true) {
                when (val e = queue.take()) {
                    is Event -> events.line("${e.phoneNs},${RunFiles.csvCell(e.name)},${RunFiles.csvCell(e.detail)}")
                    is Fps -> {
                        rates += e.renderFps
                        fps.line("${e.phoneNs},${e.glassesNs},${e.renderFps},${e.pointsDrawn}")
                    }
                    is Clock -> samples += e.sample
                    is Finish -> {
                        // The folder is complete before view.json says it is.
                        opened.forEach(BufferedWriter::close)
                        opened.clear()
                        writeViewJson(e.summary)
                        return
                    }
                    Stop -> return
                }
            }
        } catch (e: IOException) {
            Log.e(TAG, "Couldn't write the view log in $dir; logging stops", e)
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        } catch (e: Exception) {
            // Diagnostics must not take the app down: a bad value for view.json (a JSONException) ends the log.
            Log.e(TAG, "Couldn't write the view log in $dir; logging stops", e)
        } finally {
            ended = true
            for (w in opened) {
                try {
                    w.close()
                } catch (ignored: IOException) {
                    // Nothing more can be done with it.
                }
            }
        }
    }

    /** Opens [name] with its [header], and adds it to [opened] so it is closed whatever happens. */
    private fun csv(name: String, header: String, opened: MutableList<BufferedWriter>): BufferedWriter {
        val w = BufferedWriter(OutputStreamWriter(FileOutputStream(File(dir, name)), Charsets.UTF_8))
        opened += w
        w.line(header)
        return w
    }

    private fun BufferedWriter.line(text: String) {
        write(text)
        write('\n'.code)
        flush()
    }

    /** Replaces view.json whole, so it is never left half-written. */
    private fun writeViewJson(s: ViewSummary) {
        val json = JSONObject()
            .put("transferId", s.transferId)
            .put("sourceModel", s.sourceModel)
            .put("sourcePoints", s.sourcePoints)
            .put("pointsSent", s.pointsSent)
            .put("payloadBytes", s.payloadBytes)
            .put("prepareMs", s.prepareMs)
            .put("transferMs", s.transferMs ?: JSONObject.NULL)
            .put("glassesReceiveMs", s.glassesReceiveMs ?: JSONObject.NULL)
            .put("phoneSendMs", s.phoneSendMs ?: JSONObject.NULL)
            .put("throughputKbps", s.throughputKbps ?: JSONObject.NULL)
            .put("renderFps", renderFpsSummary() ?: JSONObject.NULL)
            .put("settings", s.settings)
            .put("clockSamples", JSONArray().apply { samples.forEach { put(clockJson(it)) } })
            .put("outcome", s.outcome)
        val target = File(dir, RunFiles.VIEW_JSON)
        val temporary = File(dir, RunFiles.VIEW_JSON + ".tmp")
        temporary.writeText(json.toString(2) + "\n")
        if (!temporary.renameTo(target)) throw IOException("Can't replace $target")
    }

    private fun clockJson(s: ClockSample) = JSONObject()
        .put("pingId", s.pingId)
        .put("phoneSendNs", s.phoneSendNs)
        .put("glassesRecvNs", s.glassesRecvNs)
        .put("glassesSendNs", s.glassesSendNs)
        .put("phoneRecvNs", s.phoneRecvNs)

    private fun renderFpsSummary(): JSONObject? {
        if (rates.isEmpty()) return null
        val sorted = rates.map { it.toString().toDouble() }.sorted()
        val n = sorted.size
        val median = if (n % 2 == 1) sorted[n / 2] else (sorted[n / 2 - 1] + sorted[n / 2]) / 2
        val p10 = sorted[ceil(0.1 * n).toInt() - 1]
        return JSONObject().put("median", median).put("p10", p10).put("min", sorted[0])
    }

    private companion object {
        const val TAG = "ViewLogger"
        const val CLOSE_TIMEOUT_MS = 10_000L
    }
}
