package com.example.reconstruction.logging

import android.util.Log
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamWriter
import org.json.JSONException
import org.json.JSONObject
import java.io.BufferedOutputStream
import java.io.BufferedWriter
import java.io.Closeable
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.io.OutputStream
import java.io.OutputStreamWriter
import java.io.Writer
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicLong
import kotlin.concurrent.thread

/**
 * Writes one run's files into [dir] (see [RunFiles]) on a thread of its own ("run-logger"), so whoever
 * logs never waits for the disk: [raw] and [event] put the entry on a queue of [queueCapacity] and
 * return, and when the queue is full the entry is dropped and counted in [droppedEntries].
 *
 * Nothing happens until [start]: then the writer makes the folder, writes `run.json` from the run's
 * description and opens every file with its header. Each received message goes to `stream.bin` exactly
 * as [StreamWriter] puts it on the wire, with a row in `stream-index.csv`: its sequence number (one per
 * [raw] call, so a gap shows a dropped message), wire type, arrival time and size with its header. Lines
 * go to their [LogKind]'s file. The files are flushed about once a second ([clock] is in nanoseconds),
 * when the free space ([freeBytes]) is checked too: below [minFreeBytes] the writer notes it in
 * `events.csv`, closes the files and logs nothing more, and [stoppedForStorage] says so. A file that
 * can't be opened or written stops the logging too: `events.csv` says why (`logging_error`), if it still
 * can, and so does `run.json`'s "loggingError". Files are opened with [openFile] (for tests).
 *
 * [finish] lets the writer drain what is queued, close the files and rewrite `run.json` with the
 * summary merged in, plus [droppedEntries], [stoppedForStorage], "loggingError" (null when all was
 * written) and each file's row count ("counts").
 * Entries after that are ignored, as are those before [start]. [close] finishes a run that wasn't and
 * waits for the writer; call it off the main thread. Thread-safe.
 */
class RunLogger(
    private val dir: File,
    val queueCapacity: Int = 65_536,
    val minFreeBytes: Long = 500L shl 20,
    private val freeBytes: (File) -> Long,
    private val clock: () -> Long,
    private val openFile: (File) -> OutputStream = ::FileOutputStream,
) : Closeable {

    private sealed interface Entry

    private class Raw(val seq: Long, val message: StreamMessage, val phoneRecvNs: Long) : Entry

    private class Line(val kind: LogKind, val text: String) : Entry

    private val queue = ArrayBlockingQueue<Entry>(queueCapacity)
    private val dropped = AtomicLong()
    private val written = AtomicLong()
    @Volatile private var stopped = false
    @Volatile private var failed = false

    /** Why a file couldn't be opened or written, the first time it happened; written by the writer only. */
    @Volatile private var error: String? = null

    // Guarded by this.
    private var writer: Thread? = null
    private var nextSeq = 0L

    /** The summary [finish] was given; set once. Entries are refused from then on. */
    @Volatile private var summary: String? = null

    /** Entries dropped because the queue was full. */
    val droppedEntries: Long get() = dropped.get()

    /** The free space fell below [minFreeBytes], so the logging stopped. */
    val stoppedForStorage: Boolean get() = stopped

    /** Why a file couldn't be opened or written, so the logging stopped; null while all is written. */
    val loggingError: String? get() = error

    /** Entries written so far, for tests. */
    internal val writtenEntries: Long get() = written.get()

    /** Whether the run was started and its writer has finished. */
    val done: Boolean
        get() = synchronized(this) { writer }?.isAlive == false

    /** Starts the writer, which writes [runJson] (a JSON object) as `run.json` and opens the files. Call it once. */
    @Synchronized
    fun start(runJson: String) {
        check(writer == null) { "The run has started already" }
        writer = thread(name = "run-logger") { write(runJson) }
    }

    /** Message [m], received at [phoneRecvNs], for `stream.bin`. */
    fun raw(m: StreamMessage, phoneRecvNs: Long) {
        synchronized(this) {
            if (!accepting()) return
            offer(Raw(nextSeq++, m, phoneRecvNs))
        }
    }

    /** [csvLine] (without a line break), for [kind]'s file. */
    fun event(kind: LogKind, csvLine: String) {
        synchronized(this) {
            if (!accepting()) return
            offer(Line(kind, csvLine))
        }
    }

    /**
     * Ends the run: once the queue is drained, `run.json` is rewritten with [summaryJson] (a JSON object
     * whose keys are added to the start's) and the logger's own counts. Returns at once; does nothing
     * before [start] or a second time.
     */
    fun finish(summaryJson: String) {
        synchronized(this) {
            if (writer == null || summary != null) return
            summary = summaryJson
        }
    }

    /** Finishes the run, if it was started and not finished, and waits for the writer to end. */
    override fun close() {
        finish("{}")
        val t = synchronized(this) { writer } ?: return
        try {
            t.join(CLOSE_TIMEOUT_MS)
            if (t.isAlive) Log.w(TAG, "The run log in $dir is still being written")
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    /** Holding this. */
    private fun accepting() = writer != null && summary == null && !stopped && !failed

    /** Holding this. */
    private fun offer(e: Entry) {
        if (!queue.offer(e)) dropped.incrementAndGet()
    }

    // The writer thread from here on.

    /** Counts the bytes of each message [StreamWriter] writes, and keeps its first (its type); its flushes go nowhere. */
    private class Counter(private val out: OutputStream) : OutputStream() {
        var bytes = 0L
        var type = -1

        override fun write(b: Int) {
            if (type < 0) type = b and 0xFF
            out.write(b)
            bytes++
        }

        override fun write(b: ByteArray, off: Int, len: Int) {
            if (len > 0 && type < 0) type = b[off].toInt() and 0xFF
            out.write(b, off, len)
            bytes += len
        }

        override fun flush() = Unit
    }

    /** The run's open files. [open] closes the ones it has opened if a later one fails. */
    private class Files private constructor(
        private val stream: OutputStream,
        val index: BufferedWriter,
        val logs: Map<LogKind, BufferedWriter>,
    ) : Closeable {
        val counter = Counter(stream)
        val streamWriter = StreamWriter(counter)

        fun flush() {
            stream.flush()
            index.flush()
            logs.values.forEach(Writer::flush)
        }

        /** Closes every file, even if some fail; throws the first failure. */
        override fun close() = closeAll(listOf<Closeable>(stream, index) + logs.values)

        companion object {
            fun open(dir: File, openFile: (File) -> OutputStream): Files {
                val opened = ArrayList<Closeable>()
                fun csv(name: String, header: String): BufferedWriter {
                    val w = BufferedWriter(OutputStreamWriter(openFile(File(dir, name)), Charsets.UTF_8), BUFFER_BYTES)
                    opened += w
                    w.write(header)
                    w.write('\n'.code)
                    return w
                }
                try {
                    val stream = BufferedOutputStream(openFile(File(dir, RunFiles.STREAM_BIN)), BUFFER_BYTES).also { opened += it }
                    val index = csv(RunFiles.STREAM_INDEX, RunFiles.STREAM_INDEX_HEADER)
                    val logs = LogKind.values().associateWith { csv(it.file, it.header) }
                    return Files(stream, index, logs)
                } catch (e: IOException) {
                    try {
                        closeAll(opened)
                    } catch (ignored: IOException) {
                        // The failure to open is the one that matters.
                    }
                    throw e
                }
            }

            private fun closeAll(all: List<Closeable>) {
                var failure: IOException? = null
                for (c in all) {
                    try {
                        c.close()
                    } catch (e: IOException) {
                        if (failure == null) failure = e
                    }
                }
                failure?.let { throw it }
            }
        }
    }

    private var files: Files? = null
    private val rows = HashMap<String, Long>()
    private var lastCheckNs = 0L

    private fun write(runJson: String) {
        open(runJson)
        while (true) {
            // Read before polling: once finishing, every entry is already queued, so an empty queue is the end.
            val finishing = summary != null
            val e = try {
                if (finishing) queue.poll() else queue.poll(POLL_MS, TimeUnit.MILLISECONDS)
            } catch (e: InterruptedException) {
                break
            }
            if (e == null && finishing) break
            if (e != null) write(e)
            if (clock() - lastCheckNs >= CHECK_PERIOD_NS) check()
        }
        closeFiles()
        writeRunJson(merged(runJson, summary ?: "{}"))
    }

    private fun open(runJson: String) {
        try {
            if (!dir.isDirectory && !dir.mkdirs()) throw IOException("Can't make the folder $dir")
            writeRunJson(parse(runJson))
            files = Files.open(dir, openFile)
            rows[RunFiles.STREAM_INDEX] = 0
            for (kind in LogKind.values()) rows[kind.file] = 0
            Log.i(TAG, "Logging the run in $dir")
        } catch (e: IOException) {
            fail(e)
        }
        check()
    }

    private fun write(e: Entry) {
        val f = files ?: return
        try {
            when (e) {
                is Raw -> {
                    val before = f.counter.bytes
                    f.counter.type = -1
                    try {
                        f.streamWriter.write(e.message)
                    } catch (refused: IllegalArgumentException) {
                        // The writer refuses before writing anything, so stream.bin stays whole.
                        Log.w(TAG, "Not logging ${e.message}: ${refused.message}")
                        return
                    }
                    f.index.write("${e.seq},${f.counter.type},${e.phoneRecvNs},${f.counter.bytes - before}\n")
                    count(RunFiles.STREAM_INDEX)
                }
                is Line -> {
                    val out = f.logs.getValue(e.kind)
                    out.write(e.text)
                    out.write('\n'.code)
                    count(e.kind.file)
                }
            }
            written.incrementAndGet()
        } catch (io: IOException) {
            fail(io)
        }
    }

    private fun count(file: String) {
        rows[file] = (rows[file] ?: 0) + 1
    }

    /** Flushes, then stops the logging if the free space has fallen below [minFreeBytes]. */
    private fun check() {
        val now = clock()
        lastCheckNs = now
        val f = files ?: return
        try {
            f.flush()
            val free = freeBytes(dir)
            if (free < minFreeBytes) {
                Log.w(TAG, "Only $free bytes free: logging stops; the capture carries on")
                f.logs.getValue(LogKind.EVENTS).write("$now,$LOGGING_STOPPED,${RunFiles.csvCell("$free bytes free")}\n")
                count(LogKind.EVENTS.file)
                stopped = true
                closeFiles()
            }
        } catch (io: IOException) {
            fail(io)
        }
    }

    /** A file couldn't be opened or written: events.csv says why, if it still can, and nothing more is logged. */
    private fun fail(e: IOException) {
        Log.e(TAG, "Couldn't write the run log in $dir; logging stops", e)
        val reason = e.message ?: e.javaClass.simpleName
        if (error == null) error = reason
        failed = true
        files?.let { f ->
            try {
                f.logs.getValue(LogKind.EVENTS).write("${clock()},$LOGGING_ERROR,${RunFiles.csvCell(reason)}\n")
                count(LogKind.EVENTS.file)
            } catch (ignored: IOException) {
                // Then only run.json says why.
            }
        }
        stopped = try {
            freeBytes(dir) < minFreeBytes
        } catch (e: RuntimeException) {
            false
        }
        closeFiles()
    }

    private fun closeFiles() {
        val f = files ?: return
        files = null
        try {
            f.close()
        } catch (e: IOException) {
            Log.e(TAG, "Couldn't close the run log in $dir", e)
        }
    }

    private fun merged(runJson: String, summaryJson: String): JSONObject {
        val json = parse(runJson)
        val extra = parse(summaryJson)
        for (key in extra.keys()) json.put(key, extra.get(key))
        json.put("droppedEntries", dropped.get())
        json.put("stoppedForStorage", stopped)
        json.put("loggingError", error ?: JSONObject.NULL)
        json.put("counts", JSONObject().apply { rows.toSortedMap().forEach { (file, n) -> put(file, n) } })
        return json
    }

    private fun parse(text: String): JSONObject =
        try {
            JSONObject(text)
        } catch (e: JSONException) {
            Log.e(TAG, "Not a JSON object, left out of run.json: $text", e)
            JSONObject()
        }

    /** Replaces run.json whole, so it is never left half-written. */
    private fun writeRunJson(json: JSONObject) {
        val target = File(dir, RunFiles.RUN_JSON)
        val temporary = File(dir, RunFiles.RUN_JSON + ".tmp")
        try {
            temporary.writeText(json.toString(2) + "\n")
            if (!temporary.renameTo(target)) throw IOException("Can't replace $target")
        } catch (e: IOException) {
            Log.e(TAG, "Couldn't write $target", e)
        }
    }

    private companion object {
        const val TAG = "RunLogger"
        const val BUFFER_BYTES = 64 * 1024
        const val POLL_MS = 100L
        const val CHECK_PERIOD_NS = 1_000_000_000L
        const val CLOSE_TIMEOUT_MS = 10_000L

        /** The events `events.csv` gets when the free space runs out, and when a file can't be written. */
        const val LOGGING_STOPPED = "logging_stopped"
        const val LOGGING_ERROR = "logging_error"
    }
}
