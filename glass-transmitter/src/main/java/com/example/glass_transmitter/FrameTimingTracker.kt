package com.example.glass_transmitter

import android.util.Log
import com.example.streamcore.StreamMessage

/**
 * Collects when each frame passes each stage on the glasses and, once the frame has been written to
 * the socket, turns those times into one [StreamMessage.FrameTiming]. Frames are keyed by their pts.
 *
 * The stages arrive on different threads (camera, encoder, sender, writer), so every method is
 * thread-safe. Frames that never reach the socket (dropped from the send queue to keep the stream
 * live, or still queued when the connection ended) are forgotten once [capacity] newer frames are
 * being tracked.
 */
class FrameTimingTracker(private val capacity: Int = DEFAULT_CAPACITY) {

    private class Stages {
        var sensorNs = MISSING
        var arrivalNs = MISSING
        var encodeInNs = MISSING
        var encodeOutNs = MISSING
        var enqueueNs = MISSING
        var sizeBytes = 0
        var keyframe = false

        fun missing(): List<String> = listOfNotNull(
            "sensor".takeIf { sensorNs == MISSING },
            "arrival".takeIf { arrivalNs == MISSING },
            "encoder input".takeIf { encodeInNs == MISSING },
            "encoder output".takeIf { encodeOutNs == MISSING },
            "enqueue".takeIf { enqueueNs == MISSING },
        )
    }

    /** Oldest first. */
    private val frames = LinkedHashMap<Long, Stages>()

    @Synchronized
    fun onSensor(ptsUs: Long, sensorNs: Long, arrivalNs: Long) {
        stages(ptsUs).apply {
            this.sensorNs = sensorNs
            this.arrivalNs = arrivalNs
        }
    }

    @Synchronized
    fun onEncodeIn(ptsUs: Long, ns: Long) {
        stages(ptsUs).encodeInNs = ns
    }

    @Synchronized
    fun onEncodeOut(ptsUs: Long, ns: Long, size: Int, key: Boolean) {
        stages(ptsUs).apply {
            encodeOutNs = ns
            sizeBytes = size
            keyframe = key
        }
    }

    @Synchronized
    fun onEnqueue(ptsUs: Long, ns: Long) {
        stages(ptsUs).enqueueNs = ns
    }

    /**
     * The frame's timing now that it has been written, or null (logged) if a stage was never seen.
     * [startNs] is when its own bytes began; [endNs] when the flush of the batch it went out in returned.
     */
    @Synchronized
    fun onWrite(ptsUs: Long, startNs: Long, endNs: Long): StreamMessage.FrameTiming? {
        val stages = frames.remove(ptsUs)
        if (stages == null) {
            Log.w(TAG, "No timing for frame $ptsUs: it was never seen or was forgotten")
            return null
        }
        val missing = stages.missing()
        if (missing.isNotEmpty()) {
            Log.w(TAG, "Frame $ptsUs has no ${missing.joinToString()} time, so its timing is not sent")
            return null
        }
        return StreamMessage.FrameTiming(
            ptsUs = ptsUs,
            sensorNs = stages.sensorNs,
            arrivalNs = stages.arrivalNs,
            encodeInNs = stages.encodeInNs,
            encodeOutNs = stages.encodeOutNs,
            enqueueNs = stages.enqueueNs,
            writeStartNs = startNs,
            writeEndNs = endNs,
            sizeBytes = stages.sizeBytes,
            keyframe = stages.keyframe,
        )
    }

    private fun stages(ptsUs: Long): Stages {
        frames[ptsUs]?.let { return it }
        if (frames.size >= capacity) {
            val oldest = frames.keys.first()
            frames.remove(oldest)
            Log.d(TAG, "Forgot frame $oldest: it never reached the socket")
        }
        return Stages().also { frames[ptsUs] = it }
    }

    private companion object {
        const val TAG = "FrameTimingTracker"
        const val MISSING = Long.MIN_VALUE

        /** About two seconds of frames at 30 fps, far longer than a frame spends on the glasses. */
        const val DEFAULT_CAPACITY = 64
    }
}
