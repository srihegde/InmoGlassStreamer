package com.example.reconstruction.pose

import com.example.reconstruction.geometry.Pose
import com.example.streamcore.StreamMessage
import com.example.streamcore.Tracking

/** What [PoseBuffer.poseAt] knows about the camera at one moment. */
sealed interface PoseLookup {
    data class Found(val pose: Pose) : PoseLookup

    /** No pose close enough on one side or the other. */
    object Missing : PoseLookup

    /** A neighbouring pose was not [Tracking.GOOD], so the pose can't be trusted. */
    object TrackingLost : PoseLookup
}

/**
 * The most recent [capacity] camera poses, sorted by timestamp, for looking up the pose at a frame's
 * time. Timestamps may be negative. Safe to use from more than one thread.
 */
class PoseBuffer(val maxGapUs: Long = 100_000, val capacity: Int = 4096) {

    private class Entry(val timestampUs: Long, val pose: Pose, val tracking: Tracking)

    private val entries = ArrayDeque<Entry>()

    /** Inserts [p] in timestamp order, replacing a pose with the same timestamp, and drops the oldest beyond capacity. */
    @Synchronized
    fun add(p: StreamMessage.CameraPose) {
        val entry = Entry(p.timestampUs, Pose.from(p), p.tracking)
        val index = entries.binarySearch { it.timestampUs.compareTo(p.timestampUs) }
        if (index >= 0) {
            entries[index] = entry
            return
        }
        entries.add(-index - 1, entry)
        if (entries.size > capacity) entries.removeFirst()
    }

    /**
     * The pose at [tUs], interpolated between the poses either side. An exact timestamp match counts
     * as both sides. [PoseLookup.Missing] unless both are within [maxGapUs]; [PoseLookup.TrackingLost]
     * if either isn't [Tracking.GOOD].
     */
    @Synchronized
    fun poseAt(tUs: Long): PoseLookup {
        val index = entries.binarySearch { it.timestampUs.compareTo(tUs) }
        val before: Entry
        val after: Entry
        if (index >= 0) {
            before = entries[index]
            after = before
        } else {
            val insertion = -index - 1
            if (insertion == 0 || insertion == entries.size) return PoseLookup.Missing
            before = entries[insertion - 1]
            after = entries[insertion]
        }
        if (tUs - before.timestampUs > maxGapUs || after.timestampUs - tUs > maxGapUs) return PoseLookup.Missing
        if (before.tracking != Tracking.GOOD || after.tracking != Tracking.GOOD) return PoseLookup.TrackingLost
        if (after === before) return PoseLookup.Found(before.pose)
        val t = (tUs - before.timestampUs).toDouble() / (after.timestampUs - before.timestampUs)
        return PoseLookup.Found(Pose.interpolate(before.pose, after.pose, t))
    }

    /** The newest pose with [Tracking.GOOD], or null if there is none. */
    @Synchronized
    fun latestGood(): Pose? = entries.lastOrNull { it.tracking == Tracking.GOOD }?.pose

    @Synchronized
    fun clear() = entries.clear()
}
