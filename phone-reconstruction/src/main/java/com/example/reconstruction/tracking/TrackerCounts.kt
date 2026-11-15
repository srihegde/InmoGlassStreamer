package com.example.reconstruction.tracking

/**
 * What a capture's tracking left out, for its run log (run.json's "tracker"): frames the every-other-frame
 * schedule skipped, frames dropped for want of IMU (the sync) or by the tracker's queue (including those too
 * late to be placed in order), IMU readings trimmed off what dropped frames carried, and how often the
 * tracker was closed and opened again because the glasses' clock jumped back.
 */
data class TrackerCounts(
    val framesSkippedBySchedule: Int = 0,
    val framesDroppedNoImu: Int = 0,
    val framesDroppedByQueue: Int = 0,
    val imuReadingsTrimmed: Int = 0,
    val trackerRestarts: Int = 0,
) {
    operator fun plus(o: TrackerCounts) = TrackerCounts(
        framesSkippedBySchedule + o.framesSkippedBySchedule,
        framesDroppedNoImu + o.framesDroppedNoImu,
        framesDroppedByQueue + o.framesDroppedByQueue,
        imuReadingsTrimmed + o.imuReadingsTrimmed,
        trackerRestarts + o.trackerRestarts,
    )
}
