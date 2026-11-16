package com.example.glass_transmitter.viewer

import com.example.streamcore.CaptureState

/** Whether head tracking may start now. Inmo's tracking service aborts if a session starts while camera 0 is open. */
enum class TrackingPermit {
    ALLOWED,

    /** No capture runs, but camera 0 hasn't closed yet: wait for it (see [CameraCloseWait]). */
    CAMERA_CLOSING,

    /** A capture runs or is about to start. */
    CAPTURING,
}

/**
 * [captureStarting]: a StartCapture is closing the viewer before the capture starts. [state]: the
 * capture's state, which goes IDLE or ERROR as soon as it stops. [cameraClosed]: camera 0 has really
 * closed, which comes later.
 */
fun trackingPermit(captureStarting: Boolean, state: CaptureState, cameraClosed: Boolean): TrackingPermit = when {
    captureStarting || (state != CaptureState.IDLE && state != CaptureState.ERROR) -> TrackingPermit.CAPTURING
    !cameraClosed -> TrackingPermit.CAMERA_CLOSING
    else -> TrackingPermit.ALLOWED
}

/**
 * How long the viewer waits for camera 0 to close before starting tracking: at most [limitNs] from the
 * first [TrackingPermit.CAMERA_CLOSING], then it gives up until [reset]. Not thread-safe.
 */
class CameraCloseWait(private val limitNs: Long = LIMIT_NS) {

    enum class Step { START, WAIT, GIVE_UP }

    private var sinceNs: Long? = null

    /** Whether a wait has begun (and not been ended by START or [reset]). */
    val waiting: Boolean get() = sinceNs != null

    /** What to do with [permit] at [nowNs]: start tracking, try again shortly, or give up. */
    fun next(permit: TrackingPermit, nowNs: Long): Step = when (permit) {
        TrackingPermit.ALLOWED -> {
            sinceNs = null
            Step.START
        }
        TrackingPermit.CAPTURING -> Step.GIVE_UP
        TrackingPermit.CAMERA_CLOSING -> {
            val since = sinceNs ?: nowNs.also { sinceNs = it }
            if (nowNs - since >= limitNs) Step.GIVE_UP else Step.WAIT
        }
    }

    /** Forgets the wait, e.g. when the viewer closes. */
    fun reset() {
        sinceNs = null
    }

    companion object {
        const val LIMIT_NS = 3_000_000_000L
    }
}
