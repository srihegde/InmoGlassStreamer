package com.example.glass_transmitter.viewer

import com.example.glass_transmitter.CameraReleases
import com.example.streamcore.CaptureState
import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * Head tracking may start only once no capture runs or is about to, and camera 0 has really closed:
 * Inmo's tracking service aborts if a session starts while camera 0 is open.
 */
class TrackingPermitTest {

    @Test
    fun aCaptureRefusesTracking() {
        for (state in listOf(CaptureState.STARTING, CaptureState.CAPTURING, CaptureState.PAUSED)) {
            assertEquals(state.name, TrackingPermit.CAPTURING, trackingPermit(captureStarting = false, state = state, cameraClosed = true))
        }
        assertEquals(TrackingPermit.CAPTURING, trackingPermit(captureStarting = true, state = CaptureState.IDLE, cameraClosed = true))
    }

    @Test
    fun idleWithCameraClosedAllowsTracking() {
        assertEquals(TrackingPermit.ALLOWED, trackingPermit(false, CaptureState.IDLE, cameraClosed = true))
        assertEquals(TrackingPermit.ALLOWED, trackingPermit(false, CaptureState.ERROR, cameraClosed = true))
    }

    @Test
    fun stoppedButCameraStillClosingWaits() {
        // The capture's state goes IDLE (or ERROR) about 350 ms before the camera service closes camera 0.
        assertEquals(TrackingPermit.CAMERA_CLOSING, trackingPermit(false, CaptureState.IDLE, cameraClosed = false))
        assertEquals(TrackingPermit.CAMERA_CLOSING, trackingPermit(false, CaptureState.ERROR, cameraClosed = false))
    }

    @Test
    fun aStoppedCaptureAllowsTrackingOnlyOnceTheCameraReportsClosed() {
        val releases = CameraReleases()
        var state = CaptureState.STARTING
        fun permit() = trackingPermit(false, state, releases.allClosed)

        val device = releases.opening()
        state = CaptureState.CAPTURING
        assertEquals(TrackingPermit.CAPTURING, permit())
        state = CaptureState.IDLE // Stop: the state changes at once, the camera closes later.
        assertEquals(TrackingPermit.CAMERA_CLOSING, permit())
        device.released() // CameraDevice.StateCallback.onClosed
        assertEquals(TrackingPermit.ALLOWED, permit())
    }

    private val wait = CameraCloseWait()
    private val limitNs = CameraCloseWait.LIMIT_NS

    @Test
    fun allowedStartsAtOnce() {
        assertEquals(CameraCloseWait.Step.START, wait.next(TrackingPermit.ALLOWED, 0L))
    }

    @Test
    fun aCaptureGivesUpAtOnce() {
        assertEquals(CameraCloseWait.Step.GIVE_UP, wait.next(TrackingPermit.CAPTURING, 0L))
    }

    @Test
    fun closingWaitsUpToTheLimitThenGivesUp() {
        assertEquals(3_000_000_000L, limitNs)
        assertEquals(CameraCloseWait.Step.WAIT, wait.next(TrackingPermit.CAMERA_CLOSING, 1_000L))
        assertEquals(CameraCloseWait.Step.WAIT, wait.next(TrackingPermit.CAMERA_CLOSING, 1_000L + limitNs - 1))
        assertEquals(CameraCloseWait.Step.GIVE_UP, wait.next(TrackingPermit.CAMERA_CLOSING, 1_000L + limitNs))
        // Still given up until the wait is reset, so a later try doesn't wait again.
        assertEquals(CameraCloseWait.Step.GIVE_UP, wait.next(TrackingPermit.CAMERA_CLOSING, 2 * limitNs))
    }

    @Test
    fun theCameraClosingInTimeStarts() {
        assertEquals(CameraCloseWait.Step.WAIT, wait.next(TrackingPermit.CAMERA_CLOSING, 0L))
        assertEquals(CameraCloseWait.Step.START, wait.next(TrackingPermit.ALLOWED, 350_000_000L))
    }

    @Test
    fun resetStartsANewWait() {
        wait.next(TrackingPermit.CAMERA_CLOSING, 0L)
        assertEquals(CameraCloseWait.Step.GIVE_UP, wait.next(TrackingPermit.CAMERA_CLOSING, limitNs))
        wait.reset()
        assertEquals(CameraCloseWait.Step.WAIT, wait.next(TrackingPermit.CAMERA_CLOSING, limitNs))
    }

    @Test
    fun startingEndsTheWait() {
        wait.next(TrackingPermit.CAMERA_CLOSING, 0L)
        wait.next(TrackingPermit.ALLOWED, 100L)
        // A later closing spell (another capture stopped) gets its own full wait.
        assertEquals(CameraCloseWait.Step.WAIT, wait.next(TrackingPermit.CAMERA_CLOSING, limitNs))
    }
}
