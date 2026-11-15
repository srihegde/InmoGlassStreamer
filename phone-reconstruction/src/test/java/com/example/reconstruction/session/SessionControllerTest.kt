package com.example.reconstruction.session

import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.tracking.FusionGate
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class SessionControllerTest {
    private var nowMs = 1_000L
    private val changes = mutableListOf<SessionState>()

    private var logging = false

    private fun controller(autostart: Boolean = false) =
        SessionController({ nowMs }, autostart, logging = { logging }) { changes += it }

    private fun SessionController.capturing(): SessionController {
        inputChanged(InputStatus.READY)
        assertTrue(start())
        return this
    }

    @Test
    fun startsReadyWithNoInput() {
        val c = controller()
        assertEquals(SessionState(Phase.READY, InputStatus.DISCONNECTED, false, false, 0, false), c.state)
        assertFalse(c.state.canStart)
        assertTrue(c.state.settingsEnabled)
        assertFalse(c.state.processingFrames)
    }

    @Test
    fun startRequiresReadyInput() {
        val c = controller()
        assertFalse(c.start())
        assertEquals(Phase.READY, c.state.phase)
        c.inputChanged(InputStatus.NO_POSES)
        assertFalse(c.start())
        assertEquals(Phase.READY, c.state.phase)
        c.inputChanged(InputStatus.READY)
        assertTrue(c.state.canStart)
        assertTrue(c.start())
        assertEquals(Phase.CAPTURING, c.state.phase)
        assertTrue(c.state.processingFrames)
        assertFalse(c.state.settingsEnabled)
        assertFalse(c.start()) // already capturing
    }

    @Test
    fun pauseResumeStop() {
        val c = controller().capturing()
        c.pause()
        assertEquals(Phase.PAUSED, c.state.phase)
        assertFalse(c.state.processingFrames)
        c.resume()
        assertEquals(Phase.CAPTURING, c.state.phase)
        c.stop()
        assertEquals(Phase.DONE, c.state.phase)
        assertTrue(c.state.settingsEnabled)
        assertFalse(c.state.processingFrames)

        val d = controller().capturing()
        d.pause()
        d.stop() // stopping from PAUSED
        assertEquals(Phase.DONE, d.state.phase)
    }

    @Test
    fun pauseResumeOutOfPhaseDoNothing() {
        val c = controller()
        c.pause()
        c.resume()
        assertEquals(Phase.READY, c.state.phase)
        c.capturing()
        c.resume() // already capturing
        assertEquals(Phase.CAPTURING, c.state.phase)
        c.stop()
        c.pause()
        c.resume()
        assertEquals(Phase.DONE, c.state.phase)
    }

    @Test
    fun newCaptureResets() {
        val c = controller().capturing()
        nowMs += 7_000
        c.modelFull()
        c.stop()
        assertEquals(7_000, c.state.elapsedMs)
        assertTrue(c.state.modelFull)

        c.newCapture()
        assertEquals(Phase.READY, c.state.phase)
        assertEquals(0, c.state.elapsedMs)
        assertFalse(c.state.modelFull)
        assertTrue(c.state.canStart) // input is still READY

        nowMs += 5_000
        c.tick()
        assertEquals(0, c.state.elapsedMs) // READY time doesn't count
    }

    @Test
    fun newCaptureOnlyFromDone() {
        val c = controller().capturing()
        c.newCapture()
        assertEquals(Phase.CAPTURING, c.state.phase)
    }

    @Test
    fun backgroundPausesCapture() {
        val c = controller().capturing()
        c.appBackgrounded()
        assertEquals(Phase.PAUSED, c.state.phase)
        c.resume()
        c.stop()
        c.appBackgrounded() // not capturing: nothing to pause
        assertEquals(Phase.DONE, c.state.phase)

        val r = controller()
        r.appBackgrounded()
        assertEquals(Phase.READY, r.state.phase)
    }

    @Test
    fun inputLostKeepsCapturing() {
        val c = controller().capturing()
        c.inputChanged(InputStatus.DISCONNECTED)
        assertEquals(Phase.CAPTURING, c.state.phase)
        assertTrue(c.state.inputLost)
        assertEquals(InputStatus.DISCONNECTED, c.state.input)
        assertFalse(c.state.processingFrames)

        c.pause()
        assertTrue(c.state.inputLost) // still lost while paused
        c.inputChanged(InputStatus.DISCONNECTED)
        assertEquals(Phase.PAUSED, c.state.phase)
        assertTrue(c.state.inputLost)
    }

    @Test
    fun inputLostIsNotSetOutsideCapture() {
        val c = controller()
        c.inputChanged(InputStatus.READY)
        c.inputChanged(InputStatus.DISCONNECTED)
        assertFalse(c.state.inputLost)
        c.inputChanged(InputStatus.READY)
        c.start()
        c.stop()
        c.inputChanged(InputStatus.DISCONNECTED)
        assertFalse(c.state.inputLost)
        assertEquals(Phase.DONE, c.state.phase)
    }

    @Test
    fun inputReturnClearsLost() {
        val c = controller().capturing()
        c.inputChanged(InputStatus.DISCONNECTED)
        c.inputChanged(InputStatus.NO_POSES)
        assertFalse(c.state.inputLost)
        assertEquals(InputStatus.NO_POSES, c.state.input)

        c.inputChanged(InputStatus.DISCONNECTED)
        assertTrue(c.state.inputLost)
        c.inputChanged(InputStatus.READY)
        assertFalse(c.state.inputLost)
        assertTrue(c.state.processingFrames)
    }

    @Test
    fun autostartStartsOnFirstPosedFrame() {
        val c = controller(autostart = true)
        c.firstPosedFrame() // no input yet: can't start
        assertEquals(Phase.READY, c.state.phase)
        c.inputChanged(InputStatus.READY)
        assertEquals(Phase.READY, c.state.phase) // input alone doesn't start it
        c.firstPosedFrame()
        assertEquals(Phase.CAPTURING, c.state.phase)
    }

    @Test
    fun firstPosedFrameIsIgnoredWithoutAutostart() {
        val c = controller(autostart = false)
        c.inputChanged(InputStatus.READY)
        c.firstPosedFrame()
        assertEquals(Phase.READY, c.state.phase)
    }

    @Test
    fun autostartStopsWhenInputCloses() {
        val c = controller(autostart = true)
        c.inputChanged(InputStatus.READY)
        c.firstPosedFrame()
        nowMs += 4_000
        var stops = 0
        c.onStopRequested = { stops++ }
        c.inputChanged(InputStatus.DISCONNECTED)
        assertEquals(Phase.DONE, c.state.phase)
        assertFalse(c.state.inputLost)
        assertEquals(InputStatus.DISCONNECTED, c.state.input)
        assertEquals(4_000, c.state.elapsedMs)
        assertEquals(1, stops)
    }

    @Test
    fun autostartStopsWhenInputClosesWhilePaused() {
        val c = controller(autostart = true)
        c.inputChanged(InputStatus.READY)
        c.firstPosedFrame()
        c.pause()
        c.inputChanged(InputStatus.DISCONNECTED)
        assertEquals(Phase.DONE, c.state.phase)
    }

    @Test
    fun elapsedExcludesPausedTime() {
        val c = controller().capturing()
        nowMs += 10_000
        c.pause()
        nowMs += 5_000
        c.tick()
        assertEquals(10_000, c.state.elapsedMs) // frozen while paused
        c.resume()
        nowMs += 3_000
        c.tick()
        assertEquals(13_000, c.state.elapsedMs)
        nowMs += 2_000
        c.stop()
        assertEquals(15_000, c.state.elapsedMs)
        nowMs += 9_000
        c.tick()
        assertEquals(15_000, c.state.elapsedMs) // frozen when done
    }

    @Test
    fun stopInvokesOnStopRequested() {
        val c = controller().capturing()
        var stops = 0
        var phaseSeen: Phase? = null
        c.onStopRequested = {
            stops++
            phaseSeen = c.state.phase
        }
        c.pause()
        c.stop()
        assertEquals(1, stops)
        assertEquals(Phase.DONE, phaseSeen)
        c.stop() // already done
        assertEquals(1, stops)
    }

    @Test
    fun stopWhileReadyDoesNothing() {
        val c = controller()
        var stops = 0
        c.onStopRequested = { stops++ }
        c.stop()
        assertEquals(Phase.READY, c.state.phase)
        assertEquals(0, stops)
        assertTrue(changes.isEmpty())
    }

    @Test
    fun trackingAndModelFullAreReported() {
        val c = controller().capturing()
        c.trackingChanged(true)
        assertTrue(c.state.trackingLost)
        c.trackingChanged(false)
        assertFalse(c.state.trackingLost)
        c.modelFull()
        assertTrue(c.state.modelFull)
    }

    @Test
    fun failingKeyframesAreReportedDuringACaptureOnly() {
        val c = controller()
        c.keyframesFailing(true)
        assertFalse("ignored before a capture", c.state.keyframesFailing)

        c.capturing()
        c.keyframesFailing(true)
        assertTrue(c.state.keyframesFailing)
        c.pause()
        assertTrue("still failing while paused", c.state.keyframesFailing)
        c.resume()
        c.keyframesFailing(false)
        assertFalse(c.state.keyframesFailing)

        c.keyframesFailing(true)
        c.stop()
        assertFalse("Done clears it", c.state.keyframesFailing)
        c.keyframesFailing(true)
        assertFalse("and ignores it", c.state.keyframesFailing)
    }

    @Test
    fun modelFullIsIgnoredBeforeACaptureStarts() {
        val c = controller()
        c.modelFull()
        assertFalse(c.state.modelFull)
    }

    @Test
    fun onChangeFiresOncePerChange() {
        val c = controller()
        c.inputChanged(InputStatus.READY)
        assertEquals(1, changes.size)
        c.inputChanged(InputStatus.READY) // same again: no change
        assertEquals(1, changes.size)
        c.start()
        assertEquals(2, changes.size)
        assertEquals(Phase.CAPTURING, changes.last().phase)
        c.tick() // no time has passed
        assertEquals(2, changes.size)
        nowMs += 1_000
        c.tick()
        assertEquals(3, changes.size)
        assertEquals(1_000, changes.last().elapsedMs)
        c.start() // refused
        assertEquals(3, changes.size)
        assertEquals(c.state, changes.last())
    }

    @Test
    fun autostopReportsOneChange() {
        val c = controller(autostart = true)
        c.inputChanged(InputStatus.READY)
        c.firstPosedFrame()
        changes.clear()
        c.inputChanged(InputStatus.DISCONNECTED)
        assertEquals(1, changes.size)
        assertEquals(Phase.DONE, changes.single().phase)
    }

    @Test
    fun aFailedStartGoesBackToReadyWithTheReason() {
        val c = controller().capturing()
        nowMs += 3_000
        c.startFailed("Camera 0 is in use")
        assertEquals(Phase.READY, c.state.phase)
        assertEquals("Camera 0 is in use", c.state.cameraError)
        assertEquals(0L, c.state.elapsedMs)
        assertTrue(c.state.canStart)
        assertTrue(c.start())
        assertEquals("Start clears it", null, c.state.cameraError)
    }

    @Test
    fun aFailedStartWhilePausedGoesBackToReadyToo() {
        val c = controller().capturing()
        c.pause()
        c.startFailed("x")
        assertEquals(Phase.READY, c.state.phase)
    }

    @Test
    fun aFailedStartOutsideACaptureChangesNothing() {
        val c = controller()
        c.inputChanged(InputStatus.READY)
        val before = changes.size
        c.startFailed("x")
        assertEquals(before, changes.size)
        c.start()
        c.stop()
        c.startFailed("x")
        assertEquals(Phase.DONE, c.state.phase)
        assertEquals(null, c.state.cameraError)
    }

    @Test
    fun theInputGoingAwayClearsTheCameraError() {
        val c = controller().capturing()
        c.startFailed("x")
        c.inputChanged(InputStatus.READY)
        assertEquals("x", c.state.cameraError)
        c.inputChanged(InputStatus.DISCONNECTED)
        assertEquals(null, c.state.cameraError)
    }

    @Test
    fun needsCalibrationCantStart() {
        val c = controller()
        c.inputChanged(InputStatus.NEEDS_CALIBRATION)
        assertFalse(c.state.canStart)
        assertFalse(c.start())
    }

    @Test
    fun aCameraStoppingMidCapturePausesWithTheReasonUntilResume() {
        val c = controller().capturing()
        nowMs += 4_000
        c.cameraStopped("Camera 0 was disconnected")
        assertEquals(Phase.PAUSED, c.state.phase)
        assertEquals("Camera 0 was disconnected", c.state.cameraError)
        assertEquals("capture time stops with the camera", 4_000L, c.state.elapsedMs)
        c.cameraStopped("again")
        assertEquals("while paused only the reason changes", "again", c.state.cameraError)
        assertEquals(Phase.PAUSED, c.state.phase)
        c.resume()
        assertEquals(Phase.CAPTURING, c.state.phase)
        assertEquals(null, c.state.cameraError)
    }

    @Test
    fun stopClearsTheCameraError() {
        val c = controller().capturing()
        c.cameraStopped("x")
        c.stop()
        assertEquals(Phase.DONE, c.state.phase)
        assertEquals(null, c.state.cameraError)
        c.newCapture()
        assertEquals(null, c.state.cameraError)
    }

    @Test
    fun withAutostartACameraStoppingMidCaptureEndsIt() {
        // Nobody would press Resume: the capture finishes, as when the input goes away.
        val c = controller(autostart = true)
        var stopRequested = false
        c.onStopRequested = { stopRequested = true }
        c.capturing()
        nowMs += 4_000
        c.cameraStopped("Camera 0 was disconnected")
        assertEquals(Phase.DONE, c.state.phase)
        assertEquals(4_000L, c.state.elapsedMs)
        assertTrue(stopRequested)
    }

    @Test
    fun aCameraStoppingOutsideACaptureChangesNothing() {
        val c = controller()
        c.inputChanged(InputStatus.READY)
        val before = changes.size
        c.cameraStopped("x")
        assertEquals(before, changes.size)
    }

    @Test
    fun theTrackersGateIsReportedDuringACapture() {
        val c = controller().capturing()
        assertEquals("a capture starts without a gate until the coordinator says", null, c.state.fusionGate)

        c.fusionGateChanged(FusionGate.WAITING_INIT)
        assertEquals(FusionGate.WAITING_INIT, c.state.fusionGate)
        assertFalse(c.state.trackingLost)

        c.fusionGateChanged(FusionGate.OPEN)
        assertEquals(FusionGate.OPEN, c.state.fusionGate)
        assertFalse(c.state.trackingLost)

        // A pause of the gate is project 1's "Tracking lost" chip too.
        c.fusionGateChanged(FusionGate.PAUSED_LOST)
        assertTrue(c.state.trackingLost)
        assertEquals("lost: look back", CaptureBanner.TRACKING_LOST, StatusText.captureBanner(c.state))
        c.fusionGateChanged(FusionGate.OPEN)
        assertFalse(c.state.trackingLost)
        c.fusionGateChanged(FusionGate.PAUSED_NEW_MAP)
        assertTrue(c.state.trackingLost)
        assertEquals("Tracking lost", StatusText.chip(c.state))
        assertEquals("a new map: go back to a place already scanned", CaptureBanner.TRACKING_NEW_MAP, StatusText.captureBanner(c.state))

        c.pause()
        assertEquals("kept while paused", FusionGate.PAUSED_NEW_MAP, c.state.fusionGate)
        c.resume()
        assertEquals(FusionGate.PAUSED_NEW_MAP, c.state.fusionGate)

        // Once fusion can never resume, the banner says to Stop and save.
        c.fusionGateChanged(FusionGate.PAUSED_NEW_MAP, forGood = true)
        assertTrue(c.state.fusionStopped)
        assertEquals(CaptureBanner.TRACKING_STOPPED, StatusText.captureBanner(c.state))
        c.stop()
        assertFalse("not after the capture", c.state.fusionStopped)
    }

    @Test
    fun measuringTheScaleShowsDuringACaptureAndStopClearsIt() {
        val c = controller()
        c.scaleMeasuringChanged(true)
        assertFalse("ignored outside a capture", c.state.measuringScale)
        c.capturing()
        c.fusionGateChanged(FusionGate.WAITING_INIT)
        c.scaleMeasuringChanged(true)
        assertTrue(c.state.measuringScale)
        assertEquals(CaptureBanner.MEASURING_SCALE, StatusText.captureBanner(c.state))
        c.fusionGateChanged(FusionGate.OPEN)
        assertNull(StatusText.captureBanner(c.state))
        c.stop()
        assertFalse(c.state.measuringScale)
    }

    @Test
    fun stopAndAFailedStartClearTheGate() {
        val c = controller().capturing()
        c.fusionGateChanged(FusionGate.PAUSED_LOST)
        c.stop()
        assertEquals(null, c.state.fusionGate)
        assertFalse(c.state.trackingLost)

        c.newCapture()
        assertTrue(c.start())
        c.fusionGateChanged(FusionGate.WAITING_INIT)
        c.startFailed("x")
        assertEquals(Phase.READY, c.state.phase)
        assertEquals(null, c.state.fusionGate)
    }

    @Test
    fun theGateIsIgnoredOutsideACapture() {
        val c = controller()
        c.inputChanged(InputStatus.READY)
        val before = changes.size
        c.fusionGateChanged(FusionGate.WAITING_INIT)
        assertEquals(before, changes.size)
        assertEquals(null, c.state.fusionGate)

        c.start()
        c.stop()
        c.fusionGateChanged(FusionGate.OPEN)
        assertEquals("a late report after Stop changes nothing", null, c.state.fusionGate)
    }

    @Test
    fun aTrackerThatCantOpenGoesBackToReadyWithTheReason() {
        val c = controller().capturing()
        c.fusionGateChanged(FusionGate.WAITING_INIT)
        nowMs += 2_000
        c.trackerFailed("ORB-SLAM3 failed to start")
        assertEquals(Phase.READY, c.state.phase)
        assertEquals("ORB-SLAM3 failed to start", c.state.trackerError)
        assertEquals(null, c.state.fusionGate)
        assertEquals(0L, c.state.elapsedMs)
        assertTrue(c.state.canStart)

        assertTrue(c.start())
        assertEquals("Start clears it", null, c.state.trackerError)
        c.pause()
        c.trackerFailed("x")
        assertEquals("from PAUSED too", Phase.READY, c.state.phase)
        c.inputChanged(InputStatus.DISCONNECTED)
        assertEquals("the input going away clears it", null, c.state.trackerError)
    }

    @Test
    fun aTrackerFailureOutsideACaptureChangesNothing() {
        val c = controller()
        c.inputChanged(InputStatus.READY)
        val before = changes.size
        c.trackerFailed("x")
        assertEquals(before, changes.size)
        c.start()
        c.stop()
        c.trackerFailed("x")
        assertEquals(Phase.DONE, c.state.phase)
        assertEquals(null, c.state.trackerError)
    }

    @Test
    fun oneFailedStartShowsOneReason() {
        val c = controller().capturing()
        c.trackerFailed("tracker")
        c.start()
        c.startFailed("camera")
        assertEquals("camera", c.state.cameraError)
        assertEquals(null, c.state.trackerError)
        c.start()
        c.trackerFailed("tracker")
        assertEquals(null, c.state.cameraError)
        assertEquals("tracker", c.state.trackerError)
    }

    @Test
    fun recordOnlyNeedsLoggingAndAConnectedInput() {
        val c = controller()
        c.inputChanged(InputStatus.NEEDS_CALIBRATION)
        assertFalse("not with Logging off", c.canRecordOnly)
        assertFalse(c.startRecordOnly())
        assertEquals(Phase.READY, c.state.phase)

        logging = true
        c.inputChanged(InputStatus.DISCONNECTED)
        assertFalse("not without an input", c.canRecordOnly)
        assertFalse(c.startRecordOnly())
        // Any connected input will do: it needs no calibration, tracking or poses.
        for (status in listOf(InputStatus.NO_POSES, InputStatus.NEEDS_CALIBRATION, InputStatus.READY)) {
            c.inputChanged(status)
            assertTrue(status.name, c.canRecordOnly)
        }
        c.inputChanged(InputStatus.NO_POSES)
        assertTrue(c.startRecordOnly())
        assertEquals(Phase.CAPTURING, c.state.phase)
        assertTrue(c.state.recordOnly)
        assertFalse("not while capturing", c.canRecordOnly)
        assertFalse(c.startRecordOnly())
    }

    @Test
    fun aRecordOnlyCaptureStaysOneUntilNewCapture() {
        logging = true
        val c = controller()
        c.inputChanged(InputStatus.READY)
        assertTrue(c.startRecordOnly())
        c.pause()
        assertTrue(c.state.recordOnly)
        c.resume()
        c.stop()
        assertEquals(Phase.DONE, c.state.phase)
        assertTrue("Done shows the log", c.state.recordOnly)
        c.newCapture()
        assertFalse(c.state.recordOnly)
        assertTrue(c.start())
        assertFalse("Start is a normal capture", c.state.recordOnly)
    }

    @Test
    fun aRecordOnlyCaptureWhoseCameraDidntStartGoesBackToReady() {
        logging = true
        val c = controller()
        c.inputChanged(InputStatus.NO_POSES)
        assertTrue(c.startRecordOnly())
        c.startFailed("busy")
        assertEquals(Phase.READY, c.state.phase)
        assertFalse(c.state.recordOnly)
        assertEquals("busy", c.state.cameraError)
    }

    @Test
    fun loggingStoppedShowsUntilTheNextCapture() {
        logging = true
        val c = controller()
        c.loggingStopped()
        assertFalse("ignored in READY", c.state.loggingStopped)
        c.capturing()
        c.loggingStopped()
        assertTrue(c.state.loggingStopped)
        assertEquals("the capture carries on", Phase.CAPTURING, c.state.phase)
        c.pause()
        assertTrue(c.state.loggingStopped)
        c.stop()
        assertTrue("Done still says the log is short", c.state.loggingStopped)
        c.newCapture()
        assertFalse(c.state.loggingStopped)

        // The log runs on in DONE until the last keyframes are fused, so it can stop there too.
        c.capturing()
        c.stop()
        c.loggingStopped()
        assertTrue(c.state.loggingStopped)
        c.newCapture()

        c.capturing()
        c.loggingStopped()
        c.startFailed("x")
        assertFalse(c.state.loggingStopped)
        assertTrue(c.startRecordOnly())
        assertFalse(c.state.loggingStopped)
    }
}
