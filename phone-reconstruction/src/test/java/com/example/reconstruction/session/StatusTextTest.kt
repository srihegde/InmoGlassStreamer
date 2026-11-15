package com.example.reconstruction.session

import com.example.reconstruction.input.InputKind
import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.tracking.FusionGate
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import java.io.File

class StatusTextTest {
    private fun state(
        phase: Phase,
        inputLost: Boolean = false,
        trackingLost: Boolean = false,
        elapsedMs: Long = 42_000,
    ) = SessionState(phase, InputStatus.READY, inputLost, trackingLost, elapsedMs, modelFull = false)

    @Test
    fun readyHasNoChip() {
        assertNull(StatusText.chip(state(Phase.READY)))
    }

    @Test
    fun capturingChip() {
        assertEquals("Capturing 0:42", StatusText.chip(state(Phase.CAPTURING)))
    }

    @Test
    fun trackingLostChip() {
        assertEquals("Tracking lost", StatusText.chip(state(Phase.CAPTURING, trackingLost = true)))
    }

    @Test
    fun inputLostChip() {
        assertEquals("Input lost", StatusText.chip(state(Phase.CAPTURING, inputLost = true)))
    }

    @Test
    fun inputLostOutranksTrackingLost() {
        assertEquals("Input lost", StatusText.chip(state(Phase.CAPTURING, inputLost = true, trackingLost = true)))
    }

    @Test
    fun pausedChip() {
        assertEquals("Paused 0:42", StatusText.chip(state(Phase.PAUSED)))
        assertEquals("Paused 0:42", StatusText.chip(state(Phase.PAUSED, inputLost = true, trackingLost = true)))
    }

    @Test
    fun doneChip() {
        assertEquals("Done · 1:58", StatusText.chip(state(Phase.DONE, elapsedMs = 118_000)))
    }

    @Test
    fun statsBelowAThousandPoints() {
        assertEquals("3 keyframes · 950 points", StatusText.stats(3, 950))
        assertEquals("0 keyframes · 0 points", StatusText.stats(0, 0))
        assertEquals("86 keyframes · 999 points", StatusText.stats(86, 999))
    }

    @Test
    fun statsInThousands() {
        assertEquals("86 keyframes · 412 k points", StatusText.stats(86, 412_345))
        assertEquals("86 keyframes · 1 k points", StatusText.stats(86, 1_000))
        assertEquals("86 keyframes · 999 k points", StatusText.stats(86, 999_999))
    }

    @Test
    fun statsInMillions() {
        assertEquals("120 keyframes · 1.2 M points", StatusText.stats(120, 1_234_567))
        assertEquals("120 keyframes · 1.0 M points", StatusText.stats(120, 1_000_000))
        assertEquals("120 keyframes · 12.3 M points", StatusText.stats(120, 12_345_678))
    }

    @Test
    fun clockFormatsMinutesAndSeconds() {
        assertEquals("1:58", StatusText.clock(118_000))
        assertEquals("0:00", StatusText.clock(0))
        assertEquals("0:09", StatusText.clock(9_999)) // whole seconds, rounded down
        assertEquals("10:05", StatusText.clock(605_000))
        assertEquals("75:00", StatusText.clock(4_500_000))
        assertEquals("0:00", StatusText.clock(-5))
    }

    private fun banner(
        input: InputStatus? = InputStatus.READY,
        noPosesForMs: Long = 0,
        depthOpening: Boolean = false,
        depthUnavailable: Boolean = false,
        kind: InputKind = InputKind.MAC,
        cameraError: String? = null,
        trackerError: String? = null,
    ) = StatusText.banner(input, noPosesForMs, depthOpening, depthUnavailable, kind, cameraError, trackerError)

    @Test
    fun bannerSaysTheInputIsConnectedOnceTheDepthModelIsOpen() {
        assertEquals(Banner.CONNECTED, banner())
        assertEquals(Banner.CONNECTED, banner(InputStatus.NO_POSES, noPosesForMs = 1_999))
    }

    @Test
    fun bannerWaitsForAnInput() {
        assertEquals(Banner.WAITING, banner(null))
        assertEquals(Banner.WAITING, banner(InputStatus.DISCONNECTED))
    }

    @Test
    fun bannerSaysWhenTheInputSendsNoPoses() {
        assertEquals(Banner.NO_POSES, banner(InputStatus.NO_POSES, noPosesForMs = 2_000))
    }

    @Test
    fun bannerSaysTheDepthModelIsPreparingWhileStartWaitsOnlyForIt() {
        assertEquals(Banner.DEPTH_PREPARING, banner(depthOpening = true))
        assertEquals(Banner.DEPTH_PREPARING, banner(InputStatus.NO_POSES, noPosesForMs = 1_999, depthOpening = true))
    }

    @Test
    fun anInputProblemOutranksTheDepthModelPreparing() {
        assertEquals(Banner.WAITING, banner(InputStatus.DISCONNECTED, depthOpening = true))
        assertEquals(Banner.NO_POSES, banner(InputStatus.NO_POSES, noPosesForMs = 2_000, depthOpening = true))
    }

    @Test
    fun aDepthModelThatCantRunOutranksEverything() {
        assertEquals(Banner.DEPTH_UNAVAILABLE, banner(depthUnavailable = true))
        assertEquals(Banner.DEPTH_UNAVAILABLE, banner(InputStatus.DISCONNECTED, depthUnavailable = true))
        assertEquals(Banner.DEPTH_UNAVAILABLE, banner(InputStatus.NO_POSES, noPosesForMs = 5_000, depthUnavailable = true))
    }

    @Test
    fun glassesWithoutMotionDataSaySoWhereAReplaySaysItHasNoPoses() {
        assertEquals(Banner.NO_MOTION_DATA, banner(InputStatus.NO_POSES, noPosesForMs = 2_000, kind = InputKind.GLASSES))
        assertEquals(Banner.NO_POSES, banner(InputStatus.NO_POSES, noPosesForMs = 2_000, kind = InputKind.MAC))
        assertEquals("a short grace period first", Banner.CONNECTED, banner(InputStatus.NO_POSES, noPosesForMs = 1_999, kind = InputKind.GLASSES))
    }

    @Test
    fun bannerAsksForACalibrationAtOnce() {
        assertEquals(Banner.NEEDS_CALIBRATION, banner(InputStatus.NEEDS_CALIBRATION, kind = InputKind.GLASSES))
        assertEquals(Banner.NEEDS_CALIBRATION, banner(InputStatus.NEEDS_CALIBRATION, depthOpening = true))
        assertEquals(Banner.DEPTH_UNAVAILABLE, banner(InputStatus.NEEDS_CALIBRATION, depthUnavailable = true))
    }

    @Test
    fun aCameraThatDidntStartOutranksEverythingButTheDepthModel() {
        assertEquals(Banner.CAMERA_FAILED, banner(cameraError = "Camera 0 is in use"))
        assertEquals(Banner.CAMERA_FAILED, banner(InputStatus.NEEDS_CALIBRATION, cameraError = "x"))
        assertEquals(Banner.CAMERA_FAILED, banner(InputStatus.NO_POSES, noPosesForMs = 5_000, depthOpening = true, cameraError = "x"))
        assertEquals(Banner.DEPTH_UNAVAILABLE, banner(depthUnavailable = true, cameraError = "x"))
    }

    @Test
    fun aTrackerThatDidntOpenComesAfterTheCamera() {
        assertEquals(Banner.TRACKER_FAILED, banner(trackerError = "ORB-SLAM3 failed to start"))
        assertEquals(Banner.TRACKER_FAILED, banner(InputStatus.NEEDS_CALIBRATION, trackerError = "x"))
        assertEquals(Banner.TRACKER_FAILED, banner(InputStatus.NO_POSES, noPosesForMs = 5_000, depthOpening = true, trackerError = "x"))
        assertEquals(Banner.CAMERA_FAILED, banner(cameraError = "y", trackerError = "x"))
        assertEquals(Banner.DEPTH_UNAVAILABLE, banner(depthUnavailable = true, trackerError = "x"))
    }

    private fun capturing(gate: FusionGate?, phase: Phase = Phase.CAPTURING, cameraError: String? = null, loggingStopped: Boolean = false) =
        state(phase).copy(fusionGate = gate, cameraError = cameraError, loggingStopped = loggingStopped)

    @Test
    fun captureBannersFollowTheGate() {
        assertEquals(CaptureBanner.TRACKING_STARTING, StatusText.captureBanner(capturing(FusionGate.WAITING_INIT)))
        assertEquals("lost: the tracker may relocalise", CaptureBanner.TRACKING_LOST, StatusText.captureBanner(capturing(FusionGate.PAUSED_LOST)))
        assertEquals("a new map never comes back to fusion", CaptureBanner.TRACKING_NEW_MAP, StatusText.captureBanner(capturing(FusionGate.PAUSED_NEW_MAP)))
        assertNull(StatusText.captureBanner(capturing(FusionGate.OPEN)))
        assertEquals(
            "camera-only, tracked while the scale settles",
            CaptureBanner.MEASURING_SCALE, StatusText.captureBanner(capturing(FusionGate.WAITING_INIT).copy(measuringScale = true)),
        )
        assertNull("stream poses have no gate", StatusText.captureBanner(capturing(null)))
        assertEquals(CaptureBanner.TRACKING_NEW_MAP, StatusText.captureBanner(capturing(FusionGate.PAUSED_NEW_MAP, phase = Phase.PAUSED)))
    }

    @Test
    fun aStoppedCameraOutranksTheGateAndTheGateOutranksLowStorage() {
        assertEquals(
            CaptureBanner.CAMERA_STOPPED,
            StatusText.captureBanner(capturing(FusionGate.PAUSED_NEW_MAP, phase = Phase.PAUSED, cameraError = "camera busy")),
        )
        assertEquals(CaptureBanner.TRACKING_NEW_MAP, StatusText.captureBanner(capturing(FusionGate.PAUSED_NEW_MAP, loggingStopped = true)))
        assertEquals(CaptureBanner.LOGGING_STOPPED, StatusText.captureBanner(capturing(FusionGate.OPEN, loggingStopped = true)))
        assertEquals(CaptureBanner.LOGGING_STOPPED, StatusText.captureBanner(capturing(null, phase = Phase.DONE, loggingStopped = true)))
    }

    /** The phone's banner copy, as the spec gives it (strings.xml, read from the module folder the tests run in). */
    @Test
    fun theTrackingBannersSayWhatToDo() {
        val xml = File("src/main/res/values/strings.xml").readText()
        fun string(name: String) = Regex("""<string name="$name">(.*?)</string>""").find(xml)!!.groupValues[1].replace("\\'", "'")
        assertEquals("Walk a few steps slowly to start tracking", string("tracking_starting"))
        assertEquals("Tracking lost: look back at somewhere you've already scanned", string("tracking_lost"))
        assertEquals("Tracking lost: go back to a place you already scanned", string("tracking_new_map"))
        assertEquals("Tracking lost: press Stop to save", string("tracking_stopped"))
    }
}
