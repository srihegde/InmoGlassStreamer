package com.example.reconstruction.session

import com.example.reconstruction.input.InputStatus
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class SessionControllerTest {
    private var nowMs = 1_000L
    private val changes = mutableListOf<SessionState>()

    private fun controller(autostart: Boolean = false) =
        SessionController({ nowMs }, autostart) { changes += it }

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
}
