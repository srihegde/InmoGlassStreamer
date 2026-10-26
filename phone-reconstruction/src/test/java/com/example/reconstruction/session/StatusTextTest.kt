package com.example.reconstruction.session

import com.example.reconstruction.input.InputStatus
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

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
    ) = StatusText.banner(input, noPosesForMs, depthOpening, depthUnavailable)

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
}
