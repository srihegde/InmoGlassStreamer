package com.example.glass_transmitter

import com.example.streamcore.CaptureState
import org.junit.Assert.assertEquals
import org.junit.Test

class KeepScreenOnTest {

    @Test
    fun onWhileConnectedOrCapturing() {
        for (state in CaptureState.values()) {
            assertEquals("connected, $state", true, keepScreenOn(connected = true, state = state))
        }
        assertEquals(true, keepScreenOn(connected = false, state = CaptureState.STARTING))
        assertEquals(true, keepScreenOn(connected = false, state = CaptureState.CAPTURING))
        assertEquals(true, keepScreenOn(connected = false, state = CaptureState.PAUSED))
    }

    @Test
    fun offWhenNotConnectedAndNothingIsCapturing() {
        assertEquals(false, keepScreenOn(connected = false, state = CaptureState.IDLE))
        assertEquals(false, keepScreenOn(connected = false, state = CaptureState.ERROR))
    }
}
