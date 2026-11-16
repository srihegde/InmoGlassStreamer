package com.example.glass_transmitter

import com.example.streamcore.CaptureState
import org.junit.Assert.assertEquals
import org.junit.Test

class KeepScreenOnTest {

    @Test
    fun onWhileConnectedOrCapturing() {
        for (state in CaptureState.values()) {
            assertEquals("connected, $state", true, keepScreenOn(connected = true, state = state, viewerOpen = false))
        }
        assertEquals(true, keepScreenOn(connected = false, state = CaptureState.STARTING, viewerOpen = false))
        assertEquals(true, keepScreenOn(connected = false, state = CaptureState.CAPTURING, viewerOpen = false))
        assertEquals(true, keepScreenOn(connected = false, state = CaptureState.PAUSED, viewerOpen = false))
    }

    @Test
    fun onWhileTheViewerIsOpen() {
        assertEquals(true, keepScreenOn(connected = false, state = CaptureState.IDLE, viewerOpen = true))
        assertEquals(true, keepScreenOn(connected = false, state = CaptureState.ERROR, viewerOpen = true))
    }

    @Test
    fun offWhenNotConnectedNothingIsCapturingAndNoViewer() {
        assertEquals(false, keepScreenOn(connected = false, state = CaptureState.IDLE, viewerOpen = false))
        assertEquals(false, keepScreenOn(connected = false, state = CaptureState.ERROR, viewerOpen = false))
    }
}
