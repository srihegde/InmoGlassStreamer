package com.example.glass_transmitter.viewer

import android.view.KeyEvent
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/** The right temple's touchpad keys, as the P3 Task 1 notes recorded them, to viewer gestures. */
class GestureMapperTest {

    private val right = GestureMapper.RIGHT_TEMPLE_DEVICE

    @Test
    fun oneFingerTapIsTap() =
        assertEquals(Gesture.TAP, GestureMapper.map(KeyEvent.KEYCODE_ENTER, 659, right))

    @Test
    fun doubleTapIsDoubleTap() =
        assertEquals(Gesture.DOUBLE_TAP, GestureMapper.map(KeyEvent.KEYCODE_BACK, 661, right))

    @Test
    fun longPressIsLongPress() =
        assertEquals(Gesture.LONG_PRESS, GestureMapper.map(289, 663, right))

    @Test
    fun swipeForwardIncreases() =
        assertEquals(Gesture.SWIPE_INCREASE, GestureMapper.map(KeyEvent.KEYCODE_DPAD_RIGHT, 672, right))

    @Test
    fun swipeUpIncreases() =
        assertEquals(Gesture.SWIPE_INCREASE, GestureMapper.map(KeyEvent.KEYCODE_DPAD_UP, 678, right))

    @Test
    fun swipeBackDecreases() =
        assertEquals(Gesture.SWIPE_DECREASE, GestureMapper.map(KeyEvent.KEYCODE_DPAD_LEFT, 674, right))

    @Test
    fun swipeDownDecreases() =
        assertEquals(Gesture.SWIPE_DECREASE, GestureMapper.map(KeyEvent.KEYCODE_DPAD_DOWN, 676, right))

    @Test
    fun twoFingerLongPressIsTwoFingerLongPress() =
        assertEquals(Gesture.TWO_FINGER_LONG_PRESS, GestureMapper.map(290, 669, right))

    @Test
    fun theRightTempleIsKnownByItsScanCodesWithoutADeviceName() {
        assertEquals(Gesture.TAP, GestureMapper.map(KeyEvent.KEYCODE_ENTER, 659, null))
        assertEquals(Gesture.TWO_FINGER_LONG_PRESS, GestureMapper.map(290, 669, null))
    }

    @Test
    fun theLeftTempleIsIgnored() {
        // Tap, long press (keyCode 0), swipe forward (VOLUME_UP), double tap (scan only; the system takes it).
        assertNull(GestureMapper.map(314, 658, "goodix_ts_left"))
        assertNull(GestureMapper.map(KeyEvent.KEYCODE_UNKNOWN, 662, "goodix_ts_left"))
        assertNull(GestureMapper.map(KeyEvent.KEYCODE_VOLUME_UP, 670, "goodix_ts_left"))
        assertNull(GestureMapper.map(KeyEvent.KEYCODE_BACK, 660, "goodix_ts_left"))
    }

    @Test
    fun keysFromElsewhereAreIgnored() {
        assertNull(GestureMapper.map(KeyEvent.KEYCODE_ENTER, 28, "gpio-keys"))
        assertNull(GestureMapper.map(KeyEvent.KEYCODE_BACK, 0, null))
    }

    @Test
    fun volumeKeysAreNeverGestures() {
        assertNull(GestureMapper.map(KeyEvent.KEYCODE_VOLUME_UP, 0, right))
        assertNull(GestureMapper.map(KeyEvent.KEYCODE_VOLUME_DOWN, 0, right))
    }

    @Test
    fun injectedKeysCountOnlyWhenAllowed() {
        // `adb shell input keyevent 66`: no device name, scan code 0; debug builds allow it.
        assertNull(GestureMapper.map(KeyEvent.KEYCODE_ENTER, 0, null, injected = false))
        assertEquals(Gesture.TAP, GestureMapper.map(KeyEvent.KEYCODE_ENTER, 0, null, injected = true))
    }
}
