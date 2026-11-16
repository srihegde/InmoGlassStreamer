package com.example.glass_transmitter.viewer

import android.view.KeyCharacterMap
import android.view.KeyEvent

/**
 * The right temple's touchpad keys as viewer gestures (P3 Task 1 notes, *Gestures → events*). Each
 * gesture arrives as a key down and up together at its end; the caller acts on the up. The left temple
 * is ignored (controller ruling: it fires system actions), and so is every other key, volume included.
 * The right temple is told by its device name or, without one, by its scan codes.
 */
object GestureMapper {

    const val RIGHT_TEMPLE_DEVICE = "goodix_ts_right"

    /** `KEYCODE_INMO_S_LCLICK_R` (scan 663): a one-finger long press. */
    const val KEYCODE_INMO_S_LCLICK_R = 289

    /** `KEYCODE_INMO_D_LCLICK_R` (scan 669): a two-finger long press, about 2 s after a 289. */
    const val KEYCODE_INMO_D_LCLICK_R = 290

    /** Tap, double tap, long press, two-finger long press, swipe forward, back, down, up. */
    private val RIGHT_SCAN_CODES = setOf(659, 661, 663, 669, 672, 674, 676, 678)

    /** [event]'s gesture, or null. [allowInjected] also accepts keys injected by `adb shell input` (debug builds). */
    fun map(event: KeyEvent, allowInjected: Boolean = false): Gesture? =
        map(event.keyCode, event.scanCode, event.device?.name, allowInjected && event.deviceId == KeyCharacterMap.VIRTUAL_KEYBOARD)

    fun map(keyCode: Int, scanCode: Int, deviceName: String?, injected: Boolean = false): Gesture? {
        val rightTemple = deviceName == RIGHT_TEMPLE_DEVICE || scanCode in RIGHT_SCAN_CODES || injected
        if (!rightTemple) return null
        return when (keyCode) {
            KeyEvent.KEYCODE_ENTER -> Gesture.TAP
            KeyEvent.KEYCODE_BACK -> Gesture.DOUBLE_TAP
            KEYCODE_INMO_S_LCLICK_R -> Gesture.LONG_PRESS
            KeyEvent.KEYCODE_DPAD_RIGHT, KeyEvent.KEYCODE_DPAD_UP -> Gesture.SWIPE_INCREASE
            KeyEvent.KEYCODE_DPAD_LEFT, KeyEvent.KEYCODE_DPAD_DOWN -> Gesture.SWIPE_DECREASE
            KEYCODE_INMO_D_LCLICK_R -> Gesture.TWO_FINGER_LONG_PRESS
            else -> null
        }
    }
}
