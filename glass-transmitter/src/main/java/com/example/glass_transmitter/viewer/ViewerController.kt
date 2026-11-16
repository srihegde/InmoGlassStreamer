package com.example.glass_transmitter.viewer

import com.example.streamcore.ModelState

/** A right-temple touchpad gesture, as Task 8's key mapper reports it. */
enum class Gesture { TAP, DOUBLE_TAP, LONG_PRESS, SWIPE_INCREASE, SWIPE_DECREASE, TWO_FINGER_LONG_PRESS }

enum class ViewerMode { LOOK, ADJUST, LOCKED, CLOSED }

/**
 * The viewer's gesture table (spec, *Gestures*):
 * - Look: tap places the model where the preview is, and starts adjusting Height.
 * - Adjust: tap selects the next value (Height → Distance → Turn → Size → Height …); swipes change it;
 *   double tap locks.
 * - Locked: double tap goes back to Adjust.
 * - Adjust or Locked: long press picks the model up, back to Look.
 * - Any mode: two-finger long press closes. On the device it arrives after a one-finger long press, which
 *   acts first (back to Look); there is no debounce.
 *
 * [onStatus] gets PLACING on entering Look (including now, on creation), PLACED on entering Locked and
 * CLOSED on closing. Once closed, every gesture is ignored.
 *
 * Not thread-safe: call it from one thread.
 */
class ViewerController(
    private val fit: ModelFit,
    private val inmoUp: Vec3f,
    private val onStatus: (ModelState) -> Unit,
) {

    var mode = ViewerMode.LOOK
        private set
    var selected = AdjustValue.HEIGHT
        private set

    /** Where the model is anchored; null while looking (see [preview]) and once closed. */
    var placement: Placement? = null
        private set

    // The last trustworthy level gaze, kept for when the wearer looks straight down.
    private var lastGazeHorizontal: Vec3f? = null

    init {
        onStatus(ModelState.PLACING)
    }

    /** Where the preview goes for this head pose; call it every frame while looking. */
    fun preview(headPos: Vec3f, gaze: Vec3f): Placement =
        previewPlacement(headPos, gaze, fit, inmoUp, lastGazeHorizontal).also { lastGazeHorizontal = it.gazeHorizontal }

    fun onGesture(g: Gesture, headPos: Vec3f, gaze: Vec3f) {
        if (mode == ViewerMode.CLOSED) return
        if (g == Gesture.TWO_FINGER_LONG_PRESS) {
            close()
            return
        }
        when (mode) {
            ViewerMode.LOOK -> if (g == Gesture.TAP) {
                placement = preview(headPos, gaze)
                selected = AdjustValue.HEIGHT
                mode = ViewerMode.ADJUST
            }
            ViewerMode.ADJUST -> when (g) {
                Gesture.TAP -> selected = AdjustValue.values()[(selected.ordinal + 1) % AdjustValue.values().size]
                Gesture.SWIPE_INCREASE -> adjust(increase = true)
                Gesture.SWIPE_DECREASE -> adjust(increase = false)
                Gesture.DOUBLE_TAP -> lock()
                Gesture.LONG_PRESS -> look()
                Gesture.TWO_FINGER_LONG_PRESS -> Unit
            }
            ViewerMode.LOCKED -> when (g) {
                Gesture.DOUBLE_TAP -> mode = ViewerMode.ADJUST
                Gesture.LONG_PRESS -> look()
                else -> Unit
            }
            ViewerMode.CLOSED -> Unit
        }
    }

    /** Closes the viewer (the model is discarded); does nothing if it is closed already. */
    fun close() {
        if (mode == ViewerMode.CLOSED) return
        mode = ViewerMode.CLOSED
        placement = null
        onStatus(ModelState.CLOSED)
    }

    private fun adjust(increase: Boolean) {
        placement = placement?.step(selected, increase, fit, inmoUp)
    }

    private fun lock() {
        mode = ViewerMode.LOCKED
        onStatus(ModelState.PLACED)
    }

    private fun look() {
        mode = ViewerMode.LOOK
        placement = null
        onStatus(ModelState.PLACING)
    }
}
