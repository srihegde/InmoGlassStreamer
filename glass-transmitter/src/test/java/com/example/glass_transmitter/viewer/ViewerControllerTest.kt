package com.example.glass_transmitter.viewer

import com.example.streamcore.ModelState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

/** The viewer's gesture table: Look → Adjust → Locked, and closing. */
class ViewerControllerTest {

    private val up = Vec3f(0f, 1f, 0f)
    private val head = Vec3f(0f, 1.6f, 0f)
    private val ahead = Vec3f(0f, 0f, -1f)
    private val fit = ModelFit(Vec3f(0f, 0f, 0f), Vec3f(5f, 2.5f, 4f), up = up, front = Vec3f(0f, 0f, -1f))
    private val statuses = mutableListOf<ModelState>()
    private val controller = ViewerController(fit, up) { statuses += it }

    private fun gesture(g: Gesture) = controller.onGesture(g, head, ahead)

    @Test
    fun startsInLook() {
        assertEquals(ViewerMode.LOOK, controller.mode)
        assertNull(controller.placement)
        assertEquals(listOf(ModelState.PLACING), statuses)
    }

    @Test
    fun tapPlacesFromLook() {
        controller.onGesture(Gesture.TAP, head, Vec3f(0f, -0.6f, -0.8f))

        assertEquals(ViewerMode.ADJUST, controller.mode)
        assertEquals(AdjustValue.HEIGHT, controller.selected)
        assertEquals(previewPlacement(head, Vec3f(0f, -0.6f, -0.8f), fit, up), controller.placement)
    }

    @Test
    fun otherGesturesDoNothingInLook() {
        for (g in listOf(Gesture.DOUBLE_TAP, Gesture.LONG_PRESS, Gesture.SWIPE_INCREASE, Gesture.SWIPE_DECREASE)) gesture(g)

        assertEquals(ViewerMode.LOOK, controller.mode)
        assertNull(controller.placement)
        assertEquals(listOf(ModelState.PLACING), statuses)
    }

    @Test
    fun tapCyclesAdjustValues() {
        gesture(Gesture.TAP)
        val seen = mutableListOf(controller.selected)
        repeat(4) { gesture(Gesture.TAP); seen += controller.selected }

        assertEquals(
            listOf(AdjustValue.HEIGHT, AdjustValue.DISTANCE, AdjustValue.TURN, AdjustValue.SIZE, AdjustValue.HEIGHT),
            seen,
        )
        assertEquals(ViewerMode.ADJUST, controller.mode)
    }

    @Test
    fun swipeChangesSelected() {
        gesture(Gesture.TAP)
        val placed = controller.placement!!

        gesture(Gesture.SWIPE_INCREASE)
        assertEquals(placed.step(AdjustValue.HEIGHT, true, fit, up), controller.placement)

        repeat(3) { gesture(Gesture.TAP) } // Height → Distance → Turn → Size
        gesture(Gesture.SWIPE_DECREASE)
        assertEquals(
            placed.step(AdjustValue.HEIGHT, true, fit, up).step(AdjustValue.SIZE, false, fit, up),
            controller.placement,
        )
    }

    @Test
    fun doubleTapLocks() {
        gesture(Gesture.TAP)
        gesture(Gesture.DOUBLE_TAP)

        assertEquals(ViewerMode.LOCKED, controller.mode)
        assertNotNull(controller.placement)
        assertEquals(listOf(ModelState.PLACING, ModelState.PLACED), statuses)
    }

    @Test
    fun lockedIgnoresTapAndSwipes() {
        gesture(Gesture.TAP)
        gesture(Gesture.DOUBLE_TAP)
        val locked = controller.placement

        for (g in listOf(Gesture.TAP, Gesture.SWIPE_INCREASE, Gesture.SWIPE_DECREASE)) gesture(g)

        assertEquals(ViewerMode.LOCKED, controller.mode)
        assertEquals(locked, controller.placement)
    }

    @Test
    fun doubleTapFromLockedAdjusts() {
        gesture(Gesture.TAP)
        gesture(Gesture.TAP) // Distance
        gesture(Gesture.DOUBLE_TAP)
        val locked = controller.placement

        gesture(Gesture.DOUBLE_TAP)

        assertEquals(ViewerMode.ADJUST, controller.mode)
        assertEquals(AdjustValue.DISTANCE, controller.selected)
        assertEquals(locked, controller.placement)
    }

    @Test
    fun longPressReturnsToLook() {
        gesture(Gesture.TAP)
        gesture(Gesture.LONG_PRESS)
        assertEquals(ViewerMode.LOOK, controller.mode)
        assertNull(controller.placement)

        gesture(Gesture.TAP)
        gesture(Gesture.DOUBLE_TAP)
        gesture(Gesture.LONG_PRESS)
        assertEquals(ViewerMode.LOOK, controller.mode)
        assertNull(controller.placement)
    }

    @Test
    fun placingAgainStartsAtHeight() {
        gesture(Gesture.TAP)
        gesture(Gesture.TAP) // Distance
        gesture(Gesture.LONG_PRESS)

        gesture(Gesture.TAP)

        assertEquals(AdjustValue.HEIGHT, controller.selected)
    }

    @Test
    fun twoFingerLongPressCloses() {
        for (setup in listOf(emptyList(), listOf(Gesture.TAP), listOf(Gesture.TAP, Gesture.DOUBLE_TAP))) {
            val closing = mutableListOf<ModelState>()
            val c = ViewerController(fit, up) { closing += it }
            setup.forEach { c.onGesture(it, head, ahead) }

            c.onGesture(Gesture.TWO_FINGER_LONG_PRESS, head, ahead)

            assertEquals("after $setup", ViewerMode.CLOSED, c.mode)
            assertNull(c.placement)
            assertEquals(ModelState.CLOSED, closing.last())
        }
    }

    @Test
    fun twoFingerLongPressArrivesAfterALongPress() {
        // On the device a two-finger long press first delivers the one-finger long press (289), then 290.
        gesture(Gesture.TAP)
        gesture(Gesture.DOUBLE_TAP)

        gesture(Gesture.LONG_PRESS)
        assertEquals(ViewerMode.LOOK, controller.mode)
        gesture(Gesture.TWO_FINGER_LONG_PRESS)

        assertEquals(ViewerMode.CLOSED, controller.mode)
        assertEquals(
            listOf(ModelState.PLACING, ModelState.PLACED, ModelState.PLACING, ModelState.CLOSED),
            statuses,
        )
    }

    @Test
    fun closedIgnoresEverything() {
        controller.close()
        for (g in Gesture.values()) gesture(g)
        controller.close()

        assertEquals(ViewerMode.CLOSED, controller.mode)
        assertNull(controller.placement)
        assertEquals(listOf(ModelState.PLACING, ModelState.CLOSED), statuses)
    }

    @Test
    fun statusesEmitted() {
        gesture(Gesture.TAP)            // Adjust: no status
        gesture(Gesture.DOUBLE_TAP)     // Locked: PLACED
        gesture(Gesture.DOUBLE_TAP)     // Adjust: no status
        gesture(Gesture.DOUBLE_TAP)     // Locked: PLACED
        gesture(Gesture.LONG_PRESS)     // Look: PLACING
        controller.close()              // CLOSED

        assertEquals(
            listOf(ModelState.PLACING, ModelState.PLACED, ModelState.PLACED, ModelState.PLACING, ModelState.CLOSED),
            statuses,
        )
    }

    @Test
    fun previewFollowsTheGazeAndKeepsItWhenLookingStraightDown() {
        val p = controller.preview(head, Vec3f(1f, 0f, 0f))
        assertEquals(previewPlacement(head, Vec3f(1f, 0f, 0f), fit, up), p)

        val down = controller.preview(head, Vec3f(0f, -1f, 0f))
        assertVec(Vec3f(1f, 0f, 0f), down.gazeHorizontal)

        controller.onGesture(Gesture.TAP, head, Vec3f(0f, -1f, 0f))
        assertVec(Vec3f(1f, 0f, 0f), controller.placement!!.gazeHorizontal)
    }
}
