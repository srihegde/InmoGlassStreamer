package com.example.glass_transmitter.viewer

import org.junit.Assert.assertEquals
import org.junit.Test

/** Where the model goes in the room and how the touchpad adjusts it. */
class PlacementTest {

    private val up = Vec3f(0f, 1f, 0f)
    private val head = Vec3f(0.3f, 1.5f, -0.2f)
    private val ahead = Vec3f(0f, 0f, -1f)

    // A 5 m × 2.5 m × 4 m room from an OpenCV-style capture: up is −y and the front is +z.
    private val room = ModelFit(Vec3f(-1f, -2.5f, 0f), Vec3f(4f, 0f, 4f), up = Vec3f(0f, -1f, 0f), front = Vec3f(0f, 0f, 1f))

    @Test
    fun previewIsOnePointTwoMetresAlongGaze() {
        val gaze = Vec3f(0f, -0.6f, -0.8f)

        val p = previewPlacement(head, gaze, room, up)

        assertVec(Vec3f(0.3f, 1.5f - 0.72f, -0.2f - 0.96f), p.anchor)
        assertVec(Vec3f(0f, 0f, -1f), p.gazeHorizontal)
        assertEquals(0f, p.yawRad, 0f)
        assertEquals(room.startScale, p.scale, 0f)
    }

    @Test
    fun startScaleFitsFortyCentimetres() {
        assertEquals(5f, room.longestHorizontalM, 1e-6f)
        assertEquals(0.08f, room.startScale, 1e-6f)
        assertEquals(0.02f, room.minScale, 1e-6f)
    }

    @Test
    fun longestSideIgnoresHeight() {
        // 6 m along y, but y is the model's up axis, so the floor is 2 m × 1 m.
        val tower = ModelFit(Vec3f(0f, 0f, 0f), Vec3f(2f, 6f, 1f), up = Vec3f(0f, -1f, 0f), front = Vec3f(0f, 0f, 1f))

        assertEquals(2f, tower.longestHorizontalM, 1e-6f)
    }

    @Test
    fun smallModelNeverEnlarged() {
        val small = ModelFit(Vec3f(0f, 0f, 0f), Vec3f(0.3f, 0.2f, 0.1f), up = Vec3f(0f, 1f, 0f), front = Vec3f(0f, 0f, 1f))

        assertEquals(1f, small.startScale, 0f)
        assertEquals(1f, previewPlacement(head, ahead, small, up).scale, 0f)
        assertEquals(0.10f / 0.3f, small.minScale, 1e-6f)
    }

    @Test
    fun sizeUpStopsAtOne() {
        var p = previewPlacement(head, ahead, room, up)
        repeat(100) { p = p.step(AdjustValue.SIZE, true, room, up) }

        assertEquals(1f, p.scale, 0f)
    }

    @Test
    fun sizeStepIsTenPercent() {
        val p = previewPlacement(head, ahead, room, up)

        assertEquals(0.088f, p.step(AdjustValue.SIZE, true, room, up).scale, 1e-6f)
        assertEquals(0.08f / 1.1f, p.step(AdjustValue.SIZE, false, room, up).scale, 1e-6f)
    }

    @Test
    fun sizeDownStopsAtTenCentimetres() {
        var p = previewPlacement(head, ahead, room, up)
        repeat(100) { p = p.step(AdjustValue.SIZE, false, room, up) }

        assertEquals(room.minScale, p.scale, 0f)
        assertEquals(0.10f, room.longestHorizontalM * p.scale, 1e-6f)
    }

    @Test
    fun heightStepTwoCentimetres() {
        val p = previewPlacement(head, ahead, room, up)

        val raised = p.step(AdjustValue.HEIGHT, true, room, up)
        assertVec(p.anchor + Vec3f(0f, 0.02f, 0f), raised.anchor)
        assertVec(p.anchor - Vec3f(0f, 0.02f, 0f), p.step(AdjustValue.HEIGHT, false, room, up).anchor)
        assertEquals(p.copy(anchor = raised.anchor), raised)
    }

    @Test
    fun distanceStepTwoCentimetresAlongHorizontalGaze() {
        val p = previewPlacement(head, Vec3f(0f, -0.6f, -0.8f), room, up)

        assertVec(p.anchor + Vec3f(0f, 0f, -0.02f), p.step(AdjustValue.DISTANCE, true, room, up).anchor)
        assertVec(p.anchor + Vec3f(0f, 0f, 0.02f), p.step(AdjustValue.DISTANCE, false, room, up).anchor)
    }

    @Test
    fun distanceNeverUnderThirtyCentimetres() {
        var p = previewPlacement(head, ahead, room, up)
        repeat(100) { p = p.step(AdjustValue.DISTANCE, false, room, up) }

        assertEquals(0.3f, horizontalDistance(p), 1e-5f)
        assertEquals(0.32f, horizontalDistance(p.step(AdjustValue.DISTANCE, true, room, up)), 1e-5f)
    }

    @Test
    fun distanceAlreadyUnderThirtyCentimetresIsNotPushedOut() {
        // Looking steeply down: the preview lands only about 0.17 m ahead, horizontally.
        val p = previewPlacement(head, Vec3f(0f, -0.99f, -0.14f).normalized(), room, up)
        val before = horizontalDistance(p)

        assertEquals(before, horizontalDistance(p.step(AdjustValue.DISTANCE, false, room, up)), 1e-6f)
        assertEquals(before + 0.02f, horizontalDistance(p.step(AdjustValue.DISTANCE, true, room, up)), 1e-5f)
    }

    @Test
    fun turnStepFifteenDegrees() {
        val p = previewPlacement(head, ahead, room, up)

        val turned = p.step(AdjustValue.TURN, true, room, up)
        assertEquals(Math.toRadians(15.0).toFloat(), turned.yawRad, 1e-6f)
        assertEquals(-Math.toRadians(15.0).toFloat(), p.step(AdjustValue.TURN, false, room, up).yawRad, 1e-6f)
        // The model's front, which faced the wearer (+z), turns 15° about up.
        val front = Mat4.transformDirection(turned.modelMatrix(room, up), room.front).normalized()
        assertVec(Vec3f(Math.sin(Math.toRadians(15.0)).toFloat(), 0f, Math.cos(Math.toRadians(15.0)).toFloat()), front)
    }

    @Test
    fun modelUpMapsToInmoUp() {
        val p = previewPlacement(head, Vec3f(0.6f, -0.3f, -0.7f).normalized(), room, up)
            .step(AdjustValue.TURN, true, room, up)
            .step(AdjustValue.SIZE, true, room, up)

        val mappedUp = Mat4.transformDirection(p.modelMatrix(room, up), room.up)

        assertVec(up, mappedUp.normalized())
        assertEquals(p.scale, mappedUp.length(), 1e-6f)
    }

    @Test
    fun modelUpMapsToInmoUpForAnyModelFrame() {
        // A tilted capture world: up and front are neither axes nor axis-aligned with Inmo's.
        val tilted = ModelFit(
            Vec3f(-1f, -1f, -1f), Vec3f(1f, 2f, 3f),
            up = Vec3f(0.2f, -0.9f, 0.3f), front = Vec3f(1f, 0.3f, 0.2f),
        )
        val p = previewPlacement(head, ahead, tilted, up)
        val m = p.modelMatrix(tilted, up)

        assertVec(up, Mat4.transformDirection(m, tilted.up).normalized())
        assertVec(-p.gazeHorizontal, Mat4.transformDirection(m, tilted.front).normalized())
    }

    @Test
    fun modelFrontFacesWearer() {
        val p = previewPlacement(head, Vec3f(0.6f, -0.3f, -0.7f).normalized(), room, up)

        val front = Mat4.transformDirection(p.modelMatrix(room, up), room.front).normalized()

        assertVec(-p.gazeHorizontal, front)
        // Pointing from the model back towards the wearer, level with the floor.
        assertEquals(0f, front.y, 1e-6f)
        assertEquals(true, front.dot(head - p.anchor) > 0f)
    }

    @Test
    fun baseCentreSitsOnAnchor() {
        // Up is −y, so the base is the y = 0 face of the room's box; its centre is (1.5, 0, 2).
        assertVec(Vec3f(1.5f, 0f, 2f), room.baseCentre)
        var p = previewPlacement(head, Vec3f(0.6f, -0.3f, -0.7f).normalized(), room, up)
        p = p.step(AdjustValue.TURN, true, room, up).step(AdjustValue.SIZE, true, room, up)

        assertVec(p.anchor, Mat4.transformPoint(p.modelMatrix(room, up), room.baseCentre))
    }

    @Test
    fun lookingStraightDownKeepsThePreviousHorizontalGaze() {
        val down = Vec3f(0.01f, -1f, 0f).normalized()
        val previous = Vec3f(1f, 0f, 0f)

        assertVec(previous, previewPlacement(head, down, room, up, previous).gazeHorizontal)
        assertVec(Vec3f(0f, 0f, -1f), previewPlacement(head, down, room, up).gazeHorizontal)
    }

    private fun horizontalDistance(p: Placement): Float = (p.anchor - p.placedFrom).dot(p.gazeHorizontal)
}

internal fun assertVec(expected: Vec3f, actual: Vec3f, tolerance: Float = 1e-5f) {
    assertEquals("x of $actual", expected.x, actual.x, tolerance)
    assertEquals("y of $actual", expected.y, actual.y, tolerance)
    assertEquals("z of $actual", expected.z, actual.z, tolerance)
}
