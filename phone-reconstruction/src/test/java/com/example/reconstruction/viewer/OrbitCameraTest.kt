package com.example.reconstruction.viewer

import com.example.reconstruction.geometry.Vec3
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class OrbitCameraTest {
    private val up = Vec3(0.0, 0.0, 1.0)
    private val boxMin = Vec3(-2.0, -1.0, 0.0)
    private val boxMax = Vec3(3.0, 2.0, 2.5)

    /** Half the box's diagonal over sin(30 degrees), with 10% to spare. */
    private val boxDistance = (boxMax - boxMin).norm() / 2 / 0.5 * 1.1

    private fun corners(min: Vec3, max: Vec3) = listOf(min.x, max.x).flatMap { x ->
        listOf(min.y, max.y).flatMap { y -> listOf(min.z, max.z).map { z -> Vec3(x, y, z) } }
    }

    /** The angle between the camera's line of sight and the plane perpendicular to up, positive when looking down. */
    private fun OrbitCamera.elevationDeg(): Double {
        val toEye = (eye() - target).normalized()
        return Math.toDegrees(Math.asin(toEye.dot(up)))
    }

    @Test
    fun frameKeepsBoxCornersInsideView() {
        val camera = OrbitCamera(up)
        camera.frame(boxMin, boxMax)
        val viewProjection = Mat4.multiply(camera.projection(0.5f), camera.view())
        for (corner in corners(boxMin, boxMax)) {
            val p = Mat4.transformPoint(viewProjection, corner)
            assertTrue("$corner is at x ${p.x}", p.x in -1.0..1.0)
            assertTrue("$corner is at y ${p.y}", p.y in -1.0..1.0)
            assertTrue("$corner is at depth ${p.z}", p.z in -1.0..1.0)
        }
        assertEquals(Vec3(0.5, 0.5, 1.25), camera.target)
        assertEquals(boxDistance, camera.distance, 1e-9)
    }

    @Test
    fun frameKeepsSmallBoxesAtOneMetre() {
        val camera = OrbitCamera(up)
        camera.frame(Vec3(0.0, 0.0, 0.0), Vec3(0.1, 0.1, 0.1))
        assertEquals(1.0, camera.distance, 1e-9)
    }

    @Test
    fun rotateClampsPitch() {
        val camera = OrbitCamera(up)
        camera.rotate(0f, 10_000f)
        assertEquals(85.0, camera.pitchDeg, 1e-9)
        assertEquals(85.0, camera.elevationDeg(), 1e-6)
        camera.rotate(0f, -100_000f)
        assertEquals(-85.0, camera.pitchDeg, 1e-9)
        assertEquals(-85.0, camera.elevationDeg(), 1e-6)
    }

    @Test
    fun rotateTurnsPointThreeDegreesPerPixel() {
        val camera = OrbitCamera(up)
        val yaw = camera.yawDeg
        val pitch = camera.pitchDeg
        camera.rotate(10f, 20f)
        assertEquals(yaw - 3.0, camera.yawDeg, 1e-6)
        assertEquals(pitch + 6.0, camera.pitchDeg, 1e-6)
    }

    @Test
    fun zoomClampsDistance() {
        val camera = OrbitCamera(up)
        camera.zoom(1e-6f)
        assertEquals(200.0, camera.distance, 1e-9)
        camera.zoom(1e6f)
        assertEquals(0.2, camera.distance, 1e-9)
        assertEquals(0.2, (camera.eye() - camera.target).norm(), 1e-9)
    }

    @Test
    fun userInputDisablesAutoFrame() {
        val rotated = OrbitCamera(up)
        assertTrue(rotated.autoFrame)
        rotated.rotate(5f, 0f)
        assertFalse(rotated.autoFrame)
        rotated.frame(boxMin, boxMax)
        assertEquals("frame() is ignored", Vec3(0.0, 0.0, 0.0), rotated.target)

        val zoomed = OrbitCamera(up)
        zoomed.zoom(2f)
        assertFalse(zoomed.autoFrame)
        val distance = zoomed.distance
        zoomed.frame(boxMin, boxMax)
        assertEquals(distance, zoomed.distance, 0.0)
    }

    @Test
    fun resetFramingReenablesAutoFrame() {
        val camera = OrbitCamera(up)
        val pitch = camera.pitchDeg
        camera.rotate(40f, 30f)
        camera.zoom(3f)
        camera.resetFraming()
        assertTrue(camera.autoFrame)
        assertEquals("the starting angle comes back", pitch, camera.pitchDeg, 0.0)
        camera.frame(boxMin, boxMax)
        assertEquals(Vec3(0.5, 0.5, 1.25), camera.target)
        assertEquals(boxDistance, camera.distance, 1e-9)
    }

    /** The near and far planes of a projection made by Mat4.perspective. */
    private fun nearFar(projection: FloatArray): Pair<Double, Double> {
        val a = projection[10].toDouble()
        val b = projection[14].toDouble()
        return b / (a - 1) to b / (a + 1)
    }

    @Test
    fun nearAndFarFollowDistanceAndScene() {
        val camera = OrbitCamera(up)
        camera.frame(boxMin, boxMax)
        val diagonal = (boxMax - boxMin).norm()
        val (near, far) = nearFar(camera.projection(1f))
        assertEquals("1% of the distance", boxDistance * 0.01, near, 1e-4)
        assertEquals(50.0, far, 1e-2)

        camera.zoom(1e6f)
        val (closeNear, closeFar) = nearFar(camera.projection(1f))
        assertEquals("never nearer than 5 cm", 0.05, closeNear, 1e-5)
        assertTrue("the whole box stays inside the far plane", closeFar > camera.distance + diagonal)

        camera.zoom(1e-6f)
        val (farNear, farFar) = nearFar(camera.projection(1f))
        assertEquals(2.0, farNear, 1e-3)
        assertEquals("three times the distance and the box's diagonal", 3 * (200 + diagonal), farFar, 0.5)
    }

    @Test
    fun orbitsAroundAnyUp() {
        val tilted = Vec3(0.0, -0.6, 0.8)
        val camera = OrbitCamera(tilted)
        camera.rotate(0f, 10_000f)
        val toEye = (camera.eye() - camera.target).normalized()
        assertEquals(Math.sin(Math.toRadians(85.0)), toEye.dot(tilted), 1e-9)
    }
}
