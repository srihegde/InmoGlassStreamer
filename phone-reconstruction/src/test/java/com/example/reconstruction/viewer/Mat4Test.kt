package com.example.reconstruction.viewer

import com.example.reconstruction.geometry.Vec3
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.tan

class Mat4Test {
    private fun assertVec(expected: Vec3, actual: Vec3, tolerance: Double = 1e-5) {
        assertEquals("x", expected.x, actual.x, tolerance)
        assertEquals("y", expected.y, actual.y, tolerance)
        assertEquals("z", expected.z, actual.z, tolerance)
    }

    private val eye = Vec3(1.0, 2.0, 3.0)
    private val target = Vec3(4.0, -2.0, 1.5)
    private val up = Vec3(0.0, 0.0, 1.0)

    @Test
    fun lookAtMapsEyeToOrigin() {
        assertVec(Vec3(0.0, 0.0, 0.0), Mat4.transformPoint(Mat4.lookAt(eye, target, up), eye))
    }

    @Test
    fun lookAtPutsTargetOnNegativeZ() {
        val view = Mat4.lookAt(eye, target, up)
        assertVec(Vec3(0.0, 0.0, -(target - eye).norm()), Mat4.transformPoint(view, target))
        // Up stays up: a point above the target lands above the view axis.
        assertTrue(Mat4.transformPoint(view, target + up).y > 0.5)
    }

    @Test
    fun perspectiveMapsNearPlaneToMinusOne() {
        val near = 0.1
        val far = 100.0
        val projection = Mat4.perspective(60f, 1.5f, near.toFloat(), far.toFloat())
        assertEquals(-1.0, Mat4.transformPoint(projection, Vec3(0.0, 0.0, -near)).z, 1e-4)
        assertEquals(1.0, Mat4.transformPoint(projection, Vec3(0.0, 0.0, -far)).z, 1e-4)
        // The top edge of the near plane, 30 degrees above the axis, is the top of the view.
        val top = near * tan(Math.toRadians(30.0))
        assertVec(Vec3(0.0, 1.0, -1.0), Mat4.transformPoint(projection, Vec3(0.0, top, -near)), 1e-4)
    }

    @Test
    fun multiplyAppliesRightFirst() {
        val view = Mat4.lookAt(eye, target, up)
        val projection = Mat4.perspective(60f, 1f, 0.1f, 100f)
        val p = Vec3(2.0, 0.5, 2.0)
        assertVec(
            Mat4.transformPoint(projection, Mat4.transformPoint(view, p)),
            Mat4.transformPoint(Mat4.multiply(projection, view), p),
        )
    }
}
