package com.example.reconstruction.viewer

import com.example.reconstruction.geometry.Vec3
import kotlin.math.tan

/** 4 x 4 matrices as 16 floats in column-major order, the layout GL uniforms expect. */
object Mat4 {

    /** A right-handed projection looking down −z: [near] maps to depth −1 and [far] to +1. */
    fun perspective(fovYDeg: Float, aspect: Float, near: Float, far: Float): FloatArray {
        val f = 1f / tan(Math.toRadians(fovYDeg / 2.0)).toFloat()
        return FloatArray(16).apply {
            this[0] = f / aspect
            this[5] = f
            this[10] = (far + near) / (near - far)
            this[11] = -1f
            this[14] = 2f * far * near / (near - far)
        }
    }

    /** The view from [eye] towards [target]: [eye] goes to the origin, [target] onto −z and [up] towards +y. */
    fun lookAt(eye: Vec3, target: Vec3, up: Vec3): FloatArray {
        val forward = (target - eye).normalized()
        val side = forward.cross(up).normalized()
        val cameraUp = side.cross(forward)
        return floatArrayOf(
            side.x.toFloat(), cameraUp.x.toFloat(), -forward.x.toFloat(), 0f,
            side.y.toFloat(), cameraUp.y.toFloat(), -forward.y.toFloat(), 0f,
            side.z.toFloat(), cameraUp.z.toFloat(), -forward.z.toFloat(), 0f,
            -side.dot(eye).toFloat(), -cameraUp.dot(eye).toFloat(), forward.dot(eye).toFloat(), 1f,
        )
    }

    /** [a] × [b]: the transform that applies [b] first, then [a]. */
    fun multiply(a: FloatArray, b: FloatArray): FloatArray {
        val result = FloatArray(16)
        for (column in 0 until 4) {
            for (row in 0 until 4) {
                var sum = 0f
                for (k in 0 until 4) sum += a[k * 4 + row] * b[column * 4 + k]
                result[column * 4 + row] = sum
            }
        }
        return result
    }

    /** [p] transformed by [m], divided by w. */
    fun transformPoint(m: FloatArray, p: Vec3): Vec3 {
        val x = m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12]
        val y = m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13]
        val z = m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]
        val w = m[3] * p.x + m[7] * p.y + m[11] * p.z + m[15]
        return Vec3(x / w, y / w, z / w)
    }
}
