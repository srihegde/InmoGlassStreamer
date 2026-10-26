package com.example.reconstruction.geometry

import com.example.streamcore.StreamMessage
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/** A point or direction in 3D, in metres when it is a position. */
data class Vec3(val x: Double, val y: Double, val z: Double) {
    operator fun plus(o: Vec3) = Vec3(x + o.x, y + o.y, z + o.z)

    operator fun minus(o: Vec3) = Vec3(x - o.x, y - o.y, z - o.z)

    operator fun times(s: Double) = Vec3(x * s, y * s, z * s)

    fun dot(o: Vec3): Double = x * o.x + y * o.y + z * o.z

    fun cross(o: Vec3) = Vec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x)

    fun norm(): Double = sqrt(dot(this))

    fun normalized(): Vec3 {
        val n = norm()
        require(n > 0.0) { "Cannot normalise a zero vector" }
        return this * (1.0 / n)
    }
}

/** A rotation as a Hamilton quaternion (w, x, y, z). [rotate] expects it to be unit length. */
data class Quat(val w: Double, val x: Double, val y: Double, val z: Double) {
    operator fun times(o: Quat) = Quat(
        w * o.w - x * o.x - y * o.y - z * o.z,
        w * o.x + x * o.w + y * o.z - z * o.y,
        w * o.y - x * o.z + y * o.w + z * o.x,
        w * o.z + x * o.y - y * o.x + z * o.w,
    )

    fun conjugate() = Quat(w, -x, -y, -z)

    fun rotate(v: Vec3): Vec3 {
        // v + 2w(u x v) + 2u x (u x v), with u the vector part.
        val u = Vec3(x, y, z)
        val t = u.cross(v) * 2.0
        return v + t * w + u.cross(t)
    }

    fun normalized(): Quat {
        val n = sqrt(dot(this))
        require(n > 0.0) { "Cannot normalise a zero quaternion" }
        return Quat(w / n, x / n, y / n, z / n)
    }

    private fun dot(o: Quat): Double = w * o.w + x * o.x + y * o.y + z * o.z

    companion object {
        /** Above this |dot|, the two rotations are so close that a normalised lerp is exact enough. */
        private const val NLERP_DOT = 0.9995

        /** Interpolates from [a] (t = 0) to [b] (t = 1) along the shorter of the two arcs. */
        fun slerp(a: Quat, b: Quat, t: Double): Quat {
            val d = a.dot(b)
            // q and -q are the same rotation; flipping b picks the shorter way round.
            val end = if (d < 0.0) Quat(-b.w, -b.x, -b.y, -b.z) else b
            val cosTheta = abs(d)
            val (wa, wb) = if (cosTheta > NLERP_DOT) {
                (1.0 - t) to t
            } else {
                val theta = acos(cosTheta)
                val s = sin(theta)
                sin((1.0 - t) * theta) / s to sin(t * theta) / s
            }
            return Quat(
                wa * a.w + wb * end.w,
                wa * a.x + wb * end.x,
                wa * a.y + wb * end.y,
                wa * a.z + wb * end.z,
            ).normalized()
        }

        /** The rotation by [radians] about [axis], counter-clockwise looking down the axis. */
        fun fromAxisAngle(axis: Vec3, radians: Double): Quat {
            val n = axis.normalized()
            val s = sin(radians / 2)
            return Quat(cos(radians / 2), n.x * s, n.y * s, n.z * s)
        }
    }
}

/**
 * Where a camera is: camera-to-world, so [transform] takes a point from camera coordinates (OpenCV
 * axes: x right, y down, z forward) to world coordinates, in metres.
 */
data class Pose(val position: Vec3, val rotation: Quat) {
    fun transform(p: Vec3): Vec3 = rotation.rotate(p) + position

    fun inverseTransform(p: Vec3): Vec3 = rotation.conjugate().rotate(p - position)

    fun distanceTo(o: Pose): Double = (position - o.position).norm()

    /** The angle of the rotation that turns this camera into [o], in degrees (0 to 180). */
    fun angleDegTo(o: Pose): Double {
        val r = rotation.conjugate() * o.rotation
        // atan2 rather than acos(|w|): it stays accurate for tiny angles.
        return Math.toDegrees(2 * atan2(sqrt(r.x * r.x + r.y * r.y + r.z * r.z), abs(r.w)))
    }

    /** The rotation as a 3 x 3 matrix, row by row. */
    fun rotationRowMajor(): FloatArray {
        val (w, x, y, z) = rotation
        return floatArrayOf(
            (1 - 2 * (y * y + z * z)).toFloat(), (2 * (x * y - w * z)).toFloat(), (2 * (x * z + w * y)).toFloat(),
            (2 * (x * y + w * z)).toFloat(), (1 - 2 * (x * x + z * z)).toFloat(), (2 * (y * z - w * x)).toFloat(),
            (2 * (x * z - w * y)).toFloat(), (2 * (y * z + w * x)).toFloat(), (1 - 2 * (x * x + y * y)).toFloat(),
        )
    }

    fun translation(): FloatArray = floatArrayOf(position.x.toFloat(), position.y.toFloat(), position.z.toFloat())

    companion object {
        /** The pose in [m], with its quaternion normalised (the wire allows it to be off by 1%). */
        fun from(m: StreamMessage.CameraPose) = Pose(
            Vec3(m.px.toDouble(), m.py.toDouble(), m.pz.toDouble()),
            Quat(m.qw.toDouble(), m.qx.toDouble(), m.qy.toDouble(), m.qz.toDouble()).normalized(),
        )

        /** The pose a fraction [t] of the way from [a] to [b]: linear in position, slerp in rotation. */
        fun interpolate(a: Pose, b: Pose, t: Double) = Pose(
            a.position + (b.position - a.position) * t,
            Quat.slerp(a.rotation, b.rotation, t),
        )
    }
}
