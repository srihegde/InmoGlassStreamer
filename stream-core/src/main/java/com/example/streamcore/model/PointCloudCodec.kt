package com.example.streamcore.model

import java.util.zip.CRC32

/**
 * A point cloud ready to send: [pointCount] points in [payload], whose positions lie inside the box from
 * [boxMin] to [boxMax] (x, y, z) and are quantised to it. [crc32] is the unsigned CRC-32 of [payload].
 */
class EncodedModel(
    val pointCount: Int,
    val boxMin: FloatArray,
    val boxMax: FloatArray,
    val payload: ByteArray,
    val crc32: Long,
) {
    init {
        require(boxMin.size == 3 && boxMax.size == 3) { "A bounding box needs three components per corner" }
    }
}

/** A point cloud read back from a payload: [positions] is x, y, z per point; [colors] is r, g, b per point. */
class DecodedModel(val pointCount: Int, val positions: FloatArray, val colors: ByteArray)

/**
 * Packs a point cloud into [BYTES_PER_POINT] bytes per point and back. Each point is, big-endian, three
 * unsigned 16-bit position values then red, green and blue bytes. A position value is
 * `round((v - min) / (max - min) * 65535)` inside the model's bounding box, so decoding is within one
 * step of the input on each axis. On an axis where max equals min the value is 0 and decoding returns min.
 */
object PointCloudCodec {

    /** Three 16-bit positions and three 8-bit colour channels. */
    const val BYTES_PER_POINT = 9

    private const val MAX_QUANTISED = 65535

    /**
     * Encodes the first [count] points of [positions] (x, y, z each) and [colors] (r, g, b each). Throws
     * [IllegalArgumentException] for no points, arrays too short for [count], or a position that is not finite.
     */
    fun encode(positions: FloatArray, colors: ByteArray, count: Int): EncodedModel {
        require(count >= 1) { "A model needs at least one point, got $count" }
        require(positions.size >= 3 * count) { "positions has ${positions.size} floats, $count points need ${3 * count}" }
        require(colors.size >= 3 * count) { "colors has ${colors.size} bytes, $count points need ${3 * count}" }

        val boxMin = FloatArray(3) { Float.POSITIVE_INFINITY }
        val boxMax = FloatArray(3) { Float.NEGATIVE_INFINITY }
        for (i in 0 until 3 * count) {
            val v = positions[i]
            require(v.isFinite()) { "Position value $i is not a finite number" }
            val axis = i % 3
            if (v < boxMin[axis]) boxMin[axis] = v
            if (v > boxMax[axis]) boxMax[axis] = v
        }

        val scale = DoubleArray(3) {
            val extent = boxMax[it].toDouble() - boxMin[it]
            if (extent > 0.0) MAX_QUANTISED / extent else 0.0
        }
        val payload = ByteArray(count * BYTES_PER_POINT)
        var out = 0
        for (i in 0 until count) {
            for (axis in 0..2) {
                val q = Math.round((positions[3 * i + axis].toDouble() - boxMin[axis]) * scale[axis])
                    .toInt().coerceIn(0, MAX_QUANTISED)
                payload[out++] = (q ushr 8).toByte()
                payload[out++] = q.toByte()
            }
            payload[out++] = colors[3 * i]
            payload[out++] = colors[3 * i + 1]
            payload[out++] = colors[3 * i + 2]
        }
        return EncodedModel(count, boxMin, boxMax, payload, crc32(payload))
    }

    /**
     * Decodes [count] points from [payload] inside the box from [boxMin] to [boxMax]. Throws
     * [IllegalArgumentException] for no points, a payload that isn't exactly [BYTES_PER_POINT] * [count]
     * bytes, or a box that isn't three finite values per corner with min not above max.
     */
    fun decode(payload: ByteArray, count: Int, boxMin: FloatArray, boxMax: FloatArray): DecodedModel {
        require(count >= 1) { "A model needs at least one point, got $count" }
        require(boxMin.size == 3 && boxMax.size == 3) { "A bounding box needs three components per corner" }
        require(boxMin.all { it.isFinite() } && boxMax.all { it.isFinite() }) { "Bounding box is not finite" }
        require((0..2).all { boxMin[it] <= boxMax[it] }) { "Bounding box min is above its max" }
        val expected = count.toLong() * BYTES_PER_POINT
        require(payload.size.toLong() == expected) {
            "Payload is ${payload.size} bytes, expected $expected for $count points"
        }

        val step = DoubleArray(3) { (boxMax[it].toDouble() - boxMin[it]) / MAX_QUANTISED }
        val positions = FloatArray(3 * count)
        val colors = ByteArray(3 * count)
        var at = 0
        for (i in 0 until count) {
            for (axis in 0..2) {
                val q = ((payload[at].toInt() and 0xFF) shl 8) or (payload[at + 1].toInt() and 0xFF)
                at += 2
                positions[3 * i + axis] = (boxMin[axis] + q * step[axis]).toFloat().coerceIn(boxMin[axis], boxMax[axis])
            }
            colors[3 * i] = payload[at++]
            colors[3 * i + 1] = payload[at++]
            colors[3 * i + 2] = payload[at++]
        }
        return DecodedModel(count, positions, colors)
    }

    /** The CRC-32 of [payload] as an unsigned value, between 0 and 0xFFFF_FFFF. */
    fun crc32(payload: ByteArray): Long = CRC32().also { it.update(payload, 0, payload.size) }.value
}
