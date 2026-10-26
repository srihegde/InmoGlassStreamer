package com.example.reconstruction.depth

import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt

/** How a video frame becomes the square model input: cut a centred square, or pad to a square. */
enum class Framing { CROP, PAD }

/**
 * The framing the pipeline uses. PAD had the lower depth error against Kinect on the TUM spike frames
 * (mean AbsRel 0.090 against 0.100 for CROP); see docs/superpowers/notes/2026-10-23-depth-spike.md.
 */
val DEFAULT_FRAMING = Framing.PAD

/** A pinhole camera in model pixels, for a [width] x [height] model image. */
data class ModelIntrinsics(
    val fx: Float,
    val fy: Float,
    val cx: Float,
    val cy: Float,
    val width: Int = DepthPreprocessor.SIZE,
    val height: Int = DepthPreprocessor.SIZE,
)

/**
 * The mapping between image pixels and model pixels: model = (image + 0.5) * [scale] + offset - 0.5,
 * with the offsets [tx] and [ty]. Both pixel grids put a pixel's centre half a pixel in. The valid
 * rectangle, [validLeft, validRight) by [validTop, validBottom), is the part of the model image that
 * shows the camera frame; the rest is padding.
 */
class ModelFraming(
    val scale: Float,
    val tx: Float,
    val ty: Float,
    val validLeft: Int,
    val validTop: Int,
    val validRight: Int,
    val validBottom: Int,
) {
    fun modelX(u: Float): Float = (u + 0.5f) * scale + tx - 0.5f

    fun modelY(v: Float): Float = (v + 0.5f) * scale + ty - 0.5f

    fun imageX(x: Float): Float = (x + 0.5f - tx) / scale - 0.5f

    fun imageY(y: Float): Float = (y + 0.5f - ty) / scale - 0.5f
}

/**
 * What the depth model is fed for one frame: [chw] is the normalised 3 x 448 x 448 input (planar,
 * channel first); [rgb] is the same picture as interleaved, row-major 8-bit RGB, 448 x 448 x 3, for
 * colouring points. [framing] and [intrinsics] relate the model's pixels to the camera frame.
 */
class DepthInput(
    val chw: FloatArray,
    val rgb: ByteArray,
    val framing: ModelFraming,
    val intrinsics: ModelIntrinsics,
)

/** Turns decoded video frames into Metric3D input, and the model's output into metres. */
object DepthPreprocessor {
    const val SIZE = 448

    private val MEAN = floatArrayOf(123.675f, 116.28f, 103.53f)
    private val STD = floatArrayOf(58.395f, 57.12f, 57.375f)

    /** Metric3D's canonical focal length, in pixels, divided out of the model's output. */
    private const val CANONICAL_FOCAL = 1000f

    /**
     * Converts a focal length at the 448-pixel model input to the one Metric3D's de-canonical step
     * expects. The LiteRT export runs at 448 x 448, but upstream trains and evaluates ViT-S at
     * 616 x 1064, and the network's output changes far less with input size than the de-canonical
     * rule assumes. So the focal is expressed as if the input were 616 pixels tall. Without this,
     * depth on the TUM spike frames came out about 1.5 times too close; with it, the scale is close to
     * the original model's at 616 x 1064. The factor is empirical; see
     * docs/superpowers/notes/2026-10-23-depth-spike.md.
     */
    internal const val NETWORK_FOCAL_SCALE = 616f / 448f

    /**
     * Resamples [frame] to the 448 x 448 model input under [framing] and scales [intrinsics] to match.
     * Padding is filled with the ImageNet mean, so it is exactly zero once normalised.
     */
    fun prepare(frame: I420Frame, intrinsics: StreamMessage.CameraIntrinsics, framing: Framing): DepthInput {
        val w = frame.width
        val h = frame.height
        require(w > 0 && h > 0 && w % 2 == 0 && h % 2 == 0) { "Frame size must be positive and even, was ${w}x$h" }
        val chromaWidth = w / 2
        val chromaHeight = h / 2
        require(frame.y.size == w * h) { "Expected ${w * h} luma bytes, got ${frame.y.size}" }
        require(frame.u.size == chromaWidth * chromaHeight && frame.v.size == chromaWidth * chromaHeight) {
            "Expected ${chromaWidth * chromaHeight} bytes per chroma plane, got ${frame.u.size} and ${frame.v.size}"
        }

        val mapping = frameMapping(w, h, framing)
        val colTaps = taps(mapping, w, chromaWidth, horizontal = true)
        val rowTaps = taps(mapping, h, chromaHeight, horizontal = false)

        val n = SIZE * SIZE
        val chw = FloatArray(3 * n)
        val rgb = ByteArray(3 * n)
        val padding = ByteArray(3) { MEAN[it].roundToInt().toByte() }
        val colour = FloatArray(3)
        for (row in 0 until SIZE) {
            for (col in 0 until SIZE) {
                val index = row * SIZE + col
                val inside = col >= mapping.validLeft && col < mapping.validRight &&
                    row >= mapping.validTop && row < mapping.validBottom
                if (!inside) {
                    for (c in 0 until 3) rgb[3 * index + c] = padding[c]
                    continue
                }
                sampleRgb(frame, chromaWidth, colTaps, col, rowTaps, row, colour)
                for (c in 0 until 3) {
                    chw[c * n + index] = (colour[c] - MEAN[c]) / STD[c]
                    rgb[3 * index + c] = colour[c].roundToInt().toByte()
                }
            }
        }

        val modelIntrinsics = ModelIntrinsics(
            fx = intrinsics.fx * mapping.scale,
            fy = intrinsics.fy * mapping.scale,
            cx = mapping.modelX(intrinsics.cx),
            cy = mapping.modelY(intrinsics.cy),
        )
        return DepthInput(chw, rgb, mapping, modelIntrinsics)
    }

    /**
     * Turns the model's canonical-camera [canonical] depth into metres:
     * value * fx * [NETWORK_FOCAL_SCALE] / 1000, where fx is the focal in model pixels.
     */
    fun toMetric(canonical: FloatArray, intrinsics: ModelIntrinsics): FloatArray {
        val factor = intrinsics.fx * NETWORK_FOCAL_SCALE / CANONICAL_FOCAL
        return FloatArray(canonical.size) { canonical[it] * factor }
    }

    /** Sets [depth] (448 x 448, row-major) to 0 wherever [framing] says the model image is padding. */
    fun maskOutsideValid(depth: FloatArray, framing: ModelFraming) {
        require(depth.size == SIZE * SIZE) { "Expected ${SIZE * SIZE} depth values, got ${depth.size}" }
        for (row in 0 until SIZE) {
            for (col in 0 until SIZE) {
                val inside = col >= framing.validLeft && col < framing.validRight &&
                    row >= framing.validTop && row < framing.validBottom
                if (!inside) depth[row * SIZE + col] = 0f
            }
        }
    }

    private fun frameMapping(w: Int, h: Int, framing: Framing): ModelFraming = when (framing) {
        Framing.CROP -> {
            val side = min(w, h)
            val scale = SIZE.toFloat() / side
            ModelFraming(scale, -((w - side) / 2f) * scale, -((h - side) / 2f) * scale, 0, 0, SIZE, SIZE)
        }
        Framing.PAD -> {
            val side = max(w, h)
            val scale = SIZE.toFloat() / side
            val tx = (SIZE - w * scale) / 2f
            val ty = (SIZE - h * scale) / 2f
            ModelFraming(
                scale, tx, ty,
                validLeft = tx.roundToInt(),
                validTop = ty.roundToInt(),
                validRight = (tx + w * scale).roundToInt(),
                validBottom = (ty + h * scale).roundToInt(),
            )
        }
    }

    /** For each model column (or row), the two source samples to blend and the weight of the second. */
    private class Taps(val first: IntArray, val second: IntArray, val weight: FloatArray)

    /** Luma and chroma taps for one axis; chroma planes have half the samples, centred on 2x2 blocks. */
    private class AxisTaps(val luma: Taps, val chroma: Taps)

    private fun taps(mapping: ModelFraming, lumaSize: Int, chromaSize: Int, horizontal: Boolean): AxisTaps {
        val luma = Taps(IntArray(SIZE), IntArray(SIZE), FloatArray(SIZE))
        val chroma = Taps(IntArray(SIZE), IntArray(SIZE), FloatArray(SIZE))
        for (i in 0 until SIZE) {
            val position = if (horizontal) mapping.imageX(i.toFloat()) else mapping.imageY(i.toFloat())
            setTap(luma, i, position, lumaSize)
            setTap(chroma, i, (position + 0.5f) / 2f - 0.5f, chromaSize)
        }
        return AxisTaps(luma, chroma)
    }

    /** Records at [i] the pair of samples around [position], clamped to the plane's edges. */
    private fun setTap(taps: Taps, i: Int, position: Float, size: Int) {
        val clamped = position.coerceIn(0f, (size - 1).toFloat())
        val first = min(floor(clamped).toInt(), size - 1)
        taps.first[i] = first
        taps.second[i] = min(first + 1, size - 1)
        taps.weight[i] = clamped - first
    }

    /** Writes the bilinearly sampled BT.601 limited-range colour of model pixel ([col], [row]) to [out]. */
    private fun sampleRgb(
        frame: I420Frame,
        chromaWidth: Int,
        colTaps: AxisTaps,
        col: Int,
        rowTaps: AxisTaps,
        row: Int,
        out: FloatArray,
    ) {
        val y = bilinear(frame.y, frame.width, colTaps.luma, col, rowTaps.luma, row)
        val u = bilinear(frame.u, chromaWidth, colTaps.chroma, col, rowTaps.chroma, row)
        val v = bilinear(frame.v, chromaWidth, colTaps.chroma, col, rowTaps.chroma, row)
        val luma = 1.164f * (y - 16f)
        out[0] = (luma + 1.596f * (v - 128f)).coerceIn(0f, 255f)
        out[1] = (luma - 0.813f * (v - 128f) - 0.391f * (u - 128f)).coerceIn(0f, 255f)
        out[2] = (luma + 2.018f * (u - 128f)).coerceIn(0f, 255f)
    }

    private fun bilinear(plane: ByteArray, stride: Int, colTaps: Taps, col: Int, rowTaps: Taps, row: Int): Float {
        val r0 = rowTaps.first[row] * stride
        val r1 = rowTaps.second[row] * stride
        val c0 = colTaps.first[col]
        val c1 = colTaps.second[col]
        val wx = colTaps.weight[col]
        val wy = rowTaps.weight[row]
        val top = (plane[r0 + c0].toInt() and 0xFF) * (1f - wx) + (plane[r0 + c1].toInt() and 0xFF) * wx
        val bottom = (plane[r1 + c0].toInt() and 0xFF) * (1f - wx) + (plane[r1 + c1].toInt() and 0xFF) * wx
        return top * (1f - wy) + bottom * wy
    }
}
