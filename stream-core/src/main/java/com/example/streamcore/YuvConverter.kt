package com.example.streamcore

import java.nio.Buffer
import java.nio.ByteBuffer

/** A video frame in I420 layout: a full-size Y plane, then quarter-size U and V planes. */
class I420Frame(val width: Int, val height: Int, val y: ByteArray, val u: ByteArray, val v: ByteArray)

/** Turns pictures into the raw YUV frames the encoder accepts in buffer mode. */
object YuvConverter {

    /**
     * Converts [argb] pixels, as returned by `Bitmap.getPixels`, to I420 using BT.601 limited-range
     * coefficients. Luma is kept per pixel; chroma is taken from the average colour of each 2x2
     * block. [width] and [height] must be even.
     */
    fun argbToI420(argb: IntArray, width: Int, height: Int): I420Frame {
        require(width > 0 && height > 0 && width % 2 == 0 && height % 2 == 0) {
            "Frame size must be positive and even, was ${width}x$height"
        }
        require(argb.size == width * height) { "Expected ${width * height} pixels, got ${argb.size}" }

        val y = ByteArray(width * height)
        for (i in argb.indices) {
            val pixel = argb[i]
            y[i] = (((66 * red(pixel) + 129 * green(pixel) + 25 * blue(pixel) + 128) shr 8) + 16).toByte()
        }

        val chromaWidth = width / 2
        val chromaHeight = height / 2
        val u = ByteArray(chromaWidth * chromaHeight)
        val v = ByteArray(chromaWidth * chromaHeight)
        for (row in 0 until chromaHeight) {
            for (col in 0 until chromaWidth) {
                val topLeft = 2 * row * width + 2 * col
                val a = argb[topLeft]
                val b = argb[topLeft + 1]
                val c = argb[topLeft + width]
                val d = argb[topLeft + width + 1]
                val r = (red(a) + red(b) + red(c) + red(d) + 2) shr 2
                val g = (green(a) + green(b) + green(c) + green(d) + 2) shr 2
                val bl = (blue(a) + blue(b) + blue(c) + blue(d) + 2) shr 2
                val index = row * chromaWidth + col
                u[index] = (((-38 * r - 74 * g + 112 * bl + 128) shr 8) + 128).toByte()
                v[index] = (((112 * r - 94 * g - 18 * bl + 128) shr 8) + 128).toByte()
            }
        }
        return I420Frame(width, height, y, u, v)
    }

    /**
     * Writes a [width]x[height] plane into [destination] at absolute positions, which handles both
     * row padding ([rowStride] wider than [width]) and interleaved semi-planar chroma
     * ([pixelStride] of 2, where U and V are two views of one buffer).
     */
    fun writePlane(
        source: ByteArray,
        width: Int,
        height: Int,
        destination: ByteBuffer,
        rowStride: Int,
        pixelStride: Int,
        offset: Int = 0,
    ) {
        if (pixelStride == 1) {
            // Whole rows at a time: byte-by-byte puts are too slow for 1280x720 on the glasses.
            val rows = destination.duplicate()
            for (row in 0 until height) {
                (rows as Buffer).position(offset + row * rowStride)
                rows.put(source, row * width, width)
            }
            return
        }
        for (row in 0 until height) {
            val sourceRow = row * width
            val destinationRow = offset + row * rowStride
            for (col in 0 until width) {
                destination.put(destinationRow + col * pixelStride, source[sourceRow + col])
            }
        }
    }

    /**
     * Copies a [width]x[height] plane out of a camera image's [source] buffer, which may pad each row
     * ([rowStride] wider than [width]) or interleave chroma ([pixelStride] of 2). The source buffer's
     * position is left unchanged.
     */
    fun readPlane(source: ByteBuffer, width: Int, height: Int, rowStride: Int, pixelStride: Int): ByteArray {
        val plane = ByteArray(width * height)
        if (plane.isEmpty()) return plane
        if (pixelStride == 1) {
            // Whole rows at a time. The cast picks Buffer.position(int), which older Android also has.
            val rows = source.duplicate()
            for (row in 0 until height) {
                (rows as Buffer).position(row * rowStride)
                rows.get(plane, row * width, width)
            }
        } else {
            // Each row's span copied out in one go, then picked apart: per-byte gets from the
            // camera's buffer are too slow for 1280x720 on the glasses. The last row may end at its
            // last pixel, so only the span is read, not the whole stride.
            val rows = source.duplicate()
            val span = (width - 1) * pixelStride + 1
            val scratch = ByteArray(span)
            for (row in 0 until height) {
                (rows as Buffer).position(row * rowStride)
                rows.get(scratch, 0, span)
                val planeRow = row * width
                for (col in 0 until width) {
                    plane[planeRow + col] = scratch[col * pixelStride]
                }
            }
        }
        return plane
    }

    /**
     * Writes [frame] into a contiguous byte buffer in one of the two classic encoder layouts:
     * planar I420 (Y, then U, then V) or semi-planar NV12 (Y, then interleaved U and V).
     */
    fun writeContiguous(frame: I420Frame, destination: ByteBuffer, semiPlanar: Boolean) {
        val lumaBytes = frame.width * frame.height
        val chromaWidth = frame.width / 2
        val chromaHeight = frame.height / 2
        writePlane(frame.y, frame.width, frame.height, destination, frame.width, 1, offset = 0)
        if (semiPlanar) {
            writePlane(frame.u, chromaWidth, chromaHeight, destination, frame.width, 2, offset = lumaBytes)
            writePlane(frame.v, chromaWidth, chromaHeight, destination, frame.width, 2, offset = lumaBytes + 1)
        } else {
            writePlane(frame.u, chromaWidth, chromaHeight, destination, chromaWidth, 1, offset = lumaBytes)
            writePlane(frame.v, chromaWidth, chromaHeight, destination, chromaWidth, 1, offset = lumaBytes + lumaBytes / 4)
        }
    }

    private fun red(argb: Int) = (argb shr 16) and 0xFF

    private fun green(argb: Int) = (argb shr 8) and 0xFF

    private fun blue(argb: Int) = argb and 0xFF
}
