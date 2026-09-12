package com.example.glass_transmitter

import java.nio.Buffer
import java.nio.ByteBuffer

/**
 * Packs the three YUV_420_888 planes CameraX produces into one NV21 buffer: every luma
 * sample, followed by interleaved V/U pairs. That is the layout org.webrtc.NV21Buffer
 * expects, and WebRTC converts it to I420 natively when a frame is encoded.
 *
 * Row and pixel strides are honoured, so the same code handles planar output (chroma
 * pixel stride 1) and semi-planar output (chroma pixel stride 2), with or without row
 * padding.
 */
object Nv21Converter {

    /** Size of the NV21 buffer needed for a [width] x [height] frame. */
    fun byteCount(width: Int, height: Int): Int = width * height + 2 * (width / 2) * (height / 2)

    fun fromYuv420(
        y: ByteBuffer,
        yRowStride: Int,
        u: ByteBuffer,
        v: ByteBuffer,
        uvRowStride: Int,
        uvPixelStride: Int,
        width: Int,
        height: Int,
        out: ByteArray,
    ) {
        val needed = byteCount(width, height)
        require(out.size >= needed) { "Output buffer holds ${out.size} bytes, need $needed" }

        // Duplicated so the caller's buffer position is left alone. The cast to Buffer
        // picks Buffer.position(int): ByteBuffer's covariant override is missing on
        // older Android versions and would throw NoSuchMethodError there.
        val luma = y.duplicate()
        var offset = 0
        for (row in 0 until height) {
            (luma as Buffer).position(row * yRowStride)
            luma.get(out, offset, width)
            offset += width
        }

        // Absolute reads: for semi-planar output u and v are two views of one
        // interleaved plane, so the same index applies to both.
        val chromaWidth = width / 2
        val chromaHeight = height / 2
        for (row in 0 until chromaHeight) {
            val rowStart = row * uvRowStride
            for (col in 0 until chromaWidth) {
                val index = rowStart + col * uvPixelStride
                out[offset++] = v.get(index)
                out[offset++] = u.get(index)
            }
        }
    }
}
