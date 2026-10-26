package com.example.reconstruction.pipeline

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SharpnessTest {
    private val w = 64
    private val h = 48

    /** Black and white squares of [square] pixels. */
    private fun checkerboard(square: Int) =
        ByteArray(w * h) { i -> if ((i % w / square + i / w / square) % 2 == 0) 0 else 255.toByte() }

    /** A 3 x 3 box blur, clamped at the edges. */
    private fun blurred(image: ByteArray) = ByteArray(w * h) { i ->
        val x = i % w
        val y = i / w
        var sum = 0
        for (dy in -1..1) for (dx in -1..1) {
            sum += image[(y + dy).coerceIn(0, h - 1) * w + (x + dx).coerceIn(0, w - 1)].toInt() and 0xFF
        }
        (sum / 9).toByte()
    }

    @Test
    fun flatImageIsZero() {
        assertEquals(0.0, Sharpness.of(ByteArray(w * h) { 128.toByte() }, w, h), 0.0)
    }

    @Test
    fun checkerboardIsHigherThanBlurredCheckerboard() {
        val board = checkerboard(4)
        val sharp = Sharpness.of(board, w, h)
        val soft = Sharpness.of(blurred(blurred(board)), w, h)
        assertTrue("sharp $sharp, blurred $soft", soft > 0.0)
        assertTrue("sharp $sharp, blurred $soft", sharp > 2 * soft)
    }
}
