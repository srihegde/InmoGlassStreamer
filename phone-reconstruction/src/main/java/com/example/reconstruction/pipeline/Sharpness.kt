package com.example.reconstruction.pipeline

/** How sharp a picture is, for telling blurred frames apart; larger is sharper. */
object Sharpness {
    /**
     * The variance of the 4-neighbour Laplacian of the luma plane [y] ([width] x [height], row-major),
     * on every 2nd pixel in each direction: about a quarter of the work of every pixel, and quick
     * enough for every decoded frame.
     */
    fun of(y: ByteArray, width: Int, height: Int): Double {
        require(width > 0 && height > 0 && y.size >= width * height) {
            "Expected ${width * height} luma bytes, got ${y.size}"
        }
        var n = 0
        var sum = 0.0
        var sumOfSquares = 0.0
        for (row in 1 until height - 1 step 2) {
            val i0 = row * width
            for (col in 1 until width - 1 step 2) {
                val i = i0 + col
                val laplacian = 4 * luma(y, i) - luma(y, i - 1) - luma(y, i + 1) - luma(y, i - width) - luma(y, i + width)
                sum += laplacian
                sumOfSquares += laplacian.toDouble() * laplacian
                n++
            }
        }
        if (n == 0) return 0.0
        val mean = sum / n
        return (sumOfSquares / n - mean * mean).coerceAtLeast(0.0)
    }

    private fun luma(y: ByteArray, i: Int): Int = y[i].toInt() and 0xFF
}
