package com.example.reconstruction.align

import androidx.test.ext.junit.runners.AndroidJUnit4
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.opencv.android.OpenCVLoader
import kotlin.math.hypot
import kotlin.random.Random

/** Runs ORB and the brute-force matcher in the real OpenCV library. */
@RunWith(AndroidJUnit4::class)
class OrbFeatureMatcherTest {

    @Before
    fun loadOpenCv() = assertTrue("OpenCV didn't load", OpenCVLoader.initLocal())

    /** Overlapping grey discs of random size and shade on a mid-grey background. */
    private fun blobTexture(width: Int, height: Int, seed: Int): ByteArray {
        val random = Random(seed)
        val pixels = ByteArray(width * height) { 128.toByte() }
        repeat(1500) {
            val cx = random.nextInt(width)
            val cy = random.nextInt(height)
            val r = random.nextInt(3, 16)
            val shade = random.nextInt(256).toByte()
            for (y in maxOf(0, cy - r)..minOf(height - 1, cy + r)) {
                for (x in maxOf(0, cx - r)..minOf(width - 1, cx + r)) {
                    if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r) pixels[y * width + x] = shade
                }
            }
        }
        return pixels
    }

    /** The [W] x [H] window of [texture] (which is [textureWidth] wide) whose top-left corner is at ([x0], [y0]). */
    private fun window(texture: ByteArray, textureWidth: Int, x0: Int, y0: Int): GrayImage {
        val out = ByteArray(W * H)
        for (y in 0 until H) System.arraycopy(texture, (y + y0) * textureWidth + x0, out, y * W, W)
        return GrayImage(out, W, H)
    }

    @Test
    fun matchesShiftedTexture() {
        val textureWidth = W + DX
        val texture = blobTexture(textureWidth, H + DY, seed = 7)
        // What A shows at (u, v), B shows at (u + 12, v + 7).
        val a = window(texture, textureWidth, DX, DY)
        val b = window(texture, textureWidth, 0, 0)

        val matches = OrbFeatureMatcher().match(a, b)
        assertTrue("only ${matches.size} matches", matches.size >= 100)
        val onShift = matches.count { hypot(it.uB - it.uA - DX, it.vB - it.vA - DY) <= 1f }
        assertTrue("$onShift of ${matches.size} matches are within 1 px of the shift", onShift >= 0.9 * matches.size)
    }

    private companion object {
        const val W = 640
        const val H = 480
        const val DX = 12
        const val DY = 7
    }
}
