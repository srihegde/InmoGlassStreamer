package com.example.reconstruction.align

import org.opencv.core.Core
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.MatOfDMatch
import org.opencv.core.MatOfKeyPoint
import org.opencv.features2d.BFMatcher
import org.opencv.features2d.ORB

/** An 8-bit greyscale image, row-major with no padding: [width] x [height] bytes of [data]. */
class GrayImage(val data: ByteArray, val width: Int, val height: Int)

/** The same scene point seen at pixel ([uA], [vA]) in image A and at ([uB], [vB]) in image B. */
class Match(val uA: Float, val vA: Float, val uB: Float, val vB: Float)

/** Finds points that two images have in common. */
interface FeatureMatching {
    fun match(a: GrayImage, b: GrayImage): List<Match>
}

/**
 * Up to [maxFeatures] ORB features per image, matched by Hamming distance; a match is kept only if its
 * best candidate beats the second best by Lowe's [ratio]. Needs OpenCV loaded (OpenCVLoader.initLocal()).
 * One thread at a time.
 *
 * The pyramid has only [PYRAMID_LEVELS] levels: keyframes paired for scale alignment differ in scale by
 * little, and a keypoint found on a coarser level is only placed to within about half that level's
 * pixel. With ORB's default eight levels, a quarter of the matches on a shifted test texture were more
 * than 1 px off; with two, about 5% are.
 */
class OrbFeatureMatcher(val maxFeatures: Int = 1500, val ratio: Float = 0.8f) : FeatureMatching {

    override fun match(a: GrayImage, b: GrayImage): List<Match> {
        val orb = ORB.create(maxFeatures, PYRAMID_SCALE, PYRAMID_LEVELS)
        val imageA = a.toMat()
        val imageB = b.toMat()
        val keypointsA = MatOfKeyPoint()
        val keypointsB = MatOfKeyPoint()
        val descriptorsA = Mat()
        val descriptorsB = Mat()
        val noMask = Mat()
        val pairs = ArrayList<MatOfDMatch>()
        try {
            orb.detectAndCompute(imageA, noMask, keypointsA, descriptorsA)
            orb.detectAndCompute(imageB, noMask, keypointsB, descriptorsB)
            if (descriptorsA.empty() || descriptorsB.empty()) return emptyList()
            BFMatcher.create(Core.NORM_HAMMING).knnMatch(descriptorsA, descriptorsB, pairs, 2)

            val pointsA = keypointsA.toArray()
            val pointsB = keypointsB.toArray()
            val matches = ArrayList<Match>(pairs.size)
            for (pair in pairs) {
                val candidates = pair.toArray()
                if (candidates.size < 2 || candidates[0].distance >= ratio * candidates[1].distance) continue
                val p = pointsA[candidates[0].queryIdx].pt
                val q = pointsB[candidates[0].trainIdx].pt
                matches += Match(p.x.toFloat(), p.y.toFloat(), q.x.toFloat(), q.y.toFloat())
            }
            return matches
        } finally {
            pairs.forEach(Mat::release)
            listOf(imageA, imageB, keypointsA, keypointsB, descriptorsA, descriptorsB, noMask).forEach(Mat::release)
        }
    }

    private fun GrayImage.toMat(): Mat = Mat(height, width, CvType.CV_8UC1).also { it.put(0, 0, data) }

    private companion object {
        const val PYRAMID_SCALE = 1.2f
        const val PYRAMID_LEVELS = 2
    }
}
