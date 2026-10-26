package com.example.reconstruction.align

import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import org.opencv.calib3d.Calib3d
import org.opencv.core.Core
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.Size
import org.opencv.imgproc.Imgproc

/**
 * Removes the lens distortion in [intrinsics] from frames, keeping the same focal lengths and principal
 * point: what comes out is a pinhole image with [intrinsics]' fx, fy, cx and cy. Luma is remapped at full
 * resolution and chroma with the intrinsics halved for its half-size planes. Without distortion it is
 * not [active] and passes frames through unchanged. Needs OpenCV loaded (OpenCVLoader.initLocal()) once
 * active.
 */
class Undistorter(private val intrinsics: StreamMessage.CameraIntrinsics) {

    val active: Boolean = intrinsics.distortion.let { d ->
        d != null && (d.k1 != 0f || d.k2 != 0f || d.p1 != 0f || d.p2 != 0f || d.k3 != 0f)
    }

    /** OpenCV's fixed-point remap tables for one plane size. */
    private class PlaneMap(val map1: Mat, val map2: Mat)

    private class Maps(val width: Int, val height: Int, val luma: PlaneMap, val chroma: PlaneMap)

    private var maps: Maps? = null // guarded by this

    /** [frame] undistorted, as a new frame; [frame] itself when not [active]. */
    @Synchronized
    fun apply(frame: I420Frame): I420Frame {
        if (!active) return frame
        val m = mapsFor(frame.width, frame.height)
        val chromaWidth = frame.width / 2
        val chromaHeight = frame.height / 2
        return I420Frame(
            frame.width, frame.height,
            remap(frame.y, frame.width, frame.height, m.luma),
            remap(frame.u, chromaWidth, chromaHeight, m.chroma),
            remap(frame.v, chromaWidth, chromaHeight, m.chroma),
        )
    }

    private fun mapsFor(width: Int, height: Int): Maps {
        maps?.let { if (it.width == width && it.height == height) return it }
        val k = intrinsics
        val luma = planeMap(width, height, k.fx.toDouble(), k.fy.toDouble(), k.cx.toDouble(), k.cy.toDouble())
        // A chroma sample sits at the centre of a 2 x 2 block of luma pixels.
        val chroma = planeMap(width / 2, height / 2, k.fx / 2.0, k.fy / 2.0, (k.cx + 0.5) / 2 - 0.5, (k.cy + 0.5) / 2 - 0.5)
        return Maps(width, height, luma, chroma).also { maps = it }
    }

    private fun planeMap(width: Int, height: Int, fx: Double, fy: Double, cx: Double, cy: Double): PlaneMap {
        val d = requireNotNull(intrinsics.distortion)
        val camera = Mat(3, 3, CvType.CV_64FC1).apply { put(0, 0, fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0) }
        val coefficients = Mat(1, 5, CvType.CV_64FC1).apply {
            put(0, 0, d.k1.toDouble(), d.k2.toDouble(), d.p1.toDouble(), d.p2.toDouble(), d.k3.toDouble())
        }
        val noRotation = Mat()
        val map = PlaneMap(Mat(), Mat())
        Calib3d.initUndistortRectifyMap(
            camera, coefficients, noRotation, camera, Size(width.toDouble(), height.toDouble()), CvType.CV_16SC2,
            map.map1, map.map2,
        )
        listOf(camera, coefficients, noRotation).forEach(Mat::release)
        return map
    }

    private fun remap(plane: ByteArray, width: Int, height: Int, map: PlaneMap): ByteArray {
        val src = Mat(height, width, CvType.CV_8UC1).apply { put(0, 0, plane) }
        val dst = Mat()
        try {
            Imgproc.remap(src, dst, map.map1, map.map2, Imgproc.INTER_LINEAR, Core.BORDER_REPLICATE)
            return ByteArray(width * height).also { dst.get(0, 0, it) }
        } finally {
            src.release()
            dst.release()
        }
    }
}
