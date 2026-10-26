package com.example.reconstruction.export

import com.example.reconstruction.depth.DepthPreprocessor
import com.example.reconstruction.depth.ModelFraming
import com.example.reconstruction.depth.ModelIntrinsics
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.io.IOException
import java.nio.ByteBuffer
import java.nio.ByteOrder

/**
 * A developer extra for the evaluation tools: saves each keyframe's metric depth, before the
 * alignment scale, in `<baseName>-depth` inside [dir], as `<t_us>.f32` (448 x 448 little-endian
 * floats, metres), with [finish] adding `frames.json`, which says how each map relates to its frame.
 * Nothing is created until the first [dump] or [finish]. Safe to use from more than one thread.
 */
class DepthDumper(dir: File, baseName: String) {
    private val folder = File(dir, "$baseName-depth")
    private val frames = JSONArray()

    /** Saves [depth], the metric depth for the keyframe at [timestampUs], and notes the rest for [finish]. */
    @Synchronized
    fun dump(timestampUs: Long, depth: FloatArray, framing: ModelFraming, k: ModelIntrinsics, scaleApplied: Double) {
        val n = DepthPreprocessor.SIZE * DepthPreprocessor.SIZE
        require(depth.size == n) { "depth has ${depth.size} values, need $n" }
        makeFolder()
        val bytes = ByteBuffer.allocate(4 * n).order(ByteOrder.LITTLE_ENDIAN)
        bytes.asFloatBuffer().put(depth)
        File(folder, "$timestampUs.f32").writeBytes(bytes.array())
        frames.put(
            JSONObject()
                .put("t_us", timestampUs)
                .put("scale_applied", scaleApplied)
                .put(
                    "framing",
                    JSONObject()
                        .put("scale", framing.scale)
                        .put("tx", framing.tx)
                        .put("ty", framing.ty)
                        .put(
                            "valid",
                            JSONArray()
                                .put(framing.validLeft)
                                .put(framing.validTop)
                                .put(framing.validRight)
                                .put(framing.validBottom),
                        ),
                )
                .put("fx", k.fx)
                .put("fy", k.fy)
                .put("cx", k.cx)
                .put("cy", k.cy),
        )
    }

    /** Writes `frames.json`, listing every frame dumped so far. */
    @Synchronized
    fun finish() {
        makeFolder()
        File(folder, "frames.json").writeText(frames.toString(2))
    }

    private fun makeFolder() {
        if (!folder.isDirectory && !folder.mkdirs() && !folder.isDirectory) throw IOException("Can't create the folder ${folder.path}")
    }
}
