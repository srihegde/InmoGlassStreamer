package com.example.reconstruction.export

import com.example.reconstruction.depth.Framing
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.pipeline.StageTimings
import com.example.reconstruction.settings.Processor
import com.example.reconstruction.settings.ReconSettings
import com.example.streamcore.StreamMessage
import org.json.JSONArray
import org.json.JSONObject

/** One fused keyframe: when and where the camera was, the depth scale it got, and how long each stage took. */
data class KeyframeRecord(
    val timestampUs: Long,
    val position: Vec3,
    val rotation: Quat,
    val scaleApplied: Double,
    val perKeyframeScale: Double?,
    val timings: StageTimings,
)

/**
 * What the JSON file next to a saved model says about the capture: what made it, what it was fed and
 * every keyframe. [startedAt] is ISO-8601 local time, [intrinsics] are those of the stream, for an
 * image of [imageWidth] x [imageHeight], and [points] is the model's point count.
 */
data class SessionRecord(
    val appVersion: String,
    val source: String,
    val startedAt: String,
    val durationS: Double,
    val settings: ReconSettings,
    val processor: Processor,
    val framing: Framing,
    val intrinsics: StreamMessage.CameraIntrinsics,
    val imageWidth: Int,
    val imageHeight: Int,
    val worldUp: Vec3,
    val keyframes: List<KeyframeRecord>,
    val skippedCandidates: Int,
    val points: Int,
) {
    fun toJson(): String = JSONObject()
        .put("app_version", appVersion)
        .put("source", source)
        .put("started_at", startedAt)
        .put("duration_s", durationS)
        .put(
            "settings",
            JSONObject()
                .put("room_size", settings.roomSize.name.lowercase())
                .put("voxel_size_m", settings.voxelSizeM)
                .put("max_depth_m", settings.maxDepthM)
                .put("processor_requested", settings.processor.name.lowercase()),
        )
        .put("processor", processor.name.lowercase())
        .put("framing", framing.name.lowercase())
        .put("intrinsics", intrinsicsJson())
        .put("world_up", vec(worldUp))
        .put("keyframes", JSONArray().apply { keyframes.forEach { put(keyframeJson(it)) } })
        .put("skipped_candidates", skippedCandidates)
        .put("points", points)
        .toString(2)

    private fun intrinsicsJson(): JSONObject {
        val d = intrinsics.distortion
        return JSONObject()
            .put("width", imageWidth)
            .put("height", imageHeight)
            .put("fx", intrinsics.fx)
            .put("fy", intrinsics.fy)
            .put("cx", intrinsics.cx)
            .put("cy", intrinsics.cy)
            .put(
                "distortion",
                if (d == null) JSONObject.NULL
                else JSONObject().put("k1", d.k1).put("k2", d.k2).put("p1", d.p1).put("p2", d.p2).put("k3", d.k3),
            )
    }

    private fun keyframeJson(k: KeyframeRecord): JSONObject = JSONObject()
        .put("t_us", k.timestampUs)
        .put("position", vec(k.position))
        .put("quaternion_wxyz", JSONArray().put(k.rotation.w).put(k.rotation.x).put(k.rotation.y).put(k.rotation.z))
        .put("scale_applied", k.scaleApplied)
        .put("per_keyframe_scale", k.perKeyframeScale ?: JSONObject.NULL)
        .put(
            "timings_ms",
            JSONObject()
                .put("depth", k.timings.depthMs)
                .put("align", k.timings.alignMs)
                .put("fuse", k.timings.fuseMs)
                .put("extract", k.timings.extractMs),
        )

    private fun vec(v: Vec3) = JSONArray().put(v.x).put(v.y).put(v.z)
}
