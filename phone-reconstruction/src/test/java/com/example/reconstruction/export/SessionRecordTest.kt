package com.example.reconstruction.export

import com.example.reconstruction.depth.Framing
import com.example.reconstruction.geometry.Quat
import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.pipeline.StageTimings
import com.example.reconstruction.settings.Processor
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.settings.RoomPreset
import com.example.streamcore.Distortion
import com.example.streamcore.StreamMessage
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SessionRecordTest {
    private fun record(
        distortion: Distortion? = null,
        perKeyframeScale: Double? = 1.4,
    ) = SessionRecord(
        appVersion = "1.0",
        source = "TUM long_office_household",
        startedAt = "2026-10-23T14:32:05",
        durationS = 118.5,
        settings = ReconSettings(roomSize = RoomPreset.OFFICE, processor = Processor.AUTOMATIC),
        processor = Processor.GPU,
        framing = Framing.PAD,
        intrinsics = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, distortion),
        imageWidth = 640,
        imageHeight = 480,
        worldUp = Vec3(0.0, 0.0, 1.0),
        keyframes = listOf(
            KeyframeRecord(
                timestampUs = 33_333,
                position = Vec3(1.0, 2.0, 3.0),
                rotation = Quat(1.0, 0.0, 0.0, 0.0),
                scaleApplied = 1.1,
                perKeyframeScale = perKeyframeScale,
                timings = StageTimings(depthMs = 120, alignMs = 8, fuseMs = 30, extractMs = 4),
            ),
        ),
        skippedCandidates = 3,
        points = 1234,
    )

    private fun json(r: SessionRecord = record()) = JSONObject(r.toJson())

    @Test
    fun jsonHasAllKeys() {
        val j = json(record(Distortion(-0.2f, 0.05f, 0.001f, 0.002f, 0.01f)))
        assertEquals("1.0", j.getString("app_version"))
        assertEquals("TUM long_office_household", j.getString("source"))
        assertEquals("2026-10-23T14:32:05", j.getString("started_at"))
        assertEquals(118.5, j.getDouble("duration_s"), 0.0)

        val settings = j.getJSONObject("settings")
        assertEquals("office", settings.getString("room_size"))
        assertEquals(0.02, settings.getDouble("voxel_size_m"), 1e-9)
        assertEquals(5.0, settings.getDouble("max_depth_m"), 1e-9)
        assertEquals("automatic", settings.getString("processor_requested"))
        assertEquals("gpu", j.getString("processor"))
        assertEquals("pad", j.getString("framing"))

        val k = j.getJSONObject("intrinsics")
        assertEquals(640, k.getInt("width"))
        assertEquals(480, k.getInt("height"))
        assertEquals(535.4, k.getDouble("fx"), 1e-4)
        assertEquals(539.2, k.getDouble("fy"), 1e-4)
        assertEquals(320.1, k.getDouble("cx"), 1e-4)
        assertEquals(247.6, k.getDouble("cy"), 1e-4)
        val d = k.getJSONObject("distortion")
        assertEquals(-0.2, d.getDouble("k1"), 1e-6)
        assertEquals(0.05, d.getDouble("k2"), 1e-6)
        assertEquals(0.001, d.getDouble("p1"), 1e-6)
        assertEquals(0.002, d.getDouble("p2"), 1e-6)
        assertEquals(0.01, d.getDouble("k3"), 1e-6)

        val up = j.getJSONArray("world_up")
        assertEquals(listOf(0.0, 0.0, 1.0), List(3) { up.getDouble(it) })

        val kf = j.getJSONArray("keyframes").getJSONObject(0)
        assertEquals(33_333L, kf.getLong("t_us"))
        val position = kf.getJSONArray("position")
        assertEquals(listOf(1.0, 2.0, 3.0), List(3) { position.getDouble(it) })
        val q = kf.getJSONArray("quaternion_wxyz")
        assertEquals(listOf(1.0, 0.0, 0.0, 0.0), List(4) { q.getDouble(it) })
        assertEquals(1.1, kf.getDouble("scale_applied"), 0.0)
        assertEquals(1.4, kf.getDouble("per_keyframe_scale"), 0.0)
        val t = kf.getJSONObject("timings_ms")
        assertEquals(listOf(120L, 8L, 30L, 4L), listOf("depth", "align", "fuse", "extract").map(t::getLong))

        assertEquals(3, j.getInt("skipped_candidates"))
        assertEquals(1234, j.getInt("points"))
    }

    @Test
    fun nullPerKeyframeScaleIsJsonNull() {
        val kf = json(record(perKeyframeScale = null)).getJSONArray("keyframes").getJSONObject(0)
        assertTrue(kf.has("per_keyframe_scale"))
        assertTrue(kf.isNull("per_keyframe_scale"))
    }

    @Test
    fun distortionNullIsJsonNull() {
        val k = json(record(distortion = null)).getJSONObject("intrinsics")
        assertTrue(k.has("distortion"))
        assertTrue(k.isNull("distortion"))
    }
}
