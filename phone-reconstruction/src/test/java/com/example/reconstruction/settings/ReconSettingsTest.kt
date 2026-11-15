package com.example.reconstruction.settings

import com.example.reconstruction.input.InputKind
import com.example.reconstruction.tracking.TrackingMode
import com.example.streamcore.StreamSettings
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class ReconSettingsTest {
    private class MapStore : KeyValueStore {
        val map = mutableMapOf<String, String>()
        override fun getString(key: String): String? = map[key]
        override fun putString(key: String, value: String?) {
            if (value == null) map.remove(key) else map[key] = value
        }
    }

    @Test
    fun presetValues() {
        assertEquals(0.02f, RoomPreset.OFFICE.voxelSizeM, 0f)
        assertEquals(5f, RoomPreset.OFFICE.maxDepthM, 0f)
        assertEquals(0.02f, RoomPreset.CLASSROOM.voxelSizeM, 0f)
        assertEquals(8f, RoomPreset.CLASSROOM.maxDepthM, 0f)
        assertEquals(0.04f, RoomPreset.AUDITORIUM.voxelSizeM, 0f)
        assertEquals(12f, RoomPreset.AUDITORIUM.maxDepthM, 0f)
    }

    @Test
    fun constants() {
        assertEquals(0.3f, ReconSettings.MIN_DEPTH_M, 0f)
        assertEquals(1_073_741_824L, ReconSettings.MEMORY_BUDGET_BYTES)
    }

    @Test
    fun defaults() {
        val s = ReconSettings()
        assertEquals(RoomPreset.CLASSROOM, s.roomSize)
        assertNull(s.voxelOverrideM)
        assertNull(s.depthRangeOverrideM)
        assertEquals(Processor.AUTOMATIC, s.processor)
        assertEquals(true, s.saveEachModel)
        assertEquals(0.02f, s.voxelSizeM, 0f)
        assertEquals(8f, s.maxDepthM, 0f)
    }

    @Test
    fun presetDrivesValuesWithoutOverrides() {
        val s = ReconSettings(roomSize = RoomPreset.AUDITORIUM)
        assertEquals(0.04f, s.voxelSizeM, 0f)
        assertEquals(12f, s.maxDepthM, 0f)
    }

    @Test
    fun overrideWins() {
        val s = ReconSettings(roomSize = RoomPreset.OFFICE, voxelOverrideM = 0.03f, depthRangeOverrideM = 6.5f)
        assertEquals(0.03f, s.voxelSizeM, 0f)
        assertEquals(6.5f, s.maxDepthM, 0f)
        val onlyVoxel = ReconSettings(roomSize = RoomPreset.OFFICE, voxelOverrideM = 0.03f)
        assertEquals(0.03f, onlyVoxel.voxelSizeM, 0f)
        assertEquals(5f, onlyVoxel.maxDepthM, 0f)
    }

    @Test
    fun withRoomSizeClearsOverrides() {
        val s = ReconSettings(
            roomSize = RoomPreset.OFFICE,
            voxelOverrideM = 0.03f,
            depthRangeOverrideM = 6.5f,
            processor = Processor.CPU,
            saveEachModel = false,
        ).withRoomSize(RoomPreset.AUDITORIUM)
        assertEquals(RoomPreset.AUDITORIUM, s.roomSize)
        assertNull(s.voxelOverrideM)
        assertNull(s.depthRangeOverrideM)
        assertEquals(0.04f, s.voxelSizeM, 0f)
        assertEquals(12f, s.maxDepthM, 0f)
        assertEquals(Processor.CPU, s.processor) // the rest is kept
        assertEquals(false, s.saveEachModel)
    }

    @Test
    fun withVoxelSizeOverridesUnlessItIsThePresetsOwn() {
        val office = ReconSettings(roomSize = RoomPreset.AUDITORIUM)
        assertEquals(0.03f, office.withVoxelSize(0.03f).voxelSizeM, 0f)
        assertEquals(0.03f, office.withVoxelSize(0.03f).voxelOverrideM)
        // Picking the preset's own value goes back to "set by room size".
        assertNull(office.withVoxelSize(0.03f).withVoxelSize(0.04f).voxelOverrideM)
        assertNull(ReconSettings().withVoxelSize(0.02f).voxelOverrideM)
        // The depth range is left alone.
        assertEquals(6f, office.copy(depthRangeOverrideM = 6f).withVoxelSize(0.03f).maxDepthM, 0f)
    }

    @Test
    fun withMaxDepthOverridesUnlessItIsThePresetsOwn() {
        val s = ReconSettings(roomSize = RoomPreset.OFFICE)
        assertEquals(10f, s.withMaxDepth(10f).maxDepthM, 0f)
        assertEquals(10f, s.withMaxDepth(10f).depthRangeOverrideM)
        assertNull(s.withMaxDepth(10f).withMaxDepth(5f).depthRangeOverrideM)
        assertEquals(0.03f, s.copy(voxelOverrideM = 0.03f).withMaxDepth(10f).voxelSizeM, 0f)
    }

    @Test
    fun emptyStoreLoadsDefaults() {
        assertEquals(ReconSettings(), SettingsStore(MapStore()).load())
    }

    @Test
    fun storeRoundTrip() {
        val kv = MapStore()
        val settings = ReconSettings(
            roomSize = RoomPreset.AUDITORIUM,
            voxelOverrideM = 0.035f,
            depthRangeOverrideM = 9.5f,
            processor = Processor.ACCELERATOR,
            saveEachModel = false,
        )
        SettingsStore(kv).save(settings)
        assertEquals(settings, SettingsStore(kv).load())
    }

    @Test
    fun storeRoundTripEveryEnumValue() {
        val kv = MapStore()
        val store = SettingsStore(kv)
        for (room in RoomPreset.values()) {
            for (processor in Processor.values()) {
                val s = ReconSettings(roomSize = room, processor = processor)
                store.save(s)
                assertEquals(s, store.load())
            }
        }
    }

    @Test
    fun clearedOverridesStayCleared() {
        val kv = MapStore()
        val store = SettingsStore(kv)
        store.save(ReconSettings(voxelOverrideM = 0.03f, depthRangeOverrideM = 6f))
        store.save(ReconSettings())
        assertEquals(ReconSettings(), store.load())
    }

    @Test
    fun unknownStoredValuesFallBackToDefaults() {
        val kv = MapStore()
        val store = SettingsStore(kv)
        store.save(ReconSettings(roomSize = RoomPreset.OFFICE, processor = Processor.GPU, saveEachModel = false))
        // Corrupt every entry; a good one stays good.
        for (key in kv.map.keys.toList()) kv.map[key] = "bogus"
        assertEquals(ReconSettings(), store.load())

        store.save(ReconSettings(roomSize = RoomPreset.OFFICE, processor = Processor.GPU, saveEachModel = false))
        val roomKey = kv.map.entries.first { it.value == RoomPreset.OFFICE.name }.key
        for (key in kv.map.keys.toList()) if (key != roomKey) kv.map[key] = "bogus"
        assertEquals(ReconSettings(roomSize = RoomPreset.OFFICE), store.load())
    }

    @Test
    fun unusableOverridesAreIgnored() {
        for (bad in listOf("abc", "", "NaN", "Infinity", "-1.0", "0")) {
            val kv = MapStore()
            val store = SettingsStore(kv)
            store.save(ReconSettings(voxelOverrideM = 0.03f, depthRangeOverrideM = 6f))
            for (key in kv.map.keys.toList()) {
                if (kv.map[key] == "0.03" || kv.map[key] == "6.0") kv.map[key] = bad
            }
            assertEquals("stored override '$bad'", ReconSettings(), store.load())
        }
    }

    @Test
    fun streamDefaultsAreTheGlobalConstraintsTable() {
        val s = ReconSettings()
        assertEquals(
            StreamSettings(width = 640, height = 480, fps = 30, bitrateBps = 1_000_000, keyframeIntervalMs = 1000, imuRateHz = 400),
            s.stream,
        )
        assertEquals(StreamSettings(), s.stream)
        assertEquals(false, s.logging)
    }

    @Test
    fun streamRoundTripEveryChoice() {
        val store = SettingsStore(MapStore())
        for ((width, height) in SettingsText.RESOLUTION_CHOICES) {
            for (fps in SettingsText.FPS_CHOICES) {
                for (bitrate in SettingsText.BITRATE_CHOICES_BPS) {
                    for (keyframe in SettingsText.KEYFRAME_CHOICES_MS) {
                        val s = ReconSettings(stream = StreamSettings(width, height, fps, bitrate, keyframe), logging = fps == 24)
                        store.save(s)
                        assertEquals(s, store.load())
                    }
                }
            }
        }
    }

    @Test
    fun loggingRoundTripsAndStartsOff() {
        val kv = MapStore()
        val store = SettingsStore(kv)
        assertEquals(false, store.load().logging)
        store.save(ReconSettings(logging = true))
        assertEquals(true, SettingsStore(kv).load().logging)
        store.save(ReconSettings(logging = false))
        assertEquals(false, SettingsStore(kv).load().logging)
    }

    @Test
    fun theImuRateIsNotStored() {
        val kv = MapStore()
        val store = SettingsStore(kv)
        store.save(ReconSettings(stream = StreamSettings(imuRateHz = 200)))
        assertEquals(400, store.load().stream.imuRateHz)
    }

    @Test
    fun streamValuesThatAreNotChoicesFallBackOneByOne() {
        val saved = StreamSettings(width = 1280, height = 720, fps = 15, bitrateBps = 3_000_000, keyframeIntervalMs = 2000)
        val defaults = StreamSettings()

        /** Loads the saved settings with [key] replaced by [bad]. */
        fun loadWith(key: String, bad: String): ReconSettings {
            val kv = MapStore()
            val store = SettingsStore(kv)
            store.save(ReconSettings(stream = saved, logging = true))
            assertEquals(saved, store.load().stream)
            kv.map[key] = bad
            return store.load()
        }

        for (bad in listOf("bogus", "", "1281x720", "100x100", "1280x", "640x480x1", "-1x-1", "0x0", "1280 720")) {
            val loaded = loadWith("stream_resolution", bad)
            assertEquals("resolution '$bad'", saved.copy(width = defaults.width, height = defaults.height), loaded.stream)
            assertEquals(true, loaded.logging)
        }
        for (bad in listOf("bogus", "", "0", "-15", "60", "15.0")) {
            assertEquals("fps '$bad'", saved.copy(fps = defaults.fps), loadWith("stream_fps", bad).stream)
        }
        for (bad in listOf("bogus", "", "0", "-1", "5000000", "1500000.0")) {
            assertEquals("bitrate '$bad'", saved.copy(bitrateBps = defaults.bitrateBps), loadWith("stream_bitrate_bps", bad).stream)
        }
        for (bad in listOf("bogus", "", "0", "-1000", "3000", "1000.5")) {
            assertEquals(
                "keyframe interval '$bad'",
                saved.copy(keyframeIntervalMs = defaults.keyframeIntervalMs),
                loadWith("stream_keyframe_interval_ms", bad).stream,
            )
        }
        assertEquals(false, loadWith("logging", "bogus").logging)
        assertEquals(saved, loadWith("logging", "bogus").stream)
    }

    @Test
    fun inputStartsOnTheMacRecordingAndRoundTrips() {
        val kv = MapStore()
        val store = SettingsStore(kv)
        assertEquals(InputKind.MAC, store.load().input)
        for (kind in InputKind.values()) {
            store.save(ReconSettings(input = kind))
            assertEquals(kind, SettingsStore(kv).load().input)
        }
        kv.map["input"] = "bogus"
        assertEquals(InputKind.MAC, store.load().input)
    }

    @Test
    fun trackingStartsOnCameraOnlyAndRoundTrips() {
        val kv = MapStore()
        val store = SettingsStore(kv)
        assertEquals(TrackingMode.CAMERA, store.load().trackingMode)
        for (mode in TrackingMode.values()) {
            store.save(ReconSettings(trackingMode = mode))
            assertEquals(mode, SettingsStore(kv).load().trackingMode)
        }
        kv.map["tracking_mode"] = "bogus"
        assertEquals(TrackingMode.CAMERA, store.load().trackingMode)
    }
}
