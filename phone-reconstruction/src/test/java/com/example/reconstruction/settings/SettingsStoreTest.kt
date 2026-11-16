package com.example.reconstruction.settings

import org.junit.Assert.assertEquals
import org.junit.Test

class SettingsStoreTest {
    private class MapStore : KeyValueStore {
        val map = mutableMapOf<String, String>()
        override fun getString(key: String): String? = map[key]
        override fun putString(key: String, value: String?) {
            if (value == null) map.remove(key) else map[key] = value
        }
    }

    @Test
    fun pointsToGlassesPersists() {
        val kv = MapStore()
        val store = SettingsStore(kv)
        assertEquals(100_000, store.load().pointsToGlasses)
        assertEquals(listOf(50_000, 100_000, 200_000), ReconSettings.POINTS_TO_GLASSES_CHOICES)
        for (points in ReconSettings.POINTS_TO_GLASSES_CHOICES) {
            store.save(ReconSettings(pointsToGlasses = points, logging = true))
            val loaded = SettingsStore(kv).load()
            assertEquals(points, loaded.pointsToGlasses)
            assertEquals(true, loaded.logging)
        }
        for (bad in listOf("bogus", "", "0", "-100000", "150000", "100000.0")) {
            kv.map["points_to_glasses"] = bad
            assertEquals("'$bad'", 100_000, store.load().pointsToGlasses)
        }
    }
}
