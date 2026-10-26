package com.example.reconstruction.depth

import com.example.reconstruction.settings.KeyValueStore
import com.example.reconstruction.settings.Processor
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class ProcessorChoiceStoreTest {
    private class MapStore : KeyValueStore {
        val map = mutableMapOf<String, String>()
        override fun getString(key: String): String? = map[key]
        override fun putString(key: String, value: String?) {
            if (value == null) map.remove(key) else map[key] = value
        }
    }

    private val backing = MapStore()
    private val store = ProcessorChoiceStore(backing)

    @Test
    fun nothingSavedMeansNoChoice() {
        assertNull(store.load("sha", 1))
    }

    @Test
    fun savedChoiceComesBackForTheSameModelAndVersion() {
        store.save("sha", 7, Processor.GPU)
        assertEquals(Processor.GPU, store.load("sha", 7))
        // A new ProcessorChoiceStore over the same backing store sees it too.
        assertEquals(Processor.GPU, ProcessorChoiceStore(backing).load("sha", 7))
    }

    @Test
    fun aDifferentModelOrAppVersionHasNoChoice() {
        store.save("sha", 7, Processor.GPU)
        assertNull(store.load("other-sha", 7))
        assertNull(store.load("sha", 8))
    }

    @Test
    fun savingReplacesTheEarlierChoice() {
        store.save("sha", 7, Processor.GPU)
        store.save("sha", 8, Processor.CPU)
        assertNull(store.load("sha", 7))
        assertEquals(Processor.CPU, store.load("sha", 8))
    }

    @Test
    fun clearForgetsTheChoice() {
        store.save("sha", 7, Processor.GPU)
        store.clear()
        assertNull(store.load("sha", 7))
        assertEquals(emptyMap<String, String>(), backing.map)
        // Clearing when nothing is saved is harmless.
        store.clear()
        assertNull(store.load("sha", 7))
    }

    @Test
    fun unusableStoredValuesAreIgnored() {
        for (stored in listOf("", "garbage", "sha|7", "sha|seven|GPU", "sha|7|TPU", "sha|7|AUTOMATIC")) {
            backing.map.clear()
            backing.map["depth_processor_choice"] = stored
            assertNull("stored \"$stored\"", store.load("sha", 7))
        }
    }
}
