package com.example.reconstruction.settings

import android.content.SharedPreferences

/** Strings kept between launches. A null value removes the key. */
interface KeyValueStore {
    fun getString(key: String): String?

    fun putString(key: String, value: String?)
}

/** A [KeyValueStore] in [prefs]. */
class SharedPreferencesStore(private val prefs: SharedPreferences) : KeyValueStore {
    override fun getString(key: String): String? = prefs.getString(key, null)

    override fun putString(key: String, value: String?) {
        val editor = prefs.edit()
        if (value == null) editor.remove(key) else editor.putString(key, value)
        editor.apply()
    }
}

/** Keeps [ReconSettings] in [store]. Each stored value is checked on loading, and a missing or unusable one falls back to its default. */
class SettingsStore(private val store: KeyValueStore) {
    fun load(): ReconSettings {
        val defaults = ReconSettings()
        return ReconSettings(
            roomSize = enumOrNull<RoomPreset>(store.getString(ROOM_SIZE)) ?: defaults.roomSize,
            voxelOverrideM = positiveFloatOrNull(store.getString(VOXEL_OVERRIDE)),
            depthRangeOverrideM = positiveFloatOrNull(store.getString(DEPTH_RANGE_OVERRIDE)),
            processor = enumOrNull<Processor>(store.getString(PROCESSOR)) ?: defaults.processor,
            saveEachModel = store.getString(SAVE_EACH_MODEL)?.toBooleanStrictOrNull() ?: defaults.saveEachModel,
        )
    }

    fun save(s: ReconSettings) {
        store.putString(ROOM_SIZE, s.roomSize.name)
        store.putString(VOXEL_OVERRIDE, s.voxelOverrideM?.toString())
        store.putString(DEPTH_RANGE_OVERRIDE, s.depthRangeOverrideM?.toString())
        store.putString(PROCESSOR, s.processor.name)
        store.putString(SAVE_EACH_MODEL, s.saveEachModel.toString())
    }

    private inline fun <reified E : Enum<E>> enumOrNull(name: String?): E? =
        enumValues<E>().firstOrNull { it.name == name }

    private fun positiveFloatOrNull(text: String?): Float? =
        text?.toFloatOrNull()?.takeIf { it.isFinite() && it > 0f }

    companion object {
        /** The SharedPreferences file the settings (and the cached processor choice) live in. */
        const val PREFS_FILE = "settings"

        private const val ROOM_SIZE = "room_size"
        private const val VOXEL_OVERRIDE = "voxel_override_m"
        private const val DEPTH_RANGE_OVERRIDE = "depth_range_override_m"
        private const val PROCESSOR = "processor"
        private const val SAVE_EACH_MODEL = "save_each_model"
    }
}
