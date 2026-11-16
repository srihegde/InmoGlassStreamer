package com.example.reconstruction.settings

import android.content.SharedPreferences
import com.example.reconstruction.input.InputKind
import com.example.reconstruction.tracking.TrackingMode
import com.example.streamcore.StreamSettings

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

/**
 * Keeps [ReconSettings] in [store]. Each stored value is checked on loading, and a missing or unusable one
 * falls back to its default. The stream settings and the points sent to the glasses must be among the
 * choices the sheet offers, and the IMU rate isn't stored: it is fixed.
 */
class SettingsStore(private val store: KeyValueStore) {
    fun load(): ReconSettings {
        val defaults = ReconSettings()
        return ReconSettings(
            roomSize = enumOrNull<RoomPreset>(store.getString(ROOM_SIZE)) ?: defaults.roomSize,
            voxelOverrideM = positiveFloatOrNull(store.getString(VOXEL_OVERRIDE)),
            depthRangeOverrideM = positiveFloatOrNull(store.getString(DEPTH_RANGE_OVERRIDE)),
            processor = enumOrNull<Processor>(store.getString(PROCESSOR)) ?: defaults.processor,
            saveEachModel = store.getString(SAVE_EACH_MODEL)?.toBooleanStrictOrNull() ?: defaults.saveEachModel,
            stream = loadStream(),
            logging = store.getString(LOGGING)?.toBooleanStrictOrNull() ?: defaults.logging,
            input = enumOrNull<InputKind>(store.getString(INPUT)) ?: defaults.input,
            trackingMode = enumOrNull<TrackingMode>(store.getString(TRACKING_MODE)) ?: defaults.trackingMode,
            pointsToGlasses = choiceOrNull(store.getString(POINTS_TO_GLASSES), ReconSettings.POINTS_TO_GLASSES_CHOICES)
                ?: defaults.pointsToGlasses,
        )
    }

    private fun loadStream(): StreamSettings {
        val defaults = StreamSettings()
        val (width, height) = resolutionOrNull(store.getString(STREAM_RESOLUTION)) ?: (defaults.width to defaults.height)
        return defaults.copy(
            width = width,
            height = height,
            fps = choiceOrNull(store.getString(STREAM_FPS), SettingsText.FPS_CHOICES) ?: defaults.fps,
            bitrateBps = choiceOrNull(store.getString(STREAM_BITRATE_BPS), SettingsText.BITRATE_CHOICES_BPS) ?: defaults.bitrateBps,
            keyframeIntervalMs = choiceOrNull(store.getString(STREAM_KEYFRAME_INTERVAL_MS), SettingsText.KEYFRAME_CHOICES_MS)
                ?: defaults.keyframeIntervalMs,
        )
    }

    fun save(s: ReconSettings) {
        store.putString(ROOM_SIZE, s.roomSize.name)
        store.putString(VOXEL_OVERRIDE, s.voxelOverrideM?.toString())
        store.putString(DEPTH_RANGE_OVERRIDE, s.depthRangeOverrideM?.toString())
        store.putString(PROCESSOR, s.processor.name)
        store.putString(SAVE_EACH_MODEL, s.saveEachModel.toString())
        store.putString(STREAM_RESOLUTION, "${s.stream.width}x${s.stream.height}")
        store.putString(STREAM_FPS, s.stream.fps.toString())
        store.putString(STREAM_BITRATE_BPS, s.stream.bitrateBps.toString())
        store.putString(STREAM_KEYFRAME_INTERVAL_MS, s.stream.keyframeIntervalMs.toString())
        store.putString(LOGGING, s.logging.toString())
        store.putString(INPUT, s.input.name)
        store.putString(TRACKING_MODE, s.trackingMode.name)
        store.putString(POINTS_TO_GLASSES, s.pointsToGlasses.toString())
    }

    private inline fun <reified E : Enum<E>> enumOrNull(name: String?): E? =
        enumValues<E>().firstOrNull { it.name == name }

    /** The number in [text] if it is one of [choices]. */
    private fun choiceOrNull(text: String?, choices: List<Int>): Int? = text?.toIntOrNull()?.takeIf { it in choices }

    /** "640x480" as width and height, if that size is one of the choices. */
    private fun resolutionOrNull(text: String?): Pair<Int, Int>? =
        SettingsText.RESOLUTION_CHOICES.firstOrNull { (w, h) -> text == "${w}x$h" }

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
        private const val STREAM_RESOLUTION = "stream_resolution"
        private const val STREAM_FPS = "stream_fps"
        private const val STREAM_BITRATE_BPS = "stream_bitrate_bps"
        private const val STREAM_KEYFRAME_INTERVAL_MS = "stream_keyframe_interval_ms"
        private const val LOGGING = "logging"
        private const val INPUT = "input"
        private const val TRACKING_MODE = "tracking_mode"
        private const val POINTS_TO_GLASSES = "points_to_glasses"
    }
}
