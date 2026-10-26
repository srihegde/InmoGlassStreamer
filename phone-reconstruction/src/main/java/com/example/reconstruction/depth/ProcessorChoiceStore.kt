package com.example.reconstruction.depth

import com.example.reconstruction.settings.KeyValueStore
import com.example.reconstruction.settings.Processor

/**
 * Remembers which processor Automatic chose, for one model file and one app version. A different
 * model or app version has no choice, so the check runs again after an update.
 */
class ProcessorChoiceStore(private val store: KeyValueStore) {
    fun load(modelSha: String, versionCode: Int): Processor? {
        val parts = store.getString(KEY)?.split(SEPARATOR) ?: return null
        if (parts.size != 3 || parts[0] != modelSha || parts[1] != versionCode.toString()) return null
        return Processor.entries.firstOrNull { it.name == parts[2] && it != Processor.AUTOMATIC }
    }

    fun save(modelSha: String, versionCode: Int, p: Processor) {
        store.putString(KEY, listOf(modelSha, versionCode, p.name).joinToString(SEPARATOR))
    }

    /** Forgets the choice, so the next Automatic open checks the processors again. */
    fun clear() {
        store.putString(KEY, null)
    }

    private companion object {
        const val KEY = "depth_processor_choice"
        const val SEPARATOR = "|"
    }
}
