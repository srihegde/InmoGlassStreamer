package com.example.reconstruction.export

import java.io.File
import java.time.LocalDateTime
import java.time.format.DateTimeFormatter
import java.util.Locale

/** How saved models are named: after the time the capture started. */
object ModelFiles {
    private val STAMP = DateTimeFormatter.ofPattern("yyyy-MM-dd-HHmm", Locale.ROOT)

    /** What each file belonging to a model ends in, after its base name. */
    private val SUFFIXES = listOf(".ply", ".json", "-depth")

    /**
     * "room-2026-10-23-1432" for a capture that started at that minute; "-2", "-3" and so on is added
     * if [existing] already holds that name or the ones before it.
     */
    fun baseName(startedAt: LocalDateTime, existing: Set<String>): String {
        val base = "room-${STAMP.format(startedAt)}"
        if (base !in existing) return base
        var n = 2
        while ("$base-$n" in existing) n++
        return "$base-$n"
    }

    /** The base names of the models already in [dir]: its files and folders, without their endings. */
    fun existingIn(dir: File): Set<String> =
        dir.list().orEmpty().mapTo(HashSet()) { name ->
            SUFFIXES.firstOrNull(name::endsWith)?.let(name::removeSuffix) ?: name
        }
}
