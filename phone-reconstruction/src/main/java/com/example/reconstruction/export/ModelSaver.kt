package com.example.reconstruction.export

import com.example.reconstruction.fusion.BlockPoints
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.io.OutputStream

/** How a save went: the PLY file's name, or why it failed. */
sealed interface SaveResult {
    data class Saved(val fileName: String) : SaveResult

    data class Failed(val message: String) : SaveResult
}

/** Saves a model in [dir] as `<base>.ply` and `<base>.json`. Files are opened with [open]. */
class ModelSaver(
    private val dir: File,
    private val open: (File) -> OutputStream = { FileOutputStream(it) },
) {
    /**
     * Writes [blocks] (read as [PlyWriter.write] reads them) and then [record] under [baseName], making
     * [dir] first if need be. The record's point count is replaced by the number of points written. If
     * anything goes wrong, running out of memory included, no file is left behind, so a retry starts clean.
     */
    fun save(baseName: String, blocks: Iterable<BlockPoints>, record: SessionRecord): SaveResult {
        val ply = File(dir, "$baseName.ply")
        val json = File(dir, "$baseName.json")
        return try {
            if (!dir.isDirectory && !dir.mkdirs() && !dir.isDirectory) throw IOException("Can't create the folder ${dir.path}")
            val points = open(ply).use { PlyWriter.write(it, blocks) }
            open(json).use { it.write(record.copy(points = points).toJson().toByteArray(Charsets.UTF_8)) }
            SaveResult.Saved(ply.name)
        } catch (e: OutOfMemoryError) {
            ply.delete()
            json.delete()
            SaveResult.Failed(OUT_OF_MEMORY)
        } catch (e: Exception) {
            ply.delete()
            json.delete()
            SaveResult.Failed(e.message ?: e.javaClass.simpleName)
        }
    }

    companion object {
        /** Why a save failed when the Java heap ran out; once the attempt's garbage is collected, a retry may work. */
        const val OUT_OF_MEMORY = "The app ran out of memory"
    }
}
