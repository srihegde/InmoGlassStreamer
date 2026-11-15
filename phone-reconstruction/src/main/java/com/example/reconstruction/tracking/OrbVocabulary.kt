package com.example.reconstruction.tracking

import android.content.Context
import java.io.File
import java.io.IOException

/**
 * ORB-SLAM3's vocabulary. It ships compressed in the APK's assets (the build checks it against its
 * SHA-256), and ORB-SLAM3 reads it from a file, so it is copied to filesDir once per installed APK.
 */
object OrbVocabulary {
    const val ASSET = "ORBvoc.bin"

    /** The size of the pinned vocabulary (tools/third_party/fetch_orbslam3.sh). */
    const val BYTES = 48_693_272L

    /**
     * The vocabulary's file in filesDir, copied from the assets first unless it is there with the right
     * size and a stamp naming this APK. The copy goes to a temporary file that is then renamed, and the
     * stamp is written last, so a stamped file of the right size is a complete copy of this APK's asset
     * (an update that brings another vocabulary of the same size is copied afresh). One caller at a
     * time. Slow the first time (49 MB): call it off the main thread.
     */
    @Synchronized
    fun install(context: Context): File {
        val file = File(context.filesDir, ASSET)
        val stamp = File(context.filesDir, "$ASSET.stamp")
        val expected = stampFor(context)
        if (file.length() == BYTES && stamp.isFile && stamp.readText() == expected) return file
        stamp.delete()
        val part = File(context.filesDir, "$ASSET.part")
        context.assets.open(ASSET).use { input -> part.outputStream().use { input.copyTo(it, BUFFER_BYTES) } }
        if (part.length() != BYTES) {
            part.delete()
            throw IOException("The vocabulary asset has ${part.length()} bytes, expected $BYTES")
        }
        if (!part.renameTo(file)) throw IOException("Couldn't rename $part to $file")
        stamp.writeText(expected)
        return file
    }

    /** What the stamp says for the APK installed now: the vocabulary's size and when the APK was installed. */
    private fun stampFor(context: Context): String {
        @Suppress("DEPRECATION") // getPackageInfo(String, PackageInfoFlags) is API 33+
        val installed = context.packageManager.getPackageInfo(context.packageName, 0).lastUpdateTime
        return "$BYTES bytes from the APK installed at $installed"
    }

    private const val BUFFER_BYTES = 1 shl 20
}
