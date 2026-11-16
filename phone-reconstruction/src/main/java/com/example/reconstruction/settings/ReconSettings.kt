package com.example.reconstruction.settings

import com.example.reconstruction.input.InputKind
import com.example.reconstruction.tracking.TrackingMode
import com.example.streamcore.StreamSettings

/** Which hardware runs the depth model. */
enum class Processor { AUTOMATIC, GPU, ACCELERATOR, CPU }

/** How big a room to expect: the voxel size and the farthest depth to trust, both in metres. */
enum class RoomPreset(val voxelSizeM: Float, val maxDepthM: Float) {
    OFFICE(0.02f, 5f),
    CLASSROOM(0.02f, 8f),
    AUDITORIUM(0.04f, 12f),
}

/**
 * What the person can change between captures. An override, when set, wins over the room preset.
 * [stream] is how the glasses capture and encode, and [logging] says whether a run keeps its log files.
 * [input] is what the phone listens to: the Mac's replay over USB, or the glasses over Bluetooth.
 * [trackingMode] is what the phone's tracker tracks with: the camera only, its metric scale from the depth
 * model (the default), or the camera and the IMU. [pointsToGlasses] is the most points a model is thinned
 * to before Done sends it to the glasses, one of [POINTS_TO_GLASSES_CHOICES].
 */
data class ReconSettings(
    val roomSize: RoomPreset = RoomPreset.CLASSROOM,
    val voxelOverrideM: Float? = null,
    val depthRangeOverrideM: Float? = null,
    val processor: Processor = Processor.AUTOMATIC,
    val saveEachModel: Boolean = true,
    val stream: StreamSettings = StreamSettings(),
    val logging: Boolean = false,
    val input: InputKind = InputKind.MAC,
    val trackingMode: TrackingMode = TrackingMode.CAMERA,
    val pointsToGlasses: Int = 100_000,
) {
    val voxelSizeM: Float get() = voxelOverrideM ?: roomSize.voxelSizeM

    val maxDepthM: Float get() = depthRangeOverrideM ?: roomSize.maxDepthM

    /** Picking a room size goes back to its voxel size and depth range, so both overrides are cleared. */
    fun withRoomSize(p: RoomPreset): ReconSettings = copy(roomSize = p, voxelOverrideM = null, depthRangeOverrideM = null)

    /** Overrides the voxel size; choosing the room size's own value goes back to it, so nothing counts as overridden. */
    fun withVoxelSize(m: Float): ReconSettings = copy(voxelOverrideM = m.takeIf { it != roomSize.voxelSizeM })

    /** Overrides the depth range; choosing the room size's own value goes back to it. */
    fun withMaxDepth(m: Float): ReconSettings = copy(depthRangeOverrideM = m.takeIf { it != roomSize.maxDepthM })

    companion object {
        /** Depth closer than this is ignored. */
        const val MIN_DEPTH_M = 0.3f

        /** What the reconstruction may use for the model, for every preset. */
        const val MEMORY_BUDGET_BYTES = 1L shl 30

        /** What Settings offers for [pointsToGlasses]. */
        val POINTS_TO_GLASSES_CHOICES = listOf(50_000, 100_000, 200_000)
    }
}
