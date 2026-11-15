package com.example.reconstruction.tracking

import com.example.reconstruction.geometry.Vec3
import com.example.reconstruction.link.ImuMeasurement
import java.io.File
import java.util.concurrent.atomic.AtomicBoolean

/**
 * [Tracker] backed by ORB-SLAM3, in liborbslam3_jni.so (GPL-3.0): in monocular mode for
 * [TrackingMode.CAMERA], where the IMU passed to [track] is ignored and each tracked frame's result
 * carries its tracked map points, or in monocular-inertial mode for [TrackingMode.CAMERA_IMU].
 *
 * Creating one loads the vocabulary at [vocabPath] (see [OrbVocabulary]) and the settings at
 * [settingsYamlPath] (see SlamSettingsWriter, written for the same [mode]), and starts ORB-SLAM3's local
 * mapping and loop closing threads. ORB-SLAM3 exits the process if it can't read either file, so both must exist. Frames passed
 * to [track] must have the size the settings give. [close] stops and joins the threads and frees the
 * native state.
 *
 * Only one can be open at a time: ORB-SLAM3 keeps ids in statics. The calls are serialised; every call
 * after [close] throws [IllegalStateException]. [worldUp] can be read from any thread.
 */
class NativeSlam(vocabPath: String, settingsYamlPath: String, val mode: TrackingMode = TrackingMode.CAMERA_IMU) : Tracker {
    private var handle: Long
    private val interpreter = SlamResultInterpreter(mode)
    private val out = DoubleArray(SlamFrame.SIZE)
    private var imuValues = DoubleArray(0)

    init {
        require(File(vocabPath).isFile) { "No vocabulary at $vocabPath" }
        require(File(settingsYamlPath).isFile) { "No settings at $settingsYamlPath" }
        check(open.compareAndSet(false, true)) { "Only one NativeSlam can be open at a time" }
        handle = try {
            nativeCreate(vocabPath, settingsYamlPath, mode == TrackingMode.CAMERA_IMU)
        } catch (t: Throwable) {
            open.set(false)
            throw t
        }
    }

    @Synchronized
    override fun track(gray: ByteArray, width: Int, height: Int, tSec: Double, imu: List<ImuMeasurement>): TrackResult {
        val h = checkOpen()
        require(width > 0 && height > 0 && gray.size >= width.toLong() * height) {
            "gray has ${gray.size} bytes, need $width x $height"
        }
        val count = imu.size
        if (imuValues.size < count * IMU_STRIDE) imuValues = DoubleArray(count * IMU_STRIDE)
        for ((i, m) in imu.withIndex()) {
            val at = i * IMU_STRIDE
            imuValues[at] = m.tSec
            imuValues[at + 1] = m.ax.toDouble()
            imuValues[at + 2] = m.ay.toDouble()
            imuValues[at + 3] = m.az.toDouble()
            imuValues[at + 4] = m.gx.toDouble()
            imuValues[at + 5] = m.gy.toDouble()
            imuValues[at + 6] = m.gz.toDouble()
        }
        val start = System.nanoTime()
        val points = nativeTrack(h, gray, width, height, tSec, imuValues, count, out, mode == TrackingMode.CAMERA)
        val trackMs = (System.nanoTime() - start) / 1e6
        return interpreter.interpret(SlamFrame.fromNative(out, points), trackMs)
    }

    @Synchronized
    override fun keepFrameOf(mapId: Int) = interpreter.keepFrameOf(mapId.toLong())

    @Synchronized
    override fun reset() {
        nativeReset(checkOpen())
        interpreter.forget()
    }

    override val worldUp: Vec3 get() = interpreter.worldUp

    @Synchronized
    override fun close() {
        if (handle == 0L) return
        nativeDestroy(handle)
        handle = 0L
        open.set(false)
    }

    private fun checkOpen(): Long {
        check(handle != 0L) { "NativeSlam is closed" }
        return handle
    }

    private external fun nativeCreate(vocabPath: String, settingsPath: String, inertial: Boolean): Long

    /**
     * Fills [out] with the frame's raw result (see [SlamFrame.fromNative]). With [wantPoints], returns the
     * frame's tracked map points as u, v, z triples if it was tracked; null otherwise.
     */
    private external fun nativeTrack(
        handle: Long,
        gray: ByteArray,
        width: Int,
        height: Int,
        tSec: Double,
        imu: DoubleArray,
        imuCount: Int,
        out: DoubleArray,
        wantPoints: Boolean,
    ): FloatArray?

    private external fun nativeReset(handle: Long)

    private external fun nativeDestroy(handle: Long)

    private companion object {
        /** Values per IMU reading passed to the native side: t, accel x y z, gyro x y z. */
        const val IMU_STRIDE = 7

        /** Whether a NativeSlam is open in this process. */
        val open = AtomicBoolean(false)

        init {
            System.loadLibrary("orbslam3_jni")
        }
    }
}
