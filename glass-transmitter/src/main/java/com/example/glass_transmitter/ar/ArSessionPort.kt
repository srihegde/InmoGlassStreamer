package com.example.glass_transmitter.ar

import android.content.Context
import android.util.Log
import com.arglasses.arsdk.ArServiceSession
import com.arglasses.arsdk.ArServiceUtil

/**
 * Head tracking: the glasses' 6-DoF pose in a gravity-aligned world frame, in metres.
 * Until the tracking service has connected, [pose], [viewMatrix] and [projection] return all zeros.
 * [pose] is Z-up while [viewMatrix] is Y-up (see docs/superpowers/notes/2026-11-15-inmo-tracking-check.md).
 */
interface ArSessionPort {
    /** Starts connecting to the tracking service; false if it is missing or refuses the binding. */
    fun create(): Boolean
    fun resume()
    fun pause()
    fun destroy()

    /** px, py, pz, qx, qy, qz, qw (w last), with no timestamp. */
    fun pose(): FloatArray

    /** World to eye, 16 floats in OpenGL's column-major order. */
    fun viewMatrix(): FloatArray

    /** 16 floats in OpenGL's column-major order. */
    fun projection(width: Int, height: Int, near: Float, far: Float): FloatArray
}

/**
 * Inmo's tracking service (`com.arglasses.arservice`) through its SDK. [create] only binds the
 * service; the SDK connects asynchronously and returns zeros until then. Every call is a binder
 * call of about 1 ms, safe from any thread. [context] should be an Activity: if the service is
 * missing the SDK shows an alert dialog with it.
 */
class InmoArSession(private val context: Context) : ArSessionPort {

    // Set on the main thread, read from the render and polling threads.
    @Volatile private var session: ArServiceSession? = null

    override fun create(): Boolean {
        val status = ArServiceUtil.isArServiceApkReady(context)
        if (status != ArServiceUtil.SERVICE_APK_STATUS_OK) {
            Log.w(TAG, "Inmo tracking service not ready, status $status")
            return false
        }
        val created = ArServiceSession(context)
        session = created
        return created.create()
    }

    override fun resume() {
        session?.resume()
    }

    override fun pause() {
        session?.pause()
    }

    override fun destroy() {
        session?.destroy()
        session = null
    }

    override fun pose(): FloatArray = session?.pose ?: FloatArray(POSE_SIZE)

    override fun viewMatrix(): FloatArray = session?.viewMatrix ?: FloatArray(MATRIX_SIZE)

    override fun projection(width: Int, height: Int, near: Float, far: Float): FloatArray =
        session?.getProjectionMatrix(width, height, near, far) ?: FloatArray(MATRIX_SIZE)

    private companion object {
        const val TAG = "InmoArSession"
        const val POSE_SIZE = 7
        const val MATRIX_SIZE = 16
    }
}
