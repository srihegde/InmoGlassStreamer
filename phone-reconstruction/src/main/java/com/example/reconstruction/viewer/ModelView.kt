package com.example.reconstruction.viewer

import android.annotation.SuppressLint
import android.content.Context
import android.opengl.EGLExt
import android.opengl.GLSurfaceView
import android.util.AttributeSet
import android.util.Log
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import android.view.WindowInsets
import com.example.streamcore.I420Frame
import javax.microedition.khronos.egl.EGL10
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.egl.EGLDisplay

/**
 * The full-screen 3D view with the camera inset in its top-left corner. Drag rotates, pinch zooms,
 * a double tap goes back to framing the whole model, and a tap on the inset swaps it with the model.
 *
 * [setScene], [setInsetFrame] and [setInsetFrozen] may be called from any thread. The owner must
 * pass on the activity's onPause and onResume.
 */
class ModelView(context: Context, attrs: AttributeSet?) : GLSurfaceView(context, attrs) {

    private val renderer = ModelRenderer(resources.displayMetrics.density)
    @Volatile private var insetFrozen = false

    private val scaleDetector = ScaleGestureDetector(
        context,
        object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
            override fun onScale(detector: ScaleGestureDetector): Boolean {
                val factor = detector.scaleFactor
                onGlThread { renderer.zoom(factor) }
                return true
            }
        },
    )

    private val gestureDetector = GestureDetector(
        context,
        object : GestureDetector.SimpleOnGestureListener() {
            override fun onScroll(e1: MotionEvent?, e2: MotionEvent, distanceX: Float, distanceY: Float): Boolean {
                // A pinch moves its fingers too; only a one-finger drag rotates.
                if (scaleDetector.isInProgress || e2.pointerCount > 1) return false
                onGlThread { renderer.rotate(-distanceX, -distanceY) }
                return true
            }

            override fun onSingleTapConfirmed(e: MotionEvent): Boolean {
                if (renderer.insetRect()?.contains(e.x, e.y) != true) return false
                return performClick()
            }

            override fun onDoubleTap(e: MotionEvent): Boolean {
                onGlThread { renderer.resetFraming() }
                return true
            }
        },
    )

    init {
        setEGLContextClientVersion(3)
        setEGLConfigChooser(DepthBufferConfigChooser())
        preserveEGLContextOnPause = true
        setRenderer(renderer)
        renderMode = RENDERMODE_WHEN_DIRTY
        // Offers the swap to accessibility services; touches are handled in onTouchEvent either way.
        isClickable = true
    }

    fun setScene(scene: SceneSnapshot) {
        renderer.scene = scene
        requestRender()
    }

    /** The newest camera frame, or null to hide the inset. Ignored while frozen, except null. */
    fun setInsetFrame(frame: I420Frame?) {
        if (frame != null && insetFrozen) return
        renderer.insetFrame = frame
        requestRender()
    }

    /** While frozen, the inset keeps its last frame, dimmed. */
    fun setInsetFrozen(frozen: Boolean) {
        if (frozen == insetFrozen) return
        insetFrozen = frozen
        renderer.insetDimmed = frozen
        requestRender()
    }

    // The gesture detector decides what is a tap on the inset and calls performClick for it.
    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(event: MotionEvent): Boolean {
        scaleDetector.onTouchEvent(event)
        gestureDetector.onTouchEvent(event)
        return true
    }

    /** Swaps the inset and the model: a tap on the inset, or an accessibility service's click. */
    override fun performClick(): Boolean {
        super.performClick()
        renderer.swapped = !renderer.swapped
        requestRender()
        return true
    }

    override fun onApplyWindowInsets(insets: WindowInsets): WindowInsets {
        val bars = insets.getInsets(WindowInsets.Type.systemBars() or WindowInsets.Type.displayCutout())
        renderer.safeLeft = bars.left
        renderer.safeTop = bars.top
        requestRender()
        return super.onApplyWindowInsets(insets)
    }

    private fun onGlThread(action: () -> Unit) {
        queueEvent(action)
        requestRender()
    }
}

/**
 * 8-bit RGB with a 24-bit depth buffer, so points metres away don't fight over the same depth; a
 * 16-bit depth buffer where the GPU offers no 24-bit one.
 */
private class DepthBufferConfigChooser : GLSurfaceView.EGLConfigChooser {
    override fun chooseConfig(egl: EGL10, display: EGLDisplay): EGLConfig {
        for (depthBits in intArrayOf(24, 16)) {
            val config = choose(egl, display, depthBits) ?: continue
            Log.i(TAG, "Depth buffer: ${attribute(egl, display, config, EGL10.EGL_DEPTH_SIZE)} bits")
            return config
        }
        throw IllegalStateException("No OpenGL ES 3 configuration with a depth buffer")
    }

    /** The first configuration with exactly 8 bits of red, green and blue, preferring no alpha, and at least [depthBits]. */
    private fun choose(egl: EGL10, display: EGLDisplay, depthBits: Int): EGLConfig? {
        val attributes = intArrayOf(
            EGL10.EGL_RED_SIZE, 8,
            EGL10.EGL_GREEN_SIZE, 8,
            EGL10.EGL_BLUE_SIZE, 8,
            EGL10.EGL_DEPTH_SIZE, depthBits,
            EGL10.EGL_RENDERABLE_TYPE, EGLExt.EGL_OPENGL_ES3_BIT_KHR,
            EGL10.EGL_NONE,
        )
        val count = IntArray(1)
        if (!egl.eglChooseConfig(display, attributes, null, 0, count) || count[0] == 0) return null
        val configs = arrayOfNulls<EGLConfig>(count[0])
        if (!egl.eglChooseConfig(display, attributes, configs, configs.size, count)) return null
        val candidates = configs.take(count[0]).filterNotNull().filter { config ->
            listOf(EGL10.EGL_RED_SIZE, EGL10.EGL_GREEN_SIZE, EGL10.EGL_BLUE_SIZE).all { attribute(egl, display, config, it) == 8 }
        }
        return candidates.firstOrNull { attribute(egl, display, it, EGL10.EGL_ALPHA_SIZE) == 0 } ?: candidates.firstOrNull()
    }

    private fun attribute(egl: EGL10, display: EGLDisplay, config: EGLConfig, name: Int): Int {
        val value = IntArray(1)
        return if (egl.eglGetConfigAttrib(display, config, name, value)) value[0] else -1
    }

    private companion object {
        const val TAG = "ModelView"
    }
}
