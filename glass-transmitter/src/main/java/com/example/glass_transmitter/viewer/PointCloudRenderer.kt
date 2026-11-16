package com.example.glass_transmitter.viewer

import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import com.example.glass_transmitter.ar.linkProgram
import com.example.streamcore.model.DecodedModel
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.util.concurrent.atomic.AtomicInteger
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * Draws the received point cloud with GLES 2.0 on black (transparent on the glasses' optics): one
 * `GL_POINTS` call from two VBOs, positions as floats and colours as normalised unsigned bytes. Points
 * shrink with distance (`clamp(k / distance, 1, 4)` pixels). While looking, the model is drawn at 45 %
 * alpha with a reticle (2D lines in NDC) at the centre of the view.
 *
 * What to draw is asked of the [scene] at the start of every frame, on the render thread.
 */
class PointCloudRenderer(private val scene: Scene) : GLSurfaceView.Renderer {

    /** One frame: world-to-eye [view], [projection] and model-to-world [model], all column-major. */
    class Frame(
        val view: FloatArray,
        val projection: FloatArray,
        val model: FloatArray,
        val alpha: Float,
        val reticle: Boolean,
    )

    interface Scene {
        /** This frame's matrices, or null to draw nothing (black). Render thread. */
        fun nextFrame(): Frame?

        /** After each frame, how many points it drew. Render thread. */
        fun onFrameDrawn(points: Int)
    }

    // Set from any thread; the render thread uploads the model when the version changes.
    @Volatile private var model: DecodedModel? = null
    private val modelVersion = AtomicInteger()

    // Render thread only.
    private var uploadedVersion = -1
    private var uploadedPoints = 0
    private val buffers = IntArray(2)
    private var pointProgram = 0
    private var reticleProgram = 0
    private var aPosition = 0
    private var aColor = 0
    private var uModelView = 0
    private var uProjection = 0
    private var uPointScale = 0
    private var uAlpha = 0
    private var aReticlePosition = 0
    private val modelView = FloatArray(16)
    private val reticle: FloatBuffer = ByteBuffer.allocateDirect(RETICLE.size * BYTES_PER_FLOAT)
        .order(ByteOrder.nativeOrder()).asFloatBuffer().apply { put(RETICLE).position(0) }

    /** The points to draw from now on, or null for none. Any thread. */
    fun setModel(m: DecodedModel?) {
        model = m
        modelVersion.incrementAndGet()
    }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0f, 0f, 0f, 1f)
        pointProgram = linkProgram(POINT_VERTEX_SHADER, POINT_FRAGMENT_SHADER)
        aPosition = GLES20.glGetAttribLocation(pointProgram, "a_Position")
        aColor = GLES20.glGetAttribLocation(pointProgram, "a_Color")
        uModelView = GLES20.glGetUniformLocation(pointProgram, "u_ModelView")
        uProjection = GLES20.glGetUniformLocation(pointProgram, "u_Projection")
        uPointScale = GLES20.glGetUniformLocation(pointProgram, "u_PointScale")
        uAlpha = GLES20.glGetUniformLocation(pointProgram, "u_Alpha")
        reticleProgram = linkProgram(RETICLE_VERTEX_SHADER, RETICLE_FRAGMENT_SHADER)
        aReticlePosition = GLES20.glGetAttribLocation(reticleProgram, "a_Position")
        GLES20.glGenBuffers(2, buffers, 0)
        // A new context has no buffers: upload again.
        uploadedVersion = -1
        uploadedPoints = 0
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
        syncModel()
        val frame = scene.nextFrame()
        var drawn = 0
        if (frame != null) {
            if (uploadedPoints > 0) {
                drawPoints(frame)
                drawn = uploadedPoints
            }
            if (frame.reticle) drawReticle()
        }
        scene.onFrameDrawn(drawn)
    }

    private fun syncModel() {
        val version = modelVersion.get()
        if (version == uploadedVersion) return
        uploadedVersion = version
        val m = model
        if (m == null || m.pointCount == 0) {
            uploadedPoints = 0
            return
        }
        val n = m.pointCount
        val positions = ByteBuffer.allocateDirect(n * 3 * BYTES_PER_FLOAT).order(ByteOrder.nativeOrder()).asFloatBuffer()
        positions.put(m.positions, 0, n * 3).position(0)
        // RGBA rather than RGB keeps each colour 4-byte aligned, which GPUs fetch faster.
        val colors = ByteBuffer.allocateDirect(n * 4).order(ByteOrder.nativeOrder())
        for (i in 0 until n) {
            colors.put(m.colors[i * 3]).put(m.colors[i * 3 + 1]).put(m.colors[i * 3 + 2]).put(OPAQUE)
        }
        colors.position(0)
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, buffers[0])
        GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, n * 3 * BYTES_PER_FLOAT, positions, GLES20.GL_STATIC_DRAW)
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, buffers[1])
        GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, n * 4, colors, GLES20.GL_STATIC_DRAW)
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0)
        uploadedPoints = n
    }

    private fun drawPoints(frame: Frame) {
        Matrix.multiplyMM(modelView, 0, frame.view, 0, frame.model, 0)
        GLES20.glUseProgram(pointProgram)
        GLES20.glUniformMatrix4fv(uModelView, 1, false, modelView, 0)
        GLES20.glUniformMatrix4fv(uProjection, 1, false, frame.projection, 0)
        GLES20.glUniform1f(uPointScale, POINT_SCALE_PX_M)
        GLES20.glUniform1f(uAlpha, frame.alpha)
        GLES20.glEnable(GLES20.GL_DEPTH_TEST)
        if (frame.alpha < 1f) {
            GLES20.glEnable(GLES20.GL_BLEND)
            GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA)
        }
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, buffers[0])
        GLES20.glVertexAttribPointer(aPosition, 3, GLES20.GL_FLOAT, false, 0, 0)
        GLES20.glEnableVertexAttribArray(aPosition)
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, buffers[1])
        GLES20.glVertexAttribPointer(aColor, 4, GLES20.GL_UNSIGNED_BYTE, true, 0, 0)
        GLES20.glEnableVertexAttribArray(aColor)
        GLES20.glDrawArrays(GLES20.GL_POINTS, 0, uploadedPoints)
        GLES20.glDisableVertexAttribArray(aPosition)
        GLES20.glDisableVertexAttribArray(aColor)
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0)
        GLES20.glDisable(GLES20.GL_BLEND)
        GLES20.glDisable(GLES20.GL_DEPTH_TEST)
    }

    private fun drawReticle() {
        GLES20.glUseProgram(reticleProgram)
        reticle.position(0)
        GLES20.glVertexAttribPointer(aReticlePosition, 2, GLES20.GL_FLOAT, false, 0, reticle)
        GLES20.glEnableVertexAttribArray(aReticlePosition)
        GLES20.glLineWidth(RETICLE_LINE_PX)
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, RETICLE.size / 2)
        GLES20.glDisableVertexAttribArray(aReticlePosition)
    }

    private companion object {
        const val BYTES_PER_FLOAT = 4
        const val OPAQUE = 0xFF.toByte()

        /** k in `k / distance`: 3.3 px at the 1.2 m preview distance, 4 px (the cap) from 1 m in. */
        const val POINT_SCALE_PX_M = 4f
        const val RETICLE_LINE_PX = 2f

        /** A small cross at the centre, in NDC; x is shorter to look square on the 16:10 view. */
        val RETICLE = floatArrayOf(
            -0.025f, 0f, 0.025f, 0f,
            0f, -0.04f, 0f, 0.04f,
        )

        const val POINT_VERTEX_SHADER = """
            uniform mat4 u_ModelView;
            uniform mat4 u_Projection;
            uniform float u_PointScale;
            attribute vec3 a_Position;
            attribute vec4 a_Color;
            varying vec4 v_Color;
            void main() {
                vec4 eye = u_ModelView * vec4(a_Position, 1.0);
                gl_Position = u_Projection * eye;
                gl_PointSize = clamp(u_PointScale / max(length(eye.xyz), 0.01), 1.0, 4.0);
                v_Color = a_Color;
            }
        """

        const val POINT_FRAGMENT_SHADER = """
            precision mediump float;
            uniform float u_Alpha;
            varying vec4 v_Color;
            void main() {
                gl_FragColor = vec4(v_Color.rgb, u_Alpha);
            }
        """

        const val RETICLE_VERTEX_SHADER = """
            attribute vec2 a_Position;
            void main() {
                gl_Position = vec4(a_Position, 0.0, 1.0);
            }
        """

        const val RETICLE_FRAGMENT_SHADER = """
            precision mediump float;
            void main() {
                gl_FragColor = vec4(0.0, 1.0, 0.0, 1.0);
            }
        """
    }
}
