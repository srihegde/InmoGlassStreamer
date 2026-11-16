package com.example.glass_transmitter.ar

import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.os.SystemClock
import android.util.Log
import android.view.ViewGroup
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.util.Locale
import java.util.concurrent.atomic.AtomicInteger
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * Debug builds only: a check that Inmo's head tracking works in this app. A 20 cm wireframe cube is
 * drawn 1.2 m in front of where the head pointed when tracking started (once it has settled; see
 * [AnchorGate]), on black (which is transparent on the glasses). If tracking works, the cube stays put in the room as the head moves.
 *
 * Once a second it logs, under [TAG], the render fps, the number of distinct poses seen and how many
 * arrived in the last second, the latest pose and the view matrix. Poses are polled on their own
 * thread, faster than the display draws, because the tracker runs at about 140 Hz; the poll rate is
 * logged too. So is the smoothed accelerometer, in the device's frame, as a reference for which way
 * is up. Per rendered frame it measures how the view matrix changed since the last frame (repeats, and
 * the largest and mean steps in eye position and rotation) and how long `viewMatrix()` took, logged
 * with the stats as `frames=`. When the projection matrix first arrives it is logged for several sizes
 * and clip ranges.
 */
class TrackingCheckLayer(private val parent: ViewGroup, private val session: ArSessionPort) {

    private var view: GLSurfaceView? = null
    private var poller: Poller? = null
    private val framesDrawn = AtomicInteger()
    private val frameSteps = FrameSteps()
    private val sensorManager = parent.context.getSystemService(SensorManager::class.java)

    // Written by the render thread, read by the poller.
    @Volatile private var latestView = FloatArray(16)

    // Written on the main thread by the accelerometer, read by the poller.
    @Volatile private var gravity = FloatArray(3)

    private val accelerometer = object : SensorEventListener {
        override fun onSensorChanged(event: SensorEvent) {
            val smoothed = gravity.copyOf()
            for (i in 0..2) smoothed[i] += ACCEL_SMOOTHING * (event.values[i] - smoothed[i])
            gravity = smoothed
        }

        override fun onAccuracyChanged(sensor: Sensor, accuracy: Int) = Unit
    }

    val isOpen: Boolean
        get() = view != null

    /** Starts a new tracking session and shows the cube. Call on the main thread. */
    fun open() {
        if (isOpen) return
        val created = session.create()
        Log.i(TAG, "create() returned $created")
        val glView = GLSurfaceView(parent.context).apply {
            setEGLContextClientVersion(2)
            setRenderer(CubeRenderer())
            keepScreenOn = true
        }
        parent.addView(glView, ViewGroup.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT))
        view = glView
        session.resume()
        startPolling()
    }

    fun onResume() {
        val glView = view ?: return
        glView.onResume()
        session.resume()
        startPolling()
    }

    fun onPause() {
        val glView = view ?: return
        stopPolling()
        session.pause()
        glView.onPause()
    }

    /** Hides the cube and ends the tracking session. */
    fun close() {
        val glView = view ?: return
        onPause()
        parent.removeView(glView)
        view = null
        session.destroy()
        Log.i(TAG, "Closed")
    }

    private fun startPolling() {
        if (poller != null) return
        sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)?.let {
            sensorManager.registerListener(accelerometer, it, SensorManager.SENSOR_DELAY_GAME)
        }
        poller = Poller().apply { start() }
    }

    private fun stopPolling() {
        val running = poller ?: return
        poller = null
        sensorManager.unregisterListener(accelerometer)
        running.running = false
        running.interrupt()
        running.join(JOIN_TIMEOUT_MS)
    }

    /** Counts distinct poses and logs the once-a-second stats. */
    private inner class Poller : Thread("tracking-check") {
        @Volatile var running = true

        override fun run() {
            var last = FloatArray(7)
            var distinct = 0L
            var distinctAtLastLog = 0L
            var polls = 0
            var lastLogNs = SystemClock.elapsedRealtimeNanos()
            var projectionsLogged = false
            while (running) {
                val pose = session.pose()
                polls++
                if (!isZero(pose) && !pose.contentEquals(last)) {
                    distinct++
                    last = pose
                }
                if (!projectionsLogged && !isZero(pose)) projectionsLogged = logProjections()
                val now = SystemClock.elapsedRealtimeNanos()
                if (now - lastLogNs >= NANOS_PER_SECOND) {
                    val seconds = (now - lastLogNs) / NANOS_PER_SECOND.toDouble()
                    val fps = framesDrawn.getAndSet(0) / seconds
                    val rate = (distinct - distinctAtLastLog) / seconds
                    Log.i(
                        TAG,
                        String.format(
                            Locale.ROOT, "stats fps=%.1f distinct=%d rate=%.1f polls=%.1f pose=%s view=%s accel=%s frames=%s",
                            fps, distinct, rate, polls / seconds, format(last), format(latestView), format(gravity), frameSteps.drain(),
                        ),
                    )
                    distinctAtLastLog = distinct
                    polls = 0
                    lastLogNs = now
                }
                try {
                    sleep(POLL_INTERVAL_MS)
                } catch (e: InterruptedException) {
                    return
                }
            }
        }

        /** Logs the projection for several sizes and clip ranges; false if it hasn't arrived yet. */
        private fun logProjections(): Boolean {
            if (isZero(session.projection(WIDTH, HEIGHT, NEAR, FAR))) return false
            for ((width, height, near, far) in PROJECTION_PROBES) {
                val m = session.projection(width.toInt(), height.toInt(), near, far)
                Log.i(TAG, String.format(Locale.ROOT, "projection w=%d h=%d near=%s far=%s m=%s", width.toInt(), height.toInt(), near, far, format(m)))
            }
            return true
        }
    }

    private inner class CubeRenderer : GLSurfaceView.Renderer {
        private val edges: FloatBuffer = ByteBuffer.allocateDirect(CUBE_EDGES.size * BYTES_PER_FLOAT)
            .order(ByteOrder.nativeOrder()).asFloatBuffer().apply { put(CUBE_EDGES).position(0) }
        private val model = FloatArray(16)
        private val viewModel = FloatArray(16)
        private val mvp = FloatArray(16)
        private var anchor: FloatArray? = null
        private val anchorGate = AnchorGate()
        private var program = 0
        private var positionHandle = 0
        private var mvpHandle = 0

        override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
            GLES20.glClearColor(0f, 0f, 0f, 1f)
            program = linkProgram(VERTEX_SHADER, FRAGMENT_SHADER)
            positionHandle = GLES20.glGetAttribLocation(program, "a_Position")
            mvpHandle = GLES20.glGetUniformLocation(program, "u_MVPMatrix")
        }

        override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
            GLES20.glViewport(0, 0, width, height)
            Log.i(TAG, "Surface ${width}x$height")
        }

        override fun onDrawFrame(gl: GL10?) {
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT)
            framesDrawn.incrementAndGet()
            val start = SystemClock.elapsedRealtimeNanos()
            val view = session.viewMatrix()
            val callNs = SystemClock.elapsedRealtimeNanos() - start
            latestView = view
            if (!isZero(view)) frameSteps.record(view, callNs)
            val projection = session.projection(WIDTH, HEIGHT, NEAR, FAR)
            if (anchor == null && anchorGate.ready(view, start)) {
                anchor = anchorInFront(view, CUBE_DISTANCE_M).also { Log.i(TAG, "Cube anchored at ${format(it)}") }
            }
            val center = anchor
            if (center == null || isZero(view) || isZero(projection)) return
            Matrix.setIdentityM(model, 0)
            Matrix.translateM(model, 0, center[0], center[1], center[2])
            Matrix.scaleM(model, 0, CUBE_SIZE_M, CUBE_SIZE_M, CUBE_SIZE_M)
            Matrix.multiplyMM(viewModel, 0, view, 0, model, 0)
            Matrix.multiplyMM(mvp, 0, projection, 0, viewModel, 0)

            GLES20.glUseProgram(program)
            GLES20.glUniformMatrix4fv(mvpHandle, 1, false, mvp, 0)
            edges.position(0)
            GLES20.glVertexAttribPointer(positionHandle, 3, GLES20.GL_FLOAT, false, 0, edges)
            GLES20.glEnableVertexAttribArray(positionHandle)
            GLES20.glLineWidth(LINE_WIDTH_PX)
            GLES20.glDrawArrays(GLES20.GL_LINES, 0, CUBE_EDGES.size / 3)
        }
    }

    companion object {
        const val TAG = "TrackingCheck"
        const val CUBE_DISTANCE_M = 1.2f
        const val CUBE_SIZE_M = 0.2f
        const val WIDTH = 640
        const val HEIGHT = 400
        const val NEAR = 0.05f
        const val FAR = 50f
        private const val POLL_INTERVAL_MS = 1L
        private const val NANOS_PER_SECOND = 1_000_000_000L
        private const val JOIN_TIMEOUT_MS = 500L
        private const val BYTES_PER_FLOAT = 4
        private const val LINE_WIDTH_PX = 3f
        private const val ACCEL_SMOOTHING = 0.05f

        /** Width, height, near, far: is the projection tied to the display size and clip range? */
        private val PROJECTION_PROBES = listOf(
            floatArrayOf(640f, 400f, NEAR, FAR),
            floatArrayOf(1280f, 800f, NEAR, FAR),
            floatArrayOf(640f, 480f, NEAR, FAR),
            floatArrayOf(400f, 640f, NEAR, FAR),
            floatArrayOf(640f, 400f, 0.2f, 20f),
        )

        /** The 12 edges of a unit cube centred on the origin, as pairs of points. */
        private val CUBE_EDGES = floatArrayOf(
            -0.5f, -0.5f, -0.5f, 0.5f, -0.5f, -0.5f,
            0.5f, -0.5f, -0.5f, 0.5f, 0.5f, -0.5f,
            0.5f, 0.5f, -0.5f, -0.5f, 0.5f, -0.5f,
            -0.5f, 0.5f, -0.5f, -0.5f, -0.5f, -0.5f,
            -0.5f, -0.5f, 0.5f, 0.5f, -0.5f, 0.5f,
            0.5f, -0.5f, 0.5f, 0.5f, 0.5f, 0.5f,
            0.5f, 0.5f, 0.5f, -0.5f, 0.5f, 0.5f,
            -0.5f, 0.5f, 0.5f, -0.5f, -0.5f, 0.5f,
            -0.5f, -0.5f, -0.5f, -0.5f, -0.5f, 0.5f,
            0.5f, -0.5f, -0.5f, 0.5f, -0.5f, 0.5f,
            0.5f, 0.5f, -0.5f, 0.5f, 0.5f, 0.5f,
            -0.5f, 0.5f, -0.5f, -0.5f, 0.5f, 0.5f,
        )

        private const val VERTEX_SHADER = """
            uniform mat4 u_MVPMatrix;
            attribute vec4 a_Position;
            void main() {
                gl_Position = u_MVPMatrix * a_Position;
            }
        """

        private const val FRAGMENT_SHADER = """
            precision mediump float;
            void main() {
                gl_FragColor = vec4(0.0, 1.0, 0.0, 1.0);
            }
        """

        private fun format(values: FloatArray) = values.joinToString(",", "[", "]") { String.format(Locale.ROOT, "%.5f", it) }
    }
}

/**
 * The world point [distance] metres straight ahead of the eye described by [view], a column-major
 * world-to-eye matrix looking down the eye's -z axis.
 */
internal fun anchorInFront(view: FloatArray, distance: Float): FloatArray {
    // The rotation's rows are the eye's axes in world coordinates; the eye sits at -Rᵀt.
    val tx = view[12]
    val ty = view[13]
    val tz = view[14]
    return FloatArray(3) { j ->
        val eye = -(view[j * 4] * tx + view[j * 4 + 1] * ty + view[j * 4 + 2] * tz)
        val forward = -view[j * 4 + 2]
        eye + distance * forward
    }
}
