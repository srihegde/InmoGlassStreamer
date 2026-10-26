package com.example.reconstruction.viewer

import android.graphics.RectF
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import com.example.reconstruction.geometry.Vec3
import com.example.streamcore.I420Frame
import java.nio.ByteBuffer
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt

/**
 * Draws [scene] on a grid with an orbit camera, and [insetFrame] in a small rectangle at the top
 * left; [swapped] puts the video full screen and the model in the rectangle instead.
 *
 * The public fields may be set from any thread. [rotate], [zoom] and [resetFraming] must run on the
 * GL thread (use GLSurfaceView.queueEvent).
 */
internal class ModelRenderer(private val density: Float) : GLSurfaceView.Renderer {

    @Volatile var scene: SceneSnapshot = SceneSnapshot.EMPTY
    @Volatile var insetFrame: I420Frame? = null
    @Volatile var insetDimmed = false
    @Volatile var swapped = false

    /** Where the system bars end, in pixels, so the inset sits clear of them. */
    @Volatile var safeLeft = 0
    @Volatile var safeTop = 0

    @Volatile private var viewWidth = 0
    @Volatile private var viewHeight = 0

    // Everything below is used on the GL thread only.
    private val camera = OrbitCamera(SceneSnapshot.DEFAULT_WORLD_UP)
    private var geometryProgram = 0
    private var mvpLocation = 0
    private var pointSizeLocation = 0
    private var geometryDimLocation = 0
    private var insetProgram = 0
    private var insetDimLocation = 0
    private val buffers = IntArray(4) // point positions, point colours, lines, the inset quad
    private val textures = IntArray(3) // Y, U and V
    private var lineWidth = 1f
    private var gridLineWidth = 1f

    // What is on the GPU, and what was worked out from it.
    private var uploadedFrame: I420Frame? = null
    private var textureWidth = 0
    private var textureHeight = 0
    private var uploadedPoints: PointSnapshot? = null
    private var pointBounds: Bounds? = null
    private var floorPoints: PointSnapshot? = null
    private var floorUp: Vec3? = null
    private var pointsFloor = 0.0

    fun rotate(dxPx: Float, dyPx: Float) = camera.rotate(dxPx, dyPx)

    fun zoom(factor: Float) = camera.zoom(factor)

    fun resetFraming() = camera.resetFraming()

    /** The inset's rectangle in view pixels (origin top left), or null while there is no video to show. */
    fun insetRect(): RectF? = insetFrame?.let { insetRect(it, scene.rotationDegrees) }

    override fun onSurfaceCreated(unused: GL10?, config: EGLConfig?) {
        geometryProgram = Shaders.program(Shaders.GEOMETRY_VERTEX, Shaders.GEOMETRY_FRAGMENT)
        mvpLocation = GLES30.glGetUniformLocation(geometryProgram, "uMvp")
        pointSizeLocation = GLES30.glGetUniformLocation(geometryProgram, "uPointSize")
        geometryDimLocation = GLES30.glGetUniformLocation(geometryProgram, "uDim")
        insetProgram = Shaders.program(Shaders.INSET_VERTEX, Shaders.INSET_FRAGMENT)
        insetDimLocation = GLES30.glGetUniformLocation(insetProgram, "uDim")
        GLES30.glUseProgram(insetProgram)
        listOf("uY", "uU", "uV").forEachIndexed { unit, name ->
            GLES30.glUniform1i(GLES30.glGetUniformLocation(insetProgram, name), unit)
        }

        GLES30.glGenBuffers(buffers.size, buffers, 0)
        GLES30.glGenTextures(textures.size, textures, 0)
        for (texture in textures) {
            GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, texture)
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D, GLES30.GL_TEXTURE_MIN_FILTER, GLES30.GL_LINEAR)
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D, GLES30.GL_TEXTURE_MAG_FILTER, GLES30.GL_LINEAR)
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D, GLES30.GL_TEXTURE_WRAP_S, GLES30.GL_CLAMP_TO_EDGE)
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D, GLES30.GL_TEXTURE_WRAP_T, GLES30.GL_CLAMP_TO_EDGE)
        }
        // Plane rows are tightly packed, whatever their width.
        GLES30.glPixelStorei(GLES30.GL_UNPACK_ALIGNMENT, 1)
        GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)

        val range = FloatArray(2)
        GLES30.glGetFloatv(GLES30.GL_ALIASED_LINE_WIDTH_RANGE, range, 0)
        lineWidth = (PATH_WIDTH_DP * density).coerceIn(range[0], range[1])
        gridLineWidth = (GRID_WIDTH_DP * density).coerceIn(range[0], range[1])

        // A new context has none of the old uploads.
        uploadedFrame = null
        textureWidth = 0
        textureHeight = 0
        uploadedPoints = null
        pointBounds = null
    }

    override fun onSurfaceChanged(unused: GL10?, width: Int, height: Int) {
        viewWidth = width
        viewHeight = height
    }

    override fun onDrawFrame(unused: GL10?) {
        val scene = scene
        val frame = insetFrame
        uploadInset(frame)
        uploadPoints(scene.points)
        val up = scene.worldUp.normalized()
        camera.up = up
        val frustum = frustumCorners(scene)
        // Even when not auto-framing, the camera needs the scene's size for its far plane.
        val bounds = sceneBounds(scene, frustum) ?: DEFAULT_BOUNDS
        camera.frame(bounds.min(), bounds.max())

        GLES30.glDisable(GLES30.GL_SCISSOR_TEST)
        GLES30.glViewport(0, 0, viewWidth, viewHeight)
        clear(BACKGROUND)

        val inset = frame?.let { insetRect(it, scene.rotationDegrees) }?.let(::toGl)
        val full = intArrayOf(0, 0, viewWidth, viewHeight)
        if (frame != null && inset != null && swapped) {
            drawVideo(fit(full, shownAspect(frame, scene.rotationDegrees)), scene.rotationDegrees)
            drawFramed(inset) { drawModel(inset, scene, up, frustum) }
        } else {
            drawModel(full, scene, up, frustum)
            if (inset != null) drawFramed(inset) { drawVideo(inset, scene.rotationDegrees) }
        }
    }

    private fun drawModel(viewport: IntArray, scene: SceneSnapshot, up: Vec3, frustum: List<Vec3>?) {
        GLES30.glViewport(viewport[0], viewport[1], viewport[2], viewport[3])
        val aspect = viewport[2].toFloat() / max(viewport[3], 1)
        val mvp = Mat4.multiply(camera.projection(aspect), camera.view())
        GLES30.glUseProgram(geometryProgram)
        GLES30.glUniformMatrix4fv(mvpLocation, 1, false, mvp, 0)
        GLES30.glUniform1f(geometryDimLocation, if (scene.dimmed) DIMMED else 1f)
        GLES30.glUniform1f(pointSizeLocation, POINT_SIZE_PX)

        GLES30.glEnable(GLES30.GL_BLEND)
        drawLines(GLES30.GL_LINES, gridVertices(scene, up), GRID_COLOR, gridLineWidth)
        GLES30.glDisable(GLES30.GL_BLEND)

        GLES30.glEnable(GLES30.GL_DEPTH_TEST)
        uploadedPoints?.takeIf { it.count > 0 }?.let { drawPoints(it.count) }
        if (scene.path.size >= 6) drawLines(GLES30.GL_LINE_STRIP, scene.path, PATH_COLOR, lineWidth)
        if (frustum != null) drawLines(GLES30.GL_LINES, frustumVertices(frustum), PATH_COLOR, lineWidth)
        GLES30.glDisable(GLES30.GL_DEPTH_TEST)
    }

    private fun drawPoints(count: Int) {
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buffers[POINT_POSITIONS])
        GLES30.glEnableVertexAttribArray(Shaders.POSITION)
        GLES30.glVertexAttribPointer(Shaders.POSITION, 3, GLES30.GL_FLOAT, false, 0, 0)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buffers[POINT_COLORS])
        GLES30.glEnableVertexAttribArray(Shaders.COLOR)
        GLES30.glVertexAttribPointer(Shaders.COLOR, 3, GLES30.GL_UNSIGNED_BYTE, true, 0, 0)
        GLES30.glDrawArrays(GLES30.GL_POINTS, 0, count)
        GLES30.glDisableVertexAttribArray(Shaders.COLOR)
    }

    /** Draws x, y, z [vertices] in one [color]. */
    private fun drawLines(mode: Int, vertices: FloatArray, color: FloatArray, width: Float) {
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buffers[LINES])
        val data = FloatBuffer.wrap(vertices)
        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, vertices.size * 4, data, GLES30.GL_STREAM_DRAW)
        GLES30.glEnableVertexAttribArray(Shaders.POSITION)
        GLES30.glVertexAttribPointer(Shaders.POSITION, 3, GLES30.GL_FLOAT, false, 0, 0)
        GLES30.glDisableVertexAttribArray(Shaders.COLOR)
        GLES30.glVertexAttrib4f(Shaders.COLOR, color[0], color[1], color[2], color[3])
        GLES30.glLineWidth(width)
        GLES30.glDrawArrays(mode, 0, vertices.size / 3)
    }

    /** Draws the video into [viewport], turned clockwise by [rotationDegrees]. */
    private fun drawVideo(viewport: IntArray, rotationDegrees: Int) {
        GLES30.glViewport(viewport[0], viewport[1], viewport[2], viewport[3])
        GLES30.glUseProgram(insetProgram)
        GLES30.glUniform1f(insetDimLocation, if (insetDimmed) DIMMED else 1f)
        for (unit in textures.indices) {
            GLES30.glActiveTexture(GLES30.GL_TEXTURE0 + unit)
            GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, textures[unit])
        }
        GLES30.glActiveTexture(GLES30.GL_TEXTURE0)
        val quad = videoQuad(rotationDegrees)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buffers[QUAD])
        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, quad.size * 4, FloatBuffer.wrap(quad), GLES30.GL_STREAM_DRAW)
        GLES30.glEnableVertexAttribArray(Shaders.POSITION)
        GLES30.glVertexAttribPointer(Shaders.POSITION, 2, GLES30.GL_FLOAT, false, 16, 0)
        GLES30.glEnableVertexAttribArray(Shaders.TEX_COORD)
        GLES30.glVertexAttribPointer(Shaders.TEX_COORD, 2, GLES30.GL_FLOAT, false, 16, 8)
        GLES30.glDrawArrays(GLES30.GL_TRIANGLE_STRIP, 0, 4)
        GLES30.glDisableVertexAttribArray(Shaders.TEX_COORD)
    }

    /** Clears a border around [rect], then runs [draw] clipped to it on a cleared background. */
    private inline fun drawFramed(rect: IntArray, draw: () -> Unit) {
        val border = max(1, (INSET_BORDER_DP * density).roundToInt())
        GLES30.glEnable(GLES30.GL_SCISSOR_TEST)
        GLES30.glScissor(rect[0] - border, rect[1] - border, rect[2] + 2 * border, rect[3] + 2 * border)
        clear(INSET_BORDER)
        GLES30.glScissor(rect[0], rect[1], rect[2], rect[3])
        clear(BACKGROUND)
        draw()
        GLES30.glDisable(GLES30.GL_SCISSOR_TEST)
    }

    private fun clear(color: FloatArray) {
        GLES30.glClearColor(color[0], color[1], color[2], 1f)
        GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)
    }

    private fun uploadInset(frame: I420Frame?) {
        if (frame == null) {
            uploadedFrame = null
            return
        }
        if (frame === uploadedFrame) return
        val allocate = frame.width != textureWidth || frame.height != textureHeight
        uploadPlane(textures[0], frame.y, frame.width, frame.height, allocate)
        uploadPlane(textures[1], frame.u, frame.width / 2, frame.height / 2, allocate)
        uploadPlane(textures[2], frame.v, frame.width / 2, frame.height / 2, allocate)
        textureWidth = frame.width
        textureHeight = frame.height
        uploadedFrame = frame
    }

    private fun uploadPlane(texture: Int, data: ByteArray, width: Int, height: Int, allocate: Boolean) {
        GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, texture)
        val pixels = ByteBuffer.wrap(data)
        val type = GLES30.GL_UNSIGNED_BYTE
        if (allocate) {
            GLES30.glTexImage2D(GLES30.GL_TEXTURE_2D, 0, GLES30.GL_R8, width, height, 0, GLES30.GL_RED, type, pixels)
        } else {
            GLES30.glTexSubImage2D(GLES30.GL_TEXTURE_2D, 0, 0, 0, width, height, GLES30.GL_RED, type, pixels)
        }
    }

    private fun uploadPoints(points: PointSnapshot?) {
        if (points === uploadedPoints) return
        uploadedPoints = points
        pointBounds = null
        if (points == null || points.count == 0) return
        val positions = points.positions.duplicate().also { it.position(0) }
        val colors = points.colors.duplicate().also { it.position(0) }
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buffers[POINT_POSITIONS])
        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, points.count * 12, positions, GLES30.GL_STATIC_DRAW)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buffers[POINT_COLORS])
        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, points.count * 3, colors, GLES30.GL_STATIC_DRAW)
        pointBounds = Bounds().apply {
            for (i in 0 until points.count) {
                include(positions[3 * i].toDouble(), positions[3 * i + 1].toDouble(), positions[3 * i + 2].toDouble())
            }
        }
    }

    /** The current camera's frustum: its apex, then the far corners clockwise from top left; null if there is none. */
    private fun frustumCorners(scene: SceneSnapshot): List<Vec3>? {
        val pose = scene.currentPose ?: return null
        val k = scene.intrinsics ?: return null
        val width = if (scene.imageWidth > 0) scene.imageWidth.toDouble() else 2.0 * k.cx
        val height = if (scene.imageHeight > 0) scene.imageHeight.toDouble() else 2.0 * k.cy
        val depth = FRUSTUM_DEPTH_M
        val corners = listOf(0.0 to 0.0, width to 0.0, width to height, 0.0 to height).map { (u, v) ->
            pose.transform(Vec3((u - k.cx) / k.fx * depth, (v - k.cy) / k.fy * depth, depth))
        }
        return listOf(pose.position) + corners
    }

    /** The frustum's eight edges: apex to each corner, then round the far rectangle. */
    private fun frustumVertices(frustum: List<Vec3>): FloatArray {
        val apex = frustum[0]
        val edges = (1..4).flatMap { listOf(apex, frustum[it]) } +
            (1..4).flatMap { listOf(frustum[it], frustum[it % 4 + 1]) }
        val out = FloatArray(edges.size * 3)
        edges.forEachIndexed { i, p ->
            out[3 * i] = p.x.toFloat()
            out[3 * i + 1] = p.y.toFloat()
            out[3 * i + 2] = p.z.toFloat()
        }
        return out
    }

    /** The box around the points, the path and the frustum; null when there is nothing. */
    private fun sceneBounds(scene: SceneSnapshot, frustum: List<Vec3>?): Bounds? {
        val bounds = Bounds()
        pointBounds?.let { bounds.include(it) }
        val path = scene.path
        for (i in 0 until path.size / 3) {
            bounds.include(path[3 * i].toDouble(), path[3 * i + 1].toDouble(), path[3 * i + 2].toDouble())
        }
        scene.currentPose?.let { bounds.include(it.position) }
        frustum?.forEach { bounds.include(it) }
        return bounds.takeUnless { it.isEmpty }
    }

    /**
     * 10 x 10 m of 1 m squares, perpendicular to [up], under the camera's target (snapped to whole
     * metres, so the lines don't slide as the target moves).
     *
     * Each line goes in 1 m pieces: some GL drivers (the emulator's, for one) drop a whole wide line
     * when one end is behind the eye, which happens whenever the camera is over the grid.
     */
    private fun gridVertices(scene: SceneSnapshot, up: Vec3): FloatArray {
        val (e1, e2) = perpendicularAxes(up)
        val target = camera.target
        val centre = e1 * Math.round(target.dot(e1)).toDouble() + e2 * Math.round(target.dot(e2)).toDouble() +
            up * floorHeight(scene, up)
        val half = GRID_HALF_LINES
        val out = FloatArray((2 * half + 1) * (2 * half) * 4 * 3)
        var n = 0
        fun put(p: Vec3) {
            out[n++] = p.x.toFloat()
            out[n++] = p.y.toFloat()
            out[n++] = p.z.toFloat()
        }
        for (i in -half..half) {
            val across = i * GRID_SPACING_M
            for (j in -half until half) {
                val from = j * GRID_SPACING_M
                val to = from + GRID_SPACING_M
                put(centre + e1 * across + e2 * from)
                put(centre + e1 * across + e2 * to)
                put(centre + e2 * across + e1 * from)
                put(centre + e2 * across + e1 * to)
            }
        }
        return out
    }

    /**
     * The grid's height along [up]: the 2nd percentile of the points' heights, so a few stray points
     * below the floor don't drag it down; without points, 1.5 m below the camera (or the view's target).
     */
    private fun floorHeight(scene: SceneSnapshot, up: Vec3): Double {
        val points = uploadedPoints?.takeIf { it.count > 0 }
            ?: return (scene.currentPose?.position ?: camera.target).dot(up) - FLOOR_BELOW_CAMERA_M
        if (points !== floorPoints || up != floorUp) {
            val positions = points.positions
            val step = max(1, points.count / FLOOR_SAMPLES)
            val heights = DoubleArray((points.count + step - 1) / step) { s ->
                val i = s * step
                positions[3 * i] * up.x + positions[3 * i + 1] * up.y + positions[3 * i + 2] * up.z
            }
            heights.sort()
            pointsFloor = heights[(heights.size - 1) * FLOOR_PERCENTILE / 100]
            floorPoints = points
            floorUp = up
        }
        return pointsFloor
    }

    /** At (12 dp, 52 dp) inside the system bars, 34% of the view's width, at the video's shape as displayed. */
    private fun insetRect(frame: I420Frame, rotationDegrees: Int): RectF? {
        val width = viewWidth
        if (width == 0 || frame.width == 0 || frame.height == 0) return null
        val left = safeLeft + INSET_LEFT_DP * density
        val top = safeTop + INSET_TOP_DP * density
        val insetWidth = width * INSET_WIDTH_FRACTION
        return RectF(left, top, left + insetWidth, top + insetWidth / shownAspect(frame, rotationDegrees))
    }

    /** The video's width over its height once turned for display. */
    private fun shownAspect(frame: I420Frame, rotationDegrees: Int): Float =
        if (rotationDegrees % 180 == 0) frame.width.toFloat() / frame.height else frame.height.toFloat() / frame.width

    /** [rect] in view pixels (origin top left) as GL's x, y, width, height (origin bottom left). */
    private fun toGl(rect: RectF): IntArray {
        val left = rect.left.roundToInt()
        val width = rect.width().roundToInt()
        val height = rect.height().roundToInt()
        return intArrayOf(left, viewHeight - rect.top.roundToInt() - height, width, height)
    }

    /** The largest rectangle of [aspect] (width / height) centred in [area]. */
    private fun fit(area: IntArray, aspect: Float): IntArray {
        val width = min(area[2].toFloat(), area[3] * aspect)
        val height = width / aspect
        return intArrayOf(
            area[0] + ((area[2] - width) / 2).roundToInt(),
            area[1] + ((area[3] - height) / 2).roundToInt(),
            width.roundToInt(),
            height.roundToInt(),
        )
    }

    /** An axis-aligned box that grows to hold what is included. */
    private class Bounds {
        private val low = doubleArrayOf(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE)
        private val high = doubleArrayOf(-Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE)

        val isEmpty: Boolean get() = low[0] > high[0]

        fun include(x: Double, y: Double, z: Double) {
            low[0] = min(low[0], x)
            low[1] = min(low[1], y)
            low[2] = min(low[2], z)
            high[0] = max(high[0], x)
            high[1] = max(high[1], y)
            high[2] = max(high[2], z)
        }

        fun include(p: Vec3) = include(p.x, p.y, p.z)

        fun include(other: Bounds) {
            if (other.isEmpty) return
            include(other.min())
            include(other.max())
        }

        fun min() = Vec3(low[0], low[1], low[2])

        fun max() = Vec3(high[0], high[1], high[2])
    }

    private companion object {
        // Buffer slots.
        const val POINT_POSITIONS = 0
        const val POINT_COLORS = 1
        const val LINES = 2
        const val QUAD = 3

        const val POINT_SIZE_PX = 3f
        const val PATH_WIDTH_DP = 2f
        const val GRID_WIDTH_DP = 1f
        const val DIMMED = 0.45f
        const val FRUSTUM_DEPTH_M = 0.3
        const val GRID_HALF_LINES = 5
        const val GRID_SPACING_M = 1.0
        const val FLOOR_BELOW_CAMERA_M = 1.5
        const val FLOOR_PERCENTILE = 2
        const val FLOOR_SAMPLES = 20_000
        const val INSET_LEFT_DP = 12f
        const val INSET_TOP_DP = 52f
        const val INSET_WIDTH_FRACTION = 0.34f
        const val INSET_BORDER_DP = 1f

        val BACKGROUND = floatArrayOf(0x0B / 255f, 0x0E / 255f, 0x12 / 255f)
        val INSET_BORDER = floatArrayOf(0.6f, 0.61f, 0.63f)
        val PATH_COLOR = floatArrayOf(0x4C / 255f, 0xC3 / 255f, 0xFF / 255f, 1f)
        val GRID_COLOR = floatArrayOf(1f, 1f, 1f, 0.12f)

        /** What the camera frames while there is nothing to show: a 4 m cube at the origin. */
        val DEFAULT_BOUNDS = Bounds().apply {
            include(-2.0, -2.0, -2.0)
            include(2.0, 2.0, 2.0)
        }

        /**
         * A quad filling the viewport as x, y, s, t (triangle strip: top left, bottom left, top right,
         * bottom right), with the texture turned clockwise by [rotationDegrees]. Texture row 0 is the
         * image's top row.
         */
        fun videoQuad(rotationDegrees: Int): FloatArray {
            // The image's corners clockwise from top left, and the screen's in the same order.
            val imageCorners = arrayOf(
                floatArrayOf(0f, 0f), floatArrayOf(1f, 0f), floatArrayOf(1f, 1f), floatArrayOf(0f, 1f),
            )
            val screenCorners = arrayOf(
                floatArrayOf(-1f, 1f), floatArrayOf(1f, 1f), floatArrayOf(1f, -1f), floatArrayOf(-1f, -1f),
            )
            val quarterTurns = Math.floorMod(rotationDegrees / 90, 4)
            // Turning clockwise by k quarters puts image corner i - k at screen corner i.
            val stripOrder = intArrayOf(0, 3, 1, 2)
            return FloatArray(16).also { out ->
                stripOrder.forEachIndexed { n, corner ->
                    val texture = imageCorners[Math.floorMod(corner - quarterTurns, 4)]
                    out[4 * n] = screenCorners[corner][0]
                    out[4 * n + 1] = screenCorners[corner][1]
                    out[4 * n + 2] = texture[0]
                    out[4 * n + 3] = texture[1]
                }
            }
        }
    }
}
