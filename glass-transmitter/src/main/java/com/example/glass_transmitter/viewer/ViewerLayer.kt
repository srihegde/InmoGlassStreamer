package com.example.glass_transmitter.viewer

import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.text.SpannableString
import android.text.Spanned
import android.text.style.UnderlineSpan
import android.util.Log
import android.view.View
import android.view.ViewGroup
import android.widget.TextView
import com.example.glass_transmitter.R
import com.example.glass_transmitter.ar.ArSessionPort
import com.example.glass_transmitter.ar.FrameSteps
import com.example.glass_transmitter.ar.isZero
import com.example.streamcore.ModelState
import com.example.streamcore.StreamMessage
import com.example.streamcore.model.PointCloudCodec
import java.util.Locale
import java.util.concurrent.atomic.AtomicInteger

/**
 * The AR viewer: a full-screen layer inside MainActivity (so the phone link survives), holding the
 * [GLSurfaceView], the HUD text at the top and bottom, the head-tracking [session] and the
 * [ViewerController]. It opens when a model starts arriving ([showReceiving]; tracking starts then, so it
 * has settled by the time the model is whole), shows the model with [show], and ends with [close], which
 * also ends the tracking session.
 *
 * Inmo's tracking service aborts if a session starts while camera 0 is open, so a session is only
 * created while [trackingPermit] allows it: no capture runs and camera 0 has really closed. Just after a
 * capture stops the camera is still closing, so the viewer opens and tries again every [RETRY_MS] for up
 * to [CameraCloseWait.LIMIT_NS]; a model that arrives meanwhile waits on the receiving screen. After that
 * the model is refused with FAILED("Glasses are capturing"). The caller closes the viewer before a
 * capture opens the camera.
 *
 * Head pose: a poller thread reads `viewMatrix()` (a binder call of about 4 ms that sometimes takes
 * 15–30 ms while 100k points render) and keeps the newest; the render thread reads that without blocking. Each frame the render thread decides, via
 * [TrackingGate], whether tracking can be trusted: if not, the model is hidden, the HUD says "Tracking
 * lost" and [ModelState.TRACKING_LOST] is sent once; on recovery the current mode's status is sent again.
 * Statuses and [StreamMessage.ViewerStats] (once a second while a model is shown) go to [send].
 *
 * Main thread, except where noted. The controller and what goes with it are shared with the render
 * thread under [lock].
 */
class ViewerLayer(
    private val container: ViewGroup,
    private val hudTop: TextView,
    private val hudBottom: TextView,
    private val session: ArSessionPort,
    private val trackingPermit: () -> TrackingPermit,
    private val send: (StreamMessage) -> Unit,
    private val onOpenChanged: () -> Unit,
    private val debugLog: Boolean = false,
) : PointCloudRenderer.Scene {

    private enum class SessionState { NONE, RUNNING, UNAVAILABLE }

    private enum class Screen { RECEIVING, FAILED, UNAVAILABLE, MODEL }

    /** What the HUD shows while a model is up; computed on the render thread. */
    private data class Hud(val lost: Boolean, val mode: ViewerMode, val selected: AdjustValue)

    private val context = container.context
    private val handler = Handler(Looper.getMainLooper())
    private var glView: GLSurfaceView? = null
    private var renderer: PointCloudRenderer? = null
    private var sessionState = SessionState.NONE
    private var poller: Poller? = null
    private var screen = Screen.RECEIVING
    private var statsSinceNs = 0L
    private val closeWait = CameraCloseWait()

    /** A model (and its skipGate) that arrived while camera 0 was still closing; shown once tracking starts. */
    private var pendingModel: Pair<ReceivedModel, Boolean>? = null
    private val retrySession = Runnable { onRetrySession() }

    // Written by the poller, read by the render and main threads.
    @Volatile private var latestView = FloatArray(16)
    @Volatile private var projection: FloatArray? = null
    private val pollStats = PollStats()

    // Render thread to main thread.
    private val framesDrawn = AtomicInteger()
    @Volatile private var pointsDrawn = 0
    private val frameSteps = FrameSteps()

    // Guarded by lock.
    private val lock = Any()
    private var controller: ViewerController? = null
    private var fit: ModelFit? = null
    private var transferId = ""
    private var payloadBytes = 0
    private var gate = TrackingGate()
    private var skipGate = false
    private var trackingReported: Boolean? = null
    private var lastHud: Hud? = null

    var isOpen = false
        private set

    /** Open and showing a transfer's progress (not a whole model waiting for camera 0 to close). */
    val isReceiving: Boolean
        get() = isOpen && screen == Screen.RECEIVING && pendingModel == null

    private val sendStats = object : Runnable {
        override fun run() {
            tickStats()
            handler.postDelayed(this, STATS_INTERVAL_MS)
        }
    }

    /** A model is arriving: opens the viewer and starts tracking, with the progress. Not during a capture. */
    fun showReceiving(percent: Int) {
        if (!isOpen && trackingPermit() == TrackingPermit.CAPTURING) return
        open()
        // A new transfer replaces a model still waiting for the camera to close.
        pendingModel = null
        // A new transfer tries head tracking again if it was unavailable last time.
        if (sessionState == SessionState.UNAVAILABLE && screen != Screen.RECEIVING) sessionState = SessionState.NONE
        ensureSession()
        if (screen != Screen.RECEIVING) dropModel()
        screen = Screen.RECEIVING
        setHud(context.getString(R.string.viewer_receiving, percent), "")
    }

    /**
     * Shows [m] in Look mode, replacing any model shown. While camera 0 is still closing it waits (see the
     * class notes). Refused while a capture runs, or if the camera doesn't close in time: FAILED("Glasses
     * are capturing") is sent and the viewer closes.
     * [skipGate] (debug builds only) trusts tracking without waiting for it to settle.
     */
    fun show(m: ReceivedModel, skipGate: Boolean = false) {
        pendingModel = null
        val bytes = m.model.pointCount * PointCloudCodec.BYTES_PER_POINT
        if (trackingPermit() == TrackingPermit.CAPTURING) {
            refuse(m)
            return
        }
        open()
        when (ensureSession()) {
            CameraCloseWait.Step.WAIT -> {
                // No model is shown without tracking; the receiving screen stays up meanwhile.
                pendingModel = m to skipGate
                screen = Screen.RECEIVING
                setHud(context.getString(R.string.viewer_receiving, 100), "")
                return
            }
            CameraCloseWait.Step.GIVE_UP -> {
                refuse(m)
                return
            }
            CameraCloseWait.Step.START -> Unit
        }
        dropModel()
        if (sessionState == SessionState.UNAVAILABLE) {
            screen = Screen.UNAVAILABLE
            setHud(context.getString(R.string.viewer_tracking_unavailable), "")
            send(StreamMessage.ModelStatus(m.transferId, ModelState.FAILED, bytes, now(), context.getString(R.string.viewer_tracking_unavailable)))
            return
        }
        screen = Screen.MODEL
        setHud("", "")
        renderer?.setModel(m.model)
        val modelFit = ModelFit.of(m)
        synchronized(lock) {
            transferId = m.transferId
            payloadBytes = bytes
            fit = modelFit
            trackingReported = null
            lastHud = null
            if (skipGate) {
                this.skipGate = true
                gate = TrackingGate(skip = true)
            }
            controller = ViewerController(modelFit, INMO_UP, ::onControllerStatus)
        }
        Log.i(TAG, "Showing model ${m.transferId}: ${m.model.pointCount} points from ${m.sourceName}" + if (skipGate) " (tracking gate skipped)" else "")
    }

    /** The transfer failed: shows [text] and stops tracking until the next send. Not during a capture. */
    fun showFailed(text: String) {
        if (!isOpen && trackingPermit() == TrackingPermit.CAPTURING) return
        open()
        stopWaiting()
        dropModel()
        closeSession()
        screen = Screen.FAILED
        setHud(text, "")
    }

    /** A touchpad gesture. Two-finger long press closes; the rest go to the controller once tracking is trusted. */
    fun onGesture(g: Gesture) {
        if (!isOpen) return
        if (g == Gesture.TWO_FINGER_LONG_PRESS) {
            Log.i(TAG, "Closed by gesture")
            close()
            return
        }
        synchronized(lock) {
            val c = controller ?: return
            if (trackingReported != true) return
            val view = usableView(latestView) ?: return
            val (head, gaze) = headFromView(view)
            c.onGesture(g, head, gaze)
        }
    }

    /** Closes the viewer: CLOSED is sent if a model was shown, and the tracking session ends. */
    fun close() {
        if (!isOpen) return
        stopWaiting()
        dropModel()
        closeSession()
        glView?.let {
            it.onPause()
            container.removeView(it)
        }
        glView = null
        renderer = null
        container.visibility = View.GONE
        setHud("", "")
        isOpen = false
        handler.removeCallbacks(sendStats)
        onOpenChanged()
    }

    /**
     * The activity resumed or paused (e.g. under Inmo's Control Center): only drawing and polling stop and
     * restart. The session stays up, since pausing it takes about 1 s; the activity's onStop closes it.
     */
    fun onResume() {
        val view = glView ?: return
        view.onResume()
        if (sessionState == SessionState.RUNNING) startPolling()
    }

    fun onPause() {
        val view = glView ?: return
        stopPolling()
        view.onPause()
    }

    // Render thread.
    override fun nextFrame(): PointCloudRenderer.Frame? {
        val now = now()
        val polled = latestView
        if (debugLog && !isZero(polled)) frameSteps.record(polled, SystemClock.elapsedRealtimeNanos() - now)
        synchronized(lock) {
            val view = usableView(polled) ?: polled
            val ok = gate.onView(view, now)
            val c = controller ?: return null
            val modelFit = fit ?: return null
            if (ok != trackingReported) {
                trackingReported = ok
                sendStatus(if (ok) modeStatus(c) else ModelState.TRACKING_LOST)
            }
            postHud(Hud(lost = !ok, mode = c.mode, selected = c.selected))
            if (!ok) return null
            val proj = projection ?: if (skipGate) FALLBACK_PROJECTION else return null
            val (head, gaze) = headFromView(view)
            val looking = c.mode == ViewerMode.LOOK
            val placement = (if (looking) c.preview(head, gaze) else c.placement) ?: return null
            return PointCloudRenderer.Frame(
                view = view,
                projection = proj,
                model = placement.modelMatrix(modelFit, INMO_UP),
                alpha = if (looking) PREVIEW_ALPHA else 1f,
                reticle = looking,
            )
        }
    }

    // Render thread.
    override fun onFrameDrawn(points: Int) {
        framesDrawn.incrementAndGet()
        pointsDrawn = points
    }

    private fun open() {
        if (isOpen) return
        isOpen = true
        container.visibility = View.VISIBLE
        val r = PointCloudRenderer(this)
        val view = GLSurfaceView(context).apply {
            setEGLContextClientVersion(2)
            preserveEGLContextOnPause = true
            setRenderer(r)
        }
        // Behind the HUD text.
        container.addView(view, 0, ViewGroup.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT))
        glView = view
        renderer = r
        framesDrawn.set(0)
        statsSinceNs = now()
        handler.postDelayed(sendStats, STATS_INTERVAL_MS)
        onOpenChanged()
    }

    /**
     * Starts tracking unless it runs already (START, also when it was unavailable). While camera 0 is still
     * closing, tries again shortly (WAIT), for a bounded time; GIVE_UP during a capture or once that has run out.
     */
    private fun ensureSession(): CameraCloseWait.Step {
        if (sessionState != SessionState.NONE) return CameraCloseWait.Step.START
        val permit = trackingPermit()
        val wasWaiting = closeWait.waiting
        when (val step = closeWait.next(permit, now())) {
            CameraCloseWait.Step.WAIT -> {
                if (!wasWaiting) Log.i(TAG, "Head tracking waits for camera 0 to close")
                handler.removeCallbacks(retrySession)
                handler.postDelayed(retrySession, RETRY_MS)
                return step
            }
            CameraCloseWait.Step.GIVE_UP -> {
                Log.w(TAG, "Not starting head tracking: camera 0 is in use ($permit)")
                return step
            }
            CameraCloseWait.Step.START -> if (wasWaiting) Log.i(TAG, "Camera 0 closed: head tracking starts")
        }
        val created = try {
            session.create()
        } catch (e: RuntimeException) {
            Log.w(TAG, "create() threw", e)
            false
        }
        Log.i(TAG, "create() returned $created")
        if (!created) {
            session.destroy()
            sessionState = SessionState.UNAVAILABLE
            return CameraCloseWait.Step.START
        }
        latestView = FloatArray(16)
        projection = null
        synchronized(lock) {
            gate = TrackingGate()
            skipGate = false
        }
        session.resume()
        sessionState = SessionState.RUNNING
        startPolling()
        return CameraCloseWait.Step.START
    }

    /** While receiving: tries to start tracking again, then shows or refuses a model that was waiting for it. */
    private fun onRetrySession() {
        if (!isOpen || screen != Screen.RECEIVING || sessionState != SessionState.NONE) return
        val step = ensureSession()
        val (m, skipGate) = pendingModel ?: return
        when (step) {
            CameraCloseWait.Step.START -> show(m, skipGate)
            CameraCloseWait.Step.GIVE_UP -> {
                pendingModel = null
                refuse(m)
            }
            CameraCloseWait.Step.WAIT -> Unit
        }
    }

    /** Stops waiting for camera 0 to close, dropping a model that was waiting. */
    private fun stopWaiting() {
        handler.removeCallbacks(retrySession)
        pendingModel = null
        closeWait.reset()
    }

    /** [m] can't be shown because camera 0 is in use: the phone hears FAILED and the viewer closes. */
    private fun refuse(m: ReceivedModel) {
        Log.w(TAG, "Not showing model ${m.transferId}: camera 0 is in use")
        val bytes = m.model.pointCount * PointCloudCodec.BYTES_PER_POINT
        send(StreamMessage.ModelStatus(m.transferId, ModelState.FAILED, bytes, now(), REASON_CAPTURING))
        close()
    }

    private fun closeSession() {
        if (sessionState == SessionState.RUNNING) {
            stopPolling()
            // About 1 s on the device: the service closes camera 1 (released ~240 ms in) before pause()
            // returns, so a capture may open camera 0 once this is done.
            session.pause()
            session.destroy()
            Log.i(TAG, "Tracking session ended")
        }
        sessionState = SessionState.NONE
    }

    /** Discards the model shown, if any; CLOSED goes to the phone for it. */
    private fun dropModel() {
        renderer?.setModel(null)
        synchronized(lock) {
            controller?.close()
            controller = null
            fit = null
        }
    }

    // Under lock.
    private fun onControllerStatus(state: ModelState) {
        // While tracking isn't trusted the phone has been told TRACKING_LOST; the mode's status follows on recovery.
        if (state == ModelState.CLOSED || trackingReported == true) sendStatus(state)
    }

    // Under lock.
    private fun sendStatus(state: ModelState) {
        send(StreamMessage.ModelStatus(transferId, state, payloadBytes, now(), ""))
    }

    private fun modeStatus(c: ViewerController) = if (c.mode == ViewerMode.LOCKED) ModelState.PLACED else ModelState.PLACING

    /** [view] if usable; in debug skip-gate mode, the identity stands in for a view that isn't. */
    private fun usableView(view: FloatArray): FloatArray? = when {
        isUsableView(view) -> view
        skipGate -> IDENTITY
        else -> null
    }

    // Render thread, under lock.
    private fun postHud(hud: Hud) {
        if (hud == lastHud) return
        lastHud = hud
        handler.post { if (isOpen && screen == Screen.MODEL) applyHud(hud) }
    }

    private fun applyHud(hud: Hud) {
        when {
            hud.lost -> setHud(context.getString(R.string.viewer_tracking_lost), "")
            hud.mode == ViewerMode.LOOK -> setHud(
                context.getString(R.string.viewer_look),
                context.getString(R.string.viewer_distance, Placement.PREVIEW_DISTANCE_M),
            )
            hud.mode == ViewerMode.ADJUST -> setHud(adjustText(hud.selected), context.getString(R.string.viewer_adjust_hint))
            else -> setHud("", "")
        }
    }

    /** "ADJUST · Height · Distance · Turn · Size" with [selected]'s word underlined. */
    private fun adjustText(selected: AdjustValue): CharSequence {
        val text = context.getString(R.string.viewer_adjust)
        val words = text.split(ADJUST_SEPARATOR)
        val index = selected.ordinal + 1
        if (words.size != AdjustValue.values().size + 1) return text
        val start = words.take(index).sumOf { it.length + ADJUST_SEPARATOR.length }
        return SpannableString(text).apply {
            setSpan(UnderlineSpan(), start, start + words[index].length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
        }
    }

    private fun setHud(top: CharSequence, bottom: CharSequence) {
        if (hudTop.text.toString() != top.toString() || top is Spanned) hudTop.text = top
        if (hudBottom.text.toString() != bottom.toString()) hudBottom.text = bottom
    }

    /** Once a second while open: ViewerStats while a model is shown, and in debug builds a log line. */
    private fun tickStats() {
        val now = now()
        val seconds = (now - statsSinceNs) / NANOS_PER_SECOND.toDouble()
        statsSinceNs = now
        val fps = (framesDrawn.getAndSet(0) / seconds).toFloat()
        val points = pointsDrawn
        val (id, showing, tracking) = synchronized(lock) { Triple(transferId, controller != null, trackingReported) }
        if (showing) send(StreamMessage.ViewerStats(id, now, fps, points))
        if (debugLog) {
            Log.i(
                TAG,
                String.format(
                    Locale.ROOT, "stats fps=%.1f points=%d tracking=%s frames=%s polls=%s",
                    fps, points, tracking, frameSteps.drain(), pollStats.drain(seconds),
                ),
            )
        }
    }

    private fun startPolling() {
        if (poller != null) return
        poller = Poller().apply { start() }
    }

    private fun stopPolling() {
        val running = poller ?: return
        poller = null
        running.running = false
        running.interrupt()
        try {
            running.join(JOIN_TIMEOUT_MS)
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    /** Reads the view matrix off the render thread and keeps the newest; fetches the projection once. */
    private inner class Poller : Thread("viewer-pose") {
        @Volatile var running = true

        override fun run() {
            var last = FloatArray(16)
            while (running) {
                val start = SystemClock.elapsedRealtimeNanos()
                val view = session.viewMatrix()
                val callNs = SystemClock.elapsedRealtimeNanos() - start
                val changed = !view.contentEquals(last)
                if (changed) {
                    last = view.copyOf()
                    latestView = last
                }
                pollStats.record(callNs, changed)
                if (projection == null && !isZero(view)) {
                    session.projection(WIDTH, HEIGHT, NEAR, FAR).takeUnless(::isZero)?.let { projection = it }
                }
                try {
                    sleep(POLL_INTERVAL_MS)
                } catch (e: InterruptedException) {
                    return
                }
            }
        }
    }

    /** The poller's calls, drained once a second as `[polls/s,new/s,meanMs,maxMs]`. */
    private class PollStats {
        private var polls = 0
        private var changed = 0
        private var sumNs = 0L
        private var maxNs = 0L

        @Synchronized
        fun record(callNs: Long, isNew: Boolean) {
            polls++
            if (isNew) changed++
            sumNs += callNs
            maxNs = maxOf(maxNs, callNs)
        }

        @Synchronized
        fun drain(seconds: Double): String {
            val text = String.format(
                Locale.ROOT, "[%.1f,%.1f,%.2f,%.2f]",
                polls / seconds, changed / seconds, if (polls > 0) sumNs / 1e6 / polls else 0.0, maxNs / 1e6,
            )
            polls = 0
            changed = 0
            sumNs = 0L
            maxNs = 0L
            return text
        }
    }

    companion object {
        const val TAG = "ArViewer"

        /** FAILED's reason when a model can't be shown because camera 0 is in use (for the phone; not shown on the glasses). */
        const val REASON_CAPTURING = "Glasses are capturing"

        /** Up in the view matrix's world (P3 Task 1 notes, 3(c)): gravity is −Y. */
        val INMO_UP = Vec3f(0f, 1f, 0f)

        private const val PREVIEW_ALPHA = 0.45f
        private const val WIDTH = 640
        private const val HEIGHT = 400
        private const val NEAR = 0.05f
        private const val FAR = 50f
        private const val POLL_INTERVAL_MS = 1L
        private const val RETRY_MS = 100L
        private const val JOIN_TIMEOUT_MS = 500L
        private const val STATS_INTERVAL_MS = 1_000L
        private const val NANOS_PER_SECOND = 1_000_000_000L
        private const val ADJUST_SEPARATOR = " · "
        private val IDENTITY = Mat4.identity()

        /** Debug skip-gate only, before the service's projection arrives: the same 13.40° × 16:10 frustum. */
        private val FALLBACK_PROJECTION = FloatArray(16).also {
            Matrix.perspectiveM(it, 0, 13.40f, WIDTH.toFloat() / HEIGHT, NEAR, FAR)
        }

        private fun now() = SystemClock.elapsedRealtimeNanos()
    }
}
