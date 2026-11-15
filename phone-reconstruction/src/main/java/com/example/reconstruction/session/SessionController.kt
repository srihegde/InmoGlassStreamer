package com.example.reconstruction.session

import com.example.reconstruction.input.InputStatus
import com.example.reconstruction.tracking.FusionGate

/** Where a capture is: waiting to start, running, paused, or finished and showing its model. */
enum class Phase { READY, CAPTURING, PAUSED, DONE }

/**
 * Everything the screen needs to know about the session. [inputLost], [trackingLost] and
 * [keyframesFailing] are only ever true while CAPTURING or PAUSED. [elapsedMs] is capture time only,
 * as of the last [SessionController.tick]. [cameraError] is why the glasses' camera didn't start: in
 * READY after [SessionController.startFailed], until the next Start, or in PAUSED after
 * [SessionController.cameraStopped], until Resume; the input going away clears it too. [trackerError] is
 * why the phone's tracker couldn't open: in READY after [SessionController.trackerFailed], cleared the
 * same way as a camera error that came at Start. [fusionGate] is
 * whether the phone's tracker lets poses into the model, during a capture that tracks on the phone
 * (see [com.example.reconstruction.tracking.TrackingPolicy]); null otherwise. The screen's tracking
 * banners follow it; with camera-only tracking, [measuringScale] says, while the gate is WAITING_INIT,
 * that the map is tracked and its depth scale is being measured. [fusionStopped] says the gate is
 * PAUSED_NEW_MAP for good: fusion can never resume in this capture. [recordOnly] is a capture that only streams and logs (see
 * [SessionController.startRecordOnly]), from its start until New capture or a failed start.
 * [loggingStopped] says the run's log stopped for lack of space, from then until the next capture.
 */
data class SessionState(
    val phase: Phase,
    val input: InputStatus,
    val inputLost: Boolean,
    val trackingLost: Boolean,
    val elapsedMs: Long,
    val modelFull: Boolean,
    val keyframesFailing: Boolean = false,
    val cameraError: String? = null,
    val fusionGate: FusionGate? = null,
    val measuringScale: Boolean = false,
    val fusionStopped: Boolean = false,
    val trackerError: String? = null,
    val recordOnly: Boolean = false,
    val loggingStopped: Boolean = false,
) {
    /** Start is offered only when the input sends everything a reconstruction needs. */
    val canStart: Boolean get() = phase == Phase.READY && input == InputStatus.READY

    val settingsEnabled: Boolean get() = phase == Phase.READY || phase == Phase.DONE

    /** Frames and poses are fed to the reconstruction only in this state. */
    val processingFrames: Boolean get() = phase == Phase.CAPTURING && !inputLost
}

/**
 * The capture's phase and status flags. Every call that changes [state] calls [onChange] straight
 * away, once; a call that changes nothing doesn't. [clock] is in milliseconds.
 *
 * [logging] is whether Logging is on, which Record only needs.
 *
 * Not thread-safe: call it from the main thread only, and report input and tracking changes to it
 * from there.
 */
class SessionController(
    private val clock: () -> Long,
    private val autostart: Boolean,
    private val logging: () -> Boolean = { false },
    private val onChange: (SessionState) -> Unit,
) {
    var state = SessionState(Phase.READY, InputStatus.DISCONNECTED, false, false, 0, false)
        private set

    /** Called after [stop] (or an autostart session's input closing) has moved the state to DONE. */
    var onStopRequested: (() -> Unit)? = null

    private var elapsedBeforeMs = 0L // capture time before the current stretch of CAPTURING
    private var stretchStartMs = 0L // when the current stretch began; only meaningful while CAPTURING

    /**
     * Record only is offered with Logging on, in READY, while any input is connected: it needs no
     * calibration, no poses and no depth model, which is how the first calibration recording is made.
     */
    val canRecordOnly: Boolean
        get() = logging() && state.phase == Phase.READY && state.input != InputStatus.DISCONNECTED

    /** Starts the capture. False, and nothing happens, unless [SessionState.canStart]. */
    fun start(): Boolean {
        if (!state.canStart) return false
        begin(recordOnly = false)
        return true
    }

    /**
     * Starts a capture that only streams and logs: no tracking, depth, fusion or model. False, and
     * nothing happens, unless [canRecordOnly].
     */
    fun startRecordOnly(): Boolean {
        if (!canRecordOnly) return false
        begin(recordOnly = true)
        return true
    }

    /**
     * The glasses' camera didn't start, for [reason]: CAPTURING or PAUSED goes back to READY, as if
     * Start hadn't been pressed, and [SessionState.cameraError] says why. Does nothing in READY or DONE.
     */
    fun startFailed(reason: String) {
        if (state.phase != Phase.CAPTURING && state.phase != Phase.PAUSED) return
        elapsedBeforeMs = 0
        commit(
            state.copy(
                phase = Phase.READY, inputLost = false, trackingLost = false, keyframesFailing = false,
                elapsedMs = 0, modelFull = false, cameraError = reason, fusionGate = null, measuringScale = false, fusionStopped = false, trackerError = null,
                recordOnly = false, loggingStopped = false,
            ),
        )
    }

    /**
     * The phone's tracker couldn't open, for [reason]: CAPTURING or PAUSED goes back to READY, as if Start
     * hadn't been pressed, and [SessionState.trackerError] says why. Does nothing in READY or DONE.
     */
    fun trackerFailed(reason: String) {
        if (state.phase != Phase.CAPTURING && state.phase != Phase.PAUSED) return
        elapsedBeforeMs = 0
        commit(
            state.copy(
                phase = Phase.READY, inputLost = false, trackingLost = false, keyframesFailing = false,
                elapsedMs = 0, modelFull = false, cameraError = null, fusionGate = null, measuringScale = false, fusionStopped = false, trackerError = reason,
                recordOnly = false, loggingStopped = false,
            ),
        )
    }

    fun pause() {
        if (state.phase != Phase.CAPTURING) return
        commit(state.copy(phase = Phase.PAUSED, elapsedMs = foldStretch()))
    }

    /** PAUSED to CAPTURING, clearing [SessionState.cameraError]: Resume starts the glasses' camera again. */
    fun resume() {
        if (state.phase != Phase.PAUSED) return
        stretchStartMs = clock()
        commit(state.copy(phase = Phase.CAPTURING, cameraError = null))
    }

    /**
     * The glasses' camera stopped during the capture, for [reason]: CAPTURING pauses, keeping the model,
     * and [SessionState.cameraError] says why until Resume. While PAUSED only the reason changes. With
     * autostart nobody would press Resume, so the capture ends instead. Does nothing in READY or DONE.
     */
    fun cameraStopped(reason: String) {
        if (autostart) return finish(state)
        when (state.phase) {
            Phase.CAPTURING -> commit(state.copy(phase = Phase.PAUSED, elapsedMs = foldStretch(), cameraError = reason))
            Phase.PAUSED -> commit(state.copy(cameraError = reason))
            Phase.READY, Phase.DONE -> Unit
        }
    }

    /** CAPTURING or PAUSED to DONE, then calls [onStopRequested]. Does nothing in READY or DONE. */
    fun stop() = finish(state)

    /** DONE to READY with the elapsed time, the model-full flag and the capture's kind cleared. */
    fun newCapture() {
        if (state.phase != Phase.DONE) return
        elapsedBeforeMs = 0
        commit(state.copy(phase = Phase.READY, elapsedMs = 0, modelFull = false, recordOnly = false, loggingStopped = false))
    }

    /** The app left the screen: a running capture pauses. */
    fun appBackgrounded() = pause()

    /**
     * DISCONNECTED during a capture sets [SessionState.inputLost] and the capture carries on, waiting
     * for the input to return. With autostart there is no one to press Stop, so the capture ends instead.
     * DISCONNECTED also clears [SessionState.cameraError] and [SessionState.trackerError]: they were about
     * an input that has gone.
     */
    fun inputChanged(status: InputStatus) {
        val disconnected = status == InputStatus.DISCONNECTED
        val active = state.phase == Phase.CAPTURING || state.phase == Phase.PAUSED
        val lost = disconnected && active
        val cameraError = if (disconnected) null else state.cameraError
        val trackerError = if (disconnected) null else state.trackerError
        if (lost && autostart) {
            finish(state.copy(input = status, cameraError = cameraError, trackerError = trackerError))
        } else {
            commit(state.copy(input = status, inputLost = lost, cameraError = cameraError, trackerError = trackerError))
        }
    }

    /** With autostart on, the first frame with a pose starts the capture, if it can start. */
    fun firstPosedFrame() {
        if (autostart) start()
    }

    /** Whether tracking has been lost long enough to warn (see [TrackingMonitor]). Ignored outside a capture. */
    fun trackingChanged(lost: Boolean) {
        if (state.phase != Phase.CAPTURING && state.phase != Phase.PAUSED) return
        commit(state.copy(trackingLost = lost))
    }

    /**
     * The phone's tracker has a new [gate], [forGood] if it can never open again (see
     * [SessionState.fusionStopped]). Its pauses also count as tracking lost, for the chip (the gate pauses
     * fusion at once, so there is no wait as with [trackingChanged]). Ignored outside a capture.
     */
    fun fusionGateChanged(gate: FusionGate, forGood: Boolean = false) {
        if (state.phase != Phase.CAPTURING && state.phase != Phase.PAUSED) return
        val lost = gate == FusionGate.PAUSED_LOST || gate == FusionGate.PAUSED_NEW_MAP
        commit(state.copy(fusionGate = gate, trackingLost = lost, fusionStopped = forGood && gate == FusionGate.PAUSED_NEW_MAP))
    }

    /** Camera-only: whether the map's depth scale is being measured (see [SessionState.measuringScale]). Ignored outside a capture. */
    fun scaleMeasuringChanged(measuring: Boolean) {
        if (state.phase != Phase.CAPTURING && state.phase != Phase.PAUSED) return
        commit(state.copy(measuringScale = measuring))
    }

    /** Whether keyframes keep failing, so the model isn't growing. Ignored outside a capture. */
    fun keyframesFailing(failing: Boolean) {
        if (state.phase != Phase.CAPTURING && state.phase != Phase.PAUSED) return
        commit(state.copy(keyframesFailing = failing))
    }

    /**
     * The run's log has stopped for lack of space; the capture carries on. Also in DONE, since the log
     * runs until the last keyframes are fused. Ignored in READY.
     */
    fun loggingStopped() {
        if (state.phase == Phase.READY) return
        commit(state.copy(loggingStopped = true))
    }

    /** The reconstruction has reached its memory budget. Ignored before a capture starts. */
    fun modelFull() {
        if (state.phase == Phase.READY) return
        commit(state.copy(modelFull = true))
    }

    /** Brings [SessionState.elapsedMs] up to date; call about once a second while capturing. */
    fun tick() {
        if (state.phase != Phase.CAPTURING) return
        commit(state.copy(elapsedMs = elapsedBeforeMs + stretchMs()))
    }

    private fun finish(base: SessionState) {
        if (base.phase != Phase.CAPTURING && base.phase != Phase.PAUSED) return
        commit(
            base.copy(
                phase = Phase.DONE, inputLost = false, trackingLost = false, keyframesFailing = false,
                elapsedMs = foldStretch(), cameraError = null, fusionGate = null, measuringScale = false, fusionStopped = false,
            ),
        )
        onStopRequested?.invoke()
    }

    private fun begin(recordOnly: Boolean) {
        elapsedBeforeMs = 0
        stretchStartMs = clock()
        commit(
            state.copy(
                phase = Phase.CAPTURING, elapsedMs = 0, cameraError = null, fusionGate = null, measuringScale = false, fusionStopped = false, trackerError = null,
                recordOnly = recordOnly, loggingStopped = false,
            ),
        )
    }

    private fun stretchMs() = (clock() - stretchStartMs).coerceAtLeast(0)

    /** Ends the current stretch of CAPTURING, if any, and returns the total capture time. */
    private fun foldStretch(): Long {
        if (state.phase == Phase.CAPTURING) elapsedBeforeMs += stretchMs()
        return elapsedBeforeMs
    }

    private fun commit(next: SessionState) {
        if (next == state) return
        state = next
        onChange(next)
    }
}
