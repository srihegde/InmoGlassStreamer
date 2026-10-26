package com.example.reconstruction.session

import com.example.reconstruction.input.InputStatus

/** Where a capture is: waiting to start, running, paused, or finished and showing its model. */
enum class Phase { READY, CAPTURING, PAUSED, DONE }

/**
 * Everything the screen needs to know about the session. [inputLost], [trackingLost] and
 * [keyframesFailing] are only ever true while CAPTURING or PAUSED. [elapsedMs] is capture time only,
 * as of the last [SessionController.tick].
 */
data class SessionState(
    val phase: Phase,
    val input: InputStatus,
    val inputLost: Boolean,
    val trackingLost: Boolean,
    val elapsedMs: Long,
    val modelFull: Boolean,
    val keyframesFailing: Boolean = false,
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
 * Not thread-safe: call it from the main thread only, and report input and tracking changes to it
 * from there.
 */
class SessionController(
    private val clock: () -> Long,
    private val autostart: Boolean,
    private val onChange: (SessionState) -> Unit,
) {
    var state = SessionState(Phase.READY, InputStatus.DISCONNECTED, false, false, 0, false)
        private set

    /** Called after [stop] (or an autostart session's input closing) has moved the state to DONE. */
    var onStopRequested: (() -> Unit)? = null

    private var elapsedBeforeMs = 0L // capture time before the current stretch of CAPTURING
    private var stretchStartMs = 0L // when the current stretch began; only meaningful while CAPTURING

    /** Starts the capture. False, and nothing happens, unless [SessionState.canStart]. */
    fun start(): Boolean {
        if (!state.canStart) return false
        elapsedBeforeMs = 0
        stretchStartMs = clock()
        commit(state.copy(phase = Phase.CAPTURING, elapsedMs = 0))
        return true
    }

    fun pause() {
        if (state.phase != Phase.CAPTURING) return
        commit(state.copy(phase = Phase.PAUSED, elapsedMs = foldStretch()))
    }

    fun resume() {
        if (state.phase != Phase.PAUSED) return
        stretchStartMs = clock()
        commit(state.copy(phase = Phase.CAPTURING))
    }

    /** CAPTURING or PAUSED to DONE, then calls [onStopRequested]. Does nothing in READY or DONE. */
    fun stop() = finish(state)

    /** DONE to READY with the elapsed time and model-full flag cleared. */
    fun newCapture() {
        if (state.phase != Phase.DONE) return
        elapsedBeforeMs = 0
        commit(state.copy(phase = Phase.READY, elapsedMs = 0, modelFull = false))
    }

    /** The app left the screen: a running capture pauses. */
    fun appBackgrounded() = pause()

    /**
     * DISCONNECTED during a capture sets [SessionState.inputLost] and the capture carries on, waiting
     * for the input to return. With autostart there is no one to press Stop, so the capture ends instead.
     */
    fun inputChanged(status: InputStatus) {
        val active = state.phase == Phase.CAPTURING || state.phase == Phase.PAUSED
        val lost = status == InputStatus.DISCONNECTED && active
        if (lost && autostart) {
            finish(state.copy(input = status))
        } else {
            commit(state.copy(input = status, inputLost = lost))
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

    /** Whether keyframes keep failing, so the model isn't growing. Ignored outside a capture. */
    fun keyframesFailing(failing: Boolean) {
        if (state.phase != Phase.CAPTURING && state.phase != Phase.PAUSED) return
        commit(state.copy(keyframesFailing = failing))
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
                elapsedMs = foldStretch(),
            ),
        )
        onStopRequested?.invoke()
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
