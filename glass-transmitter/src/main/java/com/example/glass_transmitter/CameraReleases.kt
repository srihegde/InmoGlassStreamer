package com.example.glass_transmitter

import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger

/**
 * Counts the camera devices of ours that are opening, open or still closing, so head tracking can wait
 * until camera 0 is really released (`CameraDevice.StateCallback.onClosed`), not just asked to close:
 * the camera service closes it about 350 ms after the capture has stopped. Thread-safe.
 */
class CameraReleases {

    private val pending = AtomicInteger()

    /** Whether every device opened has reported closed (or failed to open). */
    val allClosed: Boolean get() = pending.get() == 0

    /** A device is about to be opened; call [Device.released] once it has closed or couldn't open. */
    fun opening(): Device {
        pending.incrementAndGet()
        return Device()
    }

    inner class Device {
        private val done = AtomicBoolean()

        /** This device has closed; counts once, however often it is called. */
        fun released() {
            if (done.compareAndSet(false, true)) pending.decrementAndGet()
        }
    }
}
