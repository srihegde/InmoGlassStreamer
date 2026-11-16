package com.example.glass_transmitter

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** Camera 0 counts as released only once every device opened has reported closed. */
class CameraReleasesTest {

    private val releases = CameraReleases()

    @Test
    fun nothingOpenedIsReleased() {
        assertTrue(releases.allClosed)
    }

    @Test
    fun openingOrOpenIsNotReleased() {
        val device = releases.opening()
        assertFalse(releases.allClosed)
        device.released()
        assertTrue(releases.allClosed)
    }

    @Test
    fun aDeviceIsReleasedOnce() {
        // A device that errors is closed, and its onClosed follows: two reports, one release.
        val first = releases.opening()
        val second = releases.opening()
        first.released()
        first.released()
        assertFalse("the second device is still open", releases.allClosed)
        second.released()
        assertTrue(releases.allClosed)
    }
}
