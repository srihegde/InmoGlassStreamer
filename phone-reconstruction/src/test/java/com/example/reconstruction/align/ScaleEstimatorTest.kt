package com.example.reconstruction.align

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class ScaleEstimatorTest {

    private val estimator = ScaleEstimator()

    @Test
    fun medianOfRatios() {
        assertEquals(1.25, estimator.keyframeScale(DoubleArray(40) { 1.25 })!!, 1e-12)
    }

    @Test
    fun medianIgnoresOutliers() {
        val ratios = DoubleArray(40) { if (it < 15) 5.0 else 1.1 }
        assertEquals(1.1, estimator.keyframeScale(ratios)!!, 1e-12)
    }

    @Test
    fun tooFewPointsIsNull() {
        assertNull(estimator.keyframeScale(DoubleArray(29) { 1.25 }))
    }

    @Test
    fun outlierScaleIsNull() {
        assertNull(estimator.keyframeScale(DoubleArray(40) { 3.0 }))
    }

    @Test
    fun ignoresNonFiniteRatios() {
        val ratios = DoubleArray(40) { 1.2 } + doubleArrayOf(Double.NaN, Double.POSITIVE_INFINITY)
        assertEquals(1.2, estimator.keyframeScale(ratios)!!, 1e-12)
        val tooFewFinite = DoubleArray(29) { 1.2 } + DoubleArray(5) { Double.NaN }
        assertNull("only finite ratios count towards the minimum", estimator.keyframeScale(tooFewFinite))
    }

    @Test
    fun appliedIsRunningMedian() {
        val small = ScaleEstimator(window = 3)
        assertEquals(1.1, small.accept(1.1), 1e-12)
        assertEquals(1.15, small.accept(1.2), 1e-12)
        assertEquals("a keyframe without a scale keeps the estimate", 1.15, small.accept(null), 1e-12)
        assertEquals(1.2, small.accept(1.9), 1e-12)
        assertEquals("1.1 has left the window of three", 1.3, small.accept(1.3), 1e-12)
        assertEquals(1.3, small.accept(1.0), 1e-12)
    }

    @Test
    fun noHistoryAppliesOne() {
        assertEquals(1.0, estimator.accept(null), 0.0)
        estimator.accept(1.4)
        estimator.reset()
        assertEquals("reset forgets the history", 1.0, estimator.accept(null), 0.0)
    }
}
