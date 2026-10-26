package com.example.reconstruction.depth

import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import com.example.reconstruction.settings.KeyValueStore
import com.example.reconstruction.settings.Processor
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import org.junit.runner.RunWith

/** Runs the real Metric3D model through [DepthEstimator] on the bundled check image. */
@RunWith(AndroidJUnit4::class)
class DepthEstimatorTest {

    private class MapStore : KeyValueStore {
        val map = mutableMapOf<String, String>()
        override fun getString(key: String): String? = map[key]
        override fun putString(key: String, value: String?) {
            if (value == null) map.remove(key) else map[key] = value
        }
    }

    private val context = InstrumentationRegistry.getInstrumentation().targetContext
    private val store = ProcessorChoiceStore(MapStore())

    @Test
    fun automaticPicksRealProcessor() {
        DepthEstimator.open(context, Processor.AUTOMATIC, store).use { estimator ->
            assertNotEquals(Processor.AUTOMATIC, estimator.processor)
            assertEquals(
                estimator.processor,
                store.load(DepthEstimator.MODEL_SHA256, DepthEstimator.versionCode(context)),
            )
        }
    }

    @Test
    fun estimateOnCheckImageIsPlausible() {
        val input = DepthEstimator.checkInput(context)
        DepthEstimator.open(context, Processor.AUTOMATIC, store).use { estimator ->
            val metric = DepthPreprocessor.toMetric(estimator.estimate(input.chw), input.intrinsics)
            val finite = metric.filter { it.isFinite() }.sorted()
            assertEquals("every depth value is finite", metric.size, finite.size)
            val median = finite[finite.size / 2]
            assertTrue("median depth $median m on ${estimator.processor}", median in 0.5f..10.0f)
        }
    }

    @Test
    fun explicitCpuWorks() {
        val input = DepthEstimator.checkInput(context)
        DepthEstimator.open(context, Processor.CPU, store).use { estimator ->
            assertEquals(Processor.CPU, estimator.processor)
            val depth = estimator.estimate(input.chw)
            assertEquals(DepthPreprocessor.SIZE * DepthPreprocessor.SIZE, depth.size)
            assertTrue(depth.all { it.isFinite() })
        }
        // An explicit choice does not touch the Automatic cache.
        assertNull(store.load(DepthEstimator.MODEL_SHA256, DepthEstimator.versionCode(context)))
    }

    /** Whether the GPU can run the model depends on the device; either way the result is clean. */
    @Test
    fun explicitGpuOpensOrReportsUnavailable() {
        try {
            DepthEstimator.open(context, Processor.GPU, store).use { assertEquals(Processor.GPU, it.processor) }
        } catch (e: DepthModelUnavailable) {
            assertEquals(Processor.GPU, e.processor)
        }
        assertNull(store.load(DepthEstimator.MODEL_SHA256, DepthEstimator.versionCode(context)))
    }

    /** The NPU is switched off (see NPU_ENABLED), so an explicit ACCELERATOR is always unavailable. */
    @Test
    fun explicitAcceleratorIsUnavailable() {
        try {
            DepthEstimator.open(context, Processor.ACCELERATOR, store).close()
            fail("ACCELERATOR opened")
        } catch (e: DepthModelUnavailable) {
            assertEquals(Processor.ACCELERATOR, e.processor)
        }
        assertNull(store.load(DepthEstimator.MODEL_SHA256, DepthEstimator.versionCode(context)))
    }

    /**
     * A cached processor that no longer opens must not stay cached, and the replacement must be one the
     * check image validated. ACCELERATOR never opens (the NPU is switched off), so seeding it forces this path.
     */
    @Test
    fun cachedChoiceThatFailsToOpenIsReplacedByAValidatedOne() {
        val input = DepthEstimator.checkInput(context)
        val reference = DepthEstimator.open(context, Processor.CPU, store).use { it.estimate(input.chw) }
        val versionCode = DepthEstimator.versionCode(context)
        store.save(DepthEstimator.MODEL_SHA256, versionCode, Processor.ACCELERATOR)

        DepthEstimator.open(context, Processor.AUTOMATIC, store).use { estimator ->
            assertEquals(estimator.processor, store.load(DepthEstimator.MODEL_SHA256, versionCode))
            assertTrue(
                "${estimator.processor} disagrees with the CPU",
                ProcessorPolicy.matches(estimator.estimate(input.chw), reference),
            )
        }
    }
}
