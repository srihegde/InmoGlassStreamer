package com.example.reconstruction.depth

import android.graphics.BitmapFactory
import android.util.Log
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.YuvConverter
import com.google.ai.edge.litert.Accelerator
import com.google.ai.edge.litert.CompiledModel
import com.google.ai.edge.litert.Environment
import com.google.ai.edge.litert.NpuAcceleratorProvider
import com.google.ai.edge.litert.TensorBuffer
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.zip.ZipFile
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.roundToInt
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The depth spike: runs metric3d_fp16.tflite on the CPU, the GPU (default precision and FP32) and
 * the NPU, and logs, under the tag [TAG], one table row per processor and framing with the compile
 * time, the median inference time, the metric depth error against Kinect depth on five TUM frames,
 * and the agreement with the CPU. It is a measurement harness for the spike notes, so it asserts
 * only that the CPU produced full-size outputs.
 */
@RunWith(AndroidJUnit4::class)
class DepthModelSpikeTest {

    private val instrumentation = InstrumentationRegistry.getInstrumentation()

    /** TUM fr3: 640x480, already undistorted. */
    private val tum = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)

    @Test
    fun measureMetric3dOnEveryProcessor() {
        val frames = (0 until FRAME_COUNT).map(::loadFrame)
        val inputs = Framing.entries.associateWith { framing ->
            frames.map { DepthPreprocessor.prepare(it.image, tum, framing) }
        }

        // Each processor's rows are logged as soon as it finishes, so a native abort in a later
        // processor can't lose them; the whole table is logged again at the end.
        Log.i(TAG, HEADER)
        val table = mutableListOf(HEADER)
        val measurements = mutableMapOf<Processor, Measurement>()
        for (processor in PROCESSORS) {
            val rows = try {
                val measurement = measure(processor, inputs)
                measurements[processor] = measurement
                rowsFor(processor, measurement, frames, inputs, measurements[CPU])
            } catch (e: Exception) {
                Log.w(TAG, "$processor unavailable: ${e.message}", e)
                listOf("$processor | - | unavailable: ${e.message}")
            }
            rows.forEach { Log.i(TAG, it) }
            table += rows
        }
        table.forEach { Log.i(TAG, it) }

        val cpu = measurements[CPU]
        assertNotNull("CPU unavailable; see the log", cpu)
        for (run in cpu!!.runs.values) {
            for (output in run.outputs) assertEquals(SIZE * SIZE, output.size)
        }
    }

    /** A LiteRT accelerator to measure, with a GPU precision when the default isn't wanted. */
    private class Processor(
        val label: String,
        val accelerator: Accelerator,
        val gpuPrecision: CompiledModel.GpuOptions.Precision? = null,
    ) {
        override fun toString() = label
    }

    /** One TUM frame: the picture as the decoder would deliver it, and Kinect depth in metres. */
    private class TumFrame(val image: I420Frame, val depth: FloatArray)

    /** The model's canonical outputs for every frame under one framing, and the inference times. */
    private class FramingRun(val outputs: List<FloatArray>, val runMs: Double, val endToEndMs: Double)

    private class Measurement(val compileMs: Double, val runs: Map<Framing, FramingRun>)

    /**
     * How a processor's outputs compare with the CPU's, over all pixels of all frames where the CPU's
     * output is > 0: the median of |x - cpu| / cpu, the median ratio x / cpu (pooled and per frame),
     * and the median relative difference left once x is divided by that ratio.
     */
    private class Agreement(
        val relativeDifference: Double,
        val ratio: Double,
        val frameRatios: List<Double>,
        val relativeDifferenceAfterScale: Double,
    )

    /** How one metric depth map compares with Kinect depth, over the pixels where both are valid. */
    private class Score(val absRel: Double, val delta1: Double, val ratios: FloatArray)

    private fun loadFrame(index: Int): TumFrame {
        val assets = instrumentation.context.assets
        val bitmap = assets.open("tum/rgb_$index.png").use { BitmapFactory.decodeStream(it) }
        val argb = IntArray(bitmap.width * bitmap.height)
        bitmap.getPixels(argb, 0, bitmap.width, 0, 0, bitmap.width, bitmap.height)
        val image = YuvConverter.argbToI420(argb, bitmap.width, bitmap.height)
        val bytes = assets.open("tum/depth_$index.f32").use { it.readBytes() }
        val depth = FloatArray(KINECT_WIDTH * KINECT_HEIGHT)
        ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer().get(depth)
        return TumFrame(image, depth)
    }

    /** Compiles the model for [processor] and runs every frame under each framing. */
    private fun measure(processor: Processor, inputs: Map<Framing, List<DepthInput>>): Measurement {
        val accelerator = processor.accelerator
        val environment = if (accelerator == Accelerator.NPU) {
            Environment.create(instrumentation.targetContext, ExtractedNpuRuntime(extractNpuRuntime()))
        } else {
            Environment.create()
        }
        environment.use {
            // LiteRT quietly runs an accelerator it doesn't have on the CPU, so only trust offered ones.
            val offered = environment.getAvailableAccelerators()
            check(accelerator in offered) { "not offered by the LiteRT environment, which offers $offered" }
            val start = System.nanoTime()
            val model = CompiledModel.create(
                instrumentation.targetContext.assets,
                MODEL_ASSET,
                CompiledModel.Options(accelerator).apply {
                    processor.gpuPrecision?.let { gpuOptions = CompiledModel.GpuOptions(precision = it) }
                },
                environment,
            )
            val compileMs = millisSince(start)
            model.use {
                val inputBuffers = model.createInputBuffers()
                val outputBuffers = model.createOutputBuffers()
                try {
                    val runs = Framing.entries.associateWith { framing ->
                        runFrames(model, inputBuffers, outputBuffers, inputs.getValue(framing))
                    }
                    return Measurement(compileMs, runs)
                } finally {
                    (inputBuffers + outputBuffers).forEach(TensorBuffer::close)
                }
            }
        }
    }

    /**
     * Copies the Google Tensor NPU runtime out of the test APK into the app's code cache and returns
     * that folder. With minSdk 31 the APK's native libraries are not extracted, so the test APK's
     * nativeLibraryDir (where BuiltinNpuAcceleratorProvider points LiteRT) is empty and LiteRT finds
     * no compiler plugin.
     */
    private fun extractNpuRuntime(): File {
        val dir = File(instrumentation.targetContext.codeCacheDir, "litert-npu").apply { mkdirs() }
        ZipFile(instrumentation.context.applicationInfo.sourceDir).use { apk ->
            for (name in NPU_RUNTIME_LIBRARIES) {
                val target = File(dir, name)
                target.delete()
                apk.getInputStream(apk.getEntry("lib/arm64-v8a/$name")).use { input ->
                    target.outputStream().use { input.copyTo(it) }
                }
                target.setReadOnly()
            }
        }
        Log.i(TAG, "NPU runtime extracted to $dir: ${dir.list()?.toList()}")
        return dir
    }

    /** Points LiteRT's compiler-plugin and dispatch library folders at [dir]. */
    private class ExtractedNpuRuntime(private val dir: File) : NpuAcceleratorProvider {
        override fun isDeviceSupported() = true

        override fun isLibraryReady() = true

        override suspend fun downloadLibrary() = Unit

        override fun getLibraryDir(): String = dir.absolutePath
    }

    /** Runs [inputs] once to warm up, then each in turn; reports median times over the timed runs. */
    private fun runFrames(
        model: CompiledModel,
        inputBuffers: List<TensorBuffer>,
        outputBuffers: List<TensorBuffer>,
        inputs: List<DepthInput>,
    ): FramingRun {
        val runTimes = DoubleArray(inputs.size)
        val endToEndTimes = DoubleArray(inputs.size)
        fun infer(input: DepthInput, index: Int): FloatArray {
            val start = System.nanoTime()
            inputBuffers[0].writeFloat(input.chw)
            val runStart = System.nanoTime()
            model.run(inputBuffers, outputBuffers)
            val runMs = millisSince(runStart)
            val output = outputBuffers[0].readFloat()
            if (index >= 0) {
                runTimes[index] = runMs
                endToEndTimes[index] = millisSince(start)
            }
            return output
        }
        infer(inputs[0], -1)
        val outputs = inputs.mapIndexed { index, input -> infer(input, index) }
        return FramingRun(outputs, runTimes.median(), endToEndTimes.median())
    }

    /**
     * Compares [metric] with Kinect [depth] at each valid model pixel, taking the nearest image pixel
     * under [framing] and keeping Kinect readings between [MIN_DEPTH] and [MAX_DEPTH] metres.
     */
    private fun score(metric: FloatArray, framing: ModelFraming, depth: FloatArray): Score {
        val ratios = FloatArray(SIZE * SIZE)
        var count = 0
        var absRelSum = 0.0
        var withinDelta = 0
        for (row in framing.validTop until framing.validBottom) {
            val v = framing.imageY(row.toFloat()).roundToInt()
            if (v !in 0 until KINECT_HEIGHT) continue
            for (col in framing.validLeft until framing.validRight) {
                val u = framing.imageX(col.toFloat()).roundToInt()
                if (u !in 0 until KINECT_WIDTH) continue
                val kinect = depth[v * KINECT_WIDTH + u]
                if (kinect < MIN_DEPTH || kinect > MAX_DEPTH) continue
                val predicted = metric[row * SIZE + col]
                if (!predicted.isFinite() || predicted <= 0f) continue
                absRelSum += abs(predicted - kinect) / kinect
                if (max(predicted / kinect, kinect / predicted) < 1.25f) withinDelta++
                ratios[count++] = kinect / predicted
            }
        }
        return Score(absRelSum / count, withinDelta.toDouble() / count, ratios.copyOf(count))
    }

    private fun agreement(candidate: List<FloatArray>, reference: List<FloatArray>): Agreement {
        val frameRatios = reference.indices.map { frame ->
            val c = candidate[frame]
            val r = reference[frame]
            val ratios = FloatArray(r.size)
            var count = 0
            for (i in r.indices) {
                if (r[i].isFinite() && r[i] > 0f) ratios[count++] = c[i] / r[i]
            }
            ratios.copyOf(count)
        }
        val pooled = frameRatios.concat()
        val scale = pooled.median().toFloat()
        return Agreement(
            relativeDifference = FloatArray(pooled.size) { abs(pooled[it] - 1f) }.median(),
            ratio = scale.toDouble(),
            frameRatios = frameRatios.map { it.median() },
            relativeDifferenceAfterScale = FloatArray(pooled.size) { abs(pooled[it] / scale - 1f) }.median(),
        )
    }

    /** The table rows for one processor, one per framing; logs per-frame details on the way. */
    private fun rowsFor(
        processor: Processor,
        measurement: Measurement,
        frames: List<TumFrame>,
        inputs: Map<Framing, List<DepthInput>>,
        cpu: Measurement?,
    ): List<String> = Framing.entries.map { framing ->
        val run = measurement.runs.getValue(framing)
        val framed = inputs.getValue(framing)
        val scores = run.outputs.indices.map { i ->
            val metric = DepthPreprocessor.toMetric(run.outputs[i], framed[i].intrinsics)
            score(metric, framed[i].framing, frames[i].depth)
        }
        scores.forEachIndexed { i, s ->
            Log.i(
                TAG,
                "$processor $framing frame $i: AbsRel ${s.absRel.f3()} d<1.25 ${s.delta1.f3()} " +
                    "Kinect/pred ${s.ratios.median().f3()} over ${s.ratios.size} px",
            )
        }
        val versusCpu = cpu?.takeIf { processor != CPU }
            ?.let { agreement(run.outputs, it.runs.getValue(framing).outputs) }
        listOf(
            processor, framing, measurement.compileMs.roundToInt(), run.runMs.f1(), run.endToEndMs.f1(),
            scores.map { it.absRel }.average().f3(), scores.map { it.delta1 }.average().f3(),
            scores.map { it.ratios }.concat().median().f3(), scores.joinToString(" ") { it.ratios.median().f3() },
            versusCpu?.relativeDifference?.f4() ?: "-",
            versusCpu?.ratio?.f4() ?: "-",
            versusCpu?.frameRatios?.joinToString(" ") { it.f4() } ?: "-",
            versusCpu?.relativeDifferenceAfterScale?.f4() ?: "-",
        ).joinToString(" | ")
    }

    private companion object {
        const val TAG = "DepthSpike"
        const val MODEL_ASSET = "metric3d_fp16.tflite"
        const val FRAME_COUNT = 5
        const val SIZE = DepthPreprocessor.SIZE
        const val KINECT_WIDTH = 640
        const val KINECT_HEIGHT = 480
        const val MIN_DEPTH = 0.3f
        const val MAX_DEPTH = 4.0f
        val CPU = Processor("CPU", Accelerator.CPU)
        val PROCESSORS = listOf(
            CPU,
            Processor("GPU", Accelerator.GPU),
            Processor("GPU-FP32", Accelerator.GPU, CompiledModel.GpuOptions.Precision.FP32),
            Processor("NPU", Accelerator.NPU),
        )
        val NPU_RUNTIME_LIBRARIES = listOf(
            "libLiteRtCompilerPlugin_google_tensor.so",
            "libLiteRtDispatch_GoogleTensor.so",
        )
        const val HEADER = "processor | framing | compile ms | run ms | write+run+read ms | AbsRel | d<1.25 | " +
            "Kinect/pred median | per-frame Kinect/pred medians | vs CPU: median rel. diff. | " +
            "vs CPU: median ratio | vs CPU: per-frame median ratios | vs CPU: median rel. diff. after ratio"

        fun millisSince(startNanos: Long): Double = (System.nanoTime() - startNanos) / 1e6

        /** The median, or NaN when there is nothing to take it of (for example, an all-NaN output). */
        fun DoubleArray.median(): Double =
            if (isEmpty()) Double.NaN else sortedArray().let { (it[(it.size - 1) / 2] + it[it.size / 2]) / 2 }

        fun FloatArray.median(): Double =
            if (isEmpty()) Double.NaN else sortedArray().let { (it[(it.size - 1) / 2] + it[it.size / 2]) / 2.0 }

        fun List<FloatArray>.concat(): FloatArray {
            val all = FloatArray(sumOf { it.size })
            var offset = 0
            for (part in this) {
                part.copyInto(all, offset)
                offset += part.size
            }
            return all
        }

        fun Double.f1() = "%.1f".format(this)

        fun Double.f3() = "%.3f".format(this)

        fun Double.f4() = "%.4f".format(this)
    }
}
