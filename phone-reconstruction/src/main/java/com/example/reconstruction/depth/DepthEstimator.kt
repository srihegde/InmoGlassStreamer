package com.example.reconstruction.depth

import android.content.Context
import android.graphics.BitmapFactory
import android.util.Log
import com.example.reconstruction.settings.Processor
import com.example.streamcore.StreamMessage
import com.example.streamcore.YuvConverter
import com.google.ai.edge.litert.Accelerator
import com.google.ai.edge.litert.BuiltinNpuAcceleratorProvider
import com.google.ai.edge.litert.CompiledModel
import com.google.ai.edge.litert.Environment
import com.google.ai.edge.litert.TensorBuffer
import java.io.Closeable

/** Metric3D depth on one processor. */
interface DepthModel : Closeable {
    val processor: Processor

    /** The canonical-camera depth, 448 x 448 row-major, for the normalised input [chw] (3 x 448 x 448). */
    fun estimate(chw: FloatArray): FloatArray
}

/** The depth model can't run on [processor]. */
class DepthModelUnavailable(val processor: Processor, cause: Throwable) : Exception(cause)

/**
 * The Metric3D model compiled by LiteRT for one processor. Not thread-safe: one caller at a time.
 * [open] compiles the model, which can take seconds, and on Automatic with no cached choice also
 * measures every processor, so call it off the main thread.
 */
class DepthEstimator private constructor(
    override val processor: Processor,
    private val environment: Environment,
    private val model: CompiledModel,
    private val inputs: List<TensorBuffer>,
    private val outputs: List<TensorBuffer>,
) : DepthModel {

    override fun estimate(chw: FloatArray): FloatArray {
        require(chw.size == INPUT_VALUES) { "Expected $INPUT_VALUES input values, got ${chw.size}" }
        inputs[0].writeFloat(chw)
        model.run(inputs, outputs)
        val depth = outputs[0].readFloat()
        check(depth.size == OUTPUT_VALUES) { "The depth model returned ${depth.size} values, not $OUTPUT_VALUES" }
        return depth
    }

    override fun close() {
        (inputs + outputs).forEach(TensorBuffer::close)
        model.close()
        environment.close()
    }

    companion object {
        /** SHA-256 of the bundled metric3d_fp16.tflite, which a cached processor choice is tied to. */
        const val MODEL_SHA256 = "5cf30fee327626708bab0f1962c0f1506ff05558ce4e374ca99188d693422db0"

        /**
         * Whether the NPU may be tried for [Processor.ACCELERATOR]. False, so ACCELERATOR always counts
         * as unavailable: on the Pixel 8a (Tensor G3) the plugin loads but the platform refuses the
         * compile ("not in the EdgeTPU allowed list", error 16), and LiteRT then silently runs the whole
         * model on the CPU even though the environment lists the NPU. The settings sheet shows
         * Accelerator as unavailable while this is false.
         */
        const val NPU_ENABLED = false

        /**
         * How the check image is framed. CROP is fine for matching processors against the CPU: the depth
         * spike measured GPU FP32 within 0.12% of the CPU with CROP (0.05% with PAD), far inside the 2%
         * check. Captures frame their keyframes with [DEFAULT_FRAMING].
         */
        private val CHECK_FRAMING = Framing.CROP

        private const val TAG = "DepthEstimator"
        private const val MODEL_ASSET = "metric3d_fp16.tflite"
        private const val CHECK_IMAGE_ASSET = "depth-check.png"
        private const val INPUT_VALUES = 3 * DepthPreprocessor.SIZE * DepthPreprocessor.SIZE
        private const val OUTPUT_VALUES = DepthPreprocessor.SIZE * DepthPreprocessor.SIZE

        /** The first run of a processor includes warming up, so it is not timed. */
        private const val TIMED_RUNS = 3

        /** TUM fr3 camera: the check image is TUM frame 0, 640 x 480 and already undistorted. */
        private val CHECK_INTRINSICS = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)

        /**
         * Opens the depth model on [requested]. An explicit processor that can't run the model throws
         * [DepthModelUnavailable]. Automatic uses the choice cached in [store] for this model and app
         * version, or else measures every processor on the check image, keeps the fastest that agrees with
         * the CPU, and caches it. If a cached choice fails to open, the cache is cleared and the processors
         * are measured again, so a processor that fails the check is never used. If the processor that was
         * just chosen fails to open, the CPU, which the check uses as its reference, is opened and cached
         * instead. Automatic throws only when the CPU fails too.
         */
        fun open(context: Context, requested: Processor, store: ProcessorChoiceStore): DepthEstimator {
            val appContext = context.applicationContext
            if (requested != Processor.AUTOMATIC) return openOn(appContext, requested)
            val versionCode = versionCode(appContext)
            val cached = store.load(MODEL_SHA256, versionCode)
            if (cached != null) {
                try {
                    return openOn(appContext, cached)
                } catch (e: DepthModelUnavailable) {
                    Log.w(TAG, "$cached no longer opens; checking the processors again", e)
                    store.clear()
                }
            }
            val chosen = measureProcessors(appContext)
            if (cached != null && cached != chosen) Log.w(TAG, "Falling back from $cached to $chosen")
            val estimator = try {
                openOn(appContext, chosen)
            } catch (e: DepthModelUnavailable) {
                if (chosen == Processor.CPU) throw e
                Log.w(TAG, "Falling back from $chosen to ${Processor.CPU}", e)
                openOn(appContext, Processor.CPU)
            }
            store.save(MODEL_SHA256, versionCode, estimator.processor)
            return estimator
        }

        /** The normalised model input for the bundled check image, framed as [CHECK_FRAMING]. */
        internal fun checkInput(context: Context): DepthInput {
            val bitmap = context.assets.open(CHECK_IMAGE_ASSET).use { BitmapFactory.decodeStream(it) }
            try {
                val argb = IntArray(bitmap.width * bitmap.height)
                bitmap.getPixels(argb, 0, bitmap.width, 0, 0, bitmap.width, bitmap.height)
                val frame = YuvConverter.argbToI420(argb, bitmap.width, bitmap.height)
                return DepthPreprocessor.prepare(frame, CHECK_INTRINSICS, CHECK_FRAMING)
            } finally {
                bitmap.recycle()
            }
        }

        internal fun versionCode(context: Context): Int =
            context.packageManager.getPackageInfo(context.packageName, 0).longVersionCode.toInt()

        /** Runs the check image on the CPU, then on every processor in the automatic order, and picks one. */
        private fun measureProcessors(context: Context): Processor {
            val chw = checkInput(context).chw
            val cpu = measure(context, Processor.CPU, chw)
            val trials = ProcessorPolicy.AUTOMATIC_ORDER.map { processor ->
                if (processor == Processor.CPU) {
                    ProcessorTrial(processor, available = true, matchesCpu = true, inferenceMs = cpu.inferenceMs)
                } else {
                    trial(context, processor, chw, cpu)
                }
            }
            val chosen = ProcessorPolicy.choose(trials)
            Log.i(TAG, "Chose $chosen from $trials")
            return chosen
        }

        private fun trial(context: Context, processor: Processor, chw: FloatArray, cpu: Measurement): ProcessorTrial {
            val measurement = try {
                measure(context, processor, chw)
            } catch (e: DepthModelUnavailable) {
                Log.w(TAG, "$processor is unavailable", e)
                return ProcessorTrial(processor, available = false, matchesCpu = false, inferenceMs = Double.NaN)
            }
            val difference = ProcessorPolicy.medianRelativeDifference(measurement.output, cpu.output)
            Log.i(TAG, "$processor: ${measurement.inferenceMs} ms, median difference from the CPU $difference")
            return ProcessorTrial(
                processor,
                available = true,
                matchesCpu = ProcessorPolicy.matches(measurement.output, cpu.output),
                inferenceMs = measurement.inferenceMs,
            )
        }

        private class Measurement(val output: FloatArray, val inferenceMs: Double)

        /**
         * Compiles the model for [processor], runs [chw] once to warm up, then times [TIMED_RUNS] runs.
         * Throws [DepthModelUnavailable] if it can't compile or run.
         */
        private fun measure(context: Context, processor: Processor, chw: FloatArray): Measurement =
            openOn(context, processor).use { estimator ->
                onProcessor(processor) {
                    var output = estimator.estimate(chw)
                    val times = DoubleArray(TIMED_RUNS)
                    for (i in times.indices) {
                        val start = System.nanoTime()
                        output = estimator.estimate(chw)
                        times[i] = (System.nanoTime() - start) / 1e6
                    }
                    times.sort()
                    Measurement(output, times[times.size / 2])
                }
            }

        /** Compiles the model for [processor], which must not be Automatic. Throws [DepthModelUnavailable] if it can't. */
        private fun openOn(context: Context, processor: Processor): DepthEstimator {
            require(processor != Processor.AUTOMATIC) { "Automatic is not a processor" }
            return onProcessor(processor) {
                val accelerator = when (processor) {
                    Processor.CPU -> Accelerator.CPU
                    Processor.GPU -> Accelerator.GPU
                    Processor.ACCELERATOR -> {
                        check(NPU_ENABLED) { "The NPU is not usable" }
                        Accelerator.NPU
                    }
                    Processor.AUTOMATIC -> throw AssertionError("Checked above")
                }
                val environment = if (accelerator == Accelerator.NPU) {
                    // LiteRT finds the NPU runtime in the app's native library directory.
                    Environment.create(context, BuiltinNpuAcceleratorProvider(context))
                } else {
                    Environment.create()
                }
                // Everything opened so far, so a failure part-way closes it again.
                val opened = mutableListOf<AutoCloseable>(environment)
                try {
                    if (accelerator == Accelerator.NPU) {
                        // Without the NPU runtime LiteRT still compiles for the NPU, and runs it all on the CPU.
                        check(Accelerator.NPU in environment.getAvailableAccelerators()) { "LiteRT offers no NPU" }
                    }
                    val options = CompiledModel.Options(accelerator)
                    if (accelerator == Accelerator.GPU) {
                        // The default (FP16) GPU output differs from the CPU's by about 3.6% per pixel and fails
                        // the 2% check; FP32 agrees to 0.05%, at about 530 ms instead of 290 ms on the Pixel 8a.
                        options.gpuOptions = CompiledModel.GpuOptions(precision = CompiledModel.GpuOptions.Precision.FP32)
                    }
                    val model = CompiledModel.create(context.assets, MODEL_ASSET, options, environment)
                        .also { opened += it }
                    val inputs = model.createInputBuffers().also { opened += it }
                    val outputs = model.createOutputBuffers().also { opened += it }
                    DepthEstimator(processor, environment, model, inputs, outputs)
                } catch (e: Throwable) {
                    opened.asReversed().forEach { runCatching(it::close) }
                    throw e
                }
            }
        }

        /**
         * Runs [block], turning any failure to compile or run the model on [processor] into
         * [DepthModelUnavailable]. A missing native library is a [LinkageError], not an [Exception].
         */
        private inline fun <T> onProcessor(processor: Processor, block: () -> T): T {
            try {
                return block()
            } catch (e: Exception) {
                throw DepthModelUnavailable(processor, e)
            } catch (e: LinkageError) {
                throw DepthModelUnavailable(processor, e)
            }
        }
    }
}
