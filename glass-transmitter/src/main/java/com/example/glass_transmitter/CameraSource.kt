package com.example.glass_transmitter

import android.util.Log
import android.util.Size
import androidx.appcompat.app.AppCompatActivity
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.resolutionselector.AspectRatioStrategy
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.core.content.ContextCompat
import com.example.streamcore.H264Encoder
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol
import com.example.streamcore.YuvConverter
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors

/**
 * Streams the camera. CameraX's ImageAnalysis delivers YUV frames, which are copied into
 * [I420Frame]s and encoded. The camera runs only between [start] and [stop].
 *
 * Frames are copied rather than rendered into an encoder surface because, on the Android 9
 * emulator, the camera rendering into an encoder surface crashed the codec.
 */
class CameraSource(private val activity: AppCompatActivity) : StreamSource {

    /** One start-to-stop run, so a quick restart never touches the previous run's encoder. */
    private class Session(val frameExecutor: ExecutorService) {
        @Volatile var active = true
        @Volatile var encoder: H264Encoder? = null
    }

    @Volatile private var session: Session? = null
    private var cameraProvider: ProcessCameraProvider? = null
    private var analysis: ImageAnalysis? = null

    override fun start(sink: (StreamMessage) -> Unit, onError: (Exception) -> Unit) {
        if (session != null) return
        val current = Session(Executors.newSingleThreadExecutor())
        session = current
        val providerFuture = ProcessCameraProvider.getInstance(activity)
        providerFuture.addListener({
            if (!current.active) return@addListener
            try {
                val provider = providerFuture.get()
                cameraProvider = provider
                val selector = selectCamera(provider) ?: throw IllegalStateException("No camera found")
                val imageAnalysis = ImageAnalysis.Builder()
                    .setResolutionSelector(resolutionSelector())
                    // Drop frames rather than queue them when encoding falls behind.
                    .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                    .build()
                imageAnalysis.setAnalyzer(current.frameExecutor) { image ->
                    try {
                        encodeFrame(current, image, sink, onError)
                    } finally {
                        image.close()
                    }
                }
                analysis = imageAnalysis
                provider.bindToLifecycle(activity, selector, imageAnalysis)
            } catch (e: Exception) {
                onError(e)
            }
        }, ContextCompat.getMainExecutor(activity))
    }

    override fun stop() {
        val current = session ?: return
        session = null
        current.active = false
        analysis?.clearAnalyzer()
        analysis = null
        cameraProvider?.unbindAll()
        // Released on the frame thread, after any frame it is still encoding.
        current.frameExecutor.execute {
            current.encoder?.release()
            current.encoder = null
        }
        current.frameExecutor.shutdown()
    }

    override fun requestKeyframe() {
        session?.encoder?.requestKeyframe()
    }

    /** Frame thread only. The encoder is created from the first frame's actual size. */
    private fun encodeFrame(
        current: Session,
        image: ImageProxy,
        sink: (StreamMessage) -> Unit,
        reportError: (Exception) -> Unit,
    ) {
        if (!current.active) return
        // I420 works in 2x2 blocks, so an odd edge row or column is dropped.
        val width = image.width and 1.inv()
        val height = image.height and 1.inv()
        val encoder = current.encoder ?: run {
            val rotation = image.imageInfo.rotationDegrees
            Log.i(TAG, "Camera streaming at ${width}x$height, rotation $rotation")
            sink(StreamMessage.Config(width, height, rotation))
            try {
                H264Encoder(width, height, encoderListener(sink, reportError)).also { current.encoder = it }
            } catch (e: Exception) {
                current.active = false
                reportError(e)
                return
            }
        }
        if (width != encoder.width || height != encoder.height) return

        val planes = image.planes
        val chromaWidth = width / 2
        val chromaHeight = height / 2
        val frame = I420Frame(
            width = width,
            height = height,
            y = YuvConverter.readPlane(planes[0].buffer, width, height, planes[0].rowStride, planes[0].pixelStride),
            u = YuvConverter.readPlane(planes[1].buffer, chromaWidth, chromaHeight, planes[1].rowStride, planes[1].pixelStride),
            v = YuvConverter.readPlane(planes[2].buffer, chromaWidth, chromaHeight, planes[2].rowStride, planes[2].pixelStride),
        )
        encoder.encode(frame, presentationTimeUs = System.nanoTime() / 1_000)
    }

    private fun resolutionSelector() = ResolutionSelector.Builder()
        .setAspectRatioStrategy(AspectRatioStrategy.RATIO_4_3_FALLBACK_AUTO_STRATEGY)
        .setResolutionStrategy(
            ResolutionStrategy(
                Size(StreamProtocol.TARGET_WIDTH, StreamProtocol.TARGET_HEIGHT),
                ResolutionStrategy.FALLBACK_RULE_CLOSEST_HIGHER_THEN_LOWER,
            )
        )
        .build()

    // Prefer a back-facing camera, but fall back to whatever camera the glasses expose,
    // since headsets may report their only camera as front-facing or external.
    private fun selectCamera(cameraProvider: ProcessCameraProvider): CameraSelector? {
        val cameras = cameraProvider.availableCameraInfos
        val camera = cameras.firstOrNull { it.lensFacing == CameraSelector.LENS_FACING_BACK }
            ?: cameras.firstOrNull()
        return camera?.cameraSelector
    }

    private companion object {
        const val TAG = "CameraSource"
    }
}
