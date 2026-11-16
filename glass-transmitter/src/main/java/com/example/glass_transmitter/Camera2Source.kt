package com.example.glass_transmitter

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.ImageFormat
import android.hardware.camera2.CameraAccessException
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import android.util.Log
import android.util.Range
import android.util.Size
import com.example.streamcore.H264Encoder
import com.example.streamcore.I420Frame
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamSettings
import com.example.streamcore.YuvConverter
import java.util.concurrent.Executor
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Streams colour camera 0 with Camera2; camera 1 is never opened. YUV frames from an ImageReader
 * are copied into [I420Frame]s and encoded at the capture's settings. A frame's pts is its sensor
 * timestamp in µs: for camera images `Image.getTimestamp()` is `SENSOR_TIMESTAMP`, on the
 * elapsed-realtime clock, the same clock as the IMU's.
 *
 * [start] first checks that camera 0 offers the size as a YUV output and a frame-rate range that
 * tops out at the requested rate, fast enough for that size; otherwise onError says what is
 * missing. Camera work runs on one control thread, so a stop followed by a start never overlaps;
 * frames are copied on a per-capture thread and encoded on the encoder's own.
 *
 * [isCameraClosed] turns true only when every device opened has reported
 * `CameraDevice.StateCallback.onClosed`, after the camera service has disconnected it, about 350 ms
 * after [stop] on the glasses.
 */
// MainActivity starts captures only once the camera permission is granted.
@SuppressLint("MissingPermission")
class Camera2Source(
    private val context: Context,
    private val timing: FrameTimingTracker,
    private val clock: () -> Long = SystemClock::elapsedRealtimeNanos,
) : StreamSource {

    /** One start-to-stop capture. Fields without @Volatile are touched on the control thread only. */
    private class Capture(
        val settings: StreamSettings,
        private val output: (StreamMessage) -> Unit,
        private val onError: (String) -> Unit,
    ) {
        @Volatile var active = true
        @Volatile var encoder: H264Encoder? = null
        var device: CameraDevice? = null
        var session: CameraCaptureSession? = null
        var reader: ImageReader? = null
        val frameThread = HandlerThread("camera2-frames").apply { start() }
        val frameHandler = Handler(frameThread.looper)
        private val failed = AtomicBoolean(false)

        /** Reports [reason] once, unless the capture has already been stopped. */
        fun fail(reason: String) {
            if (active && failed.compareAndSet(false, true)) {
                Log.w(TAG, "Camera 0 failed: $reason")
                onError(reason)
            }
        }

        /** Sends [message] unless this capture has been stopped. */
        fun emit(message: StreamMessage) {
            if (active) output(message)
        }
    }

    /** Thrown while checking settings: the message says what camera 0 doesn't offer. */
    private class UnsupportedSettings(message: String) : Exception(message)

    private val controlThread = HandlerThread("camera2-control").apply { start() }
    private val control = Handler(controlThread.looper)
    private val controlExecutor = Executor { control.post(it) }

    /** Control thread only. */
    private var capture: Capture? = null

    private val releases = CameraReleases()

    override val isCameraClosed: Boolean get() = releases.allClosed

    override fun start(settings: StreamSettings, output: (StreamMessage) -> Unit, onError: (String) -> Unit) {
        control.post { open(settings, output, onError) }
    }

    override fun stop() {
        control.post { close() }
    }

    override fun requestKeyframe() {
        control.post { capture?.encoder?.requestKeyframe() }
    }

    override fun release() {
        control.post { close() }
        controlThread.quitSafely()
    }

    private fun open(settings: StreamSettings, output: (StreamMessage) -> Unit, onError: (String) -> Unit) {
        close()
        val current = Capture(settings, output, onError)
        capture = current
        val manager = context.getSystemService(CameraManager::class.java)
        try {
            val characteristics = manager.getCameraCharacteristics(CAMERA_ID)
            logTimestampSource(characteristics)
            val fpsRange = checkOffered(characteristics, settings)
            val rotation = characteristics[CameraCharacteristics.SENSOR_ORIENTATION] ?: 0
            val device = releases.opening()
            try {
                manager.openCamera(CAMERA_ID, DeviceCallback(current, fpsRange, rotation, device), control)
            } catch (e: Exception) {
                // No callback will come for a device that couldn't be asked for.
                device.released()
                throw e
            }
        } catch (e: UnsupportedSettings) {
            current.fail(e.message.orEmpty())
        } catch (e: CameraAccessException) {
            current.fail("camera 0 is unavailable (${e.message})")
        } catch (e: IllegalArgumentException) {
            current.fail("these glasses have no camera 0")
        } catch (e: SecurityException) {
            current.fail("the camera permission isn't granted")
        }
    }

    /** Frame pts are meant to share the IMU's elapsed-realtime clock, which only REALTIME promises. */
    private fun logTimestampSource(characteristics: CameraCharacteristics) {
        when (val source = characteristics[CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE]) {
            CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME ->
                Log.i(TAG, "Camera 0 timestamps are on the elapsed-realtime clock")
            else -> Log.w(TAG, "Camera 0 timestamp source is $source, not REALTIME: frame and IMU times may not line up")
        }
    }

    /** The auto-exposure range to request for [settings]; throws [UnsupportedSettings] if there is none. */
    private fun checkOffered(characteristics: CameraCharacteristics, settings: StreamSettings): Range<Int> {
        val described = "${settings.width}×${settings.height}"
        val size = Size(settings.width, settings.height)
        val map = characteristics[CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP]
            ?: throw UnsupportedSettings("camera 0 lists no output sizes")
        if (map.getOutputSizes(ImageFormat.YUV_420_888)?.contains(size) != true) {
            throw UnsupportedSettings("camera 0 doesn't offer $described")
        }
        // The highest lower bound keeps the rate steadiest: 30–30 rather than 5–30.
        val range = characteristics[CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES].orEmpty()
            .filter { it.upper == settings.fps }
            .maxByOrNull { it.lower }
            ?: throw UnsupportedSettings("camera 0 doesn't offer ${settings.fps} fps")
        if (map.getOutputMinFrameDuration(ImageFormat.YUV_420_888, size) > 1_000_000_000L / settings.fps) {
            throw UnsupportedSettings("camera 0 can't run $described at ${settings.fps} fps")
        }
        return range
    }

    /** Every path ends in `device.close()`, whose [onClosed] marks the device released. */
    private inner class DeviceCallback(
        private val current: Capture,
        private val fpsRange: Range<Int>,
        private val rotation: Int,
        private val release: CameraReleases.Device,
    ) : CameraDevice.StateCallback() {

        override fun onOpened(device: CameraDevice) {
            if (capture !== current) {
                device.close()
                return
            }
            current.device = device
            try {
                startSession(current, device, fpsRange, rotation)
            } catch (e: CameraAccessException) {
                current.fail("camera 0 couldn't start (${e.message})")
            } catch (e: Exception) {
                // MediaCodec and the session builder throw several unchecked exceptions.
                current.fail("the encoder couldn't start (${e.message})")
            }
        }

        override fun onDisconnected(device: CameraDevice) {
            device.close()
            current.fail("camera 0 was taken by another app")
        }

        override fun onClosed(device: CameraDevice) {
            release.released()
            Log.i(TAG, "Camera 0 closed")
        }

        override fun onError(device: CameraDevice, error: Int) {
            device.close()
            current.fail(
                when (error) {
                    ERROR_CAMERA_IN_USE, ERROR_MAX_CAMERAS_IN_USE -> "camera 0 is in use by another app"
                    ERROR_CAMERA_DISABLED -> "the camera is disabled on these glasses"
                    else -> "camera 0 stopped working (error $error)"
                }
            )
        }
    }

    private fun startSession(current: Capture, device: CameraDevice, fpsRange: Range<Int>, rotation: Int) {
        val settings = current.settings
        val reader = ImageReader.newInstance(settings.width, settings.height, ImageFormat.YUV_420_888, MAX_IMAGES)
        current.reader = reader
        // Config first, so the phone sizes its decoder before the codec config arrives.
        current.emit(StreamMessage.Config(settings.width, settings.height, rotation))
        current.encoder = H264Encoder(
            settings.width,
            settings.height,
            encoderListener(current::emit, timing, clock) { error -> current.fail("the encoder failed (${error.message})") },
            settings,
        )
        reader.setOnImageAvailableListener({ onImage(current, it) }, current.frameHandler)

        val callback = object : CameraCaptureSession.StateCallback() {
            override fun onConfigured(session: CameraCaptureSession) {
                if (capture !== current) {
                    session.close()
                    return
                }
                current.session = session
                try {
                    val request = device.createCaptureRequest(CameraDevice.TEMPLATE_RECORD).apply {
                        addTarget(reader.surface)
                        set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, fpsRange)
                    }.build()
                    session.setRepeatingRequest(request, null, control)
                    Log.i(TAG, "Camera 0 streaming ${settings.width}x${settings.height}, frame-rate range $fpsRange")
                } catch (e: CameraAccessException) {
                    current.fail("camera 0 couldn't start (${e.message})")
                } catch (e: IllegalStateException) {
                    current.fail("camera 0 closed while starting")
                }
            }

            override fun onConfigureFailed(session: CameraCaptureSession) {
                current.fail("camera 0 couldn't be set up for ${settings.width}×${settings.height}")
            }
        }
        val outputs = listOf(OutputConfiguration(reader.surface))
        device.createCaptureSession(
            SessionConfiguration(SessionConfiguration.SESSION_REGULAR, outputs, controlExecutor, callback)
        )
    }

    /** Frame thread. Takes the newest image, dropping older ones, so a slow encoder never falls behind. */
    private fun onImage(current: Capture, reader: ImageReader) {
        val image = try {
            reader.acquireLatestImage()
        } catch (e: IllegalStateException) {
            Log.d(TAG, "Image reader closed", e)
            null
        } ?: return
        val arrivalNs = clock()
        try {
            val encoder = current.encoder
            if (!current.active || encoder == null) return
            val sensorNs = image.timestamp
            val ptsUs = sensorNs / 1_000
            timing.onSensor(ptsUs, sensorNs, arrivalNs)
            encoder.encode(toI420(image), ptsUs)
        } finally {
            image.close()
        }
    }

    private fun toI420(image: Image): I420Frame {
        val width = image.width
        val height = image.height
        val planes = image.planes
        val chromaWidth = width / 2
        val chromaHeight = height / 2
        return I420Frame(
            width = width,
            height = height,
            y = YuvConverter.readPlane(planes[0].buffer, width, height, planes[0].rowStride, planes[0].pixelStride),
            u = YuvConverter.readPlane(planes[1].buffer, chromaWidth, chromaHeight, planes[1].rowStride, planes[1].pixelStride),
            v = YuvConverter.readPlane(planes[2].buffer, chromaWidth, chromaHeight, planes[2].rowStride, planes[2].pixelStride),
        )
    }

    /** Control thread. */
    private fun close() {
        val current = capture ?: return
        capture = null
        current.active = false
        current.session?.close()
        current.device?.close()
        // The reader and encoder go on the frame thread, after any frame it is still copying.
        current.frameHandler.post {
            current.reader?.close()
            current.encoder?.release()
            current.encoder = null
        }
        current.frameThread.quitSafely()
    }

    companion object {
        private const val TAG = "Camera2Source"

        /** The colour camera. Camera 1 (the tracking camera) is never used. */
        const val CAMERA_ID = "0"

        /** Images the reader may hold: one being copied plus a little slack for the camera. */
        private const val MAX_IMAGES = 3
    }
}
