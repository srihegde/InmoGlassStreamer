package com.example.glass_transmitter

import android.Manifest
import android.content.pm.PackageManager
import android.os.Bundle
import android.util.Log
import android.widget.Toast
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.Preview
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.camera.view.PreviewView
import androidx.core.content.ContextCompat
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import java.util.concurrent.Executors

class MainActivity : AppCompatActivity() {

    private lateinit var previewView: PreviewView
    private var webRtcClient: WebRtcClient? = null

    /** CameraX delivers frames for WebRTC here, off the main thread. */
    private val frameExecutor = Executors.newSingleThreadExecutor()

    // INTERNET is a normal permission granted at install time; only these need a runtime prompt.
    private val runtimePermissions = arrayOf(
        Manifest.permission.CAMERA,
        Manifest.permission.RECORD_AUDIO,
    )

    private val permissionLauncher =
        registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) { results ->
            if (results.values.any { !it }) {
                Toast.makeText(this, R.string.permissions_denied, Toast.LENGTH_LONG).show()
            }
            if (isGranted(Manifest.permission.CAMERA)) {
                startCamera()
            }
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContentView(R.layout.activity_main)
        ViewCompat.setOnApplyWindowInsetsListener(findViewById(R.id.main)) { v, insets ->
            val systemBars = insets.getInsets(WindowInsetsCompat.Type.systemBars())
            v.setPadding(systemBars.left, systemBars.top, systemBars.right, systemBars.bottom)
            insets
        }
        previewView = findViewById(R.id.preview_view)
        requestMissingPermissions()
    }

    override fun onDestroy() {
        super.onDestroy()
        frameExecutor.shutdown()
        webRtcClient?.dispose()
        webRtcClient = null
    }

    private fun requestMissingPermissions() {
        val missing = runtimePermissions.filterNot { isGranted(it) }
        if (missing.isEmpty()) {
            startCamera()
        } else {
            permissionLauncher.launch(missing.toTypedArray())
        }
    }

    private fun isGranted(permission: String) =
        ContextCompat.checkSelfPermission(this, permission) == PackageManager.PERMISSION_GRANTED

    private fun startCamera() {
        val cameraProviderFuture = ProcessCameraProvider.getInstance(this)
        cameraProviderFuture.addListener({
            try {
                val cameraProvider = cameraProviderFuture.get()
                val cameraSelector = selectCamera(cameraProvider)
                if (cameraSelector == null) {
                    Toast.makeText(this, R.string.no_camera, Toast.LENGTH_LONG).show()
                    return@addListener
                }
                val preview = Preview.Builder().build().also {
                    it.setSurfaceProvider(previewView.surfaceProvider)
                }
                val client = webRtcClient ?: WebRtcClient(applicationContext).also {
                    webRtcClient = it
                    it.connect(signalingHost, signalingPort)
                }
                // KEEP_ONLY_LATEST: drop frames rather than queue them when WebRTC
                // falls behind, so the stream stays close to live.
                val frameAnalysis = ImageAnalysis.Builder()
                    .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                    .build()
                    .also { analysis ->
                        analysis.setAnalyzer(frameExecutor) { image ->
                            try {
                                client.onCameraFrame(image)
                            } finally {
                                image.close()
                            }
                        }
                    }
                // Binding to the activity lifecycle lets CameraX open and close the camera
                // automatically as the activity starts and stops.
                cameraProvider.unbindAll()
                cameraProvider.bindToLifecycle(this, cameraSelector, preview, frameAnalysis)
            } catch (e: Exception) {
                Log.e(TAG, "Failed to start camera preview", e)
                Toast.makeText(this, R.string.camera_start_failed, Toast.LENGTH_LONG).show()
            }
        }, ContextCompat.getMainExecutor(this))
    }

    // Prefer a back-facing camera, but fall back to whatever camera the glasses expose,
    // since headsets may report their only camera as front-facing or external.
    private fun selectCamera(cameraProvider: ProcessCameraProvider): CameraSelector? {
        val cameras = cameraProvider.availableCameraInfos
        val camera = cameras.firstOrNull { it.lensFacing == CameraSelector.LENS_FACING_BACK }
            ?: cameras.firstOrNull()
        return camera?.cameraSelector
    }

    /**
     * Where the receiver is listening. The default suits an emulator: 10.0.2.2 is the
     * host machine, and "adb forward tcp:8080 tcp:8080" carries the port on to the
     * phone. Override for a phone on Wi-Fi with:
     * adb shell am start -n com.example.glass_transmitter/.MainActivity --es host <ip>
     */
    private val signalingHost: String
        get() = intent?.getStringExtra(EXTRA_HOST) ?: DEFAULT_SIGNALING_HOST

    private val signalingPort: Int
        get() = intent?.getIntExtra(EXTRA_PORT, DEFAULT_SIGNALING_PORT) ?: DEFAULT_SIGNALING_PORT

    private companion object {
        const val TAG = "MainActivity"
        const val EXTRA_HOST = "host"
        const val EXTRA_PORT = "port"
        const val DEFAULT_SIGNALING_HOST = "10.0.2.2"
        const val DEFAULT_SIGNALING_PORT = 8080
    }
}
