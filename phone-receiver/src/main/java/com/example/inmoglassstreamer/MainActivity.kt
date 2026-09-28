package com.example.inmoglassstreamer

import android.Manifest
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothManager
import android.content.Intent
import android.content.pm.PackageManager
import android.os.Bundle
import android.util.Log
import android.view.Surface
import android.view.SurfaceHolder
import android.view.View
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat

/**
 * Shows the stream from the glasses and nothing else: the video, letterboxed on black, with no
 * controls or text. Progress is logged under the BluetoothReceiver tag. Receiving runs only while
 * this screen is showing.
 *
 * To loop the bundled test images instead of receiving:
 * adb shell am start -n com.example.inmoglassstreamer/.MainActivity --ez test_frames true
 */
class MainActivity : AppCompatActivity(), VideoDisplay, SurfaceHolder.Callback {

    private lateinit var videoView: VideoSurfaceView
    private var receiver: BluetoothReceiver? = null
    private var testFramePlayer: TestFramePlayer? = null
    private var isStarted = false

    @Volatile private var currentSurface: Surface? = null

    override val surface: Surface?
        get() = currentSurface

    private val useTestFrames: Boolean
        get() = intent?.getBooleanExtra(EXTRA_TEST_FRAMES, false) == true

    private val permissionLauncher =
        registerForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
            if (!granted) {
                Log.w(TAG, "Bluetooth permission refused; nothing can be received")
            } else if (isStarted) {
                startReceiving()
            }
        }

    // The receiver keeps retrying, so it starts listening as soon as Bluetooth comes on.
    private val enableBluetoothLauncher =
        registerForActivityResult(ActivityResultContracts.StartActivityForResult()) {}

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContentView(R.layout.activity_main)
        videoView = findViewById(R.id.video)
        videoView.holder.addCallback(this)
        // Receiving: hidden until the glasses say what they are sending.
        if (!useTestFrames) videoView.visibility = View.INVISIBLE
    }

    override fun onStart() {
        super.onStart()
        isStarted = true
        if (useTestFrames) {
            testFramePlayer = TestFramePlayer(applicationContext, videoView).also { it.start() }
        } else if (hasConnectPermission()) {
            startReceiving()
        } else {
            permissionLauncher.launch(Manifest.permission.BLUETOOTH_CONNECT)
        }
    }

    override fun onStop() {
        super.onStop()
        isStarted = false
        receiver?.stop()
        receiver = null
        testFramePlayer?.stop()
        testFramePlayer = null
    }

    override fun showVideo(width: Int, height: Int) {
        runOnUiThread {
            videoView.setVideoSize(width, height)
            videoView.visibility = View.VISIBLE
        }
    }

    override fun clearVideo() {
        // Hiding the view drops its surface, which clears the last picture.
        runOnUiThread { videoView.visibility = View.INVISIBLE }
    }

    override fun surfaceCreated(holder: SurfaceHolder) {
        currentSurface = holder.surface
    }

    override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) = Unit

    override fun surfaceDestroyed(holder: SurfaceHolder) {
        currentSurface = null
    }

    private fun startReceiving() {
        if (receiver != null) return
        val adapter = getSystemService(BluetoothManager::class.java)?.adapter
        if (adapter == null) {
            Log.e(TAG, "This device has no Bluetooth")
            return
        }
        if (!adapter.isEnabled) {
            enableBluetoothLauncher.launch(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE))
        }
        receiver = BluetoothReceiver(adapter, this).also { it.start() }
    }

    private fun hasConnectPermission() =
        ContextCompat.checkSelfPermission(this, Manifest.permission.BLUETOOTH_CONNECT) ==
            PackageManager.PERMISSION_GRANTED

    private companion object {
        const val TAG = "MainActivity"
        const val EXTRA_TEST_FRAMES = "test_frames"
    }
}
