package com.example.glass_transmitter

import android.Manifest
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import android.util.Log
import android.widget.TextView
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.annotation.StringRes
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat

/**
 * Streams the glasses' camera to the paired phone over Bluetooth. Instead of a camera preview, the
 * screen says what is happening. Streaming runs only while this screen is showing.
 *
 * To stream the bundled test images instead of the camera:
 * adb shell am start -n com.example.glass_transmitter/.MainActivity --ez test_frames true
 */
class MainActivity : AppCompatActivity(), BluetoothSender.Listener {

    private lateinit var statusView: TextView
    private lateinit var source: StreamSource
    private lateinit var sender: BluetoothSender
    private var isStarted = false
    private var permissionRequestPending = false

    private val useTestFrames: Boolean
        get() = intent?.getBooleanExtra(EXTRA_TEST_FRAMES, false) == true

    private val permissionLauncher =
        registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) {
            permissionRequestPending = false
            if (isStarted) startStreamingIfPermitted()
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
        statusView = findViewById(R.id.status)
        source = if (useTestFrames) TestFrameSource(applicationContext) else CameraSource(this)
        sender = BluetoothSender(applicationContext, this, onKeyframeNeeded = { source.requestKeyframe() })

        val missing = requestedPermissions().filterNot(::isGranted)
        if (missing.isNotEmpty()) {
            permissionRequestPending = true
            permissionLauncher.launch(missing.toTypedArray())
        }
    }

    override fun onStart() {
        super.onStart()
        isStarted = true
        startStreamingIfPermitted()
    }

    override fun onStop() {
        super.onStop()
        isStarted = false
        sender.stop()
        source.stop()
    }

    override fun onStatus(status: BluetoothSender.Status) {
        statusView.text = when (status) {
            BluetoothSender.Status.LookingForPhone -> getString(R.string.status_waiting)
            BluetoothSender.Status.NoReceiverFound -> getString(R.string.status_no_receiver)
            BluetoothSender.Status.NoPairedDevices -> getString(R.string.status_no_paired)
            BluetoothSender.Status.BluetoothOff -> getString(R.string.status_bluetooth_off)
            is BluetoothSender.Status.Connected -> getString(
                if (useTestFrames) R.string.status_sending_test_images else R.string.status_capturing,
                status.phoneName,
            )
        }
    }

    override fun onConnected() {
        source.start(sink = sender::send, onError = { error ->
            Log.e(TAG, "Stream source failed; starting a fresh session", error)
            sender.dropConnection()
        })
    }

    override fun onDisconnected() {
        source.stop()
    }

    /** Starts looking for the phone once the permissions streaming needs are granted. */
    private fun startStreamingIfPermitted() {
        if (permissionRequestPending) return
        when {
            !useTestFrames && !isGranted(Manifest.permission.CAMERA) ->
                showStatus(R.string.status_camera_permission)
            needsConnectPermission() && !isGranted(Manifest.permission.BLUETOOTH_CONNECT) ->
                showStatus(R.string.status_bluetooth_permission)
            else -> sender.start()
        }
    }

    private fun requestedPermissions(): List<String> = buildList {
        if (!useTestFrames) add(Manifest.permission.CAMERA)
        add(Manifest.permission.RECORD_AUDIO)
        if (needsConnectPermission()) add(Manifest.permission.BLUETOOTH_CONNECT)
    }

    // Before Android 12 the Bluetooth permissions are granted at install time.
    private fun needsConnectPermission() = Build.VERSION.SDK_INT >= Build.VERSION_CODES.S

    private fun isGranted(permission: String) =
        ContextCompat.checkSelfPermission(this, permission) == PackageManager.PERMISSION_GRANTED

    private fun showStatus(@StringRes message: Int) {
        statusView.setText(message)
    }

    private companion object {
        const val TAG = "MainActivity"
        const val EXTRA_TEST_FRAMES = "test_frames"
    }
}
