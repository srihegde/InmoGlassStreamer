package com.example.glass_transmitter

import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import android.util.Log
import com.example.streamcore.ImuKind
import com.example.streamcore.ImuSample
import com.example.streamcore.StreamMessage
import com.example.streamcore.StreamProtocol

/**
 * The glasses' accelerometer and gyroscope. Both are requested at the capture's IMU rate and every
 * reading is sent as it arrives, without resampling, grouped by an [ImuBatcher]. Each sample keeps
 * its `SensorEvent.timestamp`, which is on the same elapsed-realtime clock as the camera's frames.
 * The sensors run only between [start] and [stop]; batches arrive on the sensor thread.
 */
class ImuSource(
    private val sensorManager: SensorManager,
    private val clock: () -> Long = SystemClock::elapsedRealtimeNanos,
) : ImuPort {

    private val accelerometer: Sensor? = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    private val gyroscope: Sensor? = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)

    override val available = accelerometer != null && gyroscope != null

    /** One start-to-stop run, with its own thread and batcher, so a restart never mixes runs. */
    private inner class Run(output: (StreamMessage.ImuBatch) -> Unit) : SensorEventListener {
        val thread = HandlerThread("imu").apply { start() }
        val handler = Handler(thread.looper)
        val batcher = ImuBatcher(emit = output)

        override fun onSensorChanged(event: SensorEvent) {
            val kind = when (event.sensor.type) {
                Sensor.TYPE_ACCELEROMETER -> ImuKind.ACCEL
                Sensor.TYPE_GYROSCOPE -> ImuKind.GYRO
                else -> return
            }
            // The framework reuses event objects, so the values are copied here.
            val values = event.values
            batcher.add(ImuSample(kind, event.timestamp, values[0], values[1], values[2]), clock())
        }

        override fun onAccuracyChanged(sensor: Sensor, accuracy: Int) = Unit
    }

    private var run: Run? = null

    @Synchronized
    override fun start(rateHz: Int, output: (StreamMessage.ImuBatch) -> Unit): Boolean {
        stop()
        if (accelerometer == null || gyroscope == null) {
            Log.w(TAG, "These glasses lack an accelerometer or gyroscope")
            return false
        }
        val current = Run(output)
        run = current
        val periodUs = 1_000_000 / rateHz
        for (sensor in listOf(accelerometer, gyroscope)) {
            if (!sensorManager.registerListener(current, sensor, periodUs, 0, current.handler)) {
                Log.w(TAG, "Could not start ${sensor.name}")
                stop()
                return false
            }
        }
        Log.i(TAG, "IMU requested every $periodUs µs")
        return true
    }

    @Synchronized
    override fun stop() {
        val current = run ?: return
        run = null
        sensorManager.unregisterListener(current)
        // On the sensor thread, after any reading still being handled; doesn't wait for it.
        current.handler.post { current.batcher.flush() }
        current.thread.quitSafely()
    }

    private companion object {
        const val TAG = "ImuSource"
    }
}

/**
 * Groups motion samples into [StreamMessage.ImuBatch]es. A batch goes out once it holds [maxSamples]
 * samples or its first sample has waited [maxAgeNs], so the phone gets IMU data at least that often
 * without a message per sample. The wait is counted from when the first sample was added, not from
 * its sensor timestamp, so a burst of late readings from the sensor's FIFO still forms one batch.
 * Not thread-safe: use it from the sensor thread.
 */
class ImuBatcher(
    val maxSamples: Int = 64,
    val maxAgeNs: Long = 15_000_000,
    val emit: (StreamMessage.ImuBatch) -> Unit,
) {

    init {
        require(maxSamples in 1..StreamProtocol.MAX_IMU_SAMPLES) {
            "maxSamples must be in 1..${StreamProtocol.MAX_IMU_SAMPLES}, was $maxSamples"
        }
    }

    private var samples = ArrayList<ImuSample>(maxSamples)
    private var firstAddedNs = 0L

    /** Adds [s], which arrived at [nowNs], and sends the batch if it is full or old enough. */
    fun add(s: ImuSample, nowNs: Long) {
        if (samples.isEmpty()) firstAddedNs = nowNs
        samples.add(s)
        if (samples.size >= maxSamples || nowNs - firstAddedNs >= maxAgeNs) flush()
    }

    /** Sends whatever is waiting. Does nothing when nothing is. */
    fun flush() {
        if (samples.isEmpty()) return
        val batch = StreamMessage.ImuBatch(samples)
        samples = ArrayList(maxSamples)
        emit(batch)
    }
}
