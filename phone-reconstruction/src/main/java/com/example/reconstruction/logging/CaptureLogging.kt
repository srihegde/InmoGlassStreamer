package com.example.reconstruction.logging

import android.util.Log
import com.example.reconstruction.calibration.Calibration
import com.example.reconstruction.input.InputKind
import com.example.reconstruction.link.ClockOffsetEstimator
import com.example.reconstruction.link.ClockSample
import com.example.reconstruction.link.LinkSnapshot
import com.example.reconstruction.pipeline.Keyframe
import com.example.reconstruction.pipeline.KeyframeStage
import com.example.reconstruction.settings.ReconSettings
import com.example.reconstruction.tracking.FusionGate
import com.example.reconstruction.tracking.MapMerge
import com.example.reconstruction.tracking.MapScale
import com.example.reconstruction.tracking.ScaleOutcome
import com.example.reconstruction.tracking.ScaleSampleRecord
import com.example.reconstruction.tracking.TrackResult
import com.example.reconstruction.tracking.TrackState
import com.example.reconstruction.tracking.TrackerCounts
import com.example.reconstruction.tracking.TrackingMode
import com.example.streamcore.StreamMessage
import org.json.JSONArray
import org.json.JSONException
import org.json.JSONObject
import java.io.Closeable
import java.io.File
import java.time.OffsetDateTime
import java.time.format.DateTimeFormatter
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger

/**
 * The run logs of [com.example.reconstruction.capture.CaptureCoordinator]'s captures: what the
 * coordinator hears, turned into a [RunLogger]'s files. Each capture with Logging on is a run, from
 * [start] to [finish], in its own folder under [root] (the app's external files, see [RunFiles.runDir]).
 * With Logging off [start] makes nothing: no folder, no files, no threads, and every other call returns
 * at once.
 *
 * `stream.bin` starts with the connection's set-up messages as they arrived before Start (the latest
 * Config, CodecConfig, CameraIntrinsics, SessionInfo, DeviceInfo and CalibrationInfo), so the run replays
 * on its own. The glasses send a new Config and CodecConfig at every StartCapture, so a glasses run
 * ([InputKind.GLASSES]) leaves out an earlier run's and starts with its own. Every message after Start
 * follows, except a FrameTiming for a frame from before the run's first frame (a run started partway
 * through a replayed glasses recording), whose frame isn't in it.
 * While a run is logged, a [UtilizationSampler] from [samplerFactory], if any, is sampled every
 * [samplePeriodMs] on a thread of its own ("run-utilization").
 *
 * [nanoClock] is the phone's elapsedRealtimeNanos, the clock of every phone time in the logs, which must be
 * the one the input stamps arrivals with. [wallClock] (written with its offset, to the millisecond) and
 * [appVersion] go into run.json, and [freeBytes] says how much space is left where the run is written.
 * The hooks may be called from any thread; [start] and [finish] from one thread at a time. [close]
 * finishes the run, if one is logged, and waits until every run's files are written: call it off the
 * main thread.
 */
class CaptureLogging(
    private val root: () -> File?,
    private val nanoClock: () -> Long,
    private val wallClock: () -> OffsetDateTime,
    private val appVersion: String,
    private val freeBytes: (File) -> Long = File::getUsableSpace,
    private val samplerFactory: () -> UtilizationSampler? = { null },
    private val samplePeriodMs: Long = 1_000L,
) : Closeable {

    /** Run [name] being logged, from [startNs] (phone clock). */
    private class Run(
        val name: String,
        val logger: RunLogger,
        private val sampling: ScheduledExecutorService?,
        @Volatile var deviceInfo: StreamMessage.DeviceInfo?,
        val startNs: Long,
    ) {
        val clockSamples = AtomicInteger()

        /** The tracker's NEW_MAP results: new maps and map resets. */
        val newMaps = AtomicInteger()

        /** ORB-SLAM3's merges of the tracked map into another, and how often fusion resumed after one. */
        val mapMerges = AtomicInteger()
        val fusionResumes = AtomicInteger()

        /** Camera-only: carry-overs of the model's map into an older one whose new scale samples disagreed. */
        val carryoversRejected = AtomicInteger()

        /** When the fusion gate first opened (phone clock); null until it has. */
        @Volatile var firstOpenNs: Long? = null

        /** Camera-only: when the map's depth scale first settled (phone clock); null until it has. */
        @Volatile var scaleSettledNs: Long? = null

        /** The pts of the run's first frame; until then, the largest there is. */
        @Volatile var firstFramePtsUs = Long.MAX_VALUE

        fun line(kind: LogKind, text: String) = logger.event(kind, text)

        /** Stops the sampling, waiting a little for a sample in progress, so none is logged after. */
        fun stopSampling() {
            val s = sampling ?: return
            s.shutdownNow()
            try {
                if (!s.awaitTermination(SAMPLING_STOP_MS, TimeUnit.MILLISECONDS)) Log.w(TAG, "A utilization sample is still running")
            } catch (e: InterruptedException) {
                Thread.currentThread().interrupt()
            }
        }
    }

    /** The connection's latest set-up message of each kind, with when it arrived. Guarded by itself. */
    private val setup = LinkedHashMap<Class<out StreamMessage>, Pair<StreamMessage, Long>>()

    /** The run being logged. Set holding [setup]'s lock, so a set-up message is either in its start or logged after it. */
    @Volatile private var current: Run? = null

    /** The loggers that may still be writing, so [close] can wait for them. Guarded by itself. */
    private val loggers = ArrayList<RunLogger>()

    /** The latest capture's log folder name (its run ID), from its start on; null if it wasn't logged. For the Done screen. */
    @Volatile var lastRunName: String? = null
        private set

    /** The folder for the send [transferId] (`views/<transferId>/`, beside `runs/`), or null if the phone's storage isn't available. */
    fun viewDir(transferId: String): File? = root()?.let { RunFiles.viewDir(it, transferId) }

    /** Whether a run is being logged. */
    val active: Boolean get() = current != null

    /** Whether run [runId] is being logged; with null, whether any run is. */
    fun isLogging(runId: String?): Boolean = current?.let { runId == null || it.name == runId } == true

    /** Whether the run being logged has stopped for lack of space; false without one. */
    val stoppedForStorage: Boolean get() = current?.logger?.stoppedForStorage == true

    /** A new connection from [input] (the sender, by name): its set-up starts afresh. */
    fun onConnected(input: String = "") {
        synchronized(setup) { setup.clear() }
        event(CONNECTED, input)
    }

    /** The connection ended, for [reason] (the sender closed it, or the exception, decoder or downlink failure). */
    fun onDisconnected(reason: String = "") = event(DISCONNECTED, reason)

    /** Every message from the input, received at [phoneRecvNs]; a frame's arrival is its `received` stage. */
    fun onRawMessage(m: StreamMessage, phoneRecvNs: Long) {
        val r = if (m.isSetUp()) {
            synchronized(setup) {
                setup[m.javaClass] = m to phoneRecvNs
                current
            }
        } else {
            current
        } ?: return
        if (m is StreamMessage.FrameTiming && m.ptsUs < r.firstFramePtsUs) return
        if (m is StreamMessage.Frame && r.firstFramePtsUs == Long.MAX_VALUE) r.firstFramePtsUs = m.presentationTimeUs
        if (m is StreamMessage.DeviceInfo) r.deviceInfo = m
        r.logger.raw(m, phoneRecvNs)
        if (m is StreamMessage.Frame) timing(r, m.presentationTimeUs, Stage.RECEIVED, phoneRecvNs)
    }

    /** The frame at [ptsUs] has reached [stage], now. */
    fun stage(ptsUs: Long, stage: Stage) {
        val r = current ?: return
        timing(r, ptsUs, stage, nanoClock())
    }

    /** For [com.example.reconstruction.pipeline.ReconstructionPipeline.onStage]. */
    fun onKeyframeStage(keyframe: Keyframe, s: KeyframeStage) = stage(
        keyframe.timestampUs,
        when (s) {
            KeyframeStage.DEPTH_DONE -> Stage.DEPTH_DONE
            KeyframeStage.ALIGNED -> Stage.ALIGNED
            KeyframeStage.FUSED -> Stage.FUSED
        },
    )

    fun onClockSample(s: ClockSample) {
        val r = current ?: return
        r.clockSamples.incrementAndGet()
        r.line(LogKind.CLOCK, "${s.pingId},${s.phoneSendNs},${s.glassesRecvNs},${s.glassesSendNs},${s.phoneRecvNs},${s.rttNs},${s.offsetNs}")
    }

    /** One of the link's periodic snapshots; its inter-arrival gaps and message counts go in one cell each, `;`-separated. */
    fun onLinkSnapshot(s: LinkSnapshot) {
        val r = current ?: return
        val gaps = s.gapsMs.joinToString(";", transform = ::decimal)
        r.line(
            LogKind.LINK,
            "${nanoClock()},${s.periodNs},${s.upBytes},${s.downBytes},${s.frames},${decimal(s.maxGapMs)},$gaps," +
                "${counts(s.upMessages)},${counts(s.downMessages)}",
        )
    }

    /**
     * The tracker's result for the frame at [ptsUs]; the pose cells are empty when it has none, and the
     * scale cell unless the pose is scaled (camera-only, once the map's scale has settled).
     */
    fun onTrackResult(ptsUs: Long, result: TrackResult) {
        val r = current ?: return
        if (result.state == TrackState.NEW_MAP) r.newMaps.incrementAndGet()
        val p = result.cameraToWorld
        val pose = if (p == null) {
            List(POSE_CELLS) { "" }
        } else {
            listOf(p.position.x, p.position.y, p.position.z, p.rotation.x, p.rotation.y, p.rotation.z, p.rotation.w).map(Double::toString)
        }
        val scale = result.scale?.toString().orEmpty()
        r.line(
            LogKind.POSES,
            (listOf(ptsUs.toString(), result.state.name, result.mapId.toString()) + pose + result.trackMs.toString() + scale).joinToString(","),
        )
    }

    /** The keyframe at [ptsUs] changed the model by [pointsAdded] points (fewer, if negative), to [pointsTotal]. */
    fun onModelUpdate(ptsUs: Long, pointsAdded: Int, pointsTotal: Int) {
        val r = current ?: return
        r.line(LogKind.MODEL, "${nanoClock()},$ptsUs,$pointsAdded,$pointsTotal")
    }

    /** The tracker's fusion gate changed, for events.csv; the first OPEN is the run's time to fusion. */
    fun onFusionGate(gate: FusionGate) {
        val r = current ?: return
        val now = nanoClock()
        if (gate == FusionGate.OPEN && r.firstOpenNs == null) r.firstOpenNs = now
        r.line(LogKind.EVENTS, "$now,$FUSION_GATE,${gate.name}")
    }

    /** Camera-only: the map's depth [scale] settled after [samples] keyframe samples, for events.csv and run.json. */
    fun onScaleSettled(scale: Double, samples: Int) {
        val r = current ?: return
        val now = nanoClock()
        if (r.scaleSettledNs == null) r.scaleSettledNs = now
        r.line(LogKind.EVENTS, "$now,$SCALE_SETTLED,${RunFiles.csvCell("$scale after $samples samples")}")
    }

    /**
     * Camera-only: a keyframe's depth scale sample and what it did, for scale-samples.csv; the scale becoming
     * uncertain or certain again also goes into events.csv.
     */
    fun onScaleSample(record: ScaleSampleRecord) {
        val r = current ?: return
        val now = nanoClock()
        val cells = listOf(
            now.toString(), record.ptsUs.toString(), record.mapId?.toString().orEmpty(), record.points.toString(),
            record.sample?.toString().orEmpty(), record.spread?.toString().orEmpty(), record.travel.toString(), record.outcome.csv,
            record.scale?.toString().orEmpty(),
        )
        r.line(LogKind.SCALE_SAMPLES, cells.joinToString(","))
        when (record.outcome) {
            ScaleOutcome.UNCERTAIN -> r.line(LogKind.EVENTS, "$now,$SCALE_UNCERTAIN,${RunFiles.csvCell("sample ${record.sample}, scale ${record.scale}")}")
            ScaleOutcome.RESTORED -> r.line(LogKind.EVENTS, "$now,$SCALE_RESTORED,${RunFiles.csvCell("scale ${record.scale}")}")
            else -> Unit
        }
    }

    /** ORB-SLAM3 merged the tracked map into an earlier one, for events.csv (`<from>,<into>`) and run.json. */
    fun onMapMerged(merge: MapMerge) {
        val r = current ?: return
        r.mapMerges.incrementAndGet()
        r.line(LogKind.EVENTS, "${nanoClock()},$MAP_MERGED,${RunFiles.csvCell("${merge.fromMapId},${merge.intoMapId}")}")
    }

    /**
     * Fusion opened again after ORB-SLAM3 merged the new map into the model's map, which goes on as map [mapId],
     * for events.csv and run.json.
     */
    fun onFusionResumed(mapId: Int) {
        val r = current ?: return
        r.fusionResumes.incrementAndGet()
        r.line(LogKind.EVENTS, "${nanoClock()},$FUSION_RESUMED,$mapId")
    }

    /**
     * Camera-only: the model's map was carried over into an older map, and its new scale samples' median over
     * the carried scale was [ratio]: [accepted] (fusion goes on) or not (it stops for good). For events.csv and
     * run.json.
     */
    fun onCarryover(ratio: Double, accepted: Boolean) {
        val r = current ?: return
        if (!accepted) r.carryoversRejected.incrementAndGet()
        r.line(LogKind.EVENTS, "${nanoClock()},${if (accepted) CARRYOVER_CHECKED else CARRYOVER_REJECTED},$ratio")
    }

    /** Something that happened, for events.csv: [name] is a short word, [detail] anything. */
    fun event(name: String, detail: String = "") {
        val r = current ?: return
        r.line(LogKind.EVENTS, "${nanoClock()},${RunFiles.csvCell(name)},${RunFiles.csvCell(detail)}")
    }

    /**
     * Starts logging run [runId] if [settings] have Logging on and there is somewhere to write it; true if
     * it did. Call it just before StartCapture goes out: run.json's start time is taken here, and the
     * glasses' first answers then land in the log. A [recordOnly] run has no tracker, depth or model. [calibration] is the one the tracker uses,
     * if any; [calibrationFromStream] says it came in the stream (run.json just says "stream" then).
     */
    fun start(runId: String, settings: ReconSettings, recordOnly: Boolean, calibration: Calibration? = null, calibrationFromStream: Boolean = false): Boolean {
        lastRunName = null
        if (!settings.logging) return false
        finish(null)
        val folder = root() ?: run {
            Log.w(TAG, "The phone's storage isn't available: run $runId isn't logged")
            return false
        }
        val logger = RunLogger(RunFiles.runDir(folder, runId), freeBytes = freeBytes, clock = nanoClock)
        synchronized(loggers) {
            loggers.removeAll { it.done }
            loggers += logger
        }
        // Made before taking the lock: the hooks wait for it.
        val sampler = samplerFactory()
        synchronized(setup) {
            if (settings.input == InputKind.GLASSES) {
                setup.remove(StreamMessage.Config::class.java)
                setup.remove(StreamMessage.CodecConfig::class.java)
            }
            val arrived = setup.values.sortedBy { it.second }
            val startNs = nanoClock()
            logger.start(runJson(runId, settings, recordOnly, calibration, calibrationFromStream, arrived.map { it.first }, startNs).toString())
            for ((m, recvNs) in arrived) logger.raw(m, recvNs)
            val device = arrived.map { it.first }.filterIsInstance<StreamMessage.DeviceInfo>().firstOrNull()
            current = Run(runId, logger, sampler?.let { startSampling(it, logger) }, device, startNs)
        }
        lastRunName = runId
        return true
    }

    /**
     * Finishes the run being logged, if any (and if it is [runId], when that is given), with the clock
     * offset [clock] last had, if known, and the run's latest DeviceInfo (the glasses send a new one with
     * each capture, so the one cached at the start may be an earlier run's). [tracker] is what the run's
     * tracker left out, for "tracker" (null without a tracker), which tracked with [mode] and, camera-only,
     * measured [scale]. [keyframes] are the capture's keyframes fused and skipped (null without a model).
     * Waits for a utilization sample in progress (a few milliseconds, at most a second) so that none is
     * logged after.
     */
    fun finish(
        clock: ClockOffsetEstimator?,
        runId: String? = null,
        tracker: TrackerCounts? = null,
        mode: TrackingMode? = null,
        scale: MapScale? = null,
        keyframes: KeyframeCounts? = null,
    ) {
        val r = synchronized(setup) {
            current?.takeIf { runId == null || it.name == runId }.also { if (it != null) current = null }
        } ?: return
        r.stopSampling()
        val summary = JSONObject()
            .put("end", now())
            .put(
                "clock",
                JSONObject()
                    .put("finalOffsetNs", clock?.offsetNs ?: JSONObject.NULL)
                    .put("rttNs", clock?.rttNs ?: JSONObject.NULL)
                    .put("samples", r.clockSamples.get()),
            )
            .put("tracker", tracker?.let { trackerJson(r, it, mode, scale) } ?: JSONObject.NULL)
            .put(
                "keyframes",
                keyframes?.let { JSONObject().put("fused", it.fused).put("skippedCandidates", it.skipped) } ?: JSONObject.NULL,
            )
        r.deviceInfo?.let { summary.put("deviceInfo", jsonOrText(it.json)) }
        r.logger.finish(summary.toString())
    }

    /**
     * run.json's "tracker": [c], the new maps, ORB-SLAM3's map merges, the fusion resumes after them and the
     * carry-overs rejected, the
     * seconds from the run's start to fusion first opening, the [mode], and camera-only the depth [scale]:
     * its samples over every map, the seconds to it settling, and each map's samples and final scale (null
     * if it never settled). Those are null with the IMU.
     */
    private fun trackerJson(r: Run, c: TrackerCounts, mode: TrackingMode?, scale: MapScale?): JSONObject = JSONObject()
        .put("mode", mode?.logName ?: JSONObject.NULL)
        .put("framesSkippedBySchedule", c.framesSkippedBySchedule)
        .put("framesDroppedNoImu", c.framesDroppedNoImu)
        .put("framesDroppedByQueue", c.framesDroppedByQueue)
        .put("imuReadingsTrimmed", c.imuReadingsTrimmed)
        .put("newMaps", r.newMaps.get())
        .put("mapMerges", r.mapMerges.get())
        .put("fusionResumes", r.fusionResumes.get())
        .put("carryoversRejected", r.carryoversRejected.get())
        .put("trackerRestarts", c.trackerRestarts)
        .put("timeToFirstOpenS", r.firstOpenNs?.let { (it - r.startNs) / NS_PER_S } ?: JSONObject.NULL)
        .put("scaleSamples", scale?.totalSamples ?: JSONObject.NULL)
        .put("scaleSettledS", r.scaleSettledNs?.let { (it - r.startNs) / NS_PER_S } ?: JSONObject.NULL)
        .put(
            "finalScalePerMap",
            scale?.let {
                JSONArray().apply {
                    for (m in it.records) {
                        put(JSONObject().put("mapId", m.mapId).put("samples", m.samples).put("finalScale", m.finalScale ?: JSONObject.NULL))
                    }
                }
            } ?: JSONObject.NULL,
        )

    override fun close() {
        finish(null)
        val all = synchronized(loggers) { loggers.toList().also { loggers.clear() } }
        all.forEach(RunLogger::close)
    }

    private fun timing(r: Run, ptsUs: Long, stage: Stage, phoneNs: Long) = r.line(LogKind.PHONE_TIMING, "$ptsUs,${stage.csv},$phoneNs")

    private fun startSampling(sampler: UtilizationSampler, logger: RunLogger): ScheduledExecutorService =
        Executors.newSingleThreadScheduledExecutor { Thread(it, "run-utilization") }.apply {
            scheduleAtFixedRate({
                try {
                    logger.event(LogKind.UTILIZATION, sampler.sample())
                } catch (e: RuntimeException) {
                    // A failed sample mustn't end the sampling.
                    Log.w(TAG, "Couldn't sample the phone's load", e)
                }
            }, 0L, samplePeriodMs, TimeUnit.MILLISECONDS)
        }

    private fun now(phoneNs: Long = nanoClock()) = JSONObject().put("wallClock", WALL_CLOCK.format(wallClock())).put("phoneNs", phoneNs)

    private fun runJson(
        runId: String,
        settings: ReconSettings,
        recordOnly: Boolean,
        calibration: Calibration?,
        calibrationFromStream: Boolean,
        setUp: List<StreamMessage>,
        startNs: Long,
    ): JSONObject = JSONObject()
        .put("runId", runId)
        .put("recordOnly", recordOnly)
        .put("input", settings.input.name.lowercase(Locale.ROOT))
        .put("source", setUp.filterIsInstance<StreamMessage.SessionInfo>().firstOrNull()?.description ?: JSONObject.NULL)
        .put("start", now(startNs))
        .put("settings", settingsJson(settings))
        .put("deviceInfo", setUp.filterIsInstance<StreamMessage.DeviceInfo>().firstOrNull()?.let { jsonOrText(it.json) } ?: JSONObject.NULL)
        .put(
            "calibration",
            when {
                calibration == null -> JSONObject.NULL
                calibrationFromStream -> STREAM
                else -> calibrationJson(calibration)
            },
        )
        .put("appVersion", appVersion)
        .put("orbSlam3Commit", ORB_SLAM3_COMMIT)
        .put("utilization", UTILIZATION_NOTES)

    /** The calibration in use, with the keys of the calibration files (tools/replay/calibration_json.py). */
    private fun calibrationJson(c: Calibration): JSONObject {
        val keys = if (c.distortionModel == Calibration.RADTAN) listOf("k1", "k2", "p1", "p2", "k3") else listOf("k1", "k2", "k3", "k4")
        val distortion = JSONObject().put("model", c.distortionModel)
        keys.forEachIndexed { i, k -> distortion.put(k, c.distortion[i]) }
        return JSONObject()
            .put("deviceId", c.deviceId)
            .put("width", c.width)
            .put("height", c.height)
            .put("fx", c.fx)
            .put("fy", c.fy)
            .put("cx", c.cx)
            .put("cy", c.cy)
            .put("distortion", distortion)
            .put("T_imu_cam", JSONArray().apply { for (r in 0 until 4) put(JSONArray().apply { for (k in 0 until 4) put(c.tImuCam[r * 4 + k]) }) })
            .put("timeOffsetS", c.timeOffsetS)
            .put(
                "imu",
                JSONObject()
                    .put("rateHz", c.imuRateHz)
                    .put("gyroNoiseDensity", c.gyroNoiseDensity)
                    .put("gyroRandomWalk", c.gyroRandomWalk)
                    .put("accelNoiseDensity", c.accelNoiseDensity)
                    .put("accelRandomWalk", c.accelRandomWalk)
                    .put("isDefault", c.imuIsDefault),
            )
            .put("reprojectionErrorPx", c.reprojectionErrorPx ?: JSONObject.NULL)
    }

    /** A capture's keyframes for run.json: [fused] into the model, and [skipped] (see ReconstructionPipeline.skippedCount). */
    data class KeyframeCounts(val fused: Int, val skipped: Int)

    companion object {
        /** The ORB-SLAM3 commit the tracker is built from, as pinned in tools/third_party/fetch_orbslam3.sh (plus its patches). */
        const val ORB_SLAM3_COMMIT = "4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4"

        // What events.csv calls what happened.
        const val CONNECTED = "connected"
        const val DISCONNECTED = "disconnected"
        const val PHASE = "phase"
        const val CAPTURE_STATUS = "capture_status"
        const val FUSION_GATE = "fusion_gate"
        const val SCALE_MEASURING = "scale_measuring"
        const val SCALE_SETTLED = "scale_settled"
        const val SCALE_UNCERTAIN = "scale_uncertain"
        const val SCALE_RESTORED = "scale_restored"
        const val MAP_MERGED = "map_merged"
        const val FUSION_RESUMED = "fusion_resumed"
        const val FUSION_STOPPED = "fusion_stopped"
        const val CARRYOVER_CHECKED = "carryover_checked"
        const val CARRYOVER_REJECTED = "carryover_rejected"
        const val TRACKER_FAILED = "tracker_failed"
        const val KEYFRAME_FAILED = "keyframe_failed"
        const val DECODER_ERROR = "decoder_error"

        private const val TAG = "CaptureLogging"
        private const val SAMPLING_STOP_MS = 1_000L
        private val WALL_CLOCK: DateTimeFormatter = DateTimeFormatter.ofPattern("yyyy-MM-dd'T'HH:mm:ss.SSSXXX", Locale.ROOT)
        private const val STREAM = "stream"
        private const val POSE_CELLS = 7
        private const val NS_PER_S = 1e9

        /** What utilization.csv's columns are, and what the phone doesn't let an app measure. */
        private val UTILIZATION_NOTES: JSONObject
            get() = JSONObject()
                .put("cpuApp", "the app's CPU time (user and system, /proc/self/stat) over the time since the previous sample, in cores")
                .put("memAppBytes", "the app's PSS (Debug.getPss), native memory included")
                .put("thermalStatus", "PowerManager.getCurrentThermalStatus: 0 none to 6 shutdown")
                .put("thermalHeadroom", "PowerManager.getThermalHeadroom(0): 1.0 is where throttling starts")
                .put("gpu", "busy percentage where an app can read it, otherwise unavailable")
                .put("cpuTotal", "unavailable: apps can't read /proc/stat")
                .put("npu", "unavailable: Android exposes no NPU load to apps")

        /** [s] as run.json, and a send's view.json, records them. */
        fun settingsJson(s: ReconSettings): JSONObject = JSONObject()
            .put("input", s.input.name)
            .put("trackingMode", s.trackingMode.name)
            .put("roomSize", s.roomSize.name)
            .put("voxelSizeM", exact(s.voxelSizeM))
            .put("maxDepthM", exact(s.maxDepthM))
            .put("voxelOverrideM", s.voxelOverrideM?.let(::exact) ?: JSONObject.NULL)
            .put("depthRangeOverrideM", s.depthRangeOverrideM?.let(::exact) ?: JSONObject.NULL)
            .put("processor", s.processor.name)
            .put("saveEachModel", s.saveEachModel)
            .put("logging", s.logging)
            .put(
                "stream",
                JSONObject()
                    .put("width", s.stream.width)
                    .put("height", s.stream.height)
                    .put("fps", s.stream.fps)
                    .put("bitrateBps", s.stream.bitrateBps)
                    .put("keyframeIntervalMs", s.stream.keyframeIntervalMs)
                    .put("imuRateHz", s.stream.imuRateHz),
            )

        private fun StreamMessage.isSetUp() =
            this is StreamMessage.Config || this is StreamMessage.CodecConfig || this is StreamMessage.CameraIntrinsics ||
                this is StreamMessage.SessionInfo || this is StreamMessage.DeviceInfo || this is StreamMessage.CalibrationInfo

        private fun decimal(x: Double) = String.format(Locale.ROOT, "%.3f", x)

        /** E.g. "3:30;8:61": wire type and count, by type. */
        private fun counts(byType: Map<Int, Int>) = byType.toSortedMap().entries.joinToString(";") { "${it.key}:${it.value}" }

        /** A float setting as the decimal it was written as (0.02, not 0.019999999552965164). */
        private fun exact(x: Float) = x.toString().toDouble()

        private fun jsonOrText(text: String): Any =
            try {
                JSONObject(text)
            } catch (e: JSONException) {
                text
            }
    }
}
