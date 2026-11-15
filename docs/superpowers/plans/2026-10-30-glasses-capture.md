# Glasses Capture (Project 2) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The Inmo Air 2 streams colour video, IMU, timing and stats to the Pixel 8a over Bluetooth; the phone tracks the head with ORB-SLAM3 (monocular-inertial), builds the project 1 model live, controls capture over a new return channel, and (when Logging is on) saves everything needed for the later Part A, Part B and project 3 evaluations; calibration and dataset tools run on the Mac.

**Architecture:** `stream-core` gains uplink and downlink message types (both directions over the existing RFCOMM socket, and over TCP for replays). `glass-transmitter` switches to Camera2 on camera 0 plus IMU, driven by downlink commands, and writes nothing to storage. `phone-reconstruction` adds a Bluetooth input, session control, a calibration store, an ORB-SLAM3 tracker (C++/JNI, GPL-3.0) that feeds project 1's `PoseBuffer`, and a run logger. Python tools add the calibration solver, dataset converters with IMU, trajectory accuracy and a log validator.

**Tech Stack:**

| Area | Stack |
|---|---|
| Phone | Kotlin, NDK 30.0.16248370, CMake 4.1.2, ORB-SLAM3 (pinned commit; bundled DBoW2, g2o, Sophus), Eigen 3.4, OpenCV 4.14.0 (existing dependency) |
| Glasses | Kotlin only (32-bit ABI, Android 9), Camera2, SensorManager, MediaCodec |
| Mac | Python 3.14 venv (`tools/replay/.venv`: numpy, scipy, pillow, pytest, plus `opencv-contrib-python` for ChArUco), Homebrew CMake for host builds |

**Spec:** `docs/superpowers/specs/2026-10-30-glasses-capture-design.md` (approved 2026-10-30). Read it before any task; it records the spike facts (camera conflict, clocks, rates).

## Global Constraints

**Glasses**
- The glasses write **nothing** to storage: no files, no databases, no SharedPreferences. The existing "last good device" preference in `BluetoothSender` becomes in-memory only.
- The glasses app stays Kotlin with no native code (32-bit only device). minSdk 28.
- The glasses app never opens camera 1 and never uses the Inmo SDK in project 2.
- Never touch other packages installed on the shared glasses (serial `YM00DEC8P06379`); install only `com.example.glass_transmitter`.

**Phone and protocol**
- `stream-core`: minSdk 28, Java 1.8; existing message layouts (types 1–6) and `StreamProtocol.VERSION = 1` unchanged. New types are added (layouts in Task 1).
- All glasses timestamps are on the glasses' `SystemClock.elapsedRealtimeNanos()` clock (camera `SENSOR_TIMESTAMP` and `SensorEvent.timestamp` use it too). All phone timestamps use the phone's `SystemClock.elapsedRealtimeNanos()`.
- Pose convention unchanged: camera-to-world, metres, OpenCV camera axes.
- **Logging is off by default.** With it off, no run folder, no log files, no logger threads.
- `phone-reconstruction` is GPL-3.0 once it links ORB-SLAM3; the rest of the repo stays MIT.

**Stream settings (phone Settings, sent in `StartCapture`)**

| Setting | Options | Default |
|---|---|---|
| Resolution | 320×240, 640×480, 1280×720 | 640×480 |
| Frame rate | 15, 24, 30 fps | 30 |
| Bitrate | 0.5, 1, 1.5, 2, 3 Mbps | 1 Mbps |
| Keyframe interval | 0.5, 1, 2 s | 1 s |
| IMU rate | 400 Hz (fixed in project 2) | 400 |

**Screen copy (exact)**
- Glasses: `● Recording %1$s` (red dot), `● Paused %1$s` (amber dot), `Connected to %1$s`, `Looking for the phone…` (existing statuses stay).
- Phone banners: `Calibrate these glasses at %1$s first`, `These glasses don't send motion data`, `The glasses' camera didn't start: %1$s`, `Walk a few steps slowly to start tracking` (changed on 2026-11-02 from `Move your head slowly to start tracking`: pure head rotation cannot initialise monocular-inertial tracking), `Tracking lost: look back at somewhere you've already scanned` (lost), `Tracking lost: go back to a place you already scanned` (after a new map, while ORB-SLAM3 can still merge it into the model's map and fusion resume; 2026-11-13), `Tracking lost: press Stop to save` (when fusion can never resume: a reset in place, a tracker restart after fusing), `Logging stopped: the phone is low on storage`.
- Phone buttons: `Record only` (visible only when Logging is on, in Ready).

**Commits:** none unless the user asks (same as project 1). Each task ends with a checkpoint step.

## Review Focus

1. **Bluetooth drops mid-capture and reconnects.** Glasses stop the camera and IMU and show status; the phone shows "Input lost", resends `StartCapture` with the same run ID on reconnect, and the tracker's reset is handled by the tracking-loss rule. Tests: Task 6 `reconnectDuringCaptureResendsStart`; Task 9 `disconnectStopsCameraAndImu`.
2. **Clock-sync samples with asymmetric or spiky delays, and few samples.** The offset estimate follows the lowest-round-trip samples and is never NaN. Test: Task 2 `ClockOffsetEstimatorTest`.
3. **IMU samples late, missing, duplicated or out of order relative to frames.** A frame goes to the tracker only once IMU covers its time; a frame whose IMU never arrives is dropped and counted, never tracked with a guessed IMU. Test: Task 2 `ImuSyncTest`.
4. **Logging under backpressure and low storage.** Entries are dropped and counted, capture is unaffected, logging stops cleanly when storage runs low. Test: Task 10 `RunLoggerTest`.
5. **Glasses asked for settings they can't do** (size or fps unsupported, camera held by another app). They report `CaptureStatus.ERROR` with a reason; the phone shows the camera banner and stays in Ready. Tests: Task 9 `unsupportedSettingsReportError`; Task 6 `captureErrorShowsBannerAndStaysReady`.

---

## Phase A: Protocol and core logic

### Task 1: Stream additions in `stream-core` and the Python mirror

**Files:**
- Modify: `stream-core/src/main/java/com/example/streamcore/StreamMessage.kt`, `StreamReader.kt`, `StreamWriter.kt`, `H264Encoder.kt`
- Create: `stream-core/src/main/java/com/example/streamcore/StreamSettings.kt`
- Modify: `stream-core/src/test/java/com/example/streamcore/StreamWireFormatTest.kt`
- Create: `stream-core/src/test/resources/wire-golden-p2.bin` (generated by the test, like `wire-golden.bin`)
- Modify: `tools/replay/streamwire.py`, `tools/replay/tests/test_streamwire.py`

**Interfaces:**
- Produces (Kotlin, package `com.example.streamcore`):
  ```kotlin
  data class StreamSettings(val width: Int = 640, val height: Int = 480, val fps: Int = 30,
                            val bitrateBps: Int = 1_000_000, val keyframeIntervalMs: Int = 1000, val imuRateHz: Int = 400)
  enum class ImuKind(val wire: Int) { ACCEL(1), GYRO(2) }
  class ImuSample(val kind: ImuKind, val timestampNs: Long, val x: Float, val y: Float, val z: Float)  // equals/hashCode by value
  enum class CaptureState(val wire: Int) { IDLE(0), STARTING(1), CAPTURING(2), PAUSED(3), ERROR(4) }
  // New StreamMessage subclasses:
  data class DeviceInfo(val json: String)                 // type 7, UTF-8 JSON ≤ 4096 bytes
  class ImuBatch(val samples: List<ImuSample>)            // type 8
  data class FrameTiming(val ptsUs: Long, val sensorNs: Long, val arrivalNs: Long, val encodeInNs: Long,
                         val encodeOutNs: Long, val enqueueNs: Long, val writeStartNs: Long, val writeEndNs: Long,
                         val sizeBytes: Int, val keyframe: Boolean)   // type 9
  data class GlassesStats(val json: String)               // type 10, UTF-8 JSON ≤ 4096 bytes
  data class ClockPong(val pingId: Int, val phoneSendNs: Long, val glassesRecvNs: Long, val glassesSendNs: Long) // type 11
  data class CaptureStatus(val state: CaptureState, val runId: String, val message: String)  // type 12
  data class CalibrationInfo(val json: String)            // type 13, UTF-8 JSON ≤ 16384 bytes (replays only)
  data class StartCapture(val runId: String, val settings: StreamSettings)  // type 20 (downlink)
  data class PauseCapture(val runId: String)              // type 21
  data class ResumeCapture(val runId: String)             // type 22
  data class StopCapture(val runId: String)               // type 23
  data class ClockPing(val pingId: Int, val phoneSendNs: Long)  // type 24
  ```
  `H264Encoder(width, height, listener, settings: StreamSettings = StreamSettings(StreamProtocol.TARGET_WIDTH, StreamProtocol.TARGET_HEIGHT, StreamProtocol.FRAME_RATE, StreamProtocol.BIT_RATE, StreamProtocol.KEYFRAME_INTERVAL_SECONDS * 1000))` — the new parameter feeds `KEY_BIT_RATE`, `KEY_FRAME_RATE`, `KEY_I_FRAME_INTERVAL` (seconds, rounded up, minimum 1); the default reproduces today's behaviour exactly.
- Produces (Python, `streamwire.py`): dataclasses with the same names and fields in snake_case, `encode()` and `read_messages()` support for types 7–13 and 20–24.

**Byte layouts** (big-endian, after the 1-byte type and 4-byte length; strings are u16 length + UTF-8 bytes unless noted)

| Type | Payload |
|---|---|
| 7 `DeviceInfo` | UTF-8 JSON (whole payload), ≤ 4096 bytes |
| 8 `ImuBatch` | u16 count (1..512), then per sample: u8 kind, i64 timestampNs, f32 x, y, z (21 bytes) |
| 9 `FrameTiming` | i64 ptsUs, i64 sensorNs, i64 arrivalNs, i64 encodeInNs, i64 encodeOutNs, i64 enqueueNs, i64 writeStartNs, i64 writeEndNs, u32 sizeBytes, u8 flags (bit 0 keyframe) = 69 bytes |
| 10 `GlassesStats` | UTF-8 JSON (whole payload), ≤ 4096 bytes |
| 11 `ClockPong` | u32 pingId, i64 phoneSendNs, i64 glassesRecvNs, i64 glassesSendNs = 28 bytes |
| 12 `CaptureStatus` | u8 state, string runId (≤ 64 bytes), string message (≤ 256 bytes) |
| 13 `CalibrationInfo` | UTF-8 JSON (whole payload), ≤ 16384 bytes |
| 20 `StartCapture` | string runId (≤ 64), u16 width, u16 height, u8 fps, u32 bitrateBps, u32 keyframeIntervalMs, u16 imuRateHz |
| 21/22/23 | string runId |
| 24 `ClockPing` | u32 pingId, i64 phoneSendNs = 12 bytes |

**Reader rules:** `ProtocolException` for wrong sizes, a count of 0 or > 512, an unknown `ImuKind`/`CaptureState`, non-finite IMU floats, invalid UTF-8, JSON payloads over their limit, width/height/fps/bitrate/keyframe/IMU values ≤ 0. JSON is not parsed by the reader (just valid UTF-8).

- [ ] **Step 1: Write the failing Kotlin tests** in `StreamWireFormatTest`: round trip of every new type; each rejection rule above; `encoderDefaultSettingsMatchProtocolConstants` (the default `StreamSettings` passed by `H264Encoder` equals 320×240, 30, 400 000, 1000 ms); `matchesGoldenBytesP2` over this exact list (writes `wire-golden-p2.bin` on first run, then compares):
  ```kotlin
  val goldenP2 = listOf(
      StreamMessage.DeviceInfo("""{"model":"Air2","deviceId":"test-device","appVersion":"2.0"}"""),
      StreamMessage.ImuBatch(listOf(ImuSample(ImuKind.GYRO, 1_000_000L, 0.1f, -0.2f, 0.3f), ImuSample(ImuKind.ACCEL, 1_002_500L, 0f, 9.81f, 0f))),
      StreamMessage.FrameTiming(33_333L, 33_333_000L, 58_000_000L, 59_000_000L, 71_000_000L, 72_000_000L, 73_000_000L, 80_000_000L, 12_345, true),
      StreamMessage.GlassesStats("""{"cpuApp":0.42,"battery":87}"""),
      StreamMessage.ClockPong(7, 1_000L, 2_000L, 2_500L),
      StreamMessage.CaptureStatus(CaptureState.ERROR, "run-1", "camera busy"),
      StreamMessage.CalibrationInfo("""{"fx":500.0}"""),
      StreamMessage.StartCapture("run-1", StreamSettings()),
      StreamMessage.PauseCapture("run-1"), StreamMessage.ResumeCapture("run-1"), StreamMessage.StopCapture("run-1"),
      StreamMessage.ClockPing(7, 1_000L),
  )
  ```
  The existing `wire-golden.bin` test must keep passing unchanged.
- [ ] **Step 2:** `./gradlew :stream-core:testDebugUnitTest` → compile errors.
- [ ] **Step 3:** Implement the types, reader/writer cases and the `H264Encoder` settings parameter.
- [ ] **Step 4:** Run twice: first run fails only `matchesGoldenBytesP2` ("Golden file created…"), second run passes everything.
- [ ] **Step 5: Python mirror.** Add the types to `streamwire.py`; add `test_encodes_golden_p2_messages` and `test_reads_golden_p2_messages` (same list) and rejection tests for count 0, unknown kind and oversized JSON. Run `tools/replay/.venv/bin/pytest tools/replay/tests -q` → all pass.
- [ ] **Step 6: Checkpoint.** `./gradlew :glass-transmitter:assembleDebug :phone-receiver:assembleDebug :phone-reconstruction:testDebugUnitTest` succeeds (add `else -> Unit` branches where a `when` over `StreamMessage` must stay exhaustive).

---

### Task 2: Phone-side link logic (pure Kotlin)

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/link/ClockOffsetEstimator.kt`, `link/ImuSync.kt`, `link/LinkMeter.kt`
- Test: `phone-reconstruction/src/test/java/com/example/reconstruction/link/ClockOffsetEstimatorTest.kt`, `ImuSyncTest.kt`, `LinkMeterTest.kt`

**Interfaces:**
- Consumes: Task 1 `ClockPong`, `ImuSample`, `ImuKind`.
- Produces:
  ```kotlin
  class ClockSample(val pingId: Int, val phoneSendNs: Long, val glassesRecvNs: Long, val glassesSendNs: Long, val phoneRecvNs: Long) {
      val rttNs: Long      // (phoneRecvNs - phoneSendNs) - (glassesSendNs - glassesRecvNs)
      val offsetNs: Long   // ((glassesRecvNs - phoneSendNs) + (glassesSendNs - phoneRecvNs)) / 2  → glasses = phone + offset
  }
  class ClockOffsetEstimator(val window: Int = 32, val bestFraction: Double = 0.25) {
      fun add(s: ClockSample)
      val offsetNs: Long?          // median offset of the lowest-RTT bestFraction of the last `window` samples; null until 3 samples
      val rttNs: Long?             // median RTT of those samples
      fun glassesToPhone(glassesNs: Long): Long?   // glassesNs - offsetNs
  }
  class ImuMeasurement(val tSec: Double, val ax: Float, val ay: Float, val az: Float, val gx: Float, val gy: Float, val gz: Float)
  class ImuSync(val waitLimitNs: Long = 200_000_000, val timeOffsetNs: Long = 0) {
      fun addImu(samples: List<ImuSample>)
      fun addFrame(ptsUs: Long): Unit                                  // frame times are camera clock; IMU time = camera time + timeOffsetNs
      fun poll(nowGlassesNs: Long): List<SyncedFrame>                  // frames whose IMU is complete, in order, plus dropped ones
      val droppedFrames: Int
  }
  class SyncedFrame(val ptsUs: Long, val imu: List<ImuMeasurement>, val dropped: Boolean)  // imu: samples since the previous frame, gyro timestamps, accel interpolated
  class LinkMeter(val clock: () -> Long) {
      fun onUplink(type: Int, bytes: Int); fun onDownlink(type: Int, bytes: Int); fun onFrameArrived(ptsUs: Long)
      fun snapshot(): LinkSnapshot     // since the previous snapshot; resets counters
  }
  data class LinkSnapshot(val periodNs: Long, val upBytes: Long, val downBytes: Long, val upMessages: Map<Int, Int>,
                          val downMessages: Map<Int, Int>, val frames: Int, val maxGapMs: Double, val gapsMs: List<Double>)
  ```

**ImuSync rules (fixed):** samples are kept sorted by time; exact duplicates (same kind and timestamp) are ignored. A frame at camera time `tc` is complete when a gyro sample with time ≥ `tc + timeOffsetNs` has arrived. Its `imu` list holds every gyro sample after the previous emitted frame's time up to and including the first one ≥ the frame's time, each with accelerometer values linearly interpolated at the gyro time (nearest accel if outside the accel range by ≤ 10 ms, else the frame is dropped). A frame still incomplete `waitLimitNs` after it was added (by `nowGlassesNs`) is emitted with `dropped = true` and an empty list. Frames are emitted strictly in pts order.

- [ ] **Step 1: Write the failing tests.**
  - `ClockOffsetEstimatorTest`: `exactOffsetWithSymmetricDelay` (glasses = phone + 5 s, 10 ms each way → 5 s ± 0.1 ms); `lowRttSamplesWinOverSpikes` (20 samples 5 ms RTT, 12 samples 200 ms RTT with skewed one-way delay → within 1 ms of truth); `nullUntilThreeSamples`; `glassesToPhoneSubtractsOffset`.
  - `ImuSyncTest`: `frameWaitsForImu`; `imuBetweenFramesGoesToNextFrame`; `accelInterpolatedAtGyroTimes`; `duplicateSamplesIgnored`; `outOfOrderBatchesSorted`; `frameDroppedAfterWaitLimit` (count 1, `dropped = true`, later frames still emitted in order); `timeOffsetApplied` (offset +5 ms shifts which samples belong to a frame).
  - `LinkMeterTest`: `countsBytesPerDirection`; `gapsBetweenFramesReported`; `snapshotResetsCounters`.
- [ ] **Step 2:** `./gradlew :phone-reconstruction:testDebugUnitTest --tests 'com.example.reconstruction.link.*'` → compile errors.
- [ ] **Step 3:** Implement the three classes.
- [ ] **Step 4:** Same command → all pass.
- [ ] **Step 5: Checkpoint.**

---

## Phase B: ORB-SLAM3

### Task 3: ORB-SLAM3 on the Mac (spike, gate)

**Files:**
- Create: `tools/third_party/fetch_orbslam3.sh`, `tools/third_party/orbslam3-patches/*.patch`, `tools/third_party/README.md` (licence notes)
- Create: `phone-reconstruction/src/main/cpp/slam/CMakeLists.txt` (host + Android, building `orbslam3_core` from the fetched tree minus Pangolin), `phone-reconstruction/src/main/cpp/slam/tools/run_euroc_mono_inertial.cpp` (host only)
- Create: `tools/replay/trajectory.py`, `tools/replay/tests/test_trajectory.py`
- Create: `docs/superpowers/notes/2026-10-30-orbslam3-spike.md`
- Modify: `.gitignore` (fetched sources, vocabulary, EuRoC data)

**Interfaces:**
- Produces: a host executable `build/host-slam/run_euroc_mono_inertial <vocab> <settings.yaml> <euroc_seq_dir> <out_tum.txt>` writing a TUM-format trajectory (`t tx ty tz qx qy qz qw`, camera-to-world); `trajectory.py` with
  ```python
  def load_tum(path) -> tuple[np.ndarray, np.ndarray, np.ndarray]      # t (s), positions (N,3), quats xyzw (N,4)
  def associate(t_a, t_b, max_dt=0.02) -> np.ndarray                   # index pairs
  def align_se3(p_est, p_gt) -> tuple[np.ndarray, np.ndarray]          # R, t (Umeyama, no scale)
  def ate_rmse(p_est, p_gt) -> float                                    # after align_se3
  def scale_factor(p_est, p_gt) -> float                                # Umeyama sim(3) scale, reported, not applied
  def rpe(t, p_est, q_est, p_gt, q_gt, delta_s=1.0) -> dict             # trans_rmse_m, rot_rmse_deg
  ```
  CLI: `trajectory.py --est est.txt --gt gt.txt [--gt-format euroc|tum]`.

**Decisions:**
- Source: `https://github.com/UZ-SLAMLab/ORB_SLAM3`, pinned to a fixed commit hash recorded in the fetch script with its archive SHA-256. Patches: remove Pangolin/viewer, build with C++17, make Boost serialization optional (off), and add the binary-vocabulary loader (`ORBvoc.txt` → `ORBvoc.bin` conversion tool run once by the fetch script).
- Spike dataset: **EuRoC V1_01_easy** (free; grayscale 20 Hz + IMU 200 Hz + Vicon GT). OpenLORIS waits for the user's download form; it is used in Task 5 when available.
- Settings: ORB-SLAM3's stock `Examples/Monocular-Inertial/EuRoC.yaml`.

- [ ] **Step 1: Trajectory tests first.** `test_trajectory.py`: `test_ate_zero_for_identical`; `test_ate_after_rigid_transform_is_zero`; `test_scale_factor_detects_half_scale` (est = 0.5 × gt → 0.5); `test_rpe_translation_and_rotation` on a synthetic circle with known per-second error; `test_associate_within_tolerance`. Run → fail; implement `trajectory.py`; run → pass.
- [ ] **Step 2: Fetch and build on the Mac.** `tools/third_party/fetch_orbslam3.sh` → sources under `phone-reconstruction/src/main/cpp/slam/third_party/ORB_SLAM3` (ignored) plus `assets/ORBvoc.bin` (ignored, checksummed). Host build: `cmake -S phone-reconstruction/src/main/cpp/slam -B build/host-slam -DCMAKE_BUILD_TYPE=Release && cmake --build build/host-slam -j`. Eigen 3.4 and OpenCV for the host come from Homebrew (`brew install eigen opencv`); record exact versions in the notes.
- [ ] **Step 3: Run V1_01_easy** with `run_euroc_mono_inertial`, then `trajectory.py --est … --gt …/state_groundtruth_estimate0/data.csv --gt-format euroc`.
- [ ] **Step 4: Gate.** Record in the notes: commit hash, build steps, ATE RMSE, RPE, scale factor, initialisation time, mean tracking time per frame on the Mac. **Pass** if ATE RMSE ≤ 0.10 m and scale factor within [0.95, 1.05] (ORB-SLAM3's paper reports a few centimetres on V1_01). **If it fails, stop and report to the user before Task 4.**
- [ ] **Step 5: Checkpoint.** `git status` shows only the listed files; fetched sources, vocabulary and data are ignored.

---

### Task 4: ORB-SLAM3 on Android (gate)

**Files:**
- Create: `phone-reconstruction/src/main/cpp/slam/slam_jni.cpp`, `phone-reconstruction/src/main/java/com/example/reconstruction/tracking/Tracker.kt`, `tracking/NativeSlam.kt`
- Modify: `phone-reconstruction/src/main/cpp/CMakeLists.txt` (add `add_subdirectory(slam)` under `if(ANDROID)`), `phone-reconstruction/build.gradle.kts` (vocabulary check like `checkDepthModel`; OpenCV native from the existing `org.opencv:opencv` package via prefab or its bundled headers/libs — the builder records which), `tools/models/` (or the fetch script) for `ORBvoc.bin`
- Create: `phone-reconstruction/LICENSE` (GPL-3.0 text) and `phone-reconstruction/NOTICE.md` (ORB-SLAM3 and its bundled libraries' licences)
- Test: `phone-reconstruction/src/androidTest/java/com/example/reconstruction/tracking/NativeSlamTest.kt`; `tools/replay/make_slam_test_assets.py` (writes a 20 s EuRoC V1_01 segment as PNG frames + `imu.csv` + `settings.yaml` into `src/androidTest/assets/euroc/`, ignored)

**Interfaces:**
- Produces:
  ```kotlin
  enum class TrackState { NOT_INITIALISED, INITIALISING, TRACKING, LOST, NEW_MAP }   // NEW_MAP: ORB-SLAM3 started a new map in its atlas
  class TrackResult(val state: TrackState, val cameraToWorld: Pose?, val mapId: Int, val trackMs: Double)
  interface Tracker : java.io.Closeable {
      fun track(gray: ByteArray, width: Int, height: Int, tSec: Double, imu: List<ImuMeasurement>): TrackResult
      fun reset()
      val worldUp: Vec3          // unit vector, world frame (opposite gravity) once IMU is initialised
  }
  class NativeSlam(vocabPath: String, settingsYamlPath: String) : Tracker   // System.loadLibrary("orbslam3_jni"); one instance at a time
  ```
  `cameraToWorld` is ORB-SLAM3's `Tcw` inverted and converted to `geometry.Pose`. `mapId` is the atlas map index so the caller can detect a new map.

- [ ] **Step 1: Write the instrumented test** `NativeSlamTest.tracksEurocSegmentInRealTime`: copies assets to `cacheDir`, feeds the 20 s segment frame by frame with its IMU through `Tracker.track`, asserts `TRACKING` is reached within 5 s of data, ≥ 90% of frames after initialisation are `TRACKING`, and logs mean/p95 `trackMs`. Plus `closeReleasesNativeState` (a second `NativeSlam` can be created after `close()`).
- [ ] **Step 2:** Run on the Pixel (`ANDROID_SERIAL=45221JEKB01860`) → compile errors.
- [ ] **Step 3:** Implement the NDK build, JNI and Kotlin wrapper. The vocabulary loads from `filesDir` (copied once from assets).
- [ ] **Step 4:** Run the test on the Pixel → passes. Record in the spike notes: APK size increase, vocabulary load time, mean/p95 tracking time per frame.
- [ ] **Step 5: Gate.** **Pass** if p95 tracking time ≤ 50 ms at 640×480-equivalent input (EuRoC is 752×480). If it misses, record the time at 15 fps decimation (frame every other) and report to the user before Task 8; do not port another library without the user.
- [ ] **Step 6: Checkpoint.** `./gradlew :phone-reconstruction:assembleDebug` and the module's JVM tests still pass; `NOTICE.md` lists each bundled licence.

---

## Phase C: Data paths

### Task 5: Dataset converters with IMU, and replay pacing

**Files:**
- Create: `tools/replay/convert_euroc.py`, `tools/replay/convert_openloris.py`, `tools/replay/calibration_json.py`
- Modify: `tools/replay/replay.py` (pacing for types 8 and 9), `tools/replay/README.md`
- Test: `tools/replay/tests/test_convert_euroc.py`, `test_convert_openloris.py`, `test_replay.py` (additions), fixtures under `tools/replay/tests/fixtures/`

**Interfaces:**
- Consumes: Task 1 Python messages.
- Produces:
  - `calibration_json.py`: `def make_calibration(*, device_id, width, height, fx, fy, cx, cy, distortion: dict, T_imu_cam: list[list[float]], time_offset_s, imu_noise: dict, reprojection_error_px=None, source: str) -> dict` and `validate(d: dict) -> None` (raises `ValueError`). Schema (shared with Task 7 Kotlin and Task 11):
    ```json
    {"schema": 1, "deviceId": "...", "width": 640, "height": 480,
     "fx": 0, "fy": 0, "cx": 0, "cy": 0,
     "distortion": {"model": "radtan", "k1": 0, "k2": 0, "p1": 0, "p2": 0, "k3": 0},
     "T_imu_cam": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]],
     "timeOffsetS": 0.0,
     "imu": {"rateHz": 400, "gyroNoiseDensity": 0, "gyroRandomWalk": 0, "accelNoiseDensity": 0, "accelRandomWalk": 0, "isDefault": true},
     "reprojectionErrorPx": null, "source": "...", "createdAt": "ISO-8601"}
    ```
    `distortion.model` is `radtan` (k1,k2,p1,p2,k3) or `equidistant` (k1..k4). `T_imu_cam` maps camera-frame points to IMU frame. `timeOffsetS`: IMU time = camera time + offset.
  - `convert_euroc.py <seq_dir> <out.stream> [--seconds N]`: H.264 of cam0 (grayscale → YUV with neutral chroma), `ImuBatch` every 10 ms of data (gyro and accel as separate samples at the same timestamps), `CalibrationInfo` from the sequence's `sensor.yaml` files, `DeviceInfo` `{"model":"EuRoC","deviceId":"euroc-cam0"}`; sidecar with GT path.
  - `convert_openloris.py <seq_dir> <out.stream> [--gt-poses]`: D435i colour (848×480), IMU (gyro 400 Hz, accel 250 Hz) as separate samples, `CalibrationInfo` from the dataset's calibration, `DeviceInfo` `{"model":"OpenLORIS-D435i"}`; ground truth into the sidecar; with `--gt-poses` also emits `CameraPose` messages (project 1 mode) and no `CalibrationInfo` IMU section is needed.
  - `replay.py`: `ImuBatch` is timed by its first sample's timestamp (µs); `FrameTiming`, `DeviceInfo`, `GlassesStats`, `CalibrationInfo` are untimed and sent in file order; downlink bytes from the phone are read and discarded so the socket never blocks.

- [ ] **Step 1: Tests first.** `test_convert_euroc.py`: on a 3-frame fixture (generated PNGs + `imu0/data.csv` + `sensor.yaml`): message order `DeviceInfo, Config, CameraIntrinsics, CalibrationInfo, CodecConfig`, then frames and IMU batches merged by time; IMU samples count = 2 × rows; `CalibrationInfo` validates and its `T_imu_cam` equals the inverse of EuRoC's `T_BS`-derived camera-to-body as documented in the script. `test_convert_openloris.py`: same on a tiny fixture in the dataset's layout; `--gt-poses` adds `CameraPose`. `test_replay.py`: `test_imu_batches_paced_by_first_sample`; `test_phone_downlink_is_drained` (a fake phone writes 100 KB back; replay completes).
- [ ] **Step 2:** Run pytest → fail. Implement. Run → pass.
- [ ] **Step 3: Real data.** Convert V1_01_easy (`recordings/euroc_v101.stream`). Convert one OpenLORIS office sequence if the user has downloaded it (else note "pending download" in the README and continue).
- [ ] **Step 4: Checkpoint.**

---

### Task 6: Phone input, downlink and session control

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/input/StreamServer.kt` (shared serve loop), `input/BluetoothStreamInput.kt`, `input/Downlink.kt`, `session/GlassesSession.kt`
- Modify: `input/TcpStreamInput.kt` (use `StreamServer`), `input/StreamSession.kt` (new message types, mode detection), `capture/CaptureCoordinator.kt` (session control hooks), `MainActivity.kt` (Bluetooth permission, input selection), `AndroidManifest.xml` (`BLUETOOTH_CONNECT`, `BLUETOOTH_SCAN` with `neverForLocation` as in `phone-receiver`)
- Test: `src/test/.../input/StreamSessionP2Test.kt`, `session/GlassesSessionTest.kt`, `input/StreamServerTest.kt`

**Interfaces:**
- Consumes: Task 1 messages; Task 2 `ClockOffsetEstimator`, `LinkMeter`; project 1 `InputListener`, `StreamSession`, `TcpStreamInput`, `SessionController`.
- Produces:
  ```kotlin
  interface Downlink { fun send(message: StreamMessage): Boolean }   // false if not connected; thread-safe
  // InputListener gains default no-op methods:
  //   fun onImu(batch: StreamMessage.ImuBatch) {}; fun onDeviceInfo(info: StreamMessage.DeviceInfo) {}
  //   fun onFrameTiming(t: StreamMessage.FrameTiming) {}; fun onGlassesStats(s: StreamMessage.GlassesStats) {}
  //   fun onClockSample(s: ClockSample) {}; fun onCaptureStatus(s: StreamMessage.CaptureStatus) {}
  //   fun onCalibrationInfo(c: StreamMessage.CalibrationInfo) {}; fun onRawMessage(m: StreamMessage, phoneRecvNs: Long) {}
  //   fun onDownlink(downlink: Downlink?) {}           // non-null on connect, null on disconnect
  enum class PoseSource { NONE, STREAM_POSES, TRACKER }   // StreamSession.poseSource: STREAM_POSES once a CameraPose arrives, TRACKER once an ImuBatch arrives and no CameraPose
  class StreamServer(/* accept loop + one connection at a time + reader + writer, shared by TCP and Bluetooth */)
  class BluetoothStreamInput(adapter: BluetoothAdapter, listener: InputListener, sessionFactory: (InputListener) -> StreamSession) : StreamInput
  class GlassesSession(clock: () -> Long, val pingIntervalMs: Long = 1000, val fastPings: Int = 10) {
      fun onConnected(downlink: Downlink); fun onDisconnected()
      fun start(runId: String, settings: StreamSettings); fun pause(); fun resume(); fun stop()
      fun tick()                                   // sends ClockPing on schedule (fastPings at 100 ms after connect, then pingIntervalMs)
      fun onPong(p: StreamMessage.ClockPong, phoneRecvNs: Long): ClockSample
      val activeRunId: String?
  }
  ```
  `StreamSession.status` becomes READY when (a) poses arrive (project 1 behaviour) or (b) `DeviceInfo` and IMU have arrived and a calibration is available (`calibrationAvailable: () -> Boolean`, injected; Task 7 supplies it). A stream with neither stays NO_POSES; with IMU but no calibration, a new status `NEEDS_CALIBRATION` (add to `InputStatus`).
  `BluetoothStreamInput` listens like `phone-receiver`'s `BluetoothReceiver` (service UUID and name from `StreamProtocol`); the phone is the server, the glasses connect.

**Banner rules (added to `StatusText.banner`):** `NEEDS_CALIBRATION` → `Calibrate these glasses at %1$s first` (resolution as `640×480`); a Bluetooth connection whose status is `NO_POSES` → `These glasses don't send motion data` (TCP replays keep project 1's `This input doesn't send camera poses`). Normal Start is disabled in both; `Record only` stays available when Logging is on (Task 10).

**Session control rules:** Start sends `StartCapture(runId, settings)` with a new run ID (`yyyyMMdd-HHmmss` + 4 random hex); Pause/Resume/Stop send their messages; a reconnect while Capturing or Paused resends `StartCapture` with the same run ID (then `PauseCapture` if Paused). A `CaptureStatus(ERROR)` while Starting returns the controller to READY and shows `The glasses' camera didn't start: %1$s`. Replays (TCP) receive the downlink too and ignore it.

- [ ] **Step 1: Tests first.** `StreamSessionP2Test`: `imuWithoutPosesSelectsTracker`; `posesSelectStreamPoses`; `needsCalibrationWithoutCalibration`; `readyWithImuAndCalibration`; `oldGlassesBuildStaysNoPoses` (Config + frames only); every new message is forwarded to its listener method and to `onRawMessage` with a phone timestamp. `GlassesSessionTest`: `startSendsStartCapture`; `reconnectDuringCaptureResendsStart`; `reconnectWhilePausedResendsStartThenPause`; `pingScheduleFastThenSlow`; `pongBecomesClockSample`; `captureErrorShowsBannerAndStaysReady` (through `CaptureCoordinator` + `SessionController`). `StreamServerTest`: `writesDownlinkOnTheSameSocket` (TCP loopback); `serveLoopSharedByTcpInput` (existing `TcpStreamInputTest` still passes).
- [ ] **Step 2:** Run the module's JVM tests → fail. Implement. Run → pass.
- [ ] **Step 3: Device check (Pixel).** With the existing old glasses build installed on the glasses (or `glass-transmitter` from Task 1, which still streams like today), the phone connects over Bluetooth and shows `These glasses don't send motion data`. Replay `recordings/euroc_v101.stream` over USB: status becomes `NEEDS_CALIBRATION`→ READY once Task 7 exists (for now, verify the session sees IMU and `CalibrationInfo` in logcat).
- [ ] **Step 4: Checkpoint.**

---

### Task 7: Settings, calibration store and ORB-SLAM3 settings file

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/calibration/Calibration.kt`, `calibration/CalibrationStore.kt`, `tracking/SlamSettingsWriter.kt`
- Modify: `settings/ReconSettings.kt` (new fields), `settings/SettingsStore.kt`, `settings/SettingsSheet.kt`, `res/layout/sheet_settings.xml`, `res/values/strings.xml`, `settings/SettingsText.kt`
- Test: `src/test/.../calibration/CalibrationTest.kt`, `CalibrationStoreTest.kt`, `tracking/SlamSettingsWriterTest.kt`, `settings/ReconSettingsTest.kt` (additions)

**Interfaces:**
- Consumes: the calibration JSON schema (Task 5); Task 1 `StreamSettings`.
- Produces:
  ```kotlin
  data class Calibration(val deviceId: String, val width: Int, val height: Int, val fx: Double, val fy: Double, val cx: Double, val cy: Double,
                         val distortionModel: String, val distortion: DoubleArray, val tImuCam: DoubleArray /*16, row-major*/,
                         val timeOffsetS: Double, val imuRateHz: Int, val gyroNoiseDensity: Double, val gyroRandomWalk: Double,
                         val accelNoiseDensity: Double, val accelRandomWalk: Double, val imuIsDefault: Boolean, val reprojectionErrorPx: Double?) {
      companion object { fun fromJson(json: String): Calibration }   // throws IllegalArgumentException on schema errors
      fun toIntrinsicsMessage(): StreamMessage.CameraIntrinsics    // radtan → Distortion; equidistant → null distortion is NOT allowed: throws (project 1 undistortion is radtan only)
  }
  class CalibrationStore(dir: java.io.File) {
      fun find(deviceId: String, width: Int, height: Int): Calibration?    // file name "<deviceId>_<w>x<h>.json"
      fun all(): List<Calibration>
  }
  object SlamSettingsWriter { fun yaml(c: Calibration, fps: Int): String }   // ORB-SLAM3 monocular-inertial settings (Camera.type PinHole, distortion, IMU.T_b_c1 = tImuCam, IMU noise, IMU.Frequency, ORB extractor defaults from EuRoC.yaml)
  // ReconSettings gains: val stream: StreamSettings = StreamSettings(), val logging: Boolean = false
  ```
  Stream-provided `CalibrationInfo` (replays) takes precedence over the store; the glasses' calibration comes from the store keyed by `DeviceInfo.deviceId` and the configured resolution. The store lives in `getExternalFilesDir("calibration")` (installed by Task 11's tool with `adb push`).

- [ ] **Step 1: Tests first.** `CalibrationTest`: parses the Task 5 schema example; rejects missing fields, a non-4×4 `T_imu_cam`, unknown distortion model. `CalibrationStoreTest`: finds by device and resolution; ignores malformed files (logged). `SlamSettingsWriterTest`: YAML contains `Camera1.fx: 500.0`-style keys with the calibration's values, `IMU.T_b_c1` as a 4×4 `!!opencv-matrix`, `IMU.Frequency: 400`, `Camera.fps: 30`. `ReconSettingsTest`: stream defaults equal the Global Constraints table; logging defaults to false; round trip through `SettingsStore`.
- [ ] **Step 2:** Run → fail. Implement, including the sheet rows (Resolution, Frame rate, Bitrate, Keyframe interval, Logging switch; a read-only "Calibration" row listing calibrated resolutions for the connected glasses). Run → pass.
- [ ] **Step 3: Checkpoint.** Screenshot of the sheet on the Pixel shows the new rows with the defaults.

---

### Task 8: Tracking integration

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/tracking/TrackingPipeline.kt`, `tracking/TrackingPolicy.kt`
- Modify: `capture/CaptureCoordinator.kt`, `MainActivity.kt`, `session/SessionController.kt` (tracking-state banners), `res/values/strings.xml`
- Test: `src/test/.../tracking/TrackingPipelineTest.kt` (fake `Tracker`), `TrackingPolicyTest.kt`

**Interfaces:**
- Consumes: Task 2 `ImuSync`, `SyncedFrame`; Task 4 `Tracker`, `TrackResult`, `TrackState`; Task 7 `Calibration`, `SlamSettingsWriter`; project 1 `PoseBuffer`, `DecodedFrame`, `TrackingMonitor`.
- Produces:
  ```kotlin
  class TrackingPipeline(tracker: Tracker, imuSync: ImuSync, val onPose: (ptsUs: Long, result: TrackResult) -> Unit, glassesNow: () -> Long) : java.io.Closeable {
      fun onImu(batch: StreamMessage.ImuBatch); fun onFrame(frame: DecodedFrame)   // copies luma; returns immediately (own worker thread)
      val droppedFrames: Int; val queueDepth: Int
  }
  enum class FusionGate { OPEN, PAUSED_LOST, PAUSED_NEW_MAP, WAITING_INIT }
  class TrackingPolicy { fun update(r: TrackResult): FusionGate }   // remembers the first tracked mapId
  ```
  **Rules (fixed):** poses reach `PoseBuffer` (as `CameraPose` at the frame's pts, tracking GOOD) only while the gate is `OPEN`. Gate: `WAITING_INIT` until the first `TRACKING` (banner `Walk a few steps slowly to start tracking`; with camera-only tracking, see the 2026-11-02 amendment, it also waits for the depth scale, banner `Measuring scale: keep moving`); `OPEN` while `TRACKING` in the first map; `PAUSED_LOST` on `LOST` (banner `Tracking lost: look back at somewhere you've already scanned`), back to `OPEN` when `TRACKING` resumes with the same `mapId`; `PAUSED_NEW_MAP` when `TRACKING` resumes with a different `mapId` (banner `Tracking lost: go back to a place you already scanned`; stays paused until ORB-SLAM3 merges that map into the model's map, whose id the merged map then takes over, see the amendment's addendum of 2026-11-13). The tracker's `worldUp` replaces `SessionInfo`'s up vector for the viewer. The worker keeps at most 3 frames waiting; older ones are dropped and counted.
  Coordinator: when `StreamSession.poseSource == TRACKER`, Start creates `NativeSlam` (vocabulary from `filesDir`, settings YAML from the calibration written to `cacheDir`) and a `TrackingPipeline`; Stop/New capture closes it. `STREAM_POSES` keeps project 1's path unchanged.

- [ ] **Step 1: Tests first.** `TrackingPolicyTest`: every transition above. `TrackingPipelineTest` (fake tracker scripted by frame index): `posesReachPoseBufferOnlyWhenOpen`; `lostPausesAndSameMapResumes`; `newMapStaysPaused`; `framesWithoutImuAreDropped`; `queueKeepsAtMostThree`.
- [ ] **Step 2:** Run → fail. Implement. Run → pass.
- [ ] **Step 3: Device check (Pixel), replay.** Install a calibration for EuRoC is not needed (the stream carries `CalibrationInfo`). Replay `recordings/euroc_v101.stream` at 1×: the banner shows the init hint, then the cloud grows; record tracking time per frame from logcat. Save the model and the poses; compute ATE of the phone's poses with `trajectory.py` against EuRoC GT (expect within 2× of the Task 3 Mac result). Record in the spike notes.
- [ ] **Step 4: Checkpoint.** Project 1 replays (`fr3_office_640.stream`, GT poses) still work unchanged.

---

## Phase D: Glasses

### Task 9: Glasses app — camera 0, IMU, timing, stats, downlink, display

**Files:**
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/Camera2Source.kt`, `ImuSource.kt`, `CaptureController.kt`, `GlassesStatsSampler.kt`, `FrameTimingTracker.kt`
- Modify: `BluetoothSender.kt` (downlink reader thread; in-memory last-good device; timing hooks around writes), `MainActivity.kt` (display states, wiring), `StreamSource.kt` (settings-aware start), `res/values/strings.xml`, `res/layout/activity_main.xml`
- Remove: `CameraSource.kt` (CameraX path) and the CameraX dependencies from `glass-transmitter/build.gradle.kts`; keep `TestFrameSource`
- Test: `glass-transmitter/src/test/java/com/example/glass_transmitter/CaptureControllerTest.kt`, `ImuBatcherTest.kt`, `FrameTimingTrackerTest.kt`, `GlassesStatsSamplerTest.kt`; `src/androidTest/.../Camera2SourceTest.kt`

**Interfaces:**
- Consumes: Task 1 messages and `StreamSettings`; `H264Encoder(…, settings)`.
- Produces:
  ```kotlin
  class CaptureController(clock: () -> Long, val camera: CameraPort, val imu: ImuPort, val send: (StreamMessage) -> Unit) {
      fun onDownlink(m: StreamMessage)        // StartCapture/Pause/Resume/Stop/ClockPing
      fun onDisconnected()                    // stops camera and IMU, state IDLE
      val state: CaptureState; val elapsedMs: Long; val runId: String?
  }
  interface CameraPort { fun start(settings: StreamSettings, onError: (String) -> Unit); fun stop(); fun pause(); fun resume() }
  interface ImuPort { fun start(rateHz: Int); fun stop() }
  class ImuBatcher(val maxSamples: Int = 64, val maxAgeNs: Long = 15_000_000, val emit: (StreamMessage.ImuBatch) -> Unit) { fun add(s: ImuSample, nowNs: Long); fun flush() }
  class FrameTimingTracker { fun onSensor(ptsUs: Long, sensorNs: Long, arrivalNs: Long); fun onEncodeIn(ptsUs: Long, ns: Long); fun onEncodeOut(ptsUs: Long, ns: Long, size: Int, key: Boolean); fun onEnqueue(ptsUs: Long, ns: Long); fun onWrite(ptsUs: Long, startNs: Long, endNs: Long): StreamMessage.FrameTiming? }
  object GlassesStatsSampler { fun json(cpuAppFraction: Double, memAppBytes: Long, tempC: Double?, batteryPct: Int, charging: Boolean, queueDepth: Int, queueDrops: Long, bytesSent: Long, targetBitrate: Int, achievedBitrate: Int): String }
  ```
  **Rules:** `ClockPing` is answered immediately with `ClockPong` (recv and send times taken around the reply, glasses clock) in any state. `StartCapture` → state STARTING, camera and IMU start with the settings, `CaptureStatus(CAPTURING)` once the first frame is encoded, or `CaptureStatus(ERROR, reason)` if the camera can't open or the size/fps isn't offered (checked against `StreamConfigurationMap` and `CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES` first). Pause keeps camera and IMU running but stops sending frames and IMU (`CaptureStatus(PAUSED)`); Resume restarts sending with a keyframe. Stop or disconnect stops both and returns to IDLE. `DeviceInfo` is sent on every connection (model, `Settings.Secure.ANDROID_ID` as `deviceId`, app version, camera ID "0", and — after Start — configured size/fps and achieved IMU rate). `GlassesStats` every 1 s while connected. Frame pts = `SENSOR_TIMESTAMP / 1000`. Display copy and colours per Global Constraints, text ≥ 28 sp, black background.

- [ ] **Step 1: JVM tests first.** `CaptureControllerTest` (fake ports): `startStartsCameraAndImuAndReportsCapturing`; `unsupportedSettingsReportError`; `pauseStopsSendingKeepsCamera`; `resumeRequestsKeyframe`; `stopReturnsToIdle`; `disconnectStopsCameraAndImu`; `pingAnsweredInAnyState`. `ImuBatcherTest`: emits at 64 samples or 15 ms age; flush emits the rest; never emits empty. `FrameTimingTrackerTest`: a full sequence yields one `FrameTiming` with all fields; missing stages give no message (logged). `GlassesStatsSamplerTest`: JSON keys `cpuApp, memApp, tempC, battery, charging, queueDepth, queueDrops, bytesSent, targetBitrate, achievedBitrate`.
- [ ] **Step 2:** `./gradlew :glass-transmitter:testDebugUnitTest` → fail. Implement. → pass.
- [ ] **Step 3: Instrumented on the glasses** (`ANDROID_SERIAL=YM00DEC8P06379`): `Camera2SourceTest.deliversFramesAtRequestedSettings` for 640×480@30 and 1280×720@30 (≥ 90% of expected frames over 5 s, sensor timestamps increasing) and `rejectsUnofferedSize` (e.g. 1000×1000 → error callback).
- [ ] **Step 4: Storage check.** After a 2-minute capture: `adb -s YM00DEC8P06379 shell run-as com.example.glass_transmitter ls -laR` shows no app-created files (only Android's `cache`/`code_cache` dirs, empty or unchanged) and `du` of the app data is unchanged from a fresh install.
- [ ] **Step 5: Checkpoint.**

---

## Phase E: Logging and tools

### Task 10: Run logger, utilization sampling and Record only

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/logging/RunLogger.kt`, `logging/RunFiles.kt`, `logging/UtilizationSampler.kt`
- Modify: `capture/CaptureCoordinator.kt` (log hooks, Record-only mode), `MainActivity.kt` (`Record only` button, Done for record-only), `session/SessionController.kt` (record-only start), `res/values/strings.xml`
- Test: `src/test/.../logging/RunLoggerTest.kt`, `RunFilesTest.kt`, `UtilizationSamplerTest.kt`, `capture/CaptureCoordinatorTest.kt` (additions)

**Interfaces:**
- Consumes: Task 2 `LinkMeter`, `ClockSample`; Task 6 listener hooks (`onRawMessage`, `onClockSample`, …); Task 8 `TrackResult`; project 1 `FusedKeyframe`, `StageTimings`.
- Produces:
  ```kotlin
  class RunLogger(dir: java.io.File, val queueCapacity: Int = 65_536, val minFreeBytes: Long = 500L shl 20, freeBytes: (java.io.File) -> Long, clock: () -> Long) : java.io.Closeable {
      fun start(runJson: String)                                           // writes run.json, opens files
      fun raw(m: StreamMessage, phoneRecvNs: Long)                         // → stream.bin (StreamWriter encoding) + stream-index.csv (seq,type,phoneRecvNs,bytes)
      fun event(kind: LogKind, csvLine: String)                            // → <kind>.csv
      val droppedEntries: Long; val stoppedForStorage: Boolean
      fun finish(summaryJson: String)                                      // rewrites run.json with end time, counts, clock summary, drops
  }
  enum class LogKind(val file: String, val header: String) {
      PHONE_TIMING("phone-timing.csv", "ptsUs,stage,phoneNs"),
      LINK("link.csv", "phoneNs,periodNs,upBytes,downBytes,frames,maxGapMs,gapsMs,upMsgs,downMsgs"),
      CLOCK("clock.csv", "pingId,phoneSendNs,glassesRecvNs,glassesSendNs,phoneRecvNs,rttNs,offsetNs"),
      POSES("poses.csv", "ptsUs,state,mapId,tx,ty,tz,qx,qy,qz,qw,trackMs"),
      MODEL("model-updates.csv", "phoneNs,ptsUs,pointsAdded,pointsTotal"),
      UTILIZATION("utilization.csv", "phoneNs,cpuApp,memAppBytes,thermalStatus,thermalHeadroom,gpu"),
      EVENTS("events.csv", "phoneNs,event,detail")
  }
  class UtilizationSampler(clock: () -> Long, cpuNs: () -> Long, memBytes: () -> Long, thermal: () -> Pair<Int, Float?>) { fun sample(): String }  // gpu column "unavailable" unless readable without root
  object RunFiles { fun runDir(root: java.io.File, runId: String): java.io.File }   // "<root>/runs/<runId>/"
  ```
  **Phone timing stages** (exact names): `received`, `decoded`, `tracker_in`, `pose_out`, `keyframe`, `depth_done`, `aligned`, `fused`, `shown`. `GlassesStats`, `FrameTiming`, `DeviceInfo`, `CalibrationInfo` and `CaptureStatus` are saved inside `stream.bin` (they are messages), so no separate files. `run.json` holds run ID, start/end (wall clock and phone `elapsedRealtimeNanos`), `ReconSettings` incl. stream settings, `DeviceInfo` JSON, calibration JSON used (or "stream"), app version, ORB-SLAM3 commit, clock summary (final offset, RTT, sample count), dropped entries, `stoppedForStorage`.
  **Behaviour:** writer thread drains the bounded queue; a full queue drops and counts; when free space < `minFreeBytes` the logger closes files, sets `stoppedForStorage`, and the coordinator shows `Logging stopped: the phone is low on storage` while capture continues. Logging off → no `RunLogger` is created.
  **Record only:** available only when Logging is on and the glasses are connected; starts glasses capture and logging but no tracker, depth, fusion or model; Done shows `Saved the log as %1$s` and New capture.

- [ ] **Step 1: Tests first.** `RunLoggerTest`: `writesAllFilesWithHeaders`; `streamBinReplaysToSameMessages` (read back with `StreamReader`); `fullQueueDropsAndCounts`; `lowStorageStopsLoggingCaptureContinues` (fake `freeBytes`); `finishRecordsSummary`; `nothingCreatedWhenNotStarted`. `RunFilesTest`: path layout. `UtilizationSamplerTest`: CSV line shape, `gpu` = `unavailable` when not readable. `CaptureCoordinatorTest` additions: `loggingOffCreatesNoRunFolder`; `recordOnlyStartsGlassesButNoPipeline`; `recordOnlyUnavailableWhenLoggingOff`; `stageEventsLoggedInOrderForOneKeyframe`.
- [ ] **Step 2:** Run → fail. Implement. Run → pass.
- [ ] **Step 3: Device check.** Replay `euroc_v101.stream` with Logging on; pull `runs/<id>/`; replay its `stream.bin` with `replay.py` → the phone tracks again.
- [ ] **Step 4: Checkpoint.**

---

### Task 11: Calibration tool

**Files:**
- Create: `tools/calibration/calibrate.py`, `tools/calibration/charuco.py`, `tools/calibration/imu_align.py`, `tools/calibration/imu_noise.py`, `tools/calibration/install.sh`, `tools/calibration/README.md`, `tools/calibration/board.pdf` (generated board for printing; also shown full-screen on the laptop)
- Test: `tools/calibration/tests/test_charuco.py`, `test_imu_align.py`, `test_imu_noise.py`
- Modify: `tools/replay/requirements.txt` (`opencv-contrib-python`)

**Interfaces:**
- Consumes: `stream.bin` files from Record-only captures (Task 10), `streamwire.read_messages`, `calibration_json.make_calibration/validate` (Task 5).
- Produces:
  - `charuco.py`: `def calibrate_intrinsics(frames: Iterable[np.ndarray], board) -> dict` (fx, fy, cx, cy, radtan k1,k2,p1,p2,k3, reprojection_error_px, frames_used); board fixed at 7×5 squares, 30 mm squares, 22 mm markers, `DICT_5X5_100` (README states the on-screen scale check).
  - `imu_align.py`: `def estimate_rotation_and_offset(cam_times, cam_rotations, gyro_times, gyro) -> tuple[np.ndarray, float]` — camera angular velocity from per-frame board poses vs gyro; time offset by maximising the cross-correlation of angular-speed magnitudes over ±100 ms (0.5 ms resolution), then rotation by least squares (Kabsch) on time-aligned angular velocities. Translation: estimated by a linear least-squares fit of the IMU's accelerometer if well conditioned, else `[0,0,0]` with `"translationEstimated": false` in the output.
  - `imu_noise.py`: `def allan(times, samples) -> dict` — noise density (τ = 1 s intercept of the −½ slope) and random walk (τ = 3 s of the +½ slope fit) for gyro and accel from a still recording ≥ 3 minutes; returns `isDefault=false`.
  - `calibrate.py intrinsics <stream.bin>`, `calibrate.py imu-noise <stream.bin>`, `calibrate.py combine --intrinsics … --noise … --out <deviceId>_<w>x<h>.json`; `install.sh <json>` → `adb -s 45221JEKB01860 push <json> /sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/calibration/`.
  - Defaults when no noise recording exists (`isDefault: true`): gyro noise 1.7e-3 rad/s/√Hz, gyro walk 2e-5 rad/s²/√Hz, accel noise 2e-2 m/s²/√Hz, accel walk 3e-3 m/s³/√Hz (conservative consumer-IMU values).

- [ ] **Step 1: Tests first.** `test_charuco.py`: renders the board synthetically with known intrinsics and distortion from 15 poses → recovers fx, fy within 0.5%, cx, cy within 1 px, reprojection < 0.3 px. `test_imu_align.py`: synthetic rotation trajectory with known camera-IMU rotation (10°) and offset (+12 ms) plus noise → offset within 1 ms, rotation within 0.5°. `test_imu_noise.py`: synthetic white noise + random walk with known parameters → each within 30%.
- [ ] **Step 2:** `tools/replay/.venv/bin/pytest tools/calibration/tests -q` → fail. Implement. → pass.
- [ ] **Step 3: Checkpoint.** README documents the capture procedure (board on screen or printed, slow rotations about all three axes for ~60 s; then glasses still on a table for ≥ 3 minutes).

---

### Task 12: Log validator

**Files:**
- Create: `tools/replay/validate_run.py`
- Test: `tools/replay/tests/test_validate_run.py` (builds a synthetic run folder)

**Interfaces:**
- Consumes: Task 10's run-folder layout and CSV headers; `streamwire.read_messages`.
- Produces: `validate_run.py <run_dir> [--json]` → exit 0 when valid; prints/returns a report: files present with headers; `stream.bin` parses; counts of frames, `FrameTiming`, IMU samples, `GlassesStats`, clock samples; pts strictly increasing; every `FrameTiming` matches a frame pts; phone stage order per keyframe is non-decreasing in time; ≥ 3 clock samples and a final offset; IMU timestamps increasing per kind; dropped-entry count; record-only runs skip pipeline checks. Exit 1 lists every failure.

- [ ] **Step 1: Tests first.** `test_valid_run_passes`; `test_missing_file_fails`; `test_non_increasing_pts_fails`; `test_frame_timing_without_frame_fails`; `test_stage_order_violation_fails`; `test_record_only_skips_pipeline_checks`.
- [ ] **Step 2:** Run → fail. Implement. → pass.
- [ ] **Step 3: Checkpoint.** Run it on the Task 10 device run folder → exit 0.

---

## Phase F: End to end

### Task 13: Calibrate the glasses and capture a real room

**Files:**
- Create: `docs/superpowers/notes/2026-10-30-glasses-capture-results.md`
- Modify: `tools/replay/README.md`, `tools/calibration/README.md` (anything learnt)

- [ ] **Step 1: Install** the glasses app (`ANDROID_SERIAL=YM00DEC8P06379 ./gradlew :glass-transmitter:installDebug`) and the phone app on the Pixel; pair once in Android Settings if not already paired.
- [ ] **Step 2: Calibrate 640×480.** Logging on → `Record only` with the ChArUco board (procedure in `tools/calibration/README.md`); a second `Record only` with the glasses still for ≥ 3 minutes; pull both runs; `calibrate.py intrinsics`, `imu-noise`, `combine`; `install.sh`. Record reprojection error (target < 0.5 px), the camera-IMU offset and rotation, and the noise figures in the results notes. Repeat intrinsics for 320×240 and 1280×720.
- [ ] **Step 3: Real capture.** With Logging on, capture a room (an office or classroom) for ~3 minutes at default settings: the glasses show `● Recording m:ss`, the phone shows the init hint, then the cloud grows; Stop saves the model and the run.
- [ ] **Step 4: Verify logs.** `validate_run.py` on the run → exit 0. Check clock offset converged (RTT median recorded) and that frame/IMU counts match the settings × duration within 5%.
- [ ] **Step 5: Replay** the run's `stream.bin` from the Mac: the phone tracks and rebuilds a similar model.
- [ ] **Step 6: Storage check on the glasses** (Task 9 Step 4) after the session → nothing written.
- [ ] **Step 7: Regression.** `./gradlew build`; host ctest (recon and slam if any host tests); pytest (`tools/replay/tests`, `tools/calibration/tests`); project 1 `fr3_office_640.stream` replay still builds a model.
- [ ] **Step 8: Report** to the user: results notes (calibration figures, tracking time on the Pixel, stage timings, link figures from the run), file locations, open items for project 3.
