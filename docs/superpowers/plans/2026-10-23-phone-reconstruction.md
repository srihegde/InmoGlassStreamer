# Phone Reconstruction (Project 1) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A new Android app, `phone-reconstruction`, builds a metric, coloured point cloud of a room on the Pixel 8a. Its input is a TUM RGB-D recording replayed from the Mac over USB in the glasses' stream format. The cloud grows on screen during capture and is saved as PLY plus JSON.

**Architecture:**
- **Mac:** Python tools turn a TUM sequence into a `.stream` file of `stream-core` messages (H.264 video, camera poses, intrinsics, session info) and replay it through `adb forward`.
- **Phone, Kotlin:** the app decodes the video, interpolates poses at frame times, picks keyframes, runs Metric3D-small through LiteRT, aligns depth scale against points triangulated with the known poses, and draws layout C with OpenGL ES 3.
- **Phone, C++ (NDK):** filters depth, fuses it into a voxel-hashed TSDF and extracts surface points. The same C++ also builds and is unit-tested on the Mac.

**Tech Stack:**

| Area | Stack |
|---|---|
| Android build | Kotlin, AGP 9.4 (built-in Kotlin), NDK 30.0.16248370, CMake 4.1.2 |
| Phone libraries | MediaCodec, LiteRT 2.3.0 (`litert`, `litert-gpu`), OpenCV 4.14.0, GLES 3.0 |
| Tests | JUnit 4, AndroidX Test, GoogleTest v1.18.0, Python 3.14 + pytest |
| Mac tools | numpy, Pillow, scipy, ffmpeg/libx264 |

**Spec:** `docs/superpowers/specs/2026-10-23-phone-reconstruction-design.md` (approved 2026-10-23). Read it before starting any task.

## Global Constraints

**Nothing must change**
- No file under `glass-transmitter/` changes. `StreamProtocol.VERSION` stays `1`, and the existing message layouts (types 1–3) are unchanged.
- `stream-core` keeps minSdk 28 and Java 1.8.

**The new app**
- `:phone-reconstruction`: namespace `com.example.reconstruction`, applicationId `com.example.inmoglassstreamer.reconstruction`, label "Room Reconstruction", minSdk 31, targetSdk 37, compileSdk 37, ABI `arm64-v8a` only.
- Permission: `INTERNET` only.
- The TCP input binds `127.0.0.1` only, on port `8765`.

**Stream contract**
- New message types 4 `CameraIntrinsics`, 5 `CameraPose`, 6 `SessionInfo`. Byte layouts are in Task 2.
- A pose is camera-to-world, in metres, with OpenCV camera axes (x right, y down, z forward).
- Pose timestamps are in µs on the same clock as `Frame.presentationTimeUs`.
- Intrinsics are for the encoded image size, before display rotation.

**Depth model**
- File `metric3d_fp16.tflite`, 77,968,144 bytes, SHA-256 `5cf30fee327626708bab0f1962c0f1506ff05558ce4e374ca99188d693422db0`.
- URL: `https://huggingface.co/mlboydaisuke/Metric3D-v2-LiteRT/resolve/main/metric3d_fp16.tflite`.
- Input `[1,3,448,448]` float, NCHW, ImageNet-normalised on a 0–255 scale: mean `[123.675, 116.28, 103.53]`, std `[58.395, 57.12, 57.375]`.
- Output `[1,1,448,448]` depth for a canonical camera. Metric depth = output × fx_model × (616/448) / 1000, where fx_model is the focal length in 448-pixel model space. (Amended 2026-10-23 by the depth spike: the export runs at 448×448 while upstream ViT-S runs at 616×1064; the original `output × fx_model / 1000` read depth ~1.5× too close. Evidence in docs/superpowers/notes/2026-10-23-depth-spike.md.)

**Reconstruction values**
- Room presets: Office 2 cm / 5 m, Classroom (default) 2 cm / 8 m, Auditorium 4 cm / 12 m.
- Minimum depth 0.3 m. Memory budget 1 GiB for every preset.
- The phone never reads dataset depth images. Kinect depth is used only by the Mac evaluation tools and by the spike test.

**Saved files**
- Location: `getExternalFilesDir("models")`.
- Names: `room-YYYY-MM-DD-HHMM.ply` and `.json`, named after the capture's start time.

**Screen copy** (exact strings, each defined in the task that first shows it)
- "Press Start to build a model of the room."
- "Input: Mac recording over USB · connected"
- "This input doesn't send camera poses"
- "Saved on the phone as %1$s"
- "drag to rotate · pinch to zoom"

**Repository hygiene**
- These stay out of git: the model file, the TUM data, `.stream` files and the Python venv.
- Credit TUM RGB-D (CC BY 4.0) in `tools/replay/README.md`.

**Commits:** none unless the user asks. Each task ends with a checkpoint step instead.

## Review Focus

1. **Connection churn.** The replay starts before the app listens, or the app restarts mid-replay. `replay.py` should wait and retry. The phone should start each connection fresh and keep the model. Tests: Task 6 `test_connect_with_retry_waits_for_listening_phone`; Task 7 `reconnectingStartsFreshSession`.
2. **Missing, late, duplicated or out-of-order poses.** A frame gets no pose rather than an extrapolated one. Tests: Task 7 `PoseBufferTest` (`missingBeforeFirstPose`, `missingWhenGapTooLarge`, `outOfOrderInsertion`, `duplicateTimestampReplaces`).
3. **Quaternion sign flips between neighbouring poses** (q and −q). Interpolation takes the short path. Test: Task 7 `shortestPathAcrossSignFlip`.
4. **Degenerate keyframes for scale alignment** (turning on the spot, textureless walls). The applied scale stays the previous one, never NaN, zero or infinity. Tests: Task 14 `pureRotationKeepsPreviousScale`, `noMatchesKeepsPreviousScale`, `ignoresNonFiniteRatios`.
5. **NaN, infinite, negative or zero depth from the GPU model.** It is treated as invalid and never reaches the TSDF. Tests: Task 10 `DepthFilter.RejectsOutOfRangeAndNonFinite`, `TsdfVolume.IgnoresInvalidDepth`.

---

## Phase A: Setup, stream messages and depth spike

### Task 1: Toolchain, model fetch and module scaffold

**Files:**
- Create: `tools/models/fetch_metric3d.sh`, `tools/datasets/fetch_tum.sh`, `tools/replay/requirements.txt`
- Create: `phone-reconstruction/build.gradle.kts`, `phone-reconstruction/src/main/AndroidManifest.xml`, `phone-reconstruction/src/main/java/com/example/reconstruction/MainActivity.kt` (placeholder), `phone-reconstruction/src/main/res/values/strings.xml`, `phone-reconstruction/src/main/res/values/themes.xml`
- Modify: `settings.gradle.kts` (add `include(":phone-reconstruction")`), `gradle/libs.versions.toml`, `.gitignore`

**Interfaces:**
- Produces: a module that builds; the model at `phone-reconstruction/src/main/assets/metric3d_fp16.tflite`; the TUM sequence at `$TUM_DIR/rgbd_dataset_freiburg3_long_office_household` (default `TUM_DIR=~/datasets/tum`); a venv at `tools/replay/.venv`.

- [ ] **Step 1: Repair ffmpeg**

Run: `brew upgrade ffmpeg || brew reinstall x265 ffmpeg`, then `ffmpeg -hide_banner -encoders | grep libx264`.
Expected: one line containing `libx264`.

- [ ] **Step 2: Install the NDK and CMake**

```bash
export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"
A=~/Library/Android/sdk/cmdline-tools/latest/bin/android
$A sdk install ndk@30.0.16248370 --sdk=$HOME/Library/Android/sdk
$A sdk install cmake@4.1.2 --sdk=$HOME/Library/Android/sdk
ls ~/Library/Android/sdk/ndk ~/Library/Android/sdk/cmake
```
Expected: `30.0.16248370` and `4.1.2` are listed.

- [ ] **Step 3: Write the fetch scripts and fetch**

`fetch_metric3d.sh`:
- Downloads the model URL into the assets path with `curl -L --fail`.
- Checks it with `shasum -a 256` against the constant above.
- On a mismatch, deletes the file and exits 1 with "Checksum mismatch".

`fetch_tum.sh`:
- Downloads `https://cvg.cit.tum.de/rgbd/dataset/freiburg3/rgbd_dataset_freiburg3_long_office_household.tgz`, using `curl -L` because the URL redirects.
- Extracts it into `$TUM_DIR` and skips the download if the folder already exists.

Run both.
Expected: the model file is 77,968,144 bytes, and `$TUM_DIR/rgbd_dataset_freiburg3_long_office_household/rgb.txt` exists.

- [ ] **Step 4: Create the Python venv**

`requirements.txt`: `numpy`, `pillow`, `scipy`, `pytest`, each unpinned.
Run: `python3 -m venv tools/replay/.venv && tools/replay/.venv/bin/pip install -r tools/replay/requirements.txt`
Expected: the install exits 0.

- [ ] **Step 5: Scaffold the module**

Version catalog additions:
- `litert = "2.3.0"`, `opencv = "4.14.0"`, `orgJson = "20260814"`.
- Libraries `litert` (`com.google.ai.edge.litert:litert`), `litert-gpu` (`com.google.ai.edge.litert:litert-gpu`), `opencv` (`org.opencv:opencv`), `org-json` (`org.json:json`).

`build.gradle.kts`, following `phone-receiver/build.gradle.kts`:
- The namespace, IDs, SDK levels and label from Global Constraints.
- `ndk { abiFilters += "arm64-v8a" }`.
- `androidResources { noCompress += "tflite" }`.
- `testOptions { unitTests.isReturnDefaultValues = true }`.
- Java 11.
- Dependencies: `project(":stream-core")`, `activity-ktx`, `appcompat`, `constraintlayout`, `core-ktx`, `material`, `litert`, `litert-gpu`, `opencv`.
- Tests: `testImplementation(libs.junit)`, `testImplementation(libs.org.json)`, androidTest `androidx-junit` and `espresso-core`.
- Add a `checkDepthModel` task that `preBuild` depends on. It fails with "Missing depth model: run tools/models/fetch_metric3d.sh" when the asset is absent.

Manifest: `INTERNET` permission and `MainActivity` as the launcher.

`.gitignore` additions: `phone-reconstruction/src/main/assets/metric3d_fp16.tflite`, `phone-reconstruction/src/androidTest/assets/tum/`, `tools/replay/.venv/`, `recordings/`, `build/host-cpp/`, `.superpowers/`, `__pycache__/`.

- [ ] **Step 6: Build**

Run: `./gradlew :phone-reconstruction:assembleDebug`
Expected: BUILD SUCCESSFUL.

Then temporarily move the model away and rerun.
Expected: the build fails with the "Missing depth model" message. Move the model back.

- [ ] **Step 7: Checkpoint**

Run: `git status --short`
Expected: only the files above, plus `.gitignore`, `settings.gradle.kts` and `gradle/libs.versions.toml`. The model and dataset are not listed.

---

### Task 2: New stream messages in `stream-core`

**Files:**
- Modify: `stream-core/src/main/java/com/example/streamcore/StreamMessage.kt`, `StreamWriter.kt`, `StreamReader.kt`
- Modify: `stream-core/src/test/java/com/example/streamcore/StreamWireFormatTest.kt`
- Create: `stream-core/src/test/resources/wire-golden.bin` (generated by the test)

**Interfaces:**
- Produces:
  ```kotlin
  data class CameraIntrinsics(val fx: Float, val fy: Float, val cx: Float, val cy: Float, val distortion: Distortion?) : StreamMessage()
  data class Distortion(val k1: Float, val k2: Float, val p1: Float, val p2: Float, val k3: Float)
  enum class Tracking(val wire: Int) { LOST(0), LIMITED(1), GOOD(2) }
  data class CameraPose(val timestampUs: Long, val px: Float, val py: Float, val pz: Float,
                        val qw: Float, val qx: Float, val qy: Float, val qz: Float, val tracking: Tracking) : StreamMessage()
  data class SessionInfo(val upX: Float, val upY: Float, val upZ: Float, val description: String) : StreamMessage()
  ```
  `Distortion` and `Tracking` are top-level types in `com.example.streamcore`. The three messages are nested in `StreamMessage`, like the existing ones.

**Byte layouts** (big-endian, after the existing 1-byte type and 4-byte length)

| Type | Message | Payload |
|---|---|---|
| 4 | `CameraIntrinsics` | 37 bytes: fx, fy, cx, cy (f32); distortion model (u8: 0 = none, 1 = Brown–Conrady); k1, k2, p1, p2, k3 (f32, zero when model 0) |
| 5 | `CameraPose` | 37 bytes: timestamp µs (i64); px, py, pz (f32); qw, qx, qy, qz (f32); tracking (u8) |
| 6 | `SessionInfo` | 12 + n bytes: upX, upY, upZ (f32), then n bytes of UTF-8 description, n ≤ 256 |

**Reader rules**
- An unknown type within the length limit is skipped: read and discarded, then the reader returns the next message.
- `ProtocolException` for any of:
  - a wrong payload size;
  - a non-finite float;
  - fx or fy ≤ 0;
  - a distortion model other than 0 or 1;
  - a quaternion norm outside [0.99, 1.01];
  - a tracking value other than 0–2;
  - an up-vector norm outside [0.99, 1.01];
  - an invalid UTF-8 description.

**Writer rule:** `IllegalArgumentException` for a description over 256 bytes. Add `const val MAX_DESCRIPTION_BYTES = 256` to the companion.

- [ ] **Step 1: Write the failing tests**

Change `rejectsUnknownMessageType` into `skipsUnknownMessageType`: a type-99 message with a 3-byte payload, followed by a `Config`. `read()` returns that `Config`.

Add to `roundTripsEveryMessageType`: one message of each new type, including intrinsics with and without distortion.

Add rejection tests:
- `rejectsIntrinsicsWithWrongSize`
- `rejectsNonPositiveFocalLength`
- `rejectsNonFiniteIntrinsics`
- `rejectsUnknownDistortionModel`
- `rejectsUnnormalisedQuaternion` (qw = 1.1)
- `rejectsUnknownTracking` (3)
- `rejectsUnnormalisedUpVector`
- `writerRefusesLongDescription` (257 bytes)

Add a private test helper, `hex(String): ByteArray`, that parses a hex string.

Add `matchesGoldenBytes`:
- It encodes the list below.
- If `src/test/resources/wire-golden.bin` doesn't exist, it writes the file and fails with "Golden file created; review it and re-run".
- Otherwise it asserts the bytes are equal and that `readAll(file)` equals the list.

```kotlin
val golden = listOf(
    StreamMessage.Config(640, 480, 0),
    StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null),
    StreamMessage.CameraIntrinsics(500f, 500f, 320f, 240f, Distortion(0.1f, -0.05f, 0.001f, -0.002f, 0.01f)),
    StreamMessage.SessionInfo(0f, 0f, 1f, "TUM fr3/long_office_household"),
    StreamMessage.CodecConfig(hex("000000016742001e0000000168ce3c80")),
    StreamMessage.CameraPose(0L, 1.5f, -0.25f, 2.0f, 1f, 0f, 0f, 0f, Tracking.GOOD),
    StreamMessage.Frame(true, 0L, hex("0000000165888400")),
    StreamMessage.CameraPose(33_333L, 1.51f, -0.25f, 2.0f, 0.9998477f, 0f, 0.0174524f, 0f, Tracking.LIMITED),
    StreamMessage.Frame(false, 33_333L, hex("00000001419a0200")),
    StreamMessage.CameraPose(66_666L, 0f, 0f, 0f, 1f, 0f, 0f, 0f, Tracking.LOST),
)
```

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :stream-core:testDebugUnitTest`
Expected: compile errors for the new types.

- [ ] **Step 3: Implement the three messages, the writer cases and the reader parsing and skipping**, as specified above.

- [ ] **Step 4: Run the tests twice**

Run: `./gradlew :stream-core:testDebugUnitTest`
Expected: the first run fails only `matchesGoldenBytes` ("Golden file created"). The second run passes everything.

Check the file: `xxd -p stream-core/src/test/resources/wire-golden.bin | head -1`. Expected: it starts with `010000000d0100000280000001e000000000`, which is the `Config` message.

- [ ] **Step 5: Check the apps that use stream-core**

Run: `./gradlew :glass-transmitter:assembleDebug :phone-receiver:assembleDebug :phone-receiver:testDebugUnitTest`
Expected: BUILD SUCCESSFUL, and `git status --short glass-transmitter` prints nothing.

- [ ] **Step 6: Checkpoint**

Changed files: the 4 stream-core files and the golden file.

---

### Task 3: Depth preprocessing (pure Kotlin)

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/depth/DepthPreprocessor.kt`
- Test: `phone-reconstruction/src/test/java/com/example/reconstruction/depth/DepthPreprocessorTest.kt`

**Interfaces:**
- Consumes: `com.example.streamcore.I420Frame`; Task 2 `StreamMessage.CameraIntrinsics`.
- Produces:
  ```kotlin
  enum class Framing { CROP, PAD }
  data class ModelIntrinsics(val fx: Float, val fy: Float, val cx: Float, val cy: Float, val width: Int = 448, val height: Int = 448)
  class ModelFraming(val scale: Float, val tx: Float, val ty: Float,
                     val validLeft: Int, val validTop: Int, val validRight: Int, val validBottom: Int) {
      fun modelX(u: Float): Float   // (u + 0.5) * scale + tx - 0.5
      fun modelY(v: Float): Float
      fun imageX(x: Float): Float   // inverse
      fun imageY(y: Float): Float
  }
  class DepthInput(val chw: FloatArray, val rgb: ByteArray /* 448*448*3, interleaved RGB */,
                   val framing: ModelFraming, val intrinsics: ModelIntrinsics)
  object DepthPreprocessor {
      const val SIZE = 448
      fun prepare(frame: I420Frame, intrinsics: StreamMessage.CameraIntrinsics, framing: Framing): DepthInput
      fun toMetric(canonical: FloatArray, intrinsics: ModelIntrinsics): FloatArray   // value * fx / 1000
      fun maskOutsideValid(depth: FloatArray, framing: ModelFraming)                // writes 0 outside the valid rect
  }
  ```

**How framing works**
- **CROP:** side = min(w, h), scale = 448 / side, tx = −((w − side) / 2) × scale, and likewise ty. The valid rect is the whole 448².
- **PAD:** side = max(w, h), scale = 448 / side, tx = (448 − w × scale) / 2, and likewise ty. The valid rect is the image area, and the padding is filled with the ImageNet mean.
- **Model intrinsics:** fx' = fx × scale, fy' = fy × scale, cx' = (cx + 0.5) × scale + tx − 0.5, and likewise cy'.
- **Colour:** YUV→RGB uses BT.601 limited range, the inverse of `YuvConverter.argbToI420`: R = 1.164(Y−16) + 1.596(V−128); G = 1.164(Y−16) − 0.813(V−128) − 0.391(U−128); B = 1.164(Y−16) + 2.018(U−128). Clamp each to 0..255. Sample bilinearly.

- [ ] **Step 1: Write the failing tests**

```kotlin
class DepthPreprocessorTest {
    private val tum = StreamMessage.CameraIntrinsics(535.4f, 539.2f, 320.1f, 247.6f, null)
    private fun grey(w: Int = 640, h: Int = 480, y: Int = 126) =
        I420Frame(w, h, ByteArray(w * h) { y.toByte() }, ByteArray(w * h / 4) { 128.toByte() }, ByteArray(w * h / 4) { 128.toByte() })

    @Test fun cropMapsImageCentreToModelCentre() {
        val f = DepthPreprocessor.prepare(grey(), tum, Framing.CROP).framing
        assertEquals(223.5f, f.modelX(319.5f), 1e-4f); assertEquals(223.5f, f.modelY(239.5f), 1e-4f)
    }
    @Test fun cropScalesIntrinsics() {
        val k = DepthPreprocessor.prepare(grey(), tum, Framing.CROP).intrinsics
        assertEquals(499.7067f, k.fx, 1e-3f); assertEquals(503.2533f, k.fy, 1e-3f)
        assertEquals(224.06f, k.cx, 1e-2f); assertEquals(231.06f, k.cy, 1e-2f)
    }
    @Test fun padKeepsWholeImageAndMarksValidRect() {
        val f = DepthPreprocessor.prepare(grey(), tum, Framing.PAD).framing
        assertEquals(0.7f, f.scale, 1e-6f)
        assertEquals(listOf(0, 56, 448, 392), listOf(f.validLeft, f.validTop, f.validRight, f.validBottom))
    }
    @Test fun normalizesWithImageNetStatistics() {
        val chw = DepthPreprocessor.prepare(grey(), tum, Framing.CROP).chw
        val n = 448 * 448
        assertEquals(0.0741f, chw[0], 0.02f); assertEquals(0.2052f, chw[n], 0.02f); assertEquals(0.4265f, chw[2 * n], 0.02f)
    }
    @Test fun padRegionIsZeroAfterNormalization() {
        val chw = DepthPreprocessor.prepare(grey(), tum, Framing.PAD).chw
        val n = 448 * 448
        assertEquals(0f, chw[0], 1e-4f); assertEquals(0f, chw[n], 1e-4f); assertEquals(0f, chw[2 * n], 1e-4f)
    }
    @Test fun toMetricScalesByFocalOver1000() {
        assertEquals(1.0f, DepthPreprocessor.toMetric(floatArrayOf(2f), ModelIntrinsics(500f, 500f, 0f, 0f))[0], 1e-6f)
    }
    @Test fun maskOutsideValidZeroesPadding() { /* PAD framing, depth filled with 1f: index (0,0) becomes 0, index (224,224) stays 1 */ }
    @Test fun rgbIsInterleavedRowMajor() { /* frame with red left half and blue right half: rgb[0] > 150 and rgb[2] < 100; the last pixel has blue > 150 */ }
}
```

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest --tests 'com.example.reconstruction.depth.DepthPreprocessorTest'`
Expected: they fail to compile, because `DepthPreprocessor` is undefined.

- [ ] **Step 3: Implement `DepthPreprocessor` and its types**, as specified above.

- [ ] **Step 4: Run the tests and check they pass**

Same command. Expected: 8 tests pass.

- [ ] **Step 5: Checkpoint**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest`. Expected: it passes.

---

### Task 4: Depth spike on the Pixel 8a

**Files:**
- Create: `tools/replay/spike_assets.py`
- Create: `phone-reconstruction/src/androidTest/java/com/example/reconstruction/depth/DepthModelSpikeTest.kt`
- Create: `docs/superpowers/notes/2026-10-23-depth-spike.md`
- Create: `phone-reconstruction/src/main/assets/depth-check.png`, a copy of spike frame 0, used by Task 12

**Interfaces:**
- Consumes: Task 3 `DepthPreprocessor`; stream-core `YuvConverter.argbToI420`.
- Produces (recorded in the notes file and used by Tasks 12–13):
  - `DEFAULT_FRAMING` (CROP or PAD);
  - whether NPU works;
  - the measured latency for each processor;
  - pass or fail.

- [ ] **Step 1: Check the LiteRT API against the real library**

Find the `litert-2.3.0.aar` in the Gradle cache, unzip `classes.jar`, and run:
`javap -cp classes.jar com.google.ai.edge.litert.CompiledModel com.google.ai.edge.litert.Accelerator com.google.ai.edge.litert.TensorBuffer`

Expected:
- `CompiledModel.create(AssetManager, String, CompiledModel$Options, Environment)` or an overload close to it;
- `Accelerator` values that include `CPU`, `GPU` and `NPU`;
- `TensorBuffer.writeFloat(float[])` and `readFloat()`.

Record the exact signatures in the notes file. Every later task uses them.

- [ ] **Step 2: Write `spike_assets.py`**

`python spike_assets.py <tum_dir> <out_dir> --count 5`:
- Picks 5 RGB frames evenly spaced through `rgb.txt`.
- For each, finds the depth frame with the nearest timestamp (within 20 ms).
- Copies the RGB as `rgb_<i>.png`.
- Writes the depth as `depth_<i>.f32`: 640×480 float32 little-endian metres, computed as PNG value / 5000, with 0 meaning invalid.

Run it with `<out_dir>` = `phone-reconstruction/src/androidTest/assets/tum`.
Expected: 10 files.

- [ ] **Step 3: Write `DepthModelSpikeTest`**

One test, `measureMetric3dOnEveryProcessor()`.

For each of `CPU`, `GPU`, `NPU`:
- Create a `CompiledModel` from `metric3d_fp16.tflite`. On an exception, log "unavailable: <message>" and continue.
- Time the compile.
- Run the 5 frames for both `Framing.CROP` and `Framing.PAD`. Use one warm-up run, then take the median inference time.
- Compute metric depth = `toMetric(output, intrinsics)`.
- Compare it with the Kinect depth at each valid model pixel, mapped back through `imageX`/`imageY` (nearest pixel, Kinect depth between 0.3 and 4.0 m). Measure AbsRel, δ<1.25, and the median of Kinect / prediction.

Across processors:
- Compute the median relative difference between the GPU and CPU outputs, and the same for NPU against CPU.

Log a single table, tag `DepthSpike`, one row per processor and framing. The test asserts only that CPU produced 448×448 outputs.

- [ ] **Step 4: Run the spike on the phone**

Run: `./gradlew :phone-reconstruction:connectedDebugAndroidTest -Pandroid.testInstrumentationRunnerArguments.class=com.example.reconstruction.depth.DepthModelSpikeTest && adb logcat -d -s DepthSpike`
Expected: the table prints, and CPU has numbers.

- [ ] **Step 5: Record the results and decide**

Copy the table into the notes file, then record these decisions:
- **Framing:** `DEFAULT_FRAMING` is the one with the lower mean AbsRel. On a tie within 0.005, choose PAD.
- **Accelerator:** whether NPU works, meaning it is available and within 2% of CPU.
- **Pass or fail:** the run **passes** when all of these hold:
  - the median Kinect / prediction ratio is in [0.8, 1.25];
  - δ<1.25 ≥ 0.80 for the default framing;
  - the best processor's inference is ≤ 500 ms.

Copy `rgb_0.png` to `src/main/assets/depth-check.png`. It is one CC BY 4.0 TUM frame; it is credited in the README in Task 6.

**If the spike fails, stop and report the table to the user before Task 5.**

- [ ] **Step 6: Checkpoint**

`git status --short` shows the new files. The `androidTest/assets/tum` folder is ignored.

---

## Phase B: Mac tools and phone input

### Task 5: Mac converter (`tools/replay`)

**Files:**
- Create: `tools/replay/streamwire.py`, `tools/replay/tum.py`, `tools/replay/h264.py`, `tools/replay/convert_tum.py`
- Test: `tools/replay/tests/test_streamwire.py`, `tests/test_tum.py`, `tests/test_h264.py`, `tests/test_convert.py`, `tests/fixtures/tum_mini/{rgb.txt,depth.txt,groundtruth.txt}`, `tests/conftest.py` (adds `tools/replay` to `sys.path`)

**Interfaces:**
- Consumes: `stream-core/src/test/resources/wire-golden.bin` (Task 2).
- Produces:
  ```python
  # streamwire.py: mirrors Task 2 exactly
  VERSION = 1
  TRACKING_LOST, TRACKING_LIMITED, TRACKING_GOOD = 0, 1, 2
  @dataclass(frozen=True) class Config: width: int; height: int; rotation: int = 0
  @dataclass(frozen=True) class CodecConfig: data: bytes
  @dataclass(frozen=True) class Frame: is_keyframe: bool; pts_us: int; data: bytes
  @dataclass(frozen=True) class CameraIntrinsics: fx: float; fy: float; cx: float; cy: float; distortion: tuple[float, float, float, float, float] | None = None
  @dataclass(frozen=True) class CameraPose: t_us: int; position: tuple[float, float, float]; quaternion_wxyz: tuple[float, float, float, float]; tracking: int = TRACKING_GOOD
  @dataclass(frozen=True) class SessionInfo: up: tuple[float, float, float]; description: str
  def encode(msg) -> bytes
  def read_messages(stream: BinaryIO) -> Iterator[object]   # skips unknown types; raises ValueError on bad input

  # tum.py
  FR3_INTRINSICS = CameraIntrinsics(535.4, 539.2, 320.1, 247.6)   # at 640x480, already undistorted
  @dataclass class TumSequence: root: Path; rgb: list[tuple[float, Path]]; depth: list[tuple[float, Path]]; groundtruth: list[tuple[float, np.ndarray, np.ndarray]]  # (t, position[3], quaternion_wxyz[4])
  def load_sequence(root: Path) -> TumSequence
  def tum_quaternion_to_wxyz(qx, qy, qz, qw) -> tuple[float, float, float, float]
  def estimate_up(quaternions_wxyz: Sequence) -> np.ndarray     # normalised mean of each camera's -y axis in world
  def scale_intrinsics(k: CameraIntrinsics, sx: float, sy: float) -> CameraIntrinsics   # fx*sx, cx=(cx+0.5)*sx-0.5
  def to_relative_us(t: float, t0: float) -> int                 # round((t - t0) * 1e6)

  # h264.py
  def split_nal_units(annexb: bytes) -> list[bytes]              # each keeps its start code
  def group_access_units(nals: list[bytes]) -> tuple[bytes, list[tuple[bool, bytes]]]
  def encode_pngs(pngs: list[Path], width: int, height: int, fps: float, bitrate: int, workdir: Path) -> tuple[bytes, list[tuple[bool, bytes]]]
  ```

**`convert_tum.py` command line**
- `convert_tum.py <tum_dir> <out.stream> [--width 640] [--height 480] [--fps 30] [--bitrate 2000000] [--no-poses]`.
- `--no-poses` leaves out `CameraIntrinsics` and every `CameraPose`, imitating today's glasses. Task 17 uses it to check the "no poses" message.
- Task 16 adds the drift options.

**Message order in the output**
1. `Config(width, height, 0)`.
2. `CameraIntrinsics`: `FR3_INTRINSICS` scaled by width/640 and height/480.
3. `SessionInfo(estimate_up(all GT quaternions), "TUM " + <folder name without "rgbd_dataset_">)`.
4. `CodecConfig`.
5. Every `Frame` and every ground-truth `CameraPose`, merged in `t_us` order, with a pose before a frame on a tie.

**Timing**
- t0 is the first RGB timestamp; frame `pts_us = to_relative_us(t_rgb, t0)`.
- Only ground-truth poses with t in [t0 − 0.1, t_last + 0.1] are included.

**Sidecar:** `<out.stream>.json` holding `{"t0": t0, "sequence": "<dir>", "width": w, "height": h, "fps": fps, "bitrate": b, "drift": null}`.

**The ffmpeg call** (fixed)
- Symlink the PNGs as `workdir/f_%06d.png`, then run:
  `ffmpeg -y -loglevel error -framerate {fps} -i {workdir}/f_%06d.png -vf scale={w}:{h} -pix_fmt yuv420p -c:v libx264 -profile:v baseline -bf 0 -g {round(fps)} -keyint_min {round(fps)} -sc_threshold 0 -b:v {bitrate} -maxrate {bitrate} -bufsize {bitrate} -x264-params aud=1 -f h264 {workdir}/out.h264`
- Access units start at each AUD (NAL type 9).
- `codec_config` = the first SPS (7) and PPS (8), each with a 4-byte start code.
- Frame data = the access unit without its AUD, SPS, PPS and SEI (6) units.
- `is_keyframe` = the unit contains an IDR (5).
- Raise `RuntimeError` if the number of access units differs from the number of PNGs.

- [ ] **Step 1: Write the failing tests**

`test_streamwire.py`:
- `test_encodes_golden_messages`: the same 10 messages as Task 2, `b"".join(map(encode, msgs)) == golden_file_bytes`.
- `test_reads_golden_messages`: equal after rounding floats to f32 with `struct`.
- `test_skips_unknown_type`.
- `test_rejects_unnormalised_quaternion`.

`test_tum.py`:
- `test_load_mini_sequence`: 3 RGB, 3 depth and 5 GT entries; `#` lines skipped.
- `test_quaternion_reorder`: (1, 2, 3, 4) → (4, 1, 2, 3).
- `test_estimate_up`: cameras whose world −y axis is +z give up ≈ (0, 0, 1) within 1e-6.
- `test_scale_intrinsics_halves`: 640 → 320 gives fx 267.7 and cx 159.8.

`test_h264.py`:
- `test_split_nal_units_handles_3_and_4_byte_start_codes`.
- `test_group_access_units`: [AUD, SPS, PPS, SEI, IDR, AUD, P] gives codec_config = SPS+PPS and frames `[(True, IDR), (False, P)]`.
- `test_encode_pngs_one_unit_per_frame`: 10 generated 64×48 PNGs at 30 fps and 200 kbps give 10 units, with the first a keyframe.

`test_convert.py`:
- `test_convert_mini_sequence`: the fixture plus 3 generated PNGs. The first four messages are Config, CameraIntrinsics, SessionInfo, CodecConfig. There are 3 Frames. The timestamps never decrease. The pose count equals the GT lines in range.
- `test_no_poses_flag`: the output has no `CameraIntrinsics` and no `CameraPose`, and still has 3 Frames.

- [ ] **Step 2: Run the tests and check they fail**

Run: `tools/replay/.venv/bin/pytest tools/replay/tests -q`
Expected: they fail with `ModuleNotFoundError`.

- [ ] **Step 3: Implement the four modules**, as specified above.

- [ ] **Step 4: Run the tests and check they pass**

Same command. Expected: all pass.

- [ ] **Step 5: Convert the real sequence**

Run: `tools/replay/.venv/bin/python tools/replay/convert_tum.py $TUM_DIR/rgbd_dataset_freiburg3_long_office_household recordings/fr3_office_640.stream`
Expected:
- It prints the number of frames and poses: about 2,500 frames and about 8,700 poses.
- The file is roughly 20–30 MB.
- `recordings/fr3_office_640.stream.json` exists.

- [ ] **Step 6: Checkpoint**

`git status --short` lists only `tools/replay/` files; `recordings/` is ignored.

---

### Task 6: Mac replay tool

**Files:**
- Create: `tools/replay/replay.py`, `tools/replay/README.md`
- Test: `tools/replay/tests/test_replay.py`

**Interfaces:**
- Consumes: `streamwire.read_messages`, `streamwire.encode`.
- Produces:
  ```python
  DEFAULT_PORT = 8765
  def schedule(messages: list, speed: float) -> list[tuple[float, object]]   # (send offset in seconds, message); untimed messages at 0.0
  def shift_timestamps(messages: list, offset_us: int) -> list               # moves only Frame.pts_us and CameraPose.t_us
  def loop_duration_us(messages: list) -> int                                # last timed - first timed + median frame interval
  def connect_with_retry(port: int, log: Callable[[str], None], attempt_delay_s: float = 1.0) -> socket.socket
  def main(argv: list[str]) -> int
  ```

**Command line:** `replay.py <file.stream> [--port 8765] [--speed 1.0] [--loop] [--no-adb-forward]`.

**Behaviour**
- Unless `--no-adb-forward`, it runs `adb forward tcp:PORT tcp:PORT` first.
- **Connecting:** `connect_with_retry` connects to `127.0.0.1:PORT`, waits 0.3 s, then peeks one byte without blocking. Getting `b""` means adb closed the socket because the phone isn't listening yet. In that case it logs "Waiting for the phone app to listen on port 8765…" (once), sleeps for `attempt_delay_s` and retries.
- **Sending:** messages go out at their scheduled offsets.
- **`--loop`:** repeats the timed messages with `shift_timestamps(k × loop_duration_us)`. Untimed messages are sent only in the first pass.
- **Errors:** a `BrokenPipeError` or `ConnectionResetError` prints "The phone closed the connection." and returns 1.
- **The end:** closes the socket and prints "Sent N frames in T s".

- [ ] **Step 1: Write the failing tests**

- `test_schedule_halves_offsets_at_double_speed`: frames at 0 and 1,000,000 µs with `speed=2.0` give offsets 0.0 and 0.5.
- `test_untimed_messages_first`.
- `test_shift_moves_only_timestamps`.
- `test_loop_duration_adds_one_frame_interval`: frames at 0, 33,333 and 66,666 give 99,999.
- `test_connect_with_retry_waits_for_listening_phone`: a local server thread accepts and immediately closes the first two connections, then holds the third open. `connect_with_retry` returns a live socket, and `log` was called exactly once.

- [ ] **Step 2: Run the tests and check they fail**

Run: `tools/replay/.venv/bin/pytest tools/replay/tests/test_replay.py -q`. Expected: they fail.

- [ ] **Step 3: Implement `replay.py`**

- [ ] **Step 4: Run all the Python tests and check they pass**

Run: `tools/replay/.venv/bin/pytest tools/replay/tests -q`. Expected: they pass.

- [ ] **Step 5: Write `README.md`**

It covers:
- setup: the venv, ffmpeg and both fetch scripts;
- converting;
- replaying, including the order (start the app, then run `replay.py`);
- the port;
- attribution: "TUM RGB-D benchmark, Sturm et al., IROS 2012, CC BY 4.0", the model credit (Metric3D v2 BSD-2-Clause, DINOv2 Apache-2.0, LiteRT export by mlboydaisuke), and a note that `depth-check.png` is a TUM frame.

- [ ] **Step 6: Checkpoint**

Run: `tools/replay/.venv/bin/python tools/replay/replay.py recordings/fr3_office_640.stream --no-adb-forward` with no phone attached.
Expected: it prints the waiting message and keeps retrying until Ctrl-C.

---

### Task 7: Phone input: TCP stream, decoder and pose buffer

**Files:**
- Create in `phone-reconstruction/src/main/java/com/example/reconstruction/`:
  - `geometry/Geometry.kt` (`Vec3`, `Quat`, `Pose`)
  - `pose/PoseBuffer.kt`
  - `video/FrameDecoder.kt`
  - `input/StreamSession.kt`
  - `input/TcpStreamInput.kt`
- Test: `src/test/.../geometry/GeometryTest.kt`, `pose/PoseBufferTest.kt`, `input/StreamSessionTest.kt`, `input/TcpStreamInputTest.kt`; `src/androidTest/.../video/FrameDecoderTest.kt`

**Interfaces:**
- Consumes: Task 2 messages; stream-core `I420Frame`, `YuvConverter.readPlane`, `H264ParameterSets`.
- Produces:
  ```kotlin
  data class Vec3(val x: Double, val y: Double, val z: Double) { operator fun plus/minus/times(s: Double); fun dot(o: Vec3); fun cross(o: Vec3); fun norm(): Double; fun normalized(): Vec3 }
  data class Quat(val w: Double, val x: Double, val y: Double, val z: Double) {
      operator fun times(o: Quat): Quat; fun conjugate(): Quat; fun rotate(v: Vec3): Vec3; fun normalized(): Quat
      companion object { fun slerp(a: Quat, b: Quat, t: Double): Quat /* shortest path */; fun fromAxisAngle(axis: Vec3, radians: Double): Quat }
  }
  data class Pose(val position: Vec3, val rotation: Quat) {           // camera-to-world
      fun transform(p: Vec3): Vec3; fun inverseTransform(p: Vec3): Vec3
      fun distanceTo(o: Pose): Double; fun angleDegTo(o: Pose): Double
      fun rotationRowMajor(): FloatArray; fun translation(): FloatArray
      companion object { fun from(m: StreamMessage.CameraPose): Pose; fun interpolate(a: Pose, b: Pose, t: Double): Pose }
  }
  sealed interface PoseLookup { data class Found(val pose: Pose) : PoseLookup; object Missing : PoseLookup; object TrackingLost : PoseLookup }
  class PoseBuffer(val maxGapUs: Long = 100_000, val capacity: Int = 4096) { fun add(p: StreamMessage.CameraPose); fun poseAt(tUs: Long): PoseLookup; fun latestGood(): Pose?; fun clear() }

  class DecodedFrame(val image: I420Frame, val presentationTimeUs: Long)
  interface FrameSink : java.io.Closeable { fun decode(frame: StreamMessage.Frame): Boolean }
  class FrameDecoder(config: StreamMessage.Config, codecConfig: StreamMessage.CodecConfig, onFrame: (DecodedFrame) -> Unit) : FrameSink

  enum class InputStatus { DISCONNECTED, NO_POSES, READY }
  data class InputInfo(val config: StreamMessage.Config, val intrinsics: StreamMessage.CameraIntrinsics?, val session: StreamMessage.SessionInfo?)
  interface InputListener {
      fun onConnected(); fun onDisconnected()
      fun onInfo(info: InputInfo)                       // after every Config, CameraIntrinsics or SessionInfo
      fun onPose(pose: StreamMessage.CameraPose)
      fun onFrame(frame: DecodedFrame)
  }
  class StreamSession(listener: InputListener,
                      decoderFactory: (StreamMessage.Config, StreamMessage.CodecConfig, (DecodedFrame) -> Unit) -> FrameSink,
                      clock: () -> Long) : java.io.Closeable {
      fun handle(message: StreamMessage); val status: InputStatus   // READY once intrinsics and at least one pose have arrived
      val noPosesForMs: Long                                         // time since Config while status is NO_POSES, else 0
  }
  interface StreamInput { fun start(); fun stop() }   // P2 adds a Bluetooth implementation
  class TcpStreamInput(listener: InputListener, port: Int = DEFAULT_PORT,
                       sessionFactory: (InputListener) -> StreamSession) : StreamInput { companion object { const val DEFAULT_PORT = 8765 } }
  ```

**`PoseBuffer` rules**
- Poses are kept sorted by timestamp. An out-of-order add is inserted in place, and a duplicate timestamp replaces the existing pose. Beyond `capacity`, the oldest pose is dropped.
- `poseAt` returns:
  - `Missing` unless there are poses on both sides, each within `maxGapUs`. An exact timestamp match counts as both sides.
  - `TrackingLost` if either neighbouring pose isn't `GOOD`.
  - otherwise `Found(Pose.interpolate)`: linear for position, shortest-path slerp for rotation.

**`FrameDecoder`**
- Uses the same keyframe gating as `H264Decoder`.
- Output goes to an `ImageReader(w, h, ImageFormat.YUV_420_888, 4)` on a `HandlerThread("frame-decoder")`.
- `presentationTimeUs = image.timestamp / 1000`.
- Planes are read with `YuvConverter.readPlane`. No rotation is applied.

**`TcpStreamInput`**
- `ServerSocket(port, 1, InetAddress.getLoopbackAddress())`, one connection at a time, each with a new `StreamSession`.
- A `ProtocolException` or `IOException` ends the connection, and the input goes back to accepting.

- [ ] **Step 1: Write the failing JVM tests**

```kotlin
class PoseBufferTest {
    private fun pose(t: Long, x: Float, q: FloatArray = floatArrayOf(1f, 0f, 0f, 0f), tr: Tracking = Tracking.GOOD) =
        StreamMessage.CameraPose(t, x, 0f, 0f, q[0], q[1], q[2], q[3], tr)
    @Test fun interpolatesMidway() {                           // x 0 -> 1, rotation 0 -> 90 deg about z
        val b = PoseBuffer(); val s = Math.sqrt(0.5).toFloat()
        b.add(pose(0, 0f)); b.add(pose(100_000, 1f, floatArrayOf(s, 0f, 0f, s)))
        val p = (b.poseAt(50_000) as PoseLookup.Found).pose
        assertEquals(0.5, p.position.x, 1e-6); assertEquals(45.0, p.angleDegTo(Pose.from(pose(0, 0f))), 1e-4)
    }
    @Test fun exactTimestamp() { /* poseAt(0) == Found with x == 0 */ }
    @Test fun missingBeforeFirstPose() { /* poses at 100_000 and 200_000; poseAt(50_000) is Missing */ }
    @Test fun missingWhenGapTooLarge() { /* poses at 0 and 300_000; poseAt(150_000) is Missing */ }
    @Test fun trackingLostWhenNeighbourNotGood() { /* the second pose is LIMITED; poseAt(50_000) is TrackingLost */ }
    @Test fun outOfOrderInsertion() { /* add 100_000 then 0; poseAt(50_000) is Found with x 0.5 */ }
    @Test fun duplicateTimestampReplaces() { /* add (0, x 5) then (0, x 0) and (100_000, x 1); poseAt(50_000).x == 0.5 */ }
    @Test fun shortestPathAcrossSignFlip() { /* neighbours q and -q for the same rotation: the result's angleDegTo(q) < 1e-6 */ }
}
```

`GeometryTest`:
- `rotateMatchesAxisAngle`: 90° about z maps (1, 0, 0) to (0, 1, 0).
- `inverseTransformUndoesTransform`.
- `rotationRowMajorMatchesRotate`.
- `fromMessageNormalisesQuaternion`.

`StreamSessionTest`, with a fake `FrameSink` that counts calls:
- `statusNoPosesAfterConfigOnly`.
- `statusReadyAfterIntrinsicsAndPose`.
- `framesBeforeCodecConfigAreDropped`.
- `newConfigRecreatesDecoder`: the factory is called twice.
- `noPosesForMsCountsFromConfig`: with an injected clock, the value is 2500 at +2.5 s.

`TcpStreamInputTest`, using a free port from `ServerSocket(0)` and fakes:
- `bindsLoopbackOnly`.
- `deliversInfoAndPoses`: write Config, CameraIntrinsics and CameraPose with `StreamWriter`; the listener receives `onInfo` twice and `onPose` once.
- `reconnectingStartsFreshSession`: connect, send, close, connect again. The order is `onConnected`, `onDisconnected`, `onConnected`, and the session factory is called twice.
- `malformedStreamDisconnectsAndKeepsListening`.

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest`. Expected: compile errors.

- [ ] **Step 3: Implement `Geometry.kt`, `PoseBuffer`, `StreamSession` and `TcpStreamInput`**

- [ ] **Step 4: Run the JVM tests and check they pass**

Same command. Expected: they pass.

- [ ] **Step 5: Write the instrumented decoder test**

`FrameDecoderTest.decodesFramesWithTimestamps`:
- Encode 10 I420 frames at 640×480 with stream-core `H264Encoder`. Each has a left half at Y 40 and a right half at Y 200, with pts k × 33,333.
- Feed them to `FrameDecoder`.
- Assert:
  - at least 8 frames decoded;
  - every image is 640×480;
  - every pts is in the sent set;
  - the left-half mean Y is below the right-half mean Y.

- [ ] **Step 6: Run the decoder test and check it fails**

Run: `./gradlew :phone-reconstruction:connectedDebugAndroidTest -Pandroid.testInstrumentationRunnerArguments.class=com.example.reconstruction.video.FrameDecoderTest`
Expected: a compile error, because `FrameDecoder` is undefined.

- [ ] **Step 7: Implement `FrameDecoder`**

- [ ] **Step 8: Run the decoder test on the Pixel 8a and check it passes**

Same command. Expected: it passes.

- [ ] **Step 9: Checkpoint**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest`. Expected: it passes.

---

### Task 8: Session state machine and settings model (pure Kotlin)

**Files:**
- Create in `phone-reconstruction/src/main/java/com/example/reconstruction/`: `session/SessionController.kt`, `session/TrackingMonitor.kt`, `session/StatusText.kt`, `settings/ReconSettings.kt`, `settings/SettingsStore.kt`
- Test: `src/test/.../session/SessionControllerTest.kt`, `session/TrackingMonitorTest.kt`, `session/StatusTextTest.kt`, `settings/ReconSettingsTest.kt`

**Interfaces:**
- Consumes: Task 7 `InputStatus`.
- Produces:
  ```kotlin
  enum class Phase { READY, CAPTURING, PAUSED, DONE }
  data class SessionState(val phase: Phase, val input: InputStatus, val inputLost: Boolean, val trackingLost: Boolean,
                          val elapsedMs: Long, val modelFull: Boolean) {
      val canStart: Boolean          // phase == READY && input == READY
      val settingsEnabled: Boolean   // phase == READY || phase == DONE
      val processingFrames: Boolean  // phase == CAPTURING && !inputLost
  }
  class SessionController(clock: () -> Long, autostart: Boolean, onChange: (SessionState) -> Unit) {
      val state: SessionState
      fun start(): Boolean; fun pause(); fun resume(); fun stop(); fun newCapture(); fun appBackgrounded()
      fun inputChanged(status: InputStatus); fun firstPosedFrame(); fun trackingChanged(lost: Boolean); fun modelFull(); fun tick()
      var onStopRequested: (() -> Unit)?   // invoked when stop() moves CAPTURING/PAUSED → DONE
  }
  class TrackingMonitor(thresholdMs: Long = 2_000) { fun update(lost: Boolean, nowMs: Long): Boolean }   // true once lost for ≥ threshold continuously
  object StatusText {
      fun chip(state: SessionState): String?   // READY → null
      fun stats(keyframes: Int, points: Int): String
      fun clock(ms: Long): String               // m:ss
  }
  enum class Processor { AUTOMATIC, GPU, ACCELERATOR, CPU }
  enum class RoomPreset(val voxelSizeM: Float, val maxDepthM: Float) { OFFICE(0.02f, 5f), CLASSROOM(0.02f, 8f), AUDITORIUM(0.04f, 12f) }
  data class ReconSettings(val roomSize: RoomPreset = RoomPreset.CLASSROOM, val voxelOverrideM: Float? = null,
                           val depthRangeOverrideM: Float? = null, val processor: Processor = Processor.AUTOMATIC,
                           val saveEachModel: Boolean = true) {
      val voxelSizeM: Float; val maxDepthM: Float
      fun withRoomSize(p: RoomPreset): ReconSettings   // clears both overrides
      companion object { const val MIN_DEPTH_M = 0.3f; const val MEMORY_BUDGET_BYTES = 1L shl 30 }
  }
  interface KeyValueStore { fun getString(key: String): String?; fun putString(key: String, value: String?) }
  class SettingsStore(store: KeyValueStore) { fun load(): ReconSettings; fun save(s: ReconSettings) }
  class SharedPreferencesStore(prefs: android.content.SharedPreferences) : KeyValueStore
  ```

**State rules**
- `start` works only when `canStart`. It returns false otherwise.
- `pause`: CAPTURING → PAUSED. `resume`: PAUSED → CAPTURING.
- `stop`: CAPTURING or PAUSED → DONE.
- `newCapture`: DONE → READY, and resets `elapsedMs` and `modelFull`.
- `appBackgrounded`: CAPTURING → PAUSED.
- `inputChanged(DISCONNECTED)` while CAPTURING or PAUSED sets `inputLost`; with `autostart`, it calls `stop()` instead. Any other status clears `inputLost`.
- `firstPosedFrame` starts the capture when `autostart` is on and `canStart`.
- `elapsedMs` counts CAPTURING time only.

**Status copy**

| Situation | Chip |
|---|---|
| Capturing, input lost | "Input lost" |
| Capturing, tracking lost | "Tracking lost" |
| Capturing | "Capturing 0:42" |
| Paused | "Paused 0:42" |
| Done | "Done · 1:58" |

Stats format: "86 keyframes · 412 k points". Below 1000 points: "950 points"; at 1,000,000 or more: "1.2 M points".

- [ ] **Step 1: Write the failing tests**

`SessionControllerTest`:
- `startRequiresReadyInput`
- `pauseResumeStop`
- `newCaptureResets`
- `backgroundPausesCapture`
- `inputLostKeepsCapturing`
- `inputReturnClearsLost`
- `autostartStartsOnFirstPosedFrame`
- `autostartStopsWhenInputCloses`
- `elapsedExcludesPausedTime`: with a fake clock, 10 s capturing, 5 s paused and 3 s capturing give 13,000.
- `stopInvokesOnStopRequested`

`TrackingMonitorTest`:
- `notLostBeforeThreshold` (1,999 ms)
- `lostAtThreshold` (2,000 ms)
- `goodFrameResets`

`StatusTextTest`:
- every chip string in the table above;
- stats at 950, 412,345 and 1,234,567 points;
- `clock(118_000) == "1:58"`.

`ReconSettingsTest`:
- the preset values;
- an override wins;
- `withRoomSize` clears the overrides;
- a `SettingsStore` round trip through an in-memory `KeyValueStore`;
- unknown stored values fall back to the defaults.

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest`. Expected: compile errors.

- [ ] **Step 3: Implement everything listed in Interfaces**

- [ ] **Step 4: Run the tests and check they pass**

Same command. Expected: they pass.

- [ ] **Step 5: Checkpoint**

---

### Task 9: Layout C screen with live inset and camera path (first visible milestone)

**Files:**
- Create in `phone-reconstruction/src/main/java/com/example/reconstruction/`:
  - `viewer/Mat4.kt`
  - `viewer/OrbitCamera.kt`
  - `viewer/Scene.kt` (`PointSnapshot`, `SceneSnapshot`)
  - `viewer/ModelRenderer.kt`
  - `viewer/ModelView.kt`
  - `viewer/Shaders.kt`
  - `capture/CaptureCoordinator.kt`
- Modify: `MainActivity.kt`, `res/layout/activity_main.xml`, `res/values/strings.xml`
- Test: `src/test/.../viewer/Mat4Test.kt`, `viewer/OrbitCameraTest.kt`, `capture/CaptureCoordinatorTest.kt`

**Interfaces:**
- Consumes: Tasks 7 and 8.
- Produces:
  ```kotlin
  object Mat4 {   // column-major, GL convention
      fun perspective(fovYDeg: Float, aspect: Float, near: Float, far: Float): FloatArray
      fun lookAt(eye: Vec3, target: Vec3, up: Vec3): FloatArray
      fun multiply(a: FloatArray, b: FloatArray): FloatArray
      fun transformPoint(m: FloatArray, p: Vec3): Vec3    // with perspective divide
  }
  class OrbitCamera(var up: Vec3, val fovYDeg: Float = 60f) {
      var autoFrame: Boolean
      fun frame(min: Vec3, max: Vec3)                     // only acts while autoFrame
      fun rotate(dxPx: Float, dyPx: Float); fun zoom(factor: Float); fun resetFraming()
      fun view(): FloatArray; fun projection(aspect: Float): FloatArray
  }
  class PointSnapshot(val positions: java.nio.FloatBuffer, val colors: java.nio.ByteBuffer, val count: Int)
  class SceneSnapshot(val points: PointSnapshot?, val path: FloatArray, val currentPose: Pose?,
                      val intrinsics: StreamMessage.CameraIntrinsics?, val imageWidth: Int, val imageHeight: Int,
                      val worldUp: Vec3, val dimmed: Boolean)
  class ModelView(context: Context, attrs: AttributeSet?) : GLSurfaceView(context, attrs) {
      fun setScene(scene: SceneSnapshot); fun setInsetFrame(frame: I420Frame?); fun setInsetFrozen(frozen: Boolean)
  }
  class CaptureCoordinator(clock: () -> Long, controller: SessionController, listener: Listener) : InputListener {
      interface Listener { fun onScene(scene: SceneSnapshot); fun onInsetFrame(frame: I420Frame); fun onInputStatus(status: InputStatus, noPosesForMs: Long) }
      val poses: PoseBuffer
      fun tick()                          // re-reports input status (for the 2 s "no poses" message)
      fun onPhaseChanged(state: SessionState)
  }
  ```

**Viewer decisions**
- **Orbit camera:**
  - pitch is clamped to ±85° from the plane perpendicular to `up`;
  - distance is clamped to [0.2, 200] m;
  - `frame()` targets the box centre at distance max(halfDiagonal / sin(fov/2) × 1.1, 1.0);
  - `rotate` and `zoom` set `autoFrame = false`, and `resetFraming()` sets it back to true;
  - drag rotates at 0.3° per pixel.
- **Gestures:** pinch zooms, a double tap calls `resetFraming()`, and a tap inside the inset rect swaps the views.
- **Renderer (GLES 3.0):**
  - Points: `GL_POINTS`, 3 px.
  - Path: a line strip in `#4CC3FF`.
  - Frustum: 0.3 m deep, from the intrinsics.
  - Grid: 10 × 10 m with 1 m spacing, lying perpendicular to `up`. Its height is the 2nd percentile of point heights along `up`, or the current camera's height − 1.5 m when there are no points.
  - Inset: 3 `GL_R8` textures with a BT.601 limited-range shader, in a rect at (12 dp, 52 dp) that is 34% of the view width at the video's aspect. It is rotated for display by `Config.rotationDegrees` (0 for TUM). The pipeline itself never rotates frames.
  - Paused: colours × 0.45, and the inset stops updating.
- **What appears in each phase:** the path and frustum show only in CAPTURING, PAUSED and DONE. READY shows the grid and the inset only.

**Coordinator decisions**
- The path gets a point for each GOOD pose received while CAPTURING that is at least 2 cm from the last path point.
- The path is cleared on `newCapture`.
- `worldUp` comes from `SessionInfo`; the default is (0, 0, 1).
- Each new connection clears `poses` but keeps the path and the model.

**Layout:** a full-screen `ModelView`, with these overlays from the mockup:
- top left: a status chip (dot + text);
- top right: a gear `ImageButton`;
- centre: the empty-state text;
- an input banner;
- the hint text;
- the stats line;
- the saved-file line;
- bottom: a button row holding Start, Pause, Resume, Stop, Send to glasses (always disabled), New capture, Save and Retry, shown according to the phase.

**Strings (exact)**
- `empty_state` "Press Start to build a model of the room."
- `input_connected` "Input: Mac recording over USB · connected"
- `input_waiting` "Input: Mac recording over USB · waiting. On the Mac run: tools/replay/replay.py <file>.stream"
- `input_no_poses` "This input doesn't send camera poses"
- `hint` "drag to rotate · pinch to zoom"
- Buttons: "Start", "Pause", "Resume", "Stop", "Send to glasses", "New capture", "Save", "Retry"

**Lifecycle**
- `TcpStreamInput.start()` in `onStart`, and `stop()` plus `controller.appBackgrounded()` in `onStop`.
- A 250 ms main-thread ticker calls `controller.tick()` and `coordinator.tick()`.

**Banner:** `input_no_poses` shows when the status is NO_POSES and `noPosesForMs` ≥ 2000. Otherwise `input_connected` shows when connected, and `input_waiting` when not.

- [ ] **Step 1: Write the failing tests**

`Mat4Test`:
- `lookAtMapsEyeToOrigin`
- `lookAtPutsTargetOnNegativeZ`
- `perspectiveMapsNearPlaneToMinusOne`

`OrbitCameraTest`:
- `frameKeepsBoxCornersInsideView`: all 8 corners of the box (−2, −1, 0)…(3, 2, 2.5) project inside [−1, 1]² at aspect 0.5.
- `rotateClampsPitch`
- `zoomClampsDistance`
- `userInputDisablesAutoFrame`
- `resetFramingReenablesAutoFrame`

`CaptureCoordinatorTest`, with a fake listener:
- `pathRecordsOnlyWhileCapturing`
- `pathThinsToTwoCentimetres`: GOOD poses 1 cm apart along x for 10 cm give 6 path points.
- `newConnectionClearsPosesKeepsPath`
- `worldUpFromSessionInfo`
- `noPosesStatusReported`

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest`. Expected: compile errors.

- [ ] **Step 3: Implement `Mat4`, `OrbitCamera`, `Scene`, `CaptureCoordinator`, then `ModelRenderer`, `ModelView`, the layout, strings and `MainActivity`**

- [ ] **Step 4: Run the tests and check they pass**

Same command. Expected: they pass. Then run `./gradlew :phone-reconstruction:installDebug`.

- [ ] **Step 5: Manual check on the Pixel 8a**

Open the app. Expected: the empty grid, the empty-state text, the `input_waiting` banner, and Start disabled.

On the Mac, run `tools/replay/.venv/bin/python tools/replay/replay.py recordings/fr3_office_640.stream`. Expected:
- the banner switches to `input_connected`;
- the inset shows the office video;
- Start becomes enabled.

Press Start. Expected:
- the chip reads "Capturing 0:01" and counts up;
- a blue path and a frustum follow the camera;
- dragging rotates the view and pinching zooms;
- a double tap re-frames;
- tapping the inset swaps the views.

Pause. Expected: an amber "Paused" chip, with the view and the inset dimmed and frozen.

Resume, then Stop. Expected: "Done · m:ss", Send to glasses greyed out, and New capture available. New capture returns to Ready.

Press Home during a capture, then come back. Expected: it shows Paused.

- [ ] **Step 6: Checkpoint**

---

## Phase C: First model

### Task 10: C++ fusion core with Mac tests

**Files:**
- Create in `phone-reconstruction/src/main/cpp/`: `CMakeLists.txt`, `recon/types.h`, `recon/depth_filter.h`, `recon/depth_filter.cpp`, `recon/tsdf_volume.h`, `recon/tsdf_volume.cpp`
- Test: `phone-reconstruction/src/main/cpp/tests/synthetic.h`, `tests/depth_filter_test.cpp`, `tests/tsdf_volume_test.cpp`

**Interfaces:**
- Produces (namespace `recon`, C++17):
  ```cpp
  struct Intrinsics { float fx, fy, cx, cy; int width, height; };
  struct Pose { float r[9]; float t[3]; };             // camera-to-world, row-major R
  struct DepthFilterParams { float min_depth = 0.3f; float max_depth = 8.0f; int edge_radius = 2; float edge_relative_jump = 0.08f; };
  void filter_depth(float* depth, int width, int height, const DepthFilterParams& p);   // invalid → 0
  struct FusionParams { float voxel_size = 0.02f; float min_depth = 0.3f; float max_depth = 8.0f; float truncation_voxels = 4.0f;
                        float max_weight = 100.0f; float min_extract_weight = 0.5f; size_t memory_budget_bytes = size_t(1) << 30; int threads = 4; };
  struct IntegrateResult { int blocks_updated; int blocks_allocated; bool budget_reached; };
  struct BlockPoints { int64_t key; std::vector<float> xyz; std::vector<float> normals; std::vector<uint8_t> rgb; };
  class TsdfVolume {
   public:
    explicit TsdfVolume(const FusionParams& p);
    IntegrateResult integrate(const float* depth, const uint8_t* rgb, const Intrinsics& k, const Pose& camera_to_world);
    std::vector<int64_t> take_changed_blocks();
    BlockPoints extract_block(int64_t key) const;
    void extract_all(std::vector<BlockPoints>& out) const;
    size_t block_count() const; size_t memory_bytes() const; bool budget_reached() const; void clear();
    static int64_t pack_key(int x, int y, int z);         // 21 bits per axis, signed
    static void unpack_key(int64_t key, int& x, int& y, int& z);
  };
  ```

**Algorithms** (these decide behaviour the signatures don't)
- **Filter:**
  - Zero any pixel that is non-finite, ≤ 0, or outside [min, max].
  - Then zero any pixel where (max − min) of the valid depths in its (2r+1)² window exceeds `edge_relative_jump` × its own depth.
  - Decide on a copy, so the order of zeroing doesn't matter.
- **Storage:**
  - Blocks are 8³ voxels in `std::unordered_map<int64_t, std::unique_ptr<Block>>`.
  - A voxel is `{float tsdf; float weight; uint8_t r, g, b; }`.
  - Truncation `trunc = truncation_voxels × voxel_size`.
- **Integrating, allocation pass:**
  - For each pixel with depth d > 0, back-project to world point p.
  - Collect block keys along p ± trunc on the ray, stepping by 4 voxels.
  - Allocate missing blocks, but stop allocating once `memory_bytes()` would exceed the budget. Then set `budget_reached` and keep updating the blocks that already exist.
- **Integrating, update pass:**
  - Split the frame's block set across `threads` `std::thread`s.
  - For each voxel centre: x_c = Rᵀ(x_w − t). Skip it if z ≤ 0.
  - Project to the nearest pixel. Skip it if that is outside the image or its depth d is 0.
  - sdf = d − z. Skip it if sdf < −trunc.
  - tsdf_obs = min(1, sdf / trunc); w = min(1, 1 / z²).
  - Update the weighted running averages of tsdf and colour, then weight = min(weight + w, max_weight).
- **Changed blocks:** the blocks updated this frame, plus their existing −x, −y and −z neighbours.
- **Extraction:**
  - For each voxel with weight ≥ `min_extract_weight`, check its +x, +y and +z neighbours. The neighbour may be in the next block.
  - Where the neighbour also has enough weight and the tsdf changes sign, emit one point at the linearly interpolated zero crossing.
  - Its colour is interpolated the same way.
  - Its normal is the normalised central-difference tsdf gradient.

- [ ] **Step 1: Write `CMakeLists.txt`**

- `cmake_minimum_required(VERSION 3.22)`.
- A static library `recon_core` built from `recon/*.cpp`.
- With `option(RECON_BUILD_TESTS OFF)` turned on: GoogleTest through `FetchContent` (URL `https://github.com/google/googletest/archive/refs/tags/v1.18.0.tar.gz`), plus a `recon_tests` executable registered with `gtest_discover_tests`.
- The JNI library is added in Task 11, but only `if(ANDROID)`.

- [ ] **Step 2: Write the failing tests**

`synthetic.h` provides two renderers:
- `std::vector<float> render_plane(const Intrinsics&, const Pose&, Vec n, float d)`, which ray-casts the plane n·x = d;
- `render_box(...)`, which renders the inner faces of an axis-aligned box.

`depth_filter_test.cpp`:
- `DepthFilter.KeepsFlatPlane`: a 64×48 image at 2.0 m keeps every pixel.
- `DepthFilter.RemovesPixelsNearStepEdge`: left half 2 m, right half 4 m. Columns within 2 of the step are zeroed; the others are kept.
- `DepthFilter.RejectsOutOfRangeAndNonFinite`: NaN, +inf, −1, 0.1 and 9.0 with max 8 all become 0.

`tsdf_volume_test.cpp` (K = {50, 50, 32, 24, 64, 48}; default `FusionParams` unless stated; each observation at 2 m adds weight 0.25):
- `PlaneIsReconstructedWithinHalfVoxel`: plane z = 2, identity pose, integrated 3 times (weight 0.75 ≥ 0.5). More than 0 points, every |z − 2| < 0.01, and normals within 10° of (0, 0, −1).
- `TwoViewsOfBoxAgree`: `min_extract_weight = 0.1f`; two poses 0.3 m apart, each integrated once; every point is within one voxel of a box face.
- `ColoursAreAveraged`: `min_extract_weight = 0.1f`; red, then blue at equal depth, gives a colour within 2 of (128, 0, 128).
- `ChangedBlocksIncludeNegativeNeighbours`.
- `StopsAllocatingAtBudget`: a budget of exactly 10 blocks gives `block_count() <= 10` and `budget_reached()`.
- `PackKeyRoundTripsNegativeCoordinates`: −1,048,576, −1, 0 and 1,048,575.
- `IgnoresInvalidDepth`: an all-zero depth allocates no blocks.

- [ ] **Step 3: Build and check the tests fail**

Run: `cmake -S phone-reconstruction/src/main/cpp -B build/host-cpp -DRECON_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release && cmake --build build/host-cpp -j`
Expected: the build fails because the symbols are undefined.

- [ ] **Step 4: Implement `depth_filter.cpp` and `tsdf_volume.cpp`**

- [ ] **Step 5: Run the tests and check they pass**

Run: `cmake --build build/host-cpp -j && ctest --test-dir build/host-cpp --output-on-failure`
Expected: 10 tests pass.

- [ ] **Step 6: Checkpoint**

---

### Task 11: JNI bridge and native build in Gradle

**Files:**
- Create: `phone-reconstruction/src/main/cpp/jni_bridge.cpp`, `phone-reconstruction/src/main/java/com/example/reconstruction/fusion/NativeFusion.kt`
- Modify: `phone-reconstruction/src/main/cpp/CMakeLists.txt`, `phone-reconstruction/build.gradle.kts`
- Test: `phone-reconstruction/src/androidTest/java/com/example/reconstruction/fusion/NativeFusionTest.kt`

**Interfaces:**
- Consumes: Task 10 `recon::*`; Task 3 `ModelIntrinsics`; Task 7 `Pose`.
- Produces:
  ```kotlin
  data class FusionSettings(val voxelSize: Float, val minDepth: Float, val maxDepth: Float, val memoryBudgetBytes: Long)
  class IntegrateOutcome(val blocksUpdated: Int, val budgetReached: Boolean)
  class BlockPoints(val key: Long, val positions: FloatArray, val normals: FloatArray, val colors: ByteArray)
  interface Fusion : java.io.Closeable {
      fun filterDepth(depth: FloatArray, width: Int, height: Int)
      fun integrate(depth: FloatArray, rgb: ByteArray, k: ModelIntrinsics, cameraToWorld: Pose): IntegrateOutcome
      fun takeChangedBlocks(): LongArray
      fun extractBlock(key: Long): BlockPoints
      fun extractAll(): List<BlockPoints>
      val blockCount: Int
      fun clear()
  }
  class NativeFusion(settings: FusionSettings) : Fusion   // System.loadLibrary("recon"); calls after close() throw IllegalStateException
  ```

**Native side**
- `CMakeLists.txt` adds `if(ANDROID) add_library(recon SHARED jni_bridge.cpp) target_link_libraries(recon recon_core log)`.
- `filterDepth` uses `DepthFilterParams` with min and max from the settings.
- Use `GetPrimitiveArrayCritical` for the depth and RGB arrays.

**Gradle:** `ndkVersion = "30.0.16248370"` and `externalNativeBuild { cmake { path = file("src/main/cpp/CMakeLists.txt"); version = "4.1.2" } }`.

- [ ] **Step 1: Write the failing instrumented tests**

- `integratesSyntheticPlane`: a 448×448 depth at 2.0 m with K = {400, 400, 223.5, 223.5}, grey RGB and an identity pose, integrated 3 times so the weight passes the 0.5 extraction threshold. `takeChangedBlocks()` is not empty, and every extracted z is within 0.01 of 2.0.
- `useAfterCloseThrows`.

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:connectedDebugAndroidTest -Pandroid.testInstrumentationRunnerArguments.class=com.example.reconstruction.fusion.NativeFusionTest`
Expected: compile errors.

- [ ] **Step 3: Implement `jni_bridge.cpp` and `NativeFusion`, and add the CMake and Gradle wiring**

- [ ] **Step 4: Run the tests and check they pass**

Same command. Expected: they pass.

- [ ] **Step 5: Checkpoint**

`./gradlew :phone-reconstruction:assembleDebug` succeeds, and the host C++ tests still pass.

---

### Task 12: Depth estimator and processor choice

**Files:**
- Create in `phone-reconstruction/src/main/java/com/example/reconstruction/depth/`: `DepthEstimator.kt`, `ProcessorPolicy.kt`, `ProcessorChoiceStore.kt`
- Modify: `res/values/strings.xml`
- Test: `src/test/.../depth/ProcessorPolicyTest.kt`, `src/androidTest/.../depth/DepthEstimatorTest.kt`

**Interfaces:**
- Consumes: the LiteRT signatures recorded by Task 4; Task 8 `Processor` and `KeyValueStore`; Task 3 `DepthPreprocessor`; the `depth-check.png` asset.
- Produces:
  ```kotlin
  interface DepthModel : java.io.Closeable { val processor: Processor; fun estimate(chw: FloatArray): FloatArray }   // canonical depth, 448*448
  class DepthModelUnavailable(val processor: Processor, cause: Throwable) : Exception(cause)
  class DepthEstimator private constructor(...) : DepthModel {
      companion object { fun open(context: Context, requested: Processor, store: ProcessorChoiceStore): DepthEstimator }
  }
  data class ProcessorTrial(val processor: Processor, val available: Boolean, val matchesCpu: Boolean, val inferenceMs: Double)
  object ProcessorPolicy {
      val AUTOMATIC_ORDER: List<Processor>    // [ACCELERATOR, GPU, CPU]
      fun matches(candidate: FloatArray, reference: FloatArray): Boolean   // median |c - r| / r < 0.02 over finite r > 0
      fun choose(trials: List<ProcessorTrial>): Processor                  // fastest available+matching; CPU if none
  }
  class ProcessorChoiceStore(store: KeyValueStore) { fun load(modelSha: String, versionCode: Int): Processor?; fun save(modelSha: String, versionCode: Int, p: Processor) }
  ```

**Mapping to LiteRT:** GPU → `Accelerator.GPU`, ACCELERATOR → `Accelerator.NPU`, CPU → `Accelerator.CPU`. If Task 4 recorded NPU as unusable, ACCELERATOR always counts as unavailable.

**Automatic**
- With a cached choice for this model SHA and app version, use it.
- Otherwise run the check image on CPU (the reference), then on each processor in `AUTOMATIC_ORDER`. `choose()` picks one, which is saved.
- If the chosen processor fails later at `open`, fall back to the next one in the order and log `Log.w("DepthEstimator", "Falling back from X to Y")`.

**An explicit choice** that fails throws `DepthModelUnavailable`.

**String:** `depth_unavailable` "The depth model can't run on %1$s. Choose Automatic in Settings."

- [ ] **Step 1: Write the failing JVM tests**

`ProcessorPolicyTest`:
- `choosesFastestMatching`
- `ignoresUnavailable`
- `ignoresNonMatching`
- `fallsBackToCpu`
- `matchesWithinTwoPercent`: 1% is true; 5% is false.
- `matchesIgnoresNonFiniteReference`

- [ ] **Step 2: Run the JVM tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest --tests 'com.example.reconstruction.depth.*'`. Expected: compile errors.

- [ ] **Step 3: Implement `ProcessorPolicy` and `ProcessorChoiceStore`, then run the JVM tests and check they pass**

Same command. Expected: they pass.

- [ ] **Step 4: Write the instrumented test**

`DepthEstimatorTest`:
- `automaticPicksRealProcessor`: `processor != AUTOMATIC`.
- `estimateOnCheckImageIsPlausible`: the median of `toMetric(estimate(...))` is in [0.5, 10.0].
- `explicitCpuWorks`.

- [ ] **Step 5: Implement `DepthEstimator`, then run the instrumented test on the phone and check it passes**

Run: `./gradlew :phone-reconstruction:connectedDebugAndroidTest -Pandroid.testInstrumentationRunnerArguments.class=com.example.reconstruction.depth.DepthEstimatorTest`
Expected: 3 tests pass.

- [ ] **Step 6: Checkpoint**

---

### Task 13: Keyframes, pipeline and the growing cloud (milestone: first model)

**Files:**
- Create in `phone-reconstruction/src/main/java/com/example/reconstruction/pipeline/`: `KeyframeSelector.kt`, `Sharpness.kt`, `ReconstructionPipeline.kt`, `PointCloudModel.kt`
- Modify: `capture/CaptureCoordinator.kt`, `MainActivity.kt`
- Test: `src/test/.../pipeline/KeyframeSelectorTest.kt`, `SharpnessTest.kt`, `ReconstructionPipelineTest.kt`, `PointCloudModelTest.kt`

**Interfaces:**
- Consumes: `DepthModel` (12), `Fusion`/`BlockPoints` (11), `DepthPreprocessor` (3), `Pose`/`PoseLookup` (7), `SessionController`/`TrackingMonitor`/`ReconSettings` (8), `PointSnapshot` (9), and `DEFAULT_FRAMING` from the spike notes.
- Produces:
  ```kotlin
  class KeyframeSelector(val minTranslationM: Double = 0.10, val minRotationDeg: Double = 8.0,
                         val blurRatio: Double = 0.6, val sharpnessWindow: Int = 30) {
      fun consider(pose: Pose, sharpness: Double): Boolean   // updates sharpness history
      fun accepted(pose: Pose); fun reset()
  }
  object Sharpness { fun of(y: ByteArray, width: Int, height: Int): Double }   // variance of the 4-neighbour Laplacian on every 2nd pixel
  class Keyframe(val frame: I420Frame, val timestampUs: Long, val pose: Pose)
  data class StageTimings(val depthMs: Long, val alignMs: Long, val fuseMs: Long, val extractMs: Long)
  class FusedKeyframe(val keyframe: Keyframe, val changedBlocks: List<BlockPoints>, val scaleApplied: Double,
                      val perKeyframeScale: Double?, val timings: StageTimings)
  interface PipelineListener { fun onKeyframeFused(r: FusedKeyframe); fun onBudgetReached(); fun onError(e: Throwable) }
  interface DepthStage { fun beforeFusion(keyframe: Keyframe, input: DepthInput, metricDepth: FloatArray): Pair<Double, Double?> }   // returns (applied scale, per-keyframe scale); Task 14 supplies the aligner
  class ReconstructionPipeline(depth: DepthModel, fusion: Fusion, intrinsics: StreamMessage.CameraIntrinsics, framing: Framing,
                               queueAll: Boolean, listener: PipelineListener, alignment: DepthStage? = null) : java.io.Closeable {
      fun submit(k: Keyframe): Boolean   // latest wins (replaces a waiting keyframe) unless queueAll (FIFO)
      fun drain()                        // blocks until idle and empty
      fun finishCurrent()                // drops any waiting keyframes, then blocks until the one in progress is done
      val fusedCount: Int; val skippedCount: Int
      var onAccepted: ((Keyframe) -> Unit)?   // called when the worker starts a keyframe (selector.accepted)
  }
  class PointCloudModel { fun apply(blocks: List<BlockPoints>); fun snapshot(): PointSnapshot; val pointCount: Int; fun allBlocks(): Collection<BlockPoints>; fun clear() }
  // CaptureCoordinator gains these constructor parameters (the Task 9 ones are kept):
  //   depthModel: () -> DepthModel?, settings: () -> ReconSettings, autostart: Boolean,
  //   fusionFactory: (FusionSettings) -> Fusion = ::NativeFusion,
  //   alignmentFactory: () -> DepthStage? = { null }   // Task 14 supplies the aligner
  // and these members: val pointCloud: PointCloudModel; val pipeline: ReconstructionPipeline?
  ```

**Keyframe selection:** a frame is a candidate when
- there is no accepted keyframe yet, or it has moved ≥ 0.10 m or turned ≥ 8° from the last *accepted* keyframe, **and**
- fewer than 5 sharpness samples exist, or its sharpness ≥ 0.6 × the median of the last 30.

**Worker order for one keyframe**
1. `DepthPreprocessor.prepare(frame, intrinsics, framing)`
2. `depth.estimate`
3. `toMetric`
4. `alignment?.beforeFusion` (default scale 1.0), then multiply the depth by the applied scale
5. `maskOutsideValid`
6. `fusion.filterDepth`
7. `fusion.integrate(depth, input.rgb, input.intrinsics, pose)`
8. `takeChangedBlocks` and `extractBlock` for each block
9. `listener.onKeyframeFused`

A thrown exception goes to `onError`, and the worker carries on with the next keyframe. `budgetReached` → `onBudgetReached()` (once).

**Coordinator wiring**
- **At Start:** create `NativeFusion` from the current `ReconSettings`, using `MIN_DEPTH_M` and `MEMORY_BUDGET_BYTES`, and a `ReconstructionPipeline` with `queueAll = autostart`.
- **On each decoded frame while `processingFrames`:**
  - look up the pose and feed the result into `TrackingMonitor`, which drives `controller.trackingChanged`;
  - on `Found`, compute sharpness, then `consider`, then `submit` a copy of the frame;
  - call `firstPosedFrame()` on the first `Found` frame.
- **On `onKeyframeFused`:** `PointCloudModel.apply`, then a new `SceneSnapshot` and the stats line.
- **On stop:** with `autostart`, `drain()`; otherwise `finishCurrent()`.
- **`onBudgetReached`:** `controller.modelFull()`. The stats line shows `model_full` "Model is full. Stop to save it."
- **The depth model** opens once, at activity start, on a background thread. `DepthModelUnavailable` → `depth_unavailable` in the banner, and Start stays disabled.

- [ ] **Step 1: Write the failing JVM tests**

`KeyframeSelectorTest`:
- `firstFrameAccepted`
- `smallMotionRejected` (5 cm, 3°)
- `translationTriggers` (0.11 m)
- `rotationTriggers` (9°)
- `blurryFrameRejected`: after 10 frames at sharpness 100, a frame at 30 is rejected.
- `motionMeasuredFromAcceptedNotCandidate`

`SharpnessTest`:
- `flatImageIsZero`
- `checkerboardIsHigherThanBlurredCheckerboard`

`PointCloudModelTest`:
- `applyReplacesBlock`
- `emptyBlockRemovesKey`
- `snapshotCountMatches`

`ReconstructionPipelineTest`, with a fake `DepthModel` that returns constant 2.0 and can be blocked by a latch, and a fake `Fusion` that records calls:
- `latestWinsWhileBusy`: submitting 3 while blocked processes the 1st and 3rd; `skippedCount == 1`.
- `queueAllProcessesEveryKeyframeInOrder`
- `drainWaitsForIdle`
- `depthErrorReportedAndWorkerContinues`
- `budgetReachedReportedOnce`
- `finishCurrentDropsWaiting`: one keyframe in progress (blocked) and one waiting. `finishCurrent()` returns after the first completes, and the second is never processed.
- `metricDepthUsesModelFocal`: at the centre pixel, the depth passed to `integrate` equals 2.0 × fx' × 616/448 / 1000 (amended by the spike).

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest`. Expected: compile errors.

- [ ] **Step 3: Implement the four classes and the coordinator and activity wiring**

- [ ] **Step 4: Run the tests and check they pass**

Same command. Expected: they pass. Then run `./gradlew :phone-reconstruction:installDebug`.

- [ ] **Step 5: Manual milestone check on the Pixel 8a**

Replay `fr3_office_640.stream` and press Start. Expected:
- within a few seconds, a coloured point cloud of the desk area appears and grows as the camera moves;
- the stats line counts keyframes and points;
- the UI stays smooth.

Stop. Expected: the whole model stays on screen.

Record in the spike notes:
- the mean `StageTimings` for each stage (from logcat, tag `Pipeline`);
- the number of fused and skipped keyframes over the whole sequence.

- [ ] **Step 6: Checkpoint**

---

## Phase D: Quality

### Task 14: Scale alignment and undistortion

**Files:**
- Create in `phone-reconstruction/src/main/java/com/example/reconstruction/align/`: `FeatureMatcher.kt`, `Triangulator.kt`, `ScaleEstimator.kt`, `ScaleAligner.kt`, `Undistorter.kt`
- Modify: `capture/CaptureCoordinator.kt` (pass the aligner; the `align_scale` extra), `MainActivity.kt` (`OpenCVLoader.initLocal()` in `onCreate`; read the extra)
- Test: `src/test/.../align/TriangulatorTest.kt`, `ScaleEstimatorTest.kt`, `ScaleAlignerTest.kt`; `src/androidTest/.../align/OrbFeatureMatcherTest.kt`, `UndistorterTest.kt`

**Interfaces:**
- Consumes: Task 13 `DepthStage`, `Keyframe`; Task 3 `DepthInput`/`ModelFraming`; Task 7 `Pose`.
- Produces:
  ```kotlin
  class GrayImage(val data: ByteArray, val width: Int, val height: Int)
  class Match(val uA: Float, val vA: Float, val uB: Float, val vB: Float)
  interface FeatureMatching { fun match(a: GrayImage, b: GrayImage): List<Match> }
  class OrbFeatureMatcher(val maxFeatures: Int = 1500, val ratio: Float = 0.8f) : FeatureMatching   // ORB + BFMatcher(NORM_HAMMING) knn k=2 + ratio test
  class Triangulated(val pointWorld: Vec3, val depthInB: Double)
  object Triangulator {
      fun triangulate(m: Match, poseA: Pose, poseB: Pose, k: StreamMessage.CameraIntrinsics,
                      minParallaxDeg: Double = 2.0, maxReprojPx: Double = 2.0): Triangulated?   // midpoint of closest approach; null if rejected
  }
  class ScaleEstimator(val minPoints: Int = 30, val window: Int = 10, val minScale: Double = 0.5, val maxScale: Double = 2.0) {
      fun keyframeScale(ratios: DoubleArray): Double?   // median of finite ratios if ≥ minPoints and within [minScale, maxScale]
      fun accept(scale: Double?): Double                 // records non-null; returns median of last `window`, or 1.0 if none
      fun reset()
  }
  class ScaleAligner(matcher: FeatureMatching, intrinsics: StreamMessage.CameraIntrinsics,
                     estimator: ScaleEstimator = ScaleEstimator(), history: Int = 8) : DepthStage { fun reset() }
  class Undistorter(intrinsics: StreamMessage.CameraIntrinsics) { val active: Boolean; fun apply(frame: I420Frame): I420Frame }   // OpenCV remap; Y at full, U/V at half intrinsics
  ```

**How `ScaleAligner.beforeFusion` works**
1. Choose the partner keyframe. It is the most recent earlier keyframe in history that meets both conditions:
   - baseline ≥ 0.08 × the median valid metric depth;
   - rotation difference ≤ 30°.
2. With no partner, return `(estimator.accept(null), null)`.
3. Match the partner (A) against the current keyframe (B), using the Y planes.
4. Triangulate each match.
5. For each point, ratio = `depthInB` / `metricDepth` at `(round(framing.modelX(uB)), round(framing.modelY(vB)))`. Skip it if the depth is ≤ 0 or the pixel is outside the valid rect.
6. Compute `keyframeScale` and `accept`.
7. Add B to the history.

**Undistortion:** when `intrinsics.distortion != null`, the coordinator undistorts each keyframe before submitting it. Everything after that treats the intrinsics as pinhole.

**`align_scale` launch extra:** default true. When false, no `DepthStage` is used and the scale is 1.0.

- [ ] **Step 1: Write the failing JVM tests**

`TriangulatorTest`, with K = TUM fr3, A at the origin and B at x = 0.2 m (both identity rotation), and point (0.3, −0.1, 2.0):
- `recoversExactPoint`: the match is from projecting the point. The result is within 1e-6, and `depthInB` = 2.0.
- `rejectsLowParallax`: a point 50 m away gives null.
- `rejectsInconsistentMatch`: uB shifted 10 px gives null.
- `rejectsPointBehindCamera`

`ScaleEstimatorTest`:
- `medianOfRatios`: 40 ratios of 1.25 give 1.25.
- `tooFewPointsIsNull` (29)
- `outlierScaleIsNull` (3.0)
- `ignoresNonFiniteRatios`: 40 of 1.2 plus NaN and infinity give 1.2.
- `appliedIsRunningMedian`
- `noHistoryAppliesOne`

`ScaleAlignerTest`, with a fake matcher that returns exact projections of 200 synthetic points and a depth map that predicts 0.8× the true depth:
- `convergesToTrueScale`: after 4 keyframes moving 0.25 m each, the applied scale is within 0.01 of 1.25.
- `pureRotationKeepsPreviousScale`: zero baseline gives a null per-keyframe scale and leaves the applied scale unchanged.
- `noMatchesKeepsPreviousScale`
- `outOfValidRectPixelsIgnored`

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest --tests 'com.example.reconstruction.align.*'`. Expected: compile errors.

- [ ] **Step 3: Implement `Triangulator`, `ScaleEstimator` and `ScaleAligner`**

- [ ] **Step 4: Run the JVM tests and check they pass**

Same command. Expected: they pass.

- [ ] **Step 5: Write the instrumented tests**

- `OrbFeatureMatcherTest.matchesShiftedTexture`: a 640×480 random-blob texture and a copy shifted by (12, 7) px give at least 100 matches, and at least 90% of them are within 1 px of (12, 7).
- `UndistorterTest.straightensDistortedLine`: draw a line distorted with k1 = −0.2 through a pinhole-to-distorted forward map. After `apply`, the line's points fit a straight line with a residual under 1 px. Also `inactiveWithoutDistortion` returns the same frame.

- [ ] **Step 6: Run the instrumented tests and check they fail**

Run: `./gradlew :phone-reconstruction:connectedDebugAndroidTest -Pandroid.testInstrumentationRunnerArguments.package=com.example.reconstruction.align`
Expected: compile errors.

- [ ] **Step 7: Implement `OrbFeatureMatcher` and `Undistorter`**

- [ ] **Step 8: Run the instrumented tests on the phone and check they pass**

Same command. Expected: they pass.

- [ ] **Step 9: Wire it into the coordinator through `alignmentFactory`, then do a manual check**

Replay with alignment on. Expected: logcat (tag `ScaleAligner`) shows per-keyframe scales mostly within [0.8, 1.25], and the applied scale settles within the first 10 keyframes.

- [ ] **Step 10: Checkpoint**

---

### Task 15: Saving models

**Files:**
- Create in `phone-reconstruction/src/main/java/com/example/reconstruction/export/`: `PlyWriter.kt`, `SessionRecord.kt`, `ModelFiles.kt`, `ModelSaver.kt`, `DepthDumper.kt`
- Modify: `pipeline/ReconstructionPipeline.kt` (add `depthTap`), `capture/CaptureCoordinator.kt` (record keyframes, scales, timings and skipped count; save on Done), `MainActivity.kt` (the Done line, Save and Retry, the `save_depth` extra), `res/values/strings.xml`
- Test: `src/test/.../export/PlyWriterTest.kt`, `SessionRecordTest.kt`, `ModelFilesTest.kt`, `ModelSaverTest.kt`

**Interfaces:**
- Consumes: `BlockPoints` (11), `FusedKeyframe` (13), `ReconSettings` (8), `ModelFraming`/`ModelIntrinsics` (3).
- Produces:
  ```kotlin
  object PlyWriter { fun write(out: java.io.OutputStream, blocks: Collection<BlockPoints>): Int }
  data class KeyframeRecord(val timestampUs: Long, val position: Vec3, val rotation: Quat, val scaleApplied: Double,
                            val perKeyframeScale: Double?, val timings: StageTimings)
  data class SessionRecord(val appVersion: String, val source: String, val startedAt: String /* ISO-8601 local */, val durationS: Double,
                           val settings: ReconSettings, val processor: Processor, val framing: Framing,
                           val intrinsics: StreamMessage.CameraIntrinsics, val imageWidth: Int, val imageHeight: Int,
                           val worldUp: Vec3, val keyframes: List<KeyframeRecord>, val skippedCandidates: Int, val points: Int) {
      fun toJson(): String
  }
  object ModelFiles { fun baseName(startedAt: java.time.LocalDateTime, existing: Set<String>): String }   // "room-2026-10-23-1432", then "-2", "-3"…
  sealed interface SaveResult { data class Saved(val fileName: String) : SaveResult; data class Failed(val message: String) : SaveResult }
  class ModelSaver(dir: java.io.File, open: (java.io.File) -> java.io.OutputStream = { java.io.FileOutputStream(it) }) {
      fun save(baseName: String, blocks: Collection<BlockPoints>, record: SessionRecord): SaveResult
  }
  class DepthDumper(dir: java.io.File, baseName: String) {
      fun dump(timestampUs: Long, depth: FloatArray, framing: ModelFraming, k: ModelIntrinsics, scaleApplied: Double); fun finish()
  }
  // Added to ReconstructionPipeline (Task 13). Called on the worker after alignment decides the scale, before the
  // depth is multiplied by it; metricDepth is the unscaled metric depth.
  var depthTap: ((keyframe: Keyframe, input: DepthInput, metricDepth: FloatArray, scaleApplied: Double) -> Unit)?
  ```

**PLY header (exact)**, followed by 27 little-endian bytes per vertex:
```
ply
format binary_little_endian 1.0
comment InmoGlassStreamer room model (metres, world frame of the input poses)
element vertex N
property float x
property float y
property float z
property float nx
property float ny
property float nz
property uchar red
property uchar green
property uchar blue
end_header
```

**JSON keys:** `app_version`, `source`, `started_at`, `duration_s`, `settings` {`room_size`, `voxel_size_m`, `max_depth_m`, `processor_requested`}, `processor`, `framing`, `intrinsics` {`width`, `height`, `fx`, `fy`, `cx`, `cy`, `distortion`}, `world_up`, `keyframes` [{`t_us`, `position`, `quaternion_wxyz`, `scale_applied`, `per_keyframe_scale`, `timings_ms` {`depth`, `align`, `fuse`, `extract`}}], `skipped_candidates`, `points`.

**`DepthDumper`**
- Writes `<base>-depth/<t_us>.f32`: 448×448 float32 little-endian, metric depth **before** the alignment scale.
- `finish()` writes `<base>-depth/frames.json`, a list of {`t_us`, `scale_applied`, `framing` {`scale`, `tx`, `ty`, `valid`: [l, t, r, b]}, `fx`, `fy`, `cx`, `cy`}.
- It is active only with `--ez save_depth true`.

**Done flow**
- On stop, after the pipeline is drained or idle, `extractAll()` runs on a background thread.
- If `saveEachModel` is on, save. Done shows "Saving…" (`saving`), then `saved_as` "Saved on the phone as %1$s", or `save_failed` "Couldn't save the model: %1$s" with **Retry**.
- If it is off, Done shows a **Save** button.
- The model stays in memory until New capture.

- [ ] **Step 1: Write the failing tests**

`PlyWriterTest`:
- `headerIsExact`
- `vertexCountMatches`
- `firstVertexDecodesLittleEndian`: a block with one point (1.5, −2, 3), normal (0, 0, −1) and colour (10, 20, 30) decodes back exactly.

`SessionRecordTest`:
- `jsonHasAllKeys`
- `nullPerKeyframeScaleIsJsonNull`
- `distortionNullIsJsonNull`

`ModelFilesTest`:
- `namesFromStartTime`: 2026-10-23 14:32 gives "room-2026-10-23-1432".
- `collisionAddsSuffix`: "-2", then "-3".

`ModelSaverTest`:
- `writesPlyAndJson`
- `failingStreamReturnsFailedWithMessage`: an `open` that throws `IOException("No space left on device")` gives `Failed("No space left on device")`.

Add to `ReconstructionPipelineTest`:
- `depthTapSeesUnscaledDepth`: with a fake `DepthStage` that returns scale 2.0, the tap receives the unscaled metric depth and `scaleApplied == 2.0`, while `integrate` receives the depth × 2.

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest --tests 'com.example.reconstruction.export.*' --tests 'com.example.reconstruction.pipeline.ReconstructionPipelineTest'`. Expected: compile errors.

- [ ] **Step 3: Implement the export classes, then the coordinator and activity wiring**

- [ ] **Step 4: Run the tests and check they pass**

Same command. Expected: they pass.

- [ ] **Step 5: Manual check**

Replay, Start, then Stop. Expected: "Saved on the phone as room-….ply".

Run: `adb pull /sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/models/ recordings/models/`. Expected: the PLY and JSON pulled, and the PLY opens in MeshLab or CloudCompare showing the office.

- [ ] **Step 6: Checkpoint**

---

### Task 16: Evaluation tools, comparison runs and the baseline report

**Files:**
- Create: `tools/replay/drift.py`, `tools/replay/metrics.py`, `tools/replay/evaluate.py`, `docs/superpowers/notes/2026-10-23-reconstruction-results.md`
- Modify: `tools/replay/convert_tum.py` (drift and dropout options), `tools/replay/README.md` (the evaluation section)
- Test: `tools/replay/tests/test_drift.py`, `tests/test_metrics.py`

**Interfaces:**
- Consumes: `tum.load_sequence`, `streamwire.CameraPose`, and the Task 15 file formats.
- Produces:
  ```python
  # drift.py
  def apply_drift(poses: list[CameraPose], up: np.ndarray, drift_percent: float, yaw_deg_per_m: float, seed: int) -> list[CameraPose]
  def apply_dropouts(poses: list[CameraPose], every_s: float, length_s: float) -> list[CameraPose]
  # metrics.py
  def load_ply(path: Path) -> tuple[np.ndarray, np.ndarray]                           # xyz (N,3) float64, rgb (N,3) uint8
  def reference_cloud(seq: TumSequence, every_n: int = 10, voxel: float = 0.01, max_depth: float = 4.0) -> np.ndarray
  def accuracy_completeness(ours: np.ndarray, ref: np.ndarray, threshold: float = 0.05, crop_margin: float = 0.10) -> dict   # median_m, p90_m, completeness
  def depth_errors(pred: np.ndarray, gt: np.ndarray) -> dict                          # abs_rel, delta1, n (gt in [0.3, 4.0] and pred > 0)
  ```

**Drift model** (fixed)
- s(t) is the path length travelled up to pose t.
- R_yaw(t) is a rotation of s(t) × `yaw_deg_per_m` about `up`.
- u is a unit vector drawn once from `np.random.default_rng(seed)`.
- position' = p0 + R_yaw(t)(p − p0) + s(t) × (`drift_percent` / 100) × u; rotation' = R_yaw(t) · q.

**Dropouts:** set tracking to 0 for poses in [k × every + every / 2, + length), for k = 0, 1, ….

**New `convert_tum.py` options:** `--drift-percent 0 --yaw-drift-deg-per-m 0 --dropout-every-s 0 --dropout-length-s 0 --seed 7`. The values are written into the sidecar's `drift` field.

**Reference cloud**
- Take every 10th Kinect depth image (PNG / 5000, kept within 0.3–4.0 m).
- Back-project it with FR3 intrinsics, using the GT pose interpolated at the depth timestamp, discarding depth frames more than 20 ms from a GT pose.
- Downsample to 1 cm voxels (`np.unique` on `floor(p / voxel)`).

**Accuracy:** computed over our points inside the reference's bounding box expanded by `crop_margin`, using a scipy `cKDTree`.

**`evaluate.py` command line:** `evaluate.py --tum <dir> --model <room.ply> --stream-json <x.stream.json> [--sidecar <room.json>] [--depth-dir <room-depth>]`.
- It prints a table and writes `<room>.eval.json`.
- **Depth errors:**
  - Map each `t_us` back to the dataset's time with `t0` from the stream JSON, then find the nearest depth image within 20 ms.
  - Sample predictions at Kinect pixels through the framing in `frames.json`.
  - Report "raw" (as dumped) and "aligned" (× `scale_applied`).

- [ ] **Step 1: Write the failing tests**

`test_drift.py`:
- `test_zero_options_identity`
- `test_end_error_matches_percent`: a 10 m straight path at 1% gives an end error of 0.10 m ± 0.001.
- `test_yaw_rotates_about_up`
- `test_dropout_windows`

`test_metrics.py`:
- `test_identical_clouds`: median 0, completeness 1.0.
- `test_shift_3cm`: median 0.03 ± 0.002, completeness 1.0.
- `test_half_missing`: completeness 0.5 ± 0.02.
- `test_points_outside_reference_box_ignored`
- `test_depth_errors_ten_percent`: abs_rel 0.1, delta1 1.0.
- `test_reference_cloud_backprojects`: a 4×3 synthetic depth PNG at 2.0 m (value 10000) and an identity GT pose put the centre pixel at (≈0, ≈0, 2.0).

- [ ] **Step 2: Run the tests and check they fail**

Run: `tools/replay/.venv/bin/pytest tools/replay/tests -q`. Expected: the new tests fail.

- [ ] **Step 3: Implement the modules, then run the tests and check they pass**

Same command.

- [ ] **Step 4: Make the comparison recordings**

```bash
P=tools/replay/.venv/bin/python; T=$TUM_DIR/rgbd_dataset_freiburg3_long_office_household
$P tools/replay/convert_tum.py $T recordings/fr3_office_320.stream --width 320 --height 240 --bitrate 400000
$P tools/replay/convert_tum.py $T recordings/fr3_office_drift.stream --drift-percent 1 --yaw-drift-deg-per-m 0.5 --dropout-every-s 20 --dropout-length-s 1
```

- [ ] **Step 5: Do the four runs**

Each run follows the same steps:
1. `adb shell am force-stop com.example.inmoglassstreamer.reconstruction`
2. `adb shell am start -n com.example.inmoglassstreamer.reconstruction/com.example.reconstruction.MainActivity --ez autostart true --ez save_depth true [--ez align_scale false]`
3. `$P tools/replay/replay.py <stream> --speed 0.5`
4. Wait for "Saved on the phone as …", then `adb pull` the models folder.
5. `$P tools/replay/evaluate.py --tum $T --model … --stream-json <stream>.json --sidecar … --depth-dir …`

The runs:

| Run | Recording | Alignment |
|---|---|---|
| (a) Baseline | `fr3_office_640` | on |
| (b) Alignment off | `fr3_office_640` | `align_scale false` |
| (c) Glasses-like | `fr3_office_320` | on |
| (d) Drift and dropouts | `fr3_office_drift` | on |

Run (d) is evaluated against ground truth, not the drifted poses.

Expected: each run produces a `.eval.json`.

- [ ] **Step 6: Write the results notes**

`2026-10-23-reconstruction-results.md` has:
- one table row per run: accuracy median and p90, completeness at 5 cm, raw and aligned AbsRel and δ1, keyframes fused and skipped, and the mean stage timings;
- the provisional bar (median < 5 cm, completeness > 70%) and whether run (a) meets it;
- a screenshot or PLY path for each run.

The bar is reported, not required. **Stop here and report to the user** before Phase E only if run (a) misses the bar by a wide margin (median > 10 cm). Otherwise carry on, and report at the end.

- [ ] **Step 7: Checkpoint**

---

## Phase E: Finish

### Task 17: Settings sheet and the remaining error states

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/settings/SettingsSheet.kt`, `res/layout/sheet_settings.xml`
- Modify: `MainActivity.kt`, `capture/CaptureCoordinator.kt`, `res/values/strings.xml`, `phone-reconstruction/build.gradle.kts` (`buildFeatures { buildConfig = true }`)
- Test: `src/test/.../settings/SettingsTextTest.kt`

**Debug-only launch extras.** These are read only when `BuildConfig.DEBUG` is true, and exist to exercise the error rows below:
- `memory_budget_mb` (Int) overrides `MEMORY_BUDGET_BYTES`.
- `fail_save` (Boolean) makes the `ModelSaver` `open` lambda throw `IOException("Simulated save failure")` on the first attempt only.
- `fail_depth` (Boolean) makes `DepthEstimator.open` throw `DepthModelUnavailable` for an explicit processor.

**Interfaces:**
- Consumes: Task 8 `ReconSettings`, `SettingsStore`, `SharedPreferencesStore`; Task 12 `DepthEstimator.open`.
- Produces:
  ```kotlin
  object SettingsText { fun detail(s: ReconSettings): String; fun depthRange(s: ReconSettings): String; fun overrideNote(isOverride: Boolean): String? }
  class SettingsSheet : com.google.android.material.bottomsheet.BottomSheetDialogFragment()   // reads/writes via SettingsStore; result callback onSettingsChanged(ReconSettings)
  ```

**Sheet rows (exact copy)**

| Row | Content |
|---|---|
| "Input" | "Mac recording over USB" (selected) and "Glasses over Bluetooth (coming later)" (disabled) |
| "Room size" | Segmented: "Office", "Classroom", "Auditorium" |
| "Detail" | Choice of 1–5 cm, shown as "2 cm points". "set by room size" appears when there's no override |
| "Depth range" | Choice of 4, 5, 6, 8, 10, 12 or 15 m, shown as "up to 8 m". The same note |
| "Depth model runs on" | "Automatic", "GPU", "Accelerator", "CPU". "Accelerator" is disabled, with "(not available on this phone)", when Task 4 found NPU unusable |
| "Save each model" | Switch |

**Behaviour**
- The gear is enabled only while `settingsEnabled` is true.
- Changes apply at the next Start.
- Changing "Depth model runs on" reopens the `DepthEstimator` on a background thread. Start is disabled until it finishes.

**Error states to finish wiring** (from the spec's error-handling table)
- Input lost → the "Input lost" chip.
- Tracking lost for at least 2 s → the "Tracking lost" chip.
- Explicit processor failure → the `depth_unavailable` banner.
- Model full → `model_full`.
- Save failure → Retry.
- A process kill loses the model; this is accepted, and nothing needs doing.

- [ ] **Step 1: Write the failing tests**

`SettingsTextTest`:
- `detailFormat`: 0.02 gives "2 cm points".
- `depthRangeFormat`: 8 gives "up to 8 m".
- `noteOnlyWithoutOverride`

- [ ] **Step 2: Run the tests and check they fail**

Run: `./gradlew :phone-reconstruction:testDebugUnitTest --tests 'com.example.reconstruction.settings.*'`. Expected: compile errors.

- [ ] **Step 3: Implement `SettingsText`, `SettingsSheet`, the layout and the debug extras**

- [ ] **Step 4: Run the tests and check they pass**

Same command. Expected: they pass. Then run `./gradlew :phone-reconstruction:installDebug`.

- [ ] **Step 5: Manual check of every error-table row on the Pixel 8a**

| Row | Do this | Expected |
|---|---|---|
| No input | Open the app with the replay stopped | The `input_waiting` banner; Start disabled |
| Video but no poses | Convert with `--no-poses` (Task 5) and replay that file | Video shows in the inset; after 2 s, "This input doesn't send camera poses"; Start disabled |
| Input lost | Ctrl-C the replay mid-capture | The "Input lost" chip and the model kept. Restart the replay: the capture continues |
| Tracking lost | Replay `fr3_office_drift` and wait for a dropout | "Tracking lost" for that window |
| Depth model fails | Start with `--ez fail_depth true` and "Depth model runs on" set to GPU | The `depth_unavailable` banner; Start disabled. Choosing Automatic (without the extra) recovers |
| Memory full | Start with `--ei memory_budget_mb 50` | `model_full` appears; Stop still saves |
| Background | Press Home mid-capture | Paused on return |
| Save fails | Start with `--ez fail_save true` | "Couldn't save the model: …" with Retry. Retry succeeds, because `fail_save` only fails the first attempt |
| Settings | Change Room size to Auditorium | Detail "4 cm points", range "up to 12 m"; the gear is disabled during capture and enabled in Done |

- [ ] **Step 6: Checkpoint**

---

### Task 18: Final verification

**Files:**
- Modify: `tools/replay/README.md` (final commands), `docs/superpowers/notes/2026-10-23-reconstruction-results.md` (final numbers)

- [ ] **Step 1: Run every automated test**

```bash
./gradlew build
cmake --build build/host-cpp -j && ctest --test-dir build/host-cpp --output-on-failure
tools/replay/.venv/bin/pytest tools/replay/tests -q
./gradlew :phone-reconstruction:connectedDebugAndroidTest :stream-core:connectedDebugAndroidTest
```
Expected: all of them pass, and lint reports 0 errors.

- [ ] **Step 2: Check the glasses app is untouched**

Run: `git status --short glass-transmitter && git diff --stat HEAD -- glass-transmitter`
Expected: both print nothing.

- [ ] **Step 3: Check the existing video link**

With the glasses absent, run `phone-receiver` with `--ez test_frames true`. Expected: the PNG loop still shows. That confirms its build is intact; the Bluetooth link waits for real glasses.

- [ ] **Step 4: Do a final end-to-end run**

Do run (a) from Task 16 once more on a clean install, and confirm its numbers are within noise of the recorded baseline.

- [ ] **Step 5: Report to the user**

The report covers:
- the results table;
- where the files are;
- how to run a replay;
- the open items for P2: Bluetooth input, the Inmo pose conversion, and the bitrate run (c)'s implication for Bluetooth.
