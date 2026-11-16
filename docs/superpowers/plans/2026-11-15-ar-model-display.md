# Project 3: AR model display on the glasses — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Send the saved room model from the phone's Done screen to the Inmo Air 2 over the existing RFCOMM link, and show it on the glasses as a world-locked dollhouse hologram the wearer places with gaze + touchpad.

**Architecture:**
- `stream-core` (MIT) gains:
  - five downlink and two uplink message types;
  - a point-cloud codec (16-bit quantised positions, 8-bit RGB, CRC-32).
- `phone-reconstruction` (GPL) gains:
  - voxel thinning;
  - a flow-controlled `ModelSender` state machine;
  - Done-screen wiring, a setting and a per-send log folder.
- `glass-transmitter` (MIT, Kotlin only) gains:
  - a `ModelReceiver`;
  - pure placement/gesture/pose-watch logic;
  - an AR viewer that renders with Inmo's `ArServiceSession` view/projection matrices. The viewer is a screen inside `MainActivity`, because the Bluetooth link lives in `MainActivity.onStart/onStop`.

**Tech Stack:** Kotlin, Android (glasses SDK 28 armeabi-v7a, Java 1.8 target; phone minSdk 31), GLES 2.0, `com.inmo:inmo_arsdk:0.0.1`, JUnit4 JVM tests, Python 3 / pytest for tools.

**Spec:** `docs/superpowers/specs/2026-11-15-ar-model-display-design.md` (approved 2026-11-15). Read it before any task.

## Global Constraints

- Nothing is written to the glasses' storage: no files, no caches, no prefs holding the model. The model lives in memory only.
- Logging is a phone setting, off by default. All logs are on the phone. Logging off costs nothing.
- Never touch other packages on the shared glasses (serial `YM00DEC8P06379`). Install, launch and stop only `com.example.glass_transmitter`.
- `glass-transmitter` stays Kotlin, with no native code. minSdk 28, Java 1.8 target. `stream-core` stays minSdk 28 / Java 1.8.
- `stream-core` stays backward compatible:
  - existing layouts are unchanged;
  - new types only;
  - readers skip unknown types;
  - `StreamProtocol.VERSION` stays 1.
- `phone-reconstruction` is GPL-3.0; `stream-core` and `glass-transmitter` stay MIT. The phone may not copy GPL code into MIT modules.
- Make no commits unless the user asks. Where a step says "Commit", stage and record the message in the task report instead.
- Devices:
  - adb is at `~/Library/Android/sdk/platform-tools/adb`;
  - the phone is the Pixel 8a `45221JEKB01860`; the glasses are `YM00DEC8P06379`.
- Copy is fixed by the spec (*Screens and copy*): use the strings verbatim.
- The numbers the spec fixes:

  | Quantity | Value |
  |---|---|
  | Preview distance | 1.2 m |
  | Starting size | Longest horizontal side 40 cm |
  | Size range | 10 cm up to scale 1.0 |
  | Height and distance step | 2 cm |
  | Turn step | 15° |
  | Size step | ×1.1 / ÷1.1 |
  | *Points sent to glasses* | 50k / 100k (default) / 200k |
  | Bytes per point | 9 |
  | Render fps target | ≥ 30 at 100k points |
  | Viewer stats | Once a second |

## Plan rulings (decided while planning; recorded here so executors don't relitigate)

- **The viewer is not a separate Activity.** The spec's "own Activity" assumed the link could survive it. The link is owned by `MainActivity` and stops in `onStop`, so a second Activity would drop the link. The viewer is a full-screen layer inside `MainActivity`: a `GLSurfaceView` shown over the status text. If Task 1 finds that Inmo tracking won't start in-process after a capture used camera 0, that counts as the tracking check failing. Stop and report; there is no separate-process workaround in this plan.
- **Flow control is end-to-end.**
  - The phone's `Downlink` queue holds 64 messages and drops when full (`StreamServer.QUEUE_CAPACITY`).
  - So the sender keeps at most 8 chunks of 16 KiB in flight.
  - It refills on each glasses `ModelStatus(RECEIVING, bytesSoFar)` ack.
  - The glasses ack every chunk.
- **Transfer ids** use `GlassesSession.newRunId(now)`, the same style as capture folder names. The log folder is `views/<transferId>/`.
- **Byte order** is big-endian, as in the rest of the wire format.

## Review Focus

1. **A model whose bounding box is flat on an axis** (all points have the same z, or a single point). The codec must not divide by zero, and the round trip must return that coordinate exactly. *Test in Task 3.*
2. **The link drops mid-transfer, or the glasses stop acking.** The phone must show "Failed: …" and enable Send again within 10 s. A later send must work. *Tests in Task 5.*
3. **A second send while the viewer shows a model, or while a transfer is still arriving.** The newer transfer id wins. Chunks of the old transfer are ignored and its model is discarded. *Tests in Task 6.*
4. **Size steps at the limits.** Repeated size-up stops exactly at scale 1.0. Repeated size-down stops at a 10 cm longest side. For a model already smaller than 40 cm, the starting scale is 1.0 (never enlarged). *Tests in Task 7.*
5. **The pose reads all zeros or frozen at viewer start**, before tracking initialises. The model stays hidden with "Tracking lost: look around slowly" and appears once poses move. *Test in Task 7.*

---

### Task 1: Inmo tracking go/no-go check on the glasses (GATE)

This is the spec's hard gate. **If any check fails, stop and report to the user. Do not start Task 2.**

**Files:**
- Modify: `settings.gradle.kts`. Add `maven { url = uri("https://gitee.com/inmolens/inmo-ar-sdk/raw/master") }` with `content { includeGroup("com.inmo") }`.
  - If the repo is unreachable, vendor the AAR from `~/.claude/jobs/55ad6f44/tmp/inmo-ar-sdk/com/inmo/inmo_arsdk/0.0.1/` into `glass-transmitter/libs/` instead.
  - Before vendoring, check the SDK's licence (POM, AAR `META-INF`, Gitee repo) and record it in the notes.
- Modify: `gradle/libs.versions.toml` and `glass-transmitter/build.gradle.kts` to add `com.inmo:inmo_arsdk:0.0.1`.
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/ar/ArSessionPort.kt`
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/ar/TrackingCheckLayer.kt` (debug-only screen)
- Modify: `glass-transmitter/src/main/java/com/example/glass_transmitter/MainActivity.kt`. Add the intent extra `debug_tracking_check` (debug builds only) and `dispatchKeyEvent` logging.
- Create: `docs/superpowers/notes/2026-11-15-inmo-tracking-check.md`

**Interfaces:**
- Produces:
  - `interface ArSessionPort { fun create(): Boolean; fun resume(); fun pause(); fun destroy(); fun pose(): FloatArray /* px,py,pz,qx,qy,qz,qw */; fun viewMatrix(): FloatArray; fun projection(width: Int, height: Int, near: Float, far: Float): FloatArray }`
  - `class InmoArSession(context: Context) : ArSessionPort`, which wraps `ArServiceSession`.
  - `ArServiceUtil.isArServiceApkReady(context) == SERVICE_APK_STATUS_OK` is checked before `create()`.
  - Task 8 uses `ArSessionPort` and the facts written into the notes.

- [ ] **Step 1: Build the debug check layer.** `adb shell am start -S -n com.example.glass_transmitter/.MainActivity --ez debug_tracking_check true` shows a `GLSurfaceView` that does the following:
  - It draws a 20 cm wireframe cube, fixed 1.2 m in front of where the head pointed when tracking started. It uses `viewMatrix()` and `projection(640, 400, 0.05f, 50f)` per frame, as Inmo's sample `GlRenderer` does. The background is black.
  - It logs these once a second under tag `TrackingCheck`:
    - render fps;
    - the number of distinct poses seen;
    - the latest pose;
    - the view matrix.
  - `dispatchKeyEvent` logs every key event: keyCode, `KeyEvent.keyCodeToString`, scanCode, action and repeatCount. Touch events on the window are logged too.
- [ ] **Step 2: Build and install on the glasses only.** Run `./gradlew :glass-transmitter:installDebug` with `ANDROID_SERIAL=YM00DEC8P06379`. Confirm that `adb -s YM00DEC8P06379 shell pm list packages` changed only by our package.
- [ ] **Step 3: Machine checks.** Record each in the notes with logcat excerpts.
  - (a) `create()` returns true. Distinct poses grow at ≥ 100/s while the head moves.
  - (b) After a 30 s P2 capture from the phone in the same app process (Start → Stop on the phone, then relaunch the check via a new intent without `-S`), poses move again.
  - (c) Which way is up in Inmo's world frame. Hold the head level, then nod. Record the axis that stays fixed under yaw, and its sign: the gravity direction in Inmo world coordinates.
  - (d) The projection matrix values, and whether they depend on width and height.
  - (e) Which key codes or touch events arrive for each gesture: one-finger tap, double tap, long press, swipe forward/back/up/down on the right and left temples, and two-finger long press. The wearer does each gesture on cue.
- [ ] **Step 4: Human check (needs the user wearing the glasses).** Ask the user to confirm two things:
  1. The cube stays put when they turn their head.
  2. The cube stays put when they walk a few steps around it.

  Record the answer verbatim.
- [ ] **Step 5: Verdict.**
  - **GO** needs all of the following: (a) passes, (b) passes, (c) gives a clear up axis, and the user confirms both behaviours in Step 4.
  - **On NO-GO:** write the notes, report to the user, and stop the plan.
  - **On GO:** the notes end with a table that Tasks 7 and 8 read:
    - `INMO_UP` (a unit vector in Inmo world coordinates);
    - the gesture → event mapping;
    - the projection near/far used.
- [ ] **Step 6: Commit** (message only; see Global Constraints): `feat(glasses): Inmo SDK and tracking check`

---

### Task 2: stream-core messages for model transfer and viewer status

**Files:**
- Modify: `stream-core/src/main/java/com/example/streamcore/StreamMessage.kt`, `StreamWriter.kt`, `StreamReader.kt`, `StreamProtocol.kt`
- Modify: `tools/replay/streamwire.py` (parity) and `tools/replay/tests/test_streamwire.py`
- Test: `stream-core/src/test/java/com/example/streamcore/StreamWireFormatTest.kt`

**Interfaces:**
- Produces, all in `StreamMessage`:
  - `class ModelHeader(val transferId: String, val pointCount: Int, val payloadBytes: Int, val boxMin: FloatArray, val boxMax: FloatArray, val up: FloatArray, val front: FloatArray, val encoding: Int, val sourceName: String)`.
    - Each vector is a `FloatArray` of size 3, checked in `init`. It is a plain class, so tests compare with `contentEquals`.
    - stream-core defines no vector type. `Vec3f` belongs to glass-transmitter's `ArMath` (Task 7), and the phone keeps its own `Vec3`.
    - Type 25, downlink.
    - `encoding` is 1.
    - `up` and `front` must be unit length (use the existing `requireUnitLength`).
    - `sourceName` is ≤ 256 UTF-8 bytes.
  - `class ModelChunk(val transferId: String, val offset: Int, val data: ByteArray)`. Type 26, downlink. `data.size` is ≤ `StreamProtocol.MODEL_CHUNK_BYTES = 16384`.
  - `data class ModelEnd(val transferId: String, val crc32: Long)`. Type 27, downlink. The CRC is written as an unsigned 32-bit value.
  - `data class CloseViewer(val transferId: String)`. Type 28, downlink.
  - `data class ModelStatus(val transferId: String, val state: ModelState, val bytes: Int, val glassesNs: Long, val reason: String)`. Type 14, uplink. `reason` is ≤ `MAX_STATUS_MESSAGE_BYTES`.
  - `enum class ModelState(val wire: Int) { RECEIVING(1), RECEIVED(2), PLACING(3), PLACED(4), TRACKING_LOST(5), FAILED(6), CLOSED(7) }`. An unknown wire value throws `ProtocolException`.
  - `data class ViewerStats(val transferId: String, val glassesNs: Long, val renderFps: Float, val pointsDrawn: Int)`. Type 15, uplink.
  - `StreamProtocol.MODEL_CHUNK_BYTES = 16384`, `StreamProtocol.MODEL_WINDOW_CHUNKS = 8`, `StreamProtocol.MAX_MODEL_POINTS = 200_000`.
- Transfer ids reuse `MAX_RUN_ID_BYTES` (64).

- [ ] **Step 1: Write the failing tests** in `StreamWireFormatTest`. For each new type, add a round trip: `roundTripModelHeader`, `roundTripModelChunk`, `roundTripModelEnd` (with crc `0xFFFF_FFFFL` surviving), `roundTripCloseViewer`, `roundTripModelStatus` (every `ModelState`), `roundTripViewerStats`. Also add these rejections:
  - `modelChunkOverMaxIsRejected`: 16385 bytes throws on write and on read;
  - `modelHeaderNonUnitUpIsRejected`;
  - `modelStatusUnknownStateIsRejected`;
  - `pointCountOverMaxIsRejected`: 200,001;
  - `oldReaderSkipsNewTypes`: a stream of [ModelChunk, Config] read by the current reader with the new cases removed. Simulate it by checking that the existing unknown-type path skips type 26 bytes, then returns `Config`.
- [ ] **Step 2: Run** `./gradlew :stream-core:testDebugUnitTest --tests '*StreamWireFormatTest*'`. Expected: FAIL (the types are undefined).
- [ ] **Step 3: Implement** the types, writer and reader cases in the existing style.
- [ ] **Step 4: Python parity.** Add the same seven types to `streamwire.py` (`encode`/decode), with the same pytest round trips in `test_streamwire.py`.
- [ ] **Step 5: Run** `./gradlew :stream-core:testDebugUnitTest` and `cd tools/replay && python -m pytest tests/test_streamwire.py`. Expected: all PASS, and the existing tests are unchanged.
- [ ] **Step 6: Commit:** `feat(stream-core): model transfer and viewer status messages`

---

### Task 3: Point-cloud codec (stream-core)

**Files:**
- Create: `stream-core/src/main/java/com/example/streamcore/model/PointCloudCodec.kt`
- Test: `stream-core/src/test/java/com/example/streamcore/model/PointCloudCodecTest.kt`

**Interfaces:**
- Produces:
  - `class EncodedModel(val pointCount: Int, val boxMin: FloatArray, val boxMax: FloatArray, val payload: ByteArray, val crc32: Long)`. `boxMin` and `boxMax` have size 3.
  - `class DecodedModel(val pointCount: Int, val positions: FloatArray /* 3n */, val colors: ByteArray /* 3n RGB */)`
  - `object PointCloudCodec`:
    - `const val BYTES_PER_POINT = 9`
    - `fun encode(positions: FloatArray, colors: ByteArray, count: Int): EncodedModel`
    - `fun decode(payload: ByteArray, count: Int, boxMin: FloatArray, boxMax: FloatArray): DecodedModel`
    - `fun crc32(payload: ByteArray): Long`, using `java.util.zip.CRC32`.
- The layout per point is big-endian `u16 qx, u16 qy, u16 qz, u8 r, u8 g, u8 b`, with `q = round((v - min) / (max - min) * 65535)`. When `max == min` on an axis, q is 0 and decode returns `min`.

- [ ] **Step 1: Write the failing tests:**
  - `roundTripErrorWithinOneStep`: 10,000 random points in a 6×3×4 m box. Every decoded coordinate is within `(max-min)/65535` of the input on its axis. Colours are exact.
  - `payloadIsNineBytesPerPoint`: 1,000 points give `payload.size == 9000`.
  - `flatAxisRoundTripsExactly`: all z = 1.25f; decoded z == 1.25f exactly, and no NaN.
  - `singlePointRoundTrips`.
  - `crcMatchesJavaCrc32`.
  - `zeroPointsRejected`: `encode(..., 0)` throws `IllegalArgumentException`.
  - `nonFiniteRejected`: a NaN coordinate throws `IllegalArgumentException`.
  - `decodeRejectsWrongLength`: payload size != 9 × count throws `IllegalArgumentException`.
- [ ] **Step 2: Run** `./gradlew :stream-core:testDebugUnitTest --tests '*PointCloudCodecTest*'`. Expected: FAIL.
- [ ] **Step 3: Implement `PointCloudCodec`.**
- [ ] **Step 4: Run the same command.** Expected: PASS.
- [ ] **Step 5: Commit:** `feat(stream-core): point cloud codec`

---

### Task 4: Phone: voxel thinning and model orientation

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/glassesview/VoxelThinner.kt`
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/glassesview/ModelOrientation.kt`
- Test: `phone-reconstruction/src/test/java/com/example/reconstruction/glassesview/VoxelThinnerTest.kt`, `ModelOrientationTest.kt`

**Interfaces:**
- Consumes:
  - `BlockPoints` (`fusion/NativeFusion.kt`; the source of `fusion.blocksOneAtATime()`);
  - `Vec3` (`geometry/Geometry.kt`);
  - `KeyframeRecord` (`export/SessionRecord.kt`).
- Produces:
  - `class ThinnedModel(val positions: FloatArray, val colors: ByteArray, val count: Int, val voxelM: Float)`
  - `object VoxelThinner { fun thin(blocks: () -> Iterable<BlockPoints>, maxPoints: Int): ThinnedModel }`. `blocks` is a factory, because thinning may make several passes.
    - Pass 1 counts the points. If the count is ≤ `maxPoints`, the points are copied as they are.
    - Otherwise the starting voxel is `cbrt(boxVolume / maxPoints)`. Each voxel keeps the mean position and mean colour of its points.
    - If the result is over `maxPoints`, the voxel grows ×1.25 and thinning runs again.
  - `object ModelOrientation { fun front(up: Vec3, firstCameraForward: Vec3?): Vec3 }`. It returns a unit vector perpendicular to `up`:
    - the camera forward with its `up` component removed, normalised;
    - if the camera forward is null or its horizontal part is < 0.1, world x is used the same way;
    - if that is degenerate too, world z is used.
  - `fun KeyframeRecord.cameraForward(): Vec3` gives the camera's +z axis (OpenCV) in world coordinates, from the record's pose.

- [ ] **Step 1: Write the failing tests:**
  - `underBudgetIsUnchanged`: 500 points with a budget of 1000 give exactly the same 500 points.
  - `thinsToBudget`: a 300k-point random room with a budget of 100,000 gives `count in 1..100_000`, and the count is ≥ 50,000 (it doesn't over-thin badly).
  - `voxelAveragesColour`: two points in one voxel, red and blue, give one point whose colour is the mean.
  - `frontIsHorizontal`: with up = (0,−1,0) and forward (0.2,−0.5,0.84), front·up = 0 and |front| = 1.
  - `frontFallsBackWhenLookingStraightDown`: forward ≈ up gives the world x fallback.
  - `frontFallsBackWhenNull`.
- [ ] **Step 2: Run** `./gradlew :phone-reconstruction:testDebugUnitTest --tests '*glassesview*'`. Expected: FAIL.
- [ ] **Step 3: Implement both.**
- [ ] **Step 4: Run the same command.** Expected: PASS.
- [ ] **Step 5: Commit:** `feat(phone): voxel thinning and model orientation for glasses view`

---

### Task 5: Phone: `ModelSender` transfer state machine

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/glassesview/ModelSender.kt`
- Test: `phone-reconstruction/src/test/java/com/example/reconstruction/glassesview/ModelSenderTest.kt`

**Interfaces:**
- Consumes:
  - `Downlink` (`input/Downlink.kt`);
  - `EncodedModel`, `PointCloudCodec` (Task 3);
  - `StreamMessage.ModelHeader`/`ModelChunk`/`ModelEnd`/`CloseViewer`/`ModelStatus`/`ViewerStats` (Task 2).
- Produces:
  - `sealed interface SendState`:
    - `Idle`;
    - `Sending(val percent: Int, val etaS: Int?)`;
    - `OnGlasses(val points: Int, val transferMs: Long)`;
    - `Placing`;
    - `Placed`;
    - `TrackingLost`;
    - `Failed(val reason: String)`.
  - `class ModelSender(private val clock: () -> Long /* ns */, private val listener: Listener)`:
    - `interface Listener { fun onState(s: SendState); fun onEvent(name: String, detail: String) }`;
    - `fun start(transferId: String, model: EncodedModel, up: Vec3, front: Vec3, sourceName: String, downlink: Downlink)`;
    - `fun onStatus(s: StreamMessage.ModelStatus)`;
    - `fun onViewerStats(s: StreamMessage.ViewerStats)`, which forwards to the listener as the event `render_fps`;
    - `fun tick()`;
    - `fun close(downlink: Downlink?)`, which sends `CloseViewer` and returns to Idle;
    - `fun onDisconnected()`;
    - `val transferId: String?`.
  - The event names, which Task 10 logs, are `send_started`, `first_chunk`, `last_chunk`, `glasses_received`, `placed`, `adjust_done`, `tracking_lost`, `failed` and `viewer_closed`.
- Behaviour:
  - Send the header, then chunks of `MODEL_CHUNK_BYTES` while `sentBytes - ackedBytes < MODEL_WINDOW_CHUNKS * MODEL_CHUNK_BYTES`. Send `ModelEnd` after the last chunk.
  - `percent` is acked bytes × 100 / payload bytes. `etaS` is computed from the ack rate (null until 2 acks).
  - `OnGlasses.transferMs` is the time from `start` to the `RECEIVED` status, measured on the phone clock.
  - Statuses whose transfer id differs from the current one are ignored.
  - `PLACING`, `PLACED` and `TRACKING_LOST` map to their states. `PLACED` emits the event `placed` the first time and `adjust_done` on later `PLACED` statuses after adjusting.
  - `FAILED` maps to `Failed(reason)`. `CLOSED` maps to `Idle`.
  - If no ack arrives for 10 s while sending, the state becomes `Failed("Glasses stopped answering")`.
  - `onDisconnected` mid-transfer gives `Failed("Glasses disconnected")`.
  - If `Downlink.send` returns false, the state becomes `Failed("Glasses disconnected")`.

- [ ] **Step 1: Write the failing tests**, using a fake `Downlink` that records messages and a fake clock:
  - `sendsHeaderThenWindowOfEight`: a 200 KiB payload gives the header plus 8 chunks, then nothing until an ack.
  - `ackRefillsWindow`.
  - `endFollowsLastChunkWithCrc`.
  - `progressAndEta`.
  - `receivedGivesOnGlassesWithTransferMs`: the clock advances 9.4 s, so `transferMs == 9400`.
  - `staleTransferIgnored`.
  - `noAckFor10sFails`.
  - `disconnectMidTransferFails`.
  - `downlinkRefusalFails`.
  - `restartAfterFailureWorks`.
  - `closeSendsCloseViewer`.
  - `placingPlacedTrackingLostMapped`.
  - `eventsInOrder`.
- [ ] **Step 2: Run** `./gradlew :phone-reconstruction:testDebugUnitTest --tests '*ModelSenderTest*'`. Expected: FAIL.
- [ ] **Step 3: Implement `ModelSender`.** All methods hold one lock, and listener callbacks are made outside it.
- [ ] **Step 4: Run the same command.** Expected: PASS.
- [ ] **Step 5: Commit:** `feat(phone): model sender with end-to-end flow control`

---

### Task 6: Glasses: `ModelReceiver`

**Files:**
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/viewer/ModelReceiver.kt`
- Test: `glass-transmitter/src/test/java/com/example/glass_transmitter/viewer/ModelReceiverTest.kt`

**Interfaces:**
- Consumes: the Task 2 messages and `PointCloudCodec` (Task 3).
- Produces:
  - `class ReceivedModel(val transferId: String, val model: DecodedModel, val boxMin: FloatArray, val boxMax: FloatArray, val up: FloatArray, val front: FloatArray, val sourceName: String)`
  - `class ModelReceiver(private val clock: () -> Long, private val send: (StreamMessage) -> Unit, private val listener: Listener)`:
    - `interface Listener { fun onProgress(transferId: String, percent: Int); fun onModel(m: ReceivedModel); fun onFailed(transferId: String, reason: String) }`;
    - `fun onDownlink(m: StreamMessage): Boolean`. It returns true if it consumed the message (`ModelHeader`/`ModelChunk`/`ModelEnd`).
- Behaviour:
  - A `ModelHeader` allocates `ByteArray(payloadBytes)` in memory and replaces any transfer in progress. It rejects a `payloadBytes` that doesn't equal `9 * pointCount` by sending `FAILED`.
  - Each in-order chunk is copied, then the receiver sends `ModelStatus(RECEIVING, bytesSoFar)`. A chunk with the wrong offset or an unknown id is ignored.
  - On `ModelEnd` it checks the CRC. On a match it decodes, sends `RECEIVED` and calls `onModel`. On a mismatch it sends `FAILED("Model transfer failed. Send again from the phone.")` and calls `onFailed`.
  - Nothing touches storage.

- [ ] **Step 1: Write the failing tests:**
  - `assemblesAndAcksEachChunk`.
  - `crcMismatchFails`.
  - `newHeaderReplacesTransferInProgress`: the old chunks are then ignored.
  - `outOfOrderChunkIgnored`.
  - `badPayloadSizeRejected`.
  - `nonModelMessagesNotConsumed`.
- [ ] **Step 2: Run** `./gradlew :glass-transmitter:testDebugUnitTest --tests '*ModelReceiverTest*'`. Expected: FAIL.
- [ ] **Step 3: Implement `ModelReceiver`.**
- [ ] **Step 4: Run the same command.** Expected: PASS.
- [ ] **Step 5: Commit:** `feat(glasses): model receiver`

---

### Task 7: Glasses: placement maths, gesture state machine and pose watch (pure JVM)

**Files:**
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/viewer/ArMath.kt`. It holds small `Vec3f`/`Mat4` helpers in plain Kotlin, because `android.opengl.Matrix` isn't usable in JVM tests.
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/viewer/Placement.kt`
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/viewer/ViewerController.kt`
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/viewer/PoseWatch.kt`
- Test: `glass-transmitter/src/test/java/com/example/glass_transmitter/viewer/PlacementTest.kt`, `ViewerControllerTest.kt`, `PoseWatchTest.kt`

**Interfaces:**
- Consumes: `INMO_UP` and the gesture mapping from the Task 1 notes, and `ReceivedModel` (Task 6).
- Produces:
  - `enum class Gesture { TAP, DOUBLE_TAP, LONG_PRESS, SWIPE_INCREASE, SWIPE_DECREASE, TWO_FINGER_LONG_PRESS }`
  - `enum class AdjustValue { HEIGHT, DISTANCE, TURN, SIZE }`
  - `enum class ViewerMode { LOOK, ADJUST, LOCKED, CLOSED }`
  - `class ModelFit(boxMin, boxMax, up, front)` (the model frame):
    - `longestHorizontalM`;
    - `baseCentre` (horizontal box centre; lowest point along `up`);
    - `startScale = min(1.0, 0.40 / longestHorizontalM)`;
    - `minScale = 0.10 / longestHorizontalM`, clamped to ≤ `startScale`.
  - `data class Placement(val anchor: Vec3f, val gazeHorizontal: Vec3f, val yawRad: Float, val scale: Float)`:
    - `fun modelMatrix(fit: ModelFit, inmoUp: Vec3f): FloatArray`, which maps model space to Inmo world: translate(anchor) · rotate(inmoUp, yaw) · scale · align(fit.up→inmoUp, fit.front→−gazeHorizontal) · translate(−baseCentre);
    - `fun step(value: AdjustValue, increase: Boolean, fit: ModelFit, inmoUp: Vec3f): Placement`. HEIGHT moves ±0.02 m along `inmoUp`. DISTANCE moves ±0.02 m along `gazeHorizontal`, never closer than 0.3 m to where the head was when placed. TURN is ±15°. SIZE multiplies or divides by 1.1, clamped to [minScale, 1.0].
  - `fun previewPlacement(headPos: Vec3f, gaze: Vec3f, fit: ModelFit, inmoUp: Vec3f): Placement`. The anchor is `headPos + gaze * 1.2`; the scale is `fit.startScale`.
  - `class ViewerController(fit: ModelFit, inmoUp: Vec3f, private val onStatus: (StreamMessage.ModelState) -> Unit)`:
    - `val mode`, `val selected: AdjustValue`, `val placement: Placement?`;
    - `fun onGesture(g: Gesture, headPos: Vec3f, gaze: Vec3f)`;
    - `fun close()`.

    Its transitions follow the spec's gesture table exactly. It emits `PLACING` on entering LOOK, `PLACED` on entering LOCKED, and `CLOSED` on close. The order of AdjustValue cycling is HEIGHT → DISTANCE → TURN → SIZE.
  - `class PoseWatch(private val frozenAfterNs: Long = 500_000_000)`:
    - `fun onPose(pose: FloatArray, nowNs: Long): Boolean`. It returns `tracking`, which is false while the pose is all zeros or unchanged for ≥ `frozenAfterNs`, and true again on the first changed, non-zero pose.

- [ ] **Step 1: Write the failing tests:**
  - `previewIsOnePointTwoMetresAlongGaze`.
  - `startScaleFitsFortyCentimetres`: a 5 m room gives a scale of 0.08.
  - `smallModelNeverEnlarged`: a 0.3 m model gives a scale of 1.0.
  - `sizeUpStopsAtOne`: 100 size-ups give exactly 1.0.
  - `sizeDownStopsAtTenCentimetres`.
  - `heightStepTwoCentimetres`.
  - `distanceNeverUnderThirtyCentimetres`.
  - `turnStepFifteenDegrees`.
  - `modelUpMapsToInmoUp`: the model matrix applied to `fit.up` (as a direction) equals `inmoUp`.
  - `modelFrontFacesWearer`.
  - `baseCentreSitsOnAnchor`.
  - Controller: `tapPlacesFromLook`, `tapCyclesAdjustValues`, `swipeChangesSelected`, `doubleTapLocks`, `doubleTapFromLockedAdjusts`, `longPressReturnsToLook`, `twoFingerLongPressCloses`, `statusesEmitted`.
  - Pose watch: `zerosAreNotTracking`, `frozenFor500msIsLost`, `recoversOnChange`, `stillTrackingUnder500ms`.
- [ ] **Step 2: Run** `./gradlew :glass-transmitter:testDebugUnitTest --tests '*viewer*'`. Expected: FAIL.
- [ ] **Step 3: Implement the four files.**
- [ ] **Step 4: Run the same command.** Expected: PASS.
- [ ] **Step 5: Commit:** `feat(glasses): placement, gestures and pose watch`

---

### Task 8: Glasses: AR viewer layer and wiring

**Files:**
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/viewer/PointCloudRenderer.kt`. It is a `GLSurfaceView.Renderer`: GLES 2.0, VBOs for positions (float) and colours (normalised ubyte), `GL_POINTS`, and `gl_PointSize = clamp(k / distance, 1.0, 4.0)` in the vertex shader. The background is black. It draws the reticle (LOOK only) as 2D lines in NDC. The preview is drawn at 45 % alpha in LOOK.
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/viewer/ViewerLayer.kt`. It owns the `GLSurfaceView` and the HUD `TextView`s (green monospace, top/bottom centred), along with `ArSessionPort`, `ViewerController`, `PoseWatch` and the render-fps meter. Its API is `show(m: ReceivedModel)`, `showReceiving(percent)`, `showFailed(text)`, `onGesture(g)`, `close()` and `val isOpen`.
- Create: `glass-transmitter/src/main/java/com/example/glass_transmitter/viewer/GestureMapper.kt`. It maps `KeyEvent` to `Gesture?`, filled from the Task 1 notes table. It has a JVM test, `GestureMapperTest`, with one row per mapped event.
- Modify: `MainActivity.kt` as follows:
  - Route downlink messages first to `ModelReceiver.onDownlink`, then to `CaptureController`. On `CloseViewer` and on `StartCapture`, close the viewer first.
  - Have `dispatchKeyEvent` forward to `GestureMapper` while the viewer is open.
  - Make `keepScreenOn` also true while the viewer is open.
  - Have `onStop` close the viewer and `destroy()` the AR session.
  - Remove the Task 1 debug check layer, or keep it behind `BuildConfig.DEBUG`.
- Modify: `activity_main.xml` to add the viewer container.
- Modify: `strings.xml` with the spec's copy, verbatim:
  - "Receiving model from phone… %1$d%%"
  - "Look where you want the model · tap to place"
  - "distance %1$.1f m"
  - "ADJUST · Height · Distance · Turn · Size" (the selected value is underlined with a span)
  - "swipe to change · tap: next · double-tap: done"
  - "Head tracking unavailable"
  - "Tracking lost: look around slowly"
  - "Model transfer failed. Send again from the phone."

**Interfaces:**
- Consumes: Tasks 1, 6 and 7. `BluetoothSender.send` sends `ModelStatus`, and `ViewerStats` once a second (`renderFps` over the last second, `pointsDrawn`, glasses `elapsedRealtimeNanos`).
- Behaviour:
  - The head position and gaze come from the inverse of `viewMatrix()` each frame. The gaze is the −z axis of camera space in GL convention.
  - On tracking lost, the layer hides the model, shows the copy and sends `TRACKING_LOST` once. On recovery it re-sends the current mode's status.
  - If `create()` fails or the service isn't ready, the layer shows "Head tracking unavailable" and sends `FAILED("Head tracking unavailable")`.

- [ ] **Step 1: Write `GestureMapperTest`.** Run it and see it fail, then implement `GestureMapper` and see it pass.
- [ ] **Step 2: Implement the renderer, the layer and the `MainActivity` wiring.** Run `./gradlew :glass-transmitter:testDebugUnitTest :glass-transmitter:lintDebug`. Expected: PASS, with 0 lint errors at minSdk 28.
- [ ] **Step 3: Device smoke test without the phone.** Add a debug-only intent extra `debug_viewer_points 100000` that feeds a synthetic coloured 2 m × 1 m × 2 m box model into `show()`. Install on the glasses only, launch, and read `ViewerStats` from logcat. Record the render fps at 100k points. If it is under 30, try 50k and record that too; do not change defaults here (Task 11 rules on it).
- [ ] **Step 4: No-storage check.** Run `adb -s YM00DEC8P06379 shell run-as com.example.glass_transmitter ls -laR files cache` before and after the smoke test. Expected: identical listings.
- [ ] **Step 5: Commit:** `feat(glasses): AR viewer`

---

### Task 9: Phone: Done-screen Send, status line, Close, and setting

**Files:**
- Modify: `phone-reconstruction/src/main/java/com/example/reconstruction/settings/ReconSettings.kt`. Add `val pointsToGlasses: Int = 100_000`, with allowed values `listOf(50_000, 100_000, 200_000)`.
- Modify: `settings/SettingsStore.kt` (persist it) and `settings/SettingsSheet.kt` (add the row "Points sent to glasses"). Update `settings/SettingsText.kt` if rows are rendered from it.
- Modify: `capture/CaptureCoordinator.kt`. Own one `ModelSender` and route the uplink: in `onRawMessage`, `ModelStatus` goes to `sender.onStatus` and `ViewerStats` to `sender.onViewerStats`. Add `fun sendModelToGlasses()` and `fun closeOnGlasses()`. `tick()` calls `sender.tick()`, `onDownlinkClosed` calls `sender.onDisconnected()`, and New capture / Start call `sender.close(downlink)` first.
- Modify: `input/StreamSession.kt` only if the two new uplink types need explicit `-> Unit` cases in its `when`.
- Modify: `MainActivity.kt` and its layout:
  - enable `send_button` per the spec;
  - add the status line and a **Close on glasses** button, visible in `OnGlasses`/`Placing`/`Placed`/`TrackingLost`.
- Modify: `res/values/strings.xml` with the spec's phone copy, verbatim:
  - "Glasses not connected"
  - "Sending to glasses… %1$d%% · ~%2$d s left"
  - "On glasses · %1$s points · sent in %2$.1f s"
  - "Placing"
  - "Placed"
  - "Tracking lost"
  - "Failed: %1$s"
  - "Close on glasses"
- Test: `phone-reconstruction/src/test/java/com/example/reconstruction/glassesview/SendFlowTest.kt` (coordinator-level, with the existing fakes used by `CaptureCoordinator` tests), plus a `SettingsStore` round trip for `pointsToGlasses`.

**Interfaces:**
- Consumes: Tasks 3, 4 and 5. The model blocks come from the Done capture's `fusion.blocksOneAtATime()`, the same source `save()` uses. `worldUp` comes from `record()` (`trackerWorldUp ?: atStart.worldUp`). The first camera forward comes from the first `KeyframeRecord`, via `cameraForward()`.
- Thinning and encoding run off the main thread. The source name is the saved file name if saved, else `"unsaved model"`.

- [ ] **Step 1: Write the failing tests:**
  - `SendFlowTest.sendThinsToSettingAndStartsTransfer`: 150k fused points with the setting at 100k give a header with `pointCount ≤ 100_000`.
  - `sendDisabledWithoutGlasses`.
  - `sendUnavailableForRecordOnly`.
  - `newCaptureClosesViewer`: `CloseViewer` is sent.
  - `uplinkStatusReachesSender`.
  - `SettingsStoreTest.pointsToGlassesPersists`.
- [ ] **Step 2: Run** `./gradlew :phone-reconstruction:testDebugUnitTest --tests '*SendFlowTest*' --tests '*SettingsStore*'`. Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `./gradlew :phone-reconstruction:testDebugUnitTest`. Expected: all PASS.
- [ ] **Step 5: Commit:** `feat(phone): send model to glasses from Done`

---

### Task 10: Phone: per-send log folder, validator and docs

**Files:**
- Create: `phone-reconstruction/src/main/java/com/example/reconstruction/logging/ViewLogger.kt`
- Modify: `logging/RunFiles.kt`. Add `VIEWS_DIR = "views"`, `VIEW_JSON = "view.json"`, `RENDER_FPS_CSV = "render_fps.csv"` with header `phoneNs,glassesNs,renderFps,pointsDrawn`, and `fun viewDir(root: File, transferId: String): File`, which validates the id like `runDir`.
- Modify: `capture/CaptureCoordinator.kt`. When `settings.logging` is on, wire the `ModelSender.Listener` events into a `ViewLogger`. Create nothing when it is off.
- Modify: `tools/replay/validate_run.py`. Recognise a view folder by the presence of `view.json` and validate it: required keys, the `events.csv` header `phoneNs,event,detail` (as in run folders) with known event names, and the `render_fps.csv` header and numeric rows.
- Modify: `tools/replay/tests/test_validate_run.py` and `tools/replay/RUN_FOLDER.md`.
- Test: `phone-reconstruction/src/test/java/com/example/reconstruction/logging/ViewLoggerTest.kt`

**Interfaces:**
- `class ViewLogger(dir: File, clock: () -> Long)`:
  - `fun event(name: String, detail: String)`;
  - `fun renderFps(phoneNs: Long, s: StreamMessage.ViewerStats)`;
  - `fun clockSample(s: ClockSample)`;
  - `fun finish(summary: ViewSummary)`.
- `data class ViewSummary(...)` has these `view.json` keys:
  - `transferId`, `sourceModel`, `sourcePoints`, `pointsSent`, `payloadBytes`;
  - `transferMs`, `phoneSendMs` (first to last chunk), `throughputKbps`;
  - `renderFps` as `{median, p10, min}`, or null when no stats arrived;
  - `settings`;
  - `clockSamples` (a list of `{pingId, phoneSendNs, glassesRecvNs, glassesSendNs, phoneRecvNs}`);
  - `outcome`: `"placed" | "failed" | "closed" | "disconnected"`.
- `finish` runs when the sender returns to Idle or Failed, or when the app closes.

- [ ] **Step 1: Write the failing tests:**
  - `ViewLoggerTest.writesThreeFilesWithHeaders`.
  - `renderFpsSummaryMedianP10Min`.
  - `nothingCreatedWhenLoggingOff` (coordinator level).
  - pytest: `test_valid_view_folder_passes`, `test_view_missing_transfer_ms_fails`, `test_view_bad_render_fps_header_fails`, `test_run_folders_still_validate` (the existing fixtures).
- [ ] **Step 2: Run** `./gradlew :phone-reconstruction:testDebugUnitTest --tests '*ViewLogger*'` and `cd tools/replay && python -m pytest tests/test_validate_run.py`. Expected: FAIL.
- [ ] **Step 3: Implement**, and document the folder in `RUN_FOLDER.md`.
- [ ] **Step 4: Run both commands.** Expected: PASS.
- [ ] **Step 5: Commit:** `feat(phone): log transfer time and render fps per send`

---

### Task 11: Acceptance on the devices

**Files:**
- Create: `docs/superpowers/notes/2026-11-15-ar-display-results.md`

- [ ] **Step 1: Run all the tests:**
  - `./gradlew :stream-core:testDebugUnitTest :glass-transmitter:testDebugUnitTest :phone-reconstruction:testDebugUnitTest :glass-transmitter:lintDebug`;
  - `cd tools/replay && python -m pytest`;
  - the existing host tests and the patch check (`git apply --check -p1` with `-F0` for patches 0001–0010), as in P2.

  Expected: all PASS. Record the counts.
- [ ] **Step 2: Install.** Install the phone app on `45221JEKB01860` and the glasses app on `YM00DEC8P06379`. Set the phone Settings to: Input Glasses, Tracking Camera only, Logging **on**, *Points sent to glasses* 100k.
- [ ] **Step 3: Live capture (needs the user).** Capture a room, Stop, and save. Then tap **Send to glasses**. Record:
  - the transfer time (phone UI and `view.json`);
  - the payload bytes and the throughput.
- [ ] **Step 4: Placement (needs the user).** The wearer places the model on a table, uses each adjust value, locks it, and walks one full lap around it. Record:
  - render fps (median/p10/min from `view.json`);
  - the user's verdict on "stays on the table" (verbatim);
  - their estimate of how far the model moved after one lap.
- [ ] **Step 5: Edge cases.**
  - Send again while the model is shown: it is replaced, and the view returns to Look.
  - Turn off Bluetooth on the phone mid-send: the phone shows "Failed: Glasses disconnected" within 10 s.
  - **Close on glasses** from the phone, and the two-finger long press.
  - **New capture**, then a 30 s capture: the capture still works after a send (acceptance #4).
- [ ] **Step 6: No-storage check.** List `run-as com.example.glass_transmitter ls -laR files cache` before Step 3 and after Step 5. The listings must be identical.
- [ ] **Step 7: Rule on the fps.** If render fps at 100k is < 30, rerun at 50k. If 50k meets 30 fps, change the default to 50k and record the ruling.
- [ ] **Step 8: Validate.** Run `python tools/replay/validate_run.py <pulled views/<id>>` on each send folder. Expected: no failures.
- [ ] **Step 9: Write the results notes**, then restore Settings to Tracking Camera only, Input Glasses, Logging on, 640×480 / 15 fps / 1 Mbps.
- [ ] **Step 10: Commit:** `docs: P3 acceptance results`
