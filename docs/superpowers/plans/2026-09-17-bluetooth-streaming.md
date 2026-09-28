# Bluetooth Streaming Implementation Plan

> Executed inline in the session that wrote it. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the Wi-Fi/WebRTC link between the glasses and phone apps with H.264 video over a Bluetooth Classic RFCOMM socket.

**Architecture:** A new `:stream-core` library holds the wire format, H.264 encoder/decoder wrappers and pure policy classes. `:glass-transmitter` encodes camera (or test PNG) frames from a surface and sends them to a paired phone; `:phone-receiver` listens, decodes and renders onto an aspect-fitted `SurfaceView`.

**Tech Stack:** Kotlin, Android `MediaCodec` (H.264), CameraX 1.6.2, Bluetooth Classic RFCOMM, JUnit 4, AndroidX Test.

**Spec:** `docs/superpowers/specs/2026-09-17-bluetooth-streaming-design.md`

## Global Constraints

- `:stream-core` and `:glass-transmitter` minSdk 28; `:phone-receiver` minSdk 31; compileSdk 37 everywhere.
- `:stream-core` targets Java 1.8 so both apps (1.8 and 11) can consume it.
- Service UUID `d372c79d-06e6-40c9-b8d1-64fe70e6e4d8`, service name `InmoGlassStreamer`, protocol version 1.
- Encoder target 320×240, 30 fps, 400 kbps, keyframe interval 1 s, Baseline where supported.
- Payload limit 1 MiB; queue limit 5 frames.
- Phone shows no text; glasses status strings exactly as in the spec's status table.
- No WebRTC, no `INTERNET`/`ACCESS_NETWORK_STATE` in either app. Nothing is committed.

## File Map

`:stream-core` (package `com.example.streamcore`)
- `StreamProtocol.kt` — UUID, name, version, limits, encoder settings.
- `StreamMessage.kt` — `Config`, `CodecConfig`, `Frame` and wire type codes.
- `StreamWriter.kt` / `StreamReader.kt` — framing.
- `FrameQueuePolicy.kt` — backpressure queue.
- `DeviceOrder.kt` — last-good-first ordering.
- `H264ParameterSets.kt` — split SPS/PPS for decoder csd-0/csd-1.
- `H264Encoder.kt` / `H264Decoder.kt` — MediaCodec wrappers.
- Tests: `StreamWireFormatTest`, `FrameQueuePolicyTest`, `DeviceOrderTest`, `H264ParameterSetsTest`; instrumented `CodecLoopbackTest`.

`:glass-transmitter`
- `BluetoothSender.kt` — connect loop, writer thread, status.
- `StreamSource.kt` — interface; `CameraSource.kt`, `TestFrameSource.kt`.
- `MainActivity.kt`, `activity_main.xml`, `strings.xml`, `AndroidManifest.xml`, `build.gradle.kts`.
- Delete: `WebRtcClient`, `SignalingClient`, `SignalingMessages`, `Nv21Converter` (+test), `AssetFrameSource`.

`:phone-receiver`
- `BluetoothReceiver.kt` — listen/accept/read/decode loop.
- `VideoSurfaceView.kt` — aspect-fitted `SurfaceView`; `VideoDisplay` interface.
- `TestFramePlayer.kt` — PNG loop onto the view.
- `MainActivity.kt`, `activity_main.xml`, `AndroidManifest.xml`, `build.gradle.kts`.
- Delete: `WebRtcReceiver`, `SignalingServer`, `SignalingMessages`, `FramePlayer`.

Root: `settings.gradle.kts` (include `:stream-core`), `build.gradle.kts` (library plugin), `gradle/libs.versions.toml` (add library plugin; remove WebRTC and camera-view).

## Tasks

### Task 1: `:stream-core` module and wire format
**Produces:** `StreamWriter(OutputStream).write(StreamMessage)`; `StreamReader(InputStream).read(): StreamMessage?` (null on clean end, `java.net.ProtocolException` on bad input); `StreamMessage.Config(width, height, rotationDegrees)`, `CodecConfig(data)`, `Frame(isKeyframe, presentationTimeUs, data)`.
- [x] Scaffold module (settings, root plugin, catalog, build file, manifest).
- [x] Write `StreamWireFormatTest`: round trip of each type; 1–3 byte fragmented reads; unknown type; length > 1 MiB; clean end → null; truncated header; truncated payload; version mismatch.
- [x] Run `./gradlew :stream-core:testDebugUnitTest` → fails (types missing).
- [x] Implement `StreamProtocol`, `StreamMessage`, `StreamWriter`, `StreamReader`.
- [x] Run tests → pass.

### Task 2: Pure policies
**Produces:** `FrameQueuePolicy(capacity, requestKeyframe: () -> Unit)` with `offer(StreamMessage)`, `poll(): StreamMessage?`, `take(): StreamMessage?` (blocks; null after `close()`), `close()`; `DeviceOrder.order(items, lastGoodAddress, address)`; `H264ParameterSets.split(ByteArray): Pair<ByteArray, ByteArray>?`.
- [x] Write `FrameQueuePolicyTest` (FIFO incl. config; overflow with non-keyframe clears, requests keyframe once, drops until keyframe; overflow with keyframe keeps it without request; config never dropped; close unblocks), `DeviceOrderTest`, `H264ParameterSetsTest` (3- and 4-byte start codes; missing PPS → null).
- [x] Run → fail. Implement. Run → pass.

### Task 3: Codecs and loopback test
**Produces:** `H264Encoder(width, height, listener)` with `inputSurface`, `requestKeyframe()`, `release()`, `Listener.onCodecConfig/onFrame/onError`; `H264Decoder(config, codecConfig, surface)` with `decode(frame): Boolean`, `release()`.
- [x] Write `CodecLoopbackTest` (hardware canvas → encoder → writer → bytes → reader → decoder → `ImageReader`; assert ≥1 image at encoded size with non-uniform luma).
- [x] Implement encoder and decoder.
- [x] Run `connectedDebugAndroidTest` on an API 36 emulator, then on an SDK 28 emulator → pass.

### Task 3b: YUV input for test mode (added after the Android 9 finding)
**Produces:** \`YuvConverter.argbToI420(IntArray, width, height): I420Frame\`, \`YuvConverter.writePlane(...)\`; \`H264Encoder(width, height, H264Encoder.Input, listener)\` with \`encode(I420Frame, presentationTimeUs)\` in \`Input.BUFFERS\` mode.
- [x] Write \`YuvConverterTest\` → fail. Implement \`YuvConverter\` → pass.
- [x] Split \`CodecLoopbackTest\` into a YUV-input test and a surface-input test (skipped when the surface size is wrong) → fail to compile.
- [x] Implement \`Input.BUFFERS\` in \`H264Encoder\`.
- [x] Run on the SDK 28 and API 36 emulators: YUV test passes on both; surface test passes on 36, skipped on 28.

### Task 3c: Camera via YUV buffers (added after the camera also crashed on Android 9)
**Produces:** \`YuvConverter.readPlane(ByteBuffer, width, height, rowStride, pixelStride): ByteArray\`; \`H264Encoder(width, height, listener)\` (buffer input only).
- [x] Write read-plane tests → fail. Implement → pass.
- [x] Remove the encoder's surface input and the surface loopback test.
- [x] Rewrite \`CameraSource\` on \`ImageAnalysis\`; run \`CameraSourceTest\` on both emulators.

### Task 4: Glasses app
**Consumes:** Tasks 1–3. **Produces:** status UI; `--ez test_frames true` sends PNGs.
- [x] Verify CameraX APIs used (`ResolutionSelector`, `SurfaceRequest`, `CameraInfo.getSensorRotationDegrees`) with javap.
- [x] Delete WebRTC/Wi-Fi files; add `BluetoothSender`, `StreamSource`, `CameraSource`, `TestFrameSource`; rewrite `MainActivity`, layout, strings, manifest, build file.
- [x] Build + lint (0 errors). Smoke on emulator: no paired devices → "Pair the phone in Bluetooth settings".

### Task 5: Phone app
**Consumes:** Tasks 1–3.
- [x] Delete WebRTC/Wi-Fi files; add `VideoSurfaceView`, `BluetoothReceiver`, `TestFramePlayer`; rewrite `MainActivity`, layout, manifest, build file.
- [x] Build + lint (0 errors). Smoke on emulator: `--ez test_frames true` shows the letterboxed PNG loop.

### Task 6: Final verification
- [x] Full build, all unit tests, lint on all modules; confirm no WebRTC classes or network permissions remain; record APK sizes.
- [x] Hand over the manual Bluetooth checklist from the spec.
