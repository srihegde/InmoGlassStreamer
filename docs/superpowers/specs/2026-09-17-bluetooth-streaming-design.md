# Bluetooth streaming between glasses and phone — design

**Date:** 2026-09-17
**Status:** Approved section by section in conversation. Amended 2026-09-17 during implementation:
both test mode and the camera feed raw YUV frames to the encoder, and the encoder's surface input
was removed (see *Encoder input*). Amended 2026-10-24: the wire format has message types 4–6, and
readers skip unknown types instead of rejecting them (see *Wire format*).

## Goal

Replace the Wi-Fi link between `glass-transmitter` and `phone-receiver` (WebRTC media over IP plus a
TCP signalling socket) with Bluetooth Classic for **both** the connection and the video, so the two
devices need no Wi-Fi network at all.

## Decisions

| Topic | Decision |
|---|---|
| What goes over Bluetooth | Everything: connection and video |
| How devices find each other | Pair once in Android's Bluetooth settings; the apps only use already-paired devices |
| Video quality priority | Smooth motion: target 320×240 at 30 fps |
| Video pipeline | H.264 with Android `MediaCodec`; WebRTC is removed from both apps |
| Glasses display | No camera preview; a status message instead |
| Phone display | Strictly video only; all status goes to logcat |
| Session lifetime | Tied to the app being on screen, on both devices |

## Constraints that shaped the design

- **WebRTC needs IP.** An RFCOMM socket is not an IP network, so WebRTC cannot carry the video.
- **Throughput.** Bluetooth Classic RFCOMM gives roughly 1–2 Mbps in practice, and it fluctuates.
- **Glasses run SDK 28.** BLE L2CAP sockets (`listenUsingL2capChannel`) need SDK 29, so RFCOMM is the
  practical transport.
- **Testing.** Emulators cannot use Bluetooth with a physical phone, so the Bluetooth link itself
  can only be verified on real hardware.

## Architecture

Three Gradle modules:

### `:stream-core` (new Android library, minSdk 28)

Everything both ends must agree on, in one copy so the apps cannot drift apart.

| Component | Responsibility |
|---|---|
| `StreamProtocol` | Service UUID, service name, protocol version, payload size limit |
| `StreamMessage` | Sealed type: `Config`, `CodecConfig`, `Frame` |
| `StreamWriter` | Writes messages to an `OutputStream` |
| `StreamReader` | Reads messages from an `InputStream`; returns `null` on a clean end of stream; throws `ProtocolException` on bad input |
| `H264Encoder` | Wraps `MediaCodec` encoding of raw YUV frames; reports codec config and frames; supports keyframe requests |
| `YuvConverter` | Pure: converts ARGB pixels to I420 (BT.601); reads camera planes and writes encoder buffers, honouring strides |
| `H264Decoder` | Wraps `MediaCodec` decoding onto an output `Surface` |
| `FrameQueuePolicy` | Pure backpressure logic (see *Keeping it live*) |
| `DeviceOrder` | Pure logic: orders paired devices with the last successful one first |

### `:glass-transmitter` (minSdk 28)

| Component | Responsibility |
|---|---|
| `MainActivity` | Full-screen status message; permissions; starts and stops the session with `onStart`/`onStop`; reads the `test_frames` flag |
| `BluetoothSender` | Connect loop over paired devices; remembers the last good device; writer thread draining the frame queue; reports state for the status message |
| `CameraSource` | CameraX `ImageAnalysis` delivering YUV frames, copied into `I420Frame`s for the encoder |
| `TestFrameSource` | Converts the bundled PNGs to YUV frames and hands them to the encoder in place of the camera |

### `:phone-receiver` (minSdk 31)

| Component | Responsibility |
|---|---|
| `MainActivity` | Black full-screen layout holding the video view; permissions; starts and stops listening with `onStart`/`onStop`; reads the `test_frames` flag |
| `VideoSurfaceView` | `SurfaceView` that measures itself to the video's aspect ratio and is centred (letterboxed) |
| `BluetoothReceiver` | Listens on the service UUID; serves one glasses connection at a time; reader thread feeds the decoder |
| `TestFramePlayer` | Draws the bundled PNGs onto the video view, 500 ms each, looping. In test mode the phone does not listen for Bluetooth |

### Removed

- WebRTC dependency (`io.github.webrtc-sdk:android`) from both apps and the version catalog.
- `WebRtcClient`, `WebRtcReceiver`, `SignalingClient`, `SignalingServer`, both `SignalingMessages`.
- `Nv21Converter` and `Nv21ConverterTest`.
- `AssetFrameSource` (replaced by `TestFrameSource`) and `FramePlayer` (replaced by `TestFramePlayer`).
- The `host` and `port` launch extras.
- The CameraX `PreviewView` on the glasses, and `camera-view`.
- `INTERNET` and `ACCESS_NETWORK_STATE` permissions in both apps.

Both APKs are expected to shrink from about 60 MB to a few MB.

## Data flow

### Glasses

1. On launch: check permissions, then try each paired device for the service UUID, last good device
   first, retrying every 3 s. Status: **"Waiting for phone…"**
2. On connect: start the camera (or test source) and the encoder. Status:
   **"● Capturing video — sending to {phone name}"** (test mode: **"● Sending test images to {phone name}"**).
3. Send `Config`, then `CodecConfig` once the encoder emits it, then `Frame` messages.
4. On disconnect: stop the camera and release the encoder, then return to step 1. The camera never
   runs while no phone is receiving.

### Phone

1. On launch: check `BLUETOOTH_CONNECT`, ask Android to turn Bluetooth on if it is off, then listen.
2. On connect: read `Config` and `CodecConfig`, keeping the latest of each, and resize the video view
   to the `Config` aspect ratio. Once the video surface exists, configure the decoder from them. Until
   it exists, incoming frames are discarded.
3. The decoder always starts from a keyframe: after configuring, non-keyframes are discarded until
   the next keyframe (at most 1 s away). Each decoded frame is rendered immediately; timestamps are
   not used for pacing.
4. On disconnect or error: release the decoder, clear the view, and listen again.

## Encoder settings

- Resolution: request 320×240 (4:3) through CameraX's `ResolutionSelector`. The encoder is configured
  to the size CameraX actually delivers (the first analysis frame's size), which may be the closest
  supported size.
- 30 fps, about 400 kbps, keyframe interval 1 s, H.264 Baseline profile (no B-frames).
- Rotation: taken from the frame's `imageInfo.rotationDegrees` and sent in `Config`.
- In test mode there is no camera, so the encoder is configured at exactly 320×240 with rotation 0.
  Each PNG is scaled to fit, letterboxed on black and converted to YUV once; frames are submitted at
  30 fps and the image changes every 500 ms, so the encoder sees the same cadence as the camera.

### Encoder input

Test mode does **not** draw onto the encoder's surface. On the Android 9 (SDK 28) emulator, the
surface returned by `createInputSurface()` (and by `createPersistentInputSurface()`) never reports its
size, so a canvas drawing onto it gets 1×1 pictures and the software encoder's process aborts
(`Check failed: (src.width() & 1) == 0`). Test mode therefore submits YUV frames through the encoder's
input buffers, which involves no surface. Frames are written contiguously as planar I420
(`COLOR_FormatYUV420Planar`) or, failing that, semi-planar NV12 (`COLOR_FormatYUV420SemiPlanar`),
whichever the encoder lists; only if it lists neither are they written through `getInputImage`
(`COLOR_FormatYUV420Flexible`). On the Android 9 emulator, writes through `getInputImage` reached the
encoder only intermittently (3 of 5 test runs passed), while contiguous planar writes passed 5 of 5.
If the encoder has no free input buffer when a frame arrives, the newest frame replaces the waiting
one. The camera was later found to hit the same crash when CameraX rendered into the encoder's surface
on that emulator, so the camera also uses buffer input: CameraX `ImageAnalysis` (320×240 target,
keep-only-latest) delivers `YUV_420_888` images whose planes are copied, honouring row and pixel
strides, into an `I420Frame`. This costs one copy per frame (small at 320×240) instead of the
zero-copy surface path, and makes the camera path verifiable on the Android 9 emulator. The encoder
is created from the first frame's actual size, and `Config` carries that size and the image's
rotation. With no remaining user, the encoder's surface input was removed.

These values live as constants in `:stream-core` so they can be tuned in one place after hardware
testing.

## Wire format

Every message is a header followed by a payload. All integers are big-endian.

```
+--------+----------------+-----------------------+
| type   | payload length | payload               |
| 1 byte | 4 bytes (u32)  | `length` bytes        |
+--------+----------------+-----------------------+
```

| Type | Name | Payload |
|---|---|---|
| 1 | `Config` | protocol version (u8), width (u32), height (u32), rotation degrees (u32: 0, 90, 180 or 270) |
| 2 | `CodecConfig` | H.264 SPS/PPS bytes as emitted by the encoder with `BUFFER_FLAG_CODEC_CONFIG` |
| 3 | `Frame` | flags (u8, bit 0 = keyframe), presentation time in microseconds (i64), H.264 frame bytes |
| 4 | `CameraIntrinsics` | 37 bytes: fx, fy, cx, cy (f32); distortion model (u8: 0 = none, 1 = Brown–Conrady); k1, k2, p1, p2, k3 (f32, zero when model 0) |
| 5 | `CameraPose` | 37 bytes: timestamp µs (i64); px, py, pz (f32); qw, qx, qy, qz (f32); tracking (u8: 0 = lost, 1 = limited, 2 = good) |
| 6 | `SessionInfo` | 12 + n bytes: upX, upY, upZ (f32), then n bytes of UTF-8 description, n ≤ 256 |

> **Amendment 2026-10-24.** Types 4–6 were added for the room-reconstruction project
> (`2026-10-23-phone-reconstruction-design.md`, which fixes what they mean: intrinsics for the
> encoded image before display rotation; camera-to-world poses in metres with OpenCV camera axes,
> timestamped on the `Frame` clock; the world's up direction and a description of the source).
> Types 1–3 and `StreamProtocol.VERSION` (1) are unchanged, so `glass-transmitter` sends the same
> bytes as before. `StreamReader` now skips a message of an unknown type instead of throwing, so
> newer senders can add types; a `phone-receiver` built before this change still throws.

Reader rules:

- A payload length over 1 MiB or a malformed payload throws `ProtocolException`.
- A message of an unknown type within the length limit is skipped: its payload is read and
  discarded, and the reader returns the next message.
- For types 4–6, a malformed payload is any of: a wrong payload size; a non-finite float; fx or
  fy ≤ 0; a distortion model other than 0 or 1; a quaternion norm outside [0.99, 1.01]; a tracking
  value other than 0–2; an up-vector norm outside [0.99, 1.01]; a description that isn't valid UTF-8.
- `StreamWriter` throws `IllegalArgumentException` for a `SessionInfo` description over 256 bytes.
- End of stream exactly between messages returns `null` (clean close).
- End of stream partway through a message throws `ProtocolException` (truncated).
- `StreamReader` throws `ProtocolException` for a `Config` whose protocol version differs from
  `StreamProtocol.VERSION`; the phone logs both versions and closes the connection. This catches
  mismatched app builds.

A session is always `Config`, then `CodecConfig`, then a keyframe `Frame`, then further `Frame`s.
A sender of types 4–6 sends `CameraIntrinsics` after `Config` and before the first `Frame` (again if
they change), `SessionInfo` once after `Config`, and `CameraPose` messages in between as often as it
has poses.

## Keeping it live

`FrameQueuePolicy` sits between the encoder and the Bluetooth writer on the glasses:

- The queue holds at most **5 frames**.
- `Config` and `CodecConfig` are never dropped.
- If a frame arrives when the queue is full, the queued frames are discarded. If the arriving frame
  is a keyframe it is queued and nothing more happens; otherwise it is discarded too, the policy
  enters "awaiting keyframe", and asks the encoder for a keyframe.
- While awaiting a keyframe, non-keyframes are discarded; the next keyframe is queued and normal
  operation resumes.
- A keyframe is also requested immediately when a phone connects.

The effect is that the phone skips ahead to the present when Bluetooth falls behind, instead of
drifting further from real time.

## Bluetooth connection

- **Service:** fixed UUID and name in `StreamProtocol`.
- **Phone:** `BluetoothAdapter.listenUsingRfcommWithServiceRecord(name, uuid)`, a secure (encrypted)
  socket, which Android only permits between paired devices.
- **Glasses:** for each paired device in `DeviceOrder`, `createRfcommSocketToServiceRecord(uuid)` then
  `connect()`. The address of the last device that connected is stored in `SharedPreferences`, so it
  is tried first; this matters because a failed attempt against, say, headphones can take several
  seconds.
- One glasses connection at a time on the phone.

## Permissions

| | Glasses | Phone |
|---|---|---|
| Bluetooth | `BLUETOOTH` and `BLUETOOTH_ADMIN` with `maxSdkVersion="30"` (install-time on SDK 28); `BLUETOOTH_CONNECT` (runtime on SDK 31+) | `BLUETOOTH_CONNECT` (runtime) |
| Camera | `CAMERA` (runtime) | — |
| Unchanged | `RECORD_AUDIO` | — |
| Removed | `INTERNET`, `ACCESS_NETWORK_STATE` | `INTERNET`, `ACCESS_NETWORK_STATE` |

No scan, advertise or location permissions: neither side discovers unpaired devices.

## Status messages (glasses only)

Large white text, centred on black (black is transparent on see-through optics).

| State | Message |
|---|---|
| Looking for the phone | Waiting for phone… |
| A full pass over paired devices found no receiver (retries continue) | No paired phone is running the receiver |
| No paired devices at all | Pair the phone in Bluetooth settings |
| Streaming the camera | ● Capturing video — sending to {phone name} |
| Streaming test images | ● Sending test images to {phone name} |
| Bluetooth off (keeps checking) | Bluetooth is off |
| Camera permission refused | Camera permission needed |
| Bluetooth permission refused (SDK 31+) | Bluetooth permission needed |

The phone shows no text. Its states are logged, and the only things that can appear over the video
are Android's own permission and "Turn on Bluetooth?" dialogs.

## Error handling

One recovery path: close the connection and let the normal reconnect start a fresh session with a new
`Config`, `CodecConfig` and keyframe.

| Problem | Glasses | Phone |
|---|---|---|
| Connection drops | Stop camera and encoder; retry every 3 s | Release decoder; clear view; listen again |
| Encoder error (`CodecException`) | Log; close connection; reconnect | — |
| Decoder error or `ProtocolException` | — | Log; close connection; listen again |
| Receiver not running | Keep retrying; status message | — |
| Bluetooth turned off | Status message; keep checking | System dialog to turn it on |
| Permission refused | Status message; ask again next launch | Logged; ask again next launch |
| App leaves the screen | Close connection; stop camera | Close connection |

## Threading

- **Glasses:** connect loop on its own thread; encoder callbacks on a dedicated `HandlerThread`;
  a writer thread drains `FrameQueuePolicy`; status updates are posted to the main thread.
- **Phone:** one thread accepts connections and reads messages, feeding the decoder synchronously
  and rendering each output buffer immediately.

## Testing

### Automated

1. **Unit tests, `:stream-core` message format:** round trip of every message type; messages
   delivered in small fragments; unknown type skipped (amended 2026-10-24; it was rejected);
   over-limit length and malformed types 4–6 rejected; golden bytes shared with the Python tools;
   clean close versus truncated message; protocol version mismatch.
2. **Unit tests, `FrameQueuePolicy`:** overflow discards the backlog and requests a keyframe; frames
   are dropped until a keyframe; config messages are never dropped.
3. **Unit tests, `DeviceOrder`:** last good device first; order is stable when there is none.
4. **Unit tests, `YuvConverter`:** BT.601 values for white, black and red; per-block chroma averaging;
   plane sizes; odd sizes rejected; row padding and semi-planar interleaving when writing planes.
5. **Instrumented loopback tests, `:stream-core`:** frames → encoder → messages → in-memory pipe →
   reader → decoder → `ImageReader`; asserts decoded frames arrive with non-blank content. No Bluetooth
   involved. Must pass on the **Android 9 (SDK 28) emulator** and a current emulator.
6. **Instrumented camera test, `:glass-transmitter`:** `CameraSource` on an emulator camera produces
   encoded frames that decode to images with real content.
7. Both apps build; lint reports 0 errors at the modules' `minSdk`.

### Manual, on the glasses and a phone

1. Pair the glasses and phone in Settings.
2. Open the receiver on the phone, then the transmitter on the glasses: the glasses show
   "● Capturing video — sending to …" and video appears on the phone within about 2 s.
3. Close the phone app: the glasses return to "Waiting for phone…" and the camera stops. Reopen it:
   video resumes.
4. Turn Bluetooth off and on again on the glasses: it recovers without intervention.
5. Launch the glasses with `--ez test_frames true`: the phone shows the PNG loop.
6. After a minute of streaming, wave a hand in front of the glasses camera: the phone is still close
   to real time.

## Out of scope

Audio; more than one receiver; streaming in the background; falling back to Wi-Fi; a camera preview on
the glasses; BLE; connecting to unpaired devices.

## Risks

- **Real throughput on the glasses** may be below 400 kbps. The backlog dropping keeps the view live,
  but motion may be choppier; the bitrate constant is the tuning knob.
- **Hardware encoder behaviour varies.** Some encoders round the resolution, ignore the bitrate mode,
  or respond slowly to keyframe requests. The loopback test catches configuration failures on
  emulators; the glasses' own encoder is only checked in manual testing.
- **Rotation.** `MediaFormat.KEY_ROTATION` is not honoured by every decoder. If the video appears
  sideways on the phone during manual testing, the fallback is to render through a `TextureView`
  with a rotation transform.
- **Camera sizes.** If the glasses' camera cannot deliver 320×240, the closest size is used, with the
  same bitrate.
