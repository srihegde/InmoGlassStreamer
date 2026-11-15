# Project 2: live capture from the Inmo Air 2, phone-side tracking, and logging — design

**Date:** 2026-10-30
**Status:** Draft. It has been through a builder review; the open question (GPL or permissive tracking code) is answered: ORB-SLAM3, GPL accepted. Waiting for the user's approval.
**Builds on:** `2026-10-23-phone-reconstruction-design.md` (project 1) and `2026-09-17-bluetooth-streaming-design.md` (the glasses→phone link).

## Why this exists

Project 1 builds a room model on the Pixel 8a from a dataset recording replayed from the Mac. Project 2 makes it work from the real glasses. The wearer walks through an office space, which can be anything from a cubicle to a classroom or auditorium. The glasses stream what they see to the phone, and the phone builds the model live.

Project 2 is also the start of an experiment platform. Later, the user will run experiments that vary:
- **communication load:** resolution, frame rate, bitrate, keyframe interval;
- **recording duration**, which the user grouped with communication load ("network settings" in their words);
- **reconstruction settings** from project 1.

Those experiments measure streaming performance (Part A) and reconstruction quality (Part B), and project 3 adds AR registration metrics. **The experiments and their analysis come later.** Project 2 must capture and log everything they will need.

## What the glasses can and can't do (spike, 2026-10-30)

A throwaway test app ran on the user's glasses (model `Air2`, serial `YM00DEC8P06379`). Its measurements shaped this design.

**The device**
- Android 9 (SDK 28), **32-bit only** (`armeabi-v7a`).
- Unisoc UWS6151: 4 cores (3× Cortex-A55, 1× Cortex-A75), 2 GB RAM with about 1.4 GB available.
- Display 640×400 at 160 dpi.
- 23 GB of the 27 GB storage is free, but the user wants nothing saved on the glasses.

**Camera 0, colour**
- 3264×2448 sensor, 3.256 mm lens, about 70° horizontal field of view.
- YUV outputs include 1280×720 and 640×480.
- Frame-rate ranges up to 30–30. The spike measured a steady 30 fps (33.33 ms apart).
- A frame reaches the app about 25 ms after its sensor timestamp.
- Timestamps use the `REALTIME` source, the same clock as `SystemClock.elapsedRealtimeNanos()`.

**Camera 1, monochrome fisheye, 640×480**
- This is the camera Inmo's head tracking (`com.arglasses.arservice`, VIO) uses.
- The tracking service logs its own calibration for it: fx 239.28, fy 238.31, cx 325.57, cy 237.76, equidistant model with k1..k4 = 0.003968, 0.063974, −0.060613, 0.010603.

**The two cameras can't run at the same time**
- The camera HAL treats them as conflicting devices.
- Opening camera 0 evicts the tracking service from camera 1. Logcat says: `evicting conflicting client for camera ID 1`. Inmo's poses then freeze.
- So **Inmo tracking can't run while we capture colour video**.

**Inmo tracking, running alone**
- About 140 pose updates per second.
- `ArServiceSession.getPose()` is a binder call taking about 1 ms (p99 9.5 ms).
- It returns 7 floats in the order **px, py, pz, qx, qy, qz, qw** (the quaternion has w *last*), with **no timestamp**.
- SDK: `com.inmo:inmo_arsdk:0.0.1` from Inmo's Gitee Maven repository. It isn't needed in project 2, but project 3 will need it.

**Motion sensors**
- Accelerometer, gyroscope and magnetometer, rated up to 1000 Hz. The spike got about 470 Hz when asking for 2.5 ms.
- Event timestamps are on the same `elapsedRealtime` clock as camera frames.

**Shared device:** other people's apps are installed on these glasses. Nothing in this project may touch them.

**Tracking comes back for the next user.** In the spike, a capture took camera 1 away from the tracking service. The next app session that started tracking (spike run 2) got camera 1 back and tracked normally, because the service reopens the camera whenever a session is created. So our captures only interrupt an app that is using Inmo tracking *at the same moment*, which on glasses worn by one person at a time means nothing else is running. No recovery step is needed. Whether *our own* session's tracking resumes after we release camera 0 matters only for project 3 and is checked there.

## Decisions

"You" means the user decided it in conversation. "My call" means Claude decided it, and it is open to change.

| Topic | Decision | Who |
|---|---|---|
| Capture source | Colour camera 0 plus the glasses' motion sensors (IMU). Inmo's tracking stays off during capture | You |
| Head pose during capture | Computed on the phone by visual-inertial odometry (VIO) from the glasses' video and IMU | You |
| Storage on the glasses | None. Anything the glasses measure is sent to the phone | You |
| Logging | A phone setting, **off by default**. When on, the phone saves everything for each capture: the raw stream, sensor data, timestamps, timing and KPI data from both devices | You |
| Part A | Build the logging now; the experiments come later | You |
| Part B and project 3 | Log the data their KPIs need now; evaluate later. Part B KPIs are scored only on pre-recorded datasets with ground truth | You |
| "Network settings" | Recording duration, grouped with communication load | You |
| Part B dataset | OpenLORIS-Scene, office sequences (colour, IMU, motion-capture ground truth, depth) | My call (you asked me to pick) |
| Link | Stays Bluetooth Classic RFCOMM, as built | My call |
| Return channel | The phone sends control, settings and clock pings to the glasses over the same socket | My call |
| Clock agreement | Ping exchange; glasses times are converted to phone time when analysed | My call |
| Stream settings | Chosen on the phone (controls live on the phone, from project 1) and sent to the glasses at Start | My call |
| When the glasses' camera runs | Only while the phone is Capturing or Paused. The recording message shows exactly while the camera runs | My call |
| Calibration | A one-time Mac tool. Its result lives on the phone, keyed by glasses and resolution | My call |
| "Record only" captures | When Logging is on, Start can also run a capture that only streams and logs: no tracking, no model, no calibration needed. It's used for calibration recordings and for link-only experiments at settings not yet calibrated | My call |
| VIO library | **ORB-SLAM3** (monocular-inertial mode), GPL-3.0 | You |
| Licence | GPL is acceptable. `phone-reconstruction` becomes GPL-3.0 once it links ORB-SLAM3; the rest of the repo stays MIT | You |

## Goals, non-goals and anti-goals

**Goals**
- A live room model on the phone from the real glasses, with the project 1 screen, settings and saving.
- One-time calibration of the glasses' colour camera: lens, its pose relative to the IMU, and the time offset between them.
- A recording message on the glasses while they capture.
- Complete, cross-device-alignable logging for Part A, Part B and project 3. It is switchable and costs nothing when off.
- Replays still work. Recorded glasses sessions can be replayed later through the same path, so reconstruction settings can be compared on the same walk.

**Non-goals**
- Running the experiments, and the KPI analysis tools. A small tool that checks a log is complete and readable is in scope.
- Project 3: sending the model to the glasses, AR display, registration to Inmo's tracking frame.
- Using Inmo's tracking during capture.
- Wi-Fi or other links.
- Loop closure. It's welcome if the chosen VIO library has it, but not required.

**Anti-goals: things that would make project 2 a failure even if it runs**
- Anything written to the glasses' storage.
- Logging that is on by default, or that slows capture or reconstruction when it's off.
- Logs that can't be lined up across the two devices: missing clock-sync data, run IDs or settings.
- Timestamps reconstructed after the fact instead of taken at the moment the event happens.
- Breaking project 1's replay path or its tests.
- Touching the other apps on the shared glasses.

## Constraints

- **Bluetooth Classic gives roughly 1–2 Mbps.** Video, IMU and stats share it, and the return channel is small.
- **The glasses are weak.**
  - H.264 encoding at 640×480 and 30 fps must fit alongside camera and IMU handling.
  - The glasses app stays Kotlin with no native code, because of the 32-bit-only ABI.
- **The phone already spends about 0.68 s per keyframe** on depth, alignment and fusion (project 1, Pixel GPU). VIO must keep up with the camera frame rate on the CPU alongside that.
- **`stream-core` stays backward compatible.**
  - Existing message layouts don't change. New message types are added; readers already skip unknown types.
  - `glass-transmitter` may now change: the project 1 freeze on it is lifted for project 2.
- **Glasses battery and temperature** limit long captures. They are logged, not managed.

## How it fits together

```
 Glasses (glass-transmitter)                              Phone (phone-reconstruction)
 ─────────────────────────                                ────────────────────────────
 Camera 0 ─► H.264 encoder ─┐                     ┌─► H.264 decode ─► frames ─┬─► VIO ─► poses ─┐
 Gyro + accel ─► IMU batches├─► uplink (RFCOMM) ──┤                           └──────────────────┴─► project 1 pipeline
 Timings + glasses stats ───┘                     ├─► clock sync, link stats
                                                  └─► run logger (if logging on): raw stream + logs ─► phone storage
 Status / "● Recording" ◄─── downlink: Start/Pause/Stop + settings, clock pings ◄── session controller
```

## Stream additions (`stream-core`)

The framing stays as before: a type byte, a 4-byte big-endian length, then the payload. The new messages' *meaning* is fixed here, because project 3 and the analysis tools depend on it. Their byte layouts are left to the builder, who follows the existing style and the golden-bytes pattern shared with Python.

**Uplink (glasses → phone)**

| Message | Contents |
|---|---|
| `DeviceInfo` | Glasses model, a stable device ID (not the serial if a permission is needed; e.g. `ANDROID_ID` or the Bluetooth address), app version, camera ID, the capture resolution and frame rate actually configured, IMU rates actually achieved |
| `Frame` (existing) | `presentationTimeUs` = the camera **sensor timestamp** on the glasses' `elapsedRealtime` clock, in µs |
| `ImuBatch` | A batch of gyro and accelerometer samples. Each sample has its sensor timestamp (glasses clock) and its type. Batches are sent often enough that VIO isn't starved (my call: about every 10–20 ms) |
| `FrameTiming` | For each frame, keyed by its pts: sensor timestamp, arrival in the app, encoder input, encoder output, enqueued for sending, write started (its own bytes began), write finished (the flush of the batch it was sent in returned: the glasses write queued messages in batches), all glasses clock, encoded size, keyframe flag |
| `GlassesStats` | About once per second: CPU use (total and app), app memory, temperature, battery level and charging state, send-queue depth, frames dropped by the queue policy, bytes sent, encoder target and achieved bitrate |
| `ClockPong` | Reply to a ping: the ping's ID and phone time, plus the glasses' receive and send times |

**Downlink (phone → glasses)**

| Message | Contents |
|---|---|
| `StartCapture` | Run ID, and stream settings: resolution, frame rate, bitrate, keyframe interval, IMU rate |
| `PauseCapture` / `ResumeCapture` / `StopCapture` | The run ID |
| `ClockPing` | Ping ID and phone send time |

**Rules**
- Clock pings run whenever connected: frequent for the first seconds, then about once per second (my call).
- The phone's offset estimate uses the lowest-round-trip samples. Every sample is logged so analysis can redo it.
- Today's `glass-transmitter` build sends none of the new messages. The phone must still accept it: video only, no IMU, so no tracking and Start stays disabled, as in project 1's "no poses" case.

## Glasses app (`glass-transmitter`, extended)

**Capture**
- Uses Camera2 or CameraX on camera 0, at the resolution and frame rate from `StartCapture`.
- It never opens camera 1, and the app doesn't use the Inmo SDK in project 2.
- The existing YUV-buffer H.264 encoder takes the bitrate and keyframe interval from the settings.

**IMU**
- Gyro and accelerometer listeners at the requested rate (default about 400 Hz), batched into `ImuBatch` messages.

**Timing and stats**
- Every timestamp in `FrameTiming` is taken at the moment the event happens.
- `GlassesStats` comes from `/proc` and the Android battery and thermal APIs.

**Link**
- The existing `BluetoothSender` gains a reader thread for the downlink.
- The camera and IMU run only between Start and Stop. Between captures the link stays up for clock pings and status.

**Display, which is the whole UI**

| State | Shows |
|---|---|
| Capturing | A red dot and "Recording 0:42" |
| Paused | An amber dot and "Paused 0:42" |
| Between captures | Connection status, e.g. "Connected to Pixel 8a", "Looking for the phone…" |

The text is large and high-contrast for the 640×400 display. The exact copy is my call.

**Storage:** nothing is written: no files, no databases, no caches beyond what Android does itself.

**Test frames:** the existing `test_frames` mode keeps working.

## Phone app (`phone-reconstruction`, extended)

**Input**
- A Bluetooth input sits next to the TCP replay input, behind the existing `StreamInput` interface.
- The settings sheet's Input row enables "Glasses over Bluetooth" and keeps "Mac recording over USB".
- The project 1 final review noted that the accept/serve loop should be shared rather than copied.

**Session control**
- Start, Pause and Stop on the phone also send `StartCapture`, `PauseCapture`/`ResumeCapture` and `StopCapture` to the glasses.
- A normal capture can start only when all of these hold:
  - the glasses are connected;
  - calibration exists for these glasses at the chosen resolution;
  - the depth model is ready.
- **Record only:** with Logging on, the phone also offers a capture that only streams and logs. It needs only the glasses connected. Tracking, depth, fusion and the model are skipped, and Done shows the saved log folder instead of a model. This is how the first calibration recording is made, and how link-only experiments run at settings that aren't calibrated yet. How it's offered on screen (a second button, or a mode in Settings) is the builder's choice; it must be impossible to pick by accident when Logging is off.
- While the glasses' camera warms up and VIO initialises, the screen says so.

**Calibration store**
- Holds calibration files keyed by glasses device ID and resolution.
- A calibration contains: intrinsics, distortion, camera-to-IMU rotation and translation, time offset, IMU noise figures, and a quality figure.
- The calibration tool puts it on the phone with `adb`, and it is shown in Settings.
- It supplies intrinsics and distortion to project 1's undistortion and depth path, and the full calibration to VIO.

**Tracking (VIO)**
- Consumes the decoded frames (luma) and IMU samples, all on the glasses' clock, plus the calibration.
- Produces camera-to-world poses in the OpenCV camera convention and metres, with a gravity-aligned world and arbitrary yaw and origin, plus a tracking state.
- These feed project 1's `PoseBuffer` in place of the dataset's poses. Everything downstream is unchanged: keyframes, depth, scale alignment, fusion, viewer, saving.
- Tracking states map onto project 1's existing "Tracking lost" handling.
- **Tracking loss uses ORB-SLAM3's relocalisation.**
  - When tracking is lost, fusion pauses and the screen says "Tracking lost: look back at somewhere you've already scanned". After a new map or a reset, where fusion can't resume, it says "Tracking lost: press Stop to save" (see *Error handling*).
  - If ORB-SLAM3 relocalises into the same map, poses are in the same world frame again and fusion resumes.
  - If ORB-SLAM3 starts a new map instead (its multi-map behaviour), fusion stays paused unless the new map is merged back into the original; the user can Stop and save at any time. Fusing a second, unaligned map into the same model is out of scope (my call).

**Stream settings, new in the settings sheet**

| Setting | Options |
|---|---|
| Resolution | 320×240, 640×480 (default), 1280×720 |
| Frame rate | 15, 24, 30 (default) |
| Bitrate | Default 1 Mbps (changed from 1.5 Mbps on 2026-10-31 after measuring the glasses' Bluetooth link: 30 fps at 1 Mbps, frame drops at 1.5 Mbps) |
| Keyframe interval | Default 1 s |
| Logging | Off by default |

All of these are locked during capture like the other settings. The option values are my call.

**Run logger, active only when Logging is on**

One folder per capture under the app's external files, next to the saved models. It holds:

| File | Contents |
|---|---|
| `run.json` | Run ID; start and end times; every setting (stream and reconstruction); `DeviceInfo`; the calibration used; app versions; a clock-sync summary |
| `stream.bin` | Every received message exactly as it arrived, in project 1's `.stream` format, so a glasses session can be replayed with `replay.py` |
| Phone timing log | For every frame and keyframe: received, decoded, given to VIO, pose produced, chosen as keyframe, depth done, aligned, fused, shown (phone clock) |
| Link log | About once per second, both directions: bytes, messages, frames received, inter-arrival gaps (for jitter and stalls), decoder starvation, reconnects and failures with their reasons |
| Clock-sync log | Every ping round trip |
| Poses log | Every VIO pose with its frame pts and tracking state |
| Model-update log | Each fused keyframe: time, points added, total points |
| Utilization log | About once per second: phone CPU (app and total), app memory, and thermal status. GPU and NPU use wherever Android exposes them without root; where it doesn't, record that |

**Logger behaviour**
- Writes on a background thread through a bounded queue. If it falls behind, it drops entries and counts the drops in the log rather than slowing capture.
- If storage runs low, it stops logging with a message; capture continues.
- With Logging off, none of this runs.
- The model's PLY and JSON are saved as in project 1, controlled by "Save each model".

## Calibration (one-time, `tools/calibration/`)

1. The user turns Logging on and makes a **Record only** capture of about a minute, pointing the glasses at a ChArUco board, printed or shown on the laptop screen. The capture should include rotations about all three axes. This happens once per resolution that will be used.
2. The tool reads `stream.bin`, decodes the frames, detects the board with OpenCV, and solves:
   - the intrinsics and distortion, reporting reprojection error (my call: target under 0.5 px);
   - the camera-to-IMU rotation and time offset, by matching the gyro's angular velocity with the rotation seen in the video;
   - the camera-to-IMU translation, estimated if well constrained, otherwise measured roughly and stated as such.
3. **IMU noise.** ORB-SLAM3 also needs the gyroscope's and accelerometer's noise and drift figures. A second Record only capture with the glasses lying still for a few minutes gives them (an Allan-variance estimate). Until that's done, conservative default values are used and marked as defaults in the calibration file (my call).
4. It writes a calibration file and installs it on the phone.

The phone needs no capture-time calibration features beyond Logging. If the glasses aren't calibrated yet, Start says so.

## Datasets and replay

- **TUM RGB-D (project 1)** works as before, with the dataset's ground-truth poses. It has no IMU, so it can't test VIO.
- **OpenLORIS-Scene office**
  - A new converter writes `.stream` files with colour video, `ImuBatch` messages and `CameraIntrinsics`, using the dataset's own calibration.
  - Ground-truth poses go into the sidecar for evaluation, not into the stream, so the phone's VIO runs as with the glasses.
  - An option also streams the ground-truth poses instead, for reconstruction-only comparisons.
  - The download needs a form on the dataset's website (user action). Its image and ground-truth timestamps differ slightly; the converter keeps both raw.
- **Recorded glasses sessions** (`stream.bin`) replay from the Mac through the same input, so the same walk can be re-run with different reconstruction settings.

## Which logged data serves which KPI

| KPI (when evaluated) | Logged in project 2 |
|---|---|
| **Part A** throughput, uplink and downlink | Link log on the phone (both directions); bytes sent in `GlassesStats` |
| Latency | Glasses timestamps in `FrameTiming` plus phone timing log, joined through the clock-sync log; ping round-trip times |
| Failures | Reconnects and failures in the link log; gaps in frame pts; queue drops in `GlassesStats` |
| Stalls, jitter | Inter-arrival gaps and decoder starvation (link log); frame pts sequence |
| Bitrate | Target and achieved bitrate (`GlassesStats`); encoded frame sizes (`FrameTiming`) |
| Encode quality | Encoder settings and frame sizes by type. A full-reference measure (PSNR/SSIM) needs uncompressed frames, which the glasses don't keep; how to measure it is left to the experiments phase (see *Risks*) |
| **Part B** frame–IMU/pose sync error | Raw sensor timestamps for frames and IMU; the calibration's time offset; the VIO's own time-offset estimate if the library reports one |
| Geometric accuracy, metric scale error | Saved PLY; per-keyframe scales; project 1's evaluation tools (dataset runs) |
| Pose accuracy | Poses log compared with dataset ground truth (OpenLORIS) |
| **Project 3 and general** registration error, drift | Poses log with timestamps; the model's world frame (the display side comes in project 3) |
| Update frequency | Model-update log (the glasses side comes in project 3) |
| CPU, GPU, NPU, memory | Utilization log (phone) and `GlassesStats` (glasses) |

## Error handling

| Situation | What happens |
|---|---|
| Glasses not connected | Start disabled; the banner says so |
| Glasses connected, no calibration for this resolution | Normal Start disabled: "Calibrate these glasses at 640×480 first". Record only stays available when Logging is on |
| Old `glass-transmitter` build (no IMU) | Video only; Start disabled: "These glasses don't send motion data" |
| Bluetooth drops during capture | As in project 1: "Input lost", the model is kept. The glasses stop their camera and show status. On reconnect the phone resends `StartCapture`; VIO re-initialises, so the rule for a tracking reset applies |
| VIO loses tracking or re-initialises | Fusion stops; "Tracking lost: press Stop to save" |
| Glasses camera fails to open | The glasses report it; the phone shows "The glasses' camera didn't start" and stays in Ready. If another app holds the camera, Android's eviction rules apply |
| Logging falls behind | Entries dropped and counted; capture unaffected |
| Phone storage low while logging | Logging stops with a message; capture continues |

## Testing

**JVM tests**
- New messages: round trips, rejections, golden bytes shared with the Python mirror.
- The clock-offset estimator on synthetic pings with asymmetric delays.
- The logger: formats, bounded queue and drop counting, low storage, nothing written when off.
- Settings defaults; the calibration store; session control sending the right downlink messages.

**Python tests**
- The OpenLORIS converter.
- The calibration tool: synthetic board images with known intrinsics; gyro and visual rotation alignment on synthetic data with a known offset.
- A log-validator that checks a run folder is complete and consistent.

**VIO accuracy**
- Absolute and relative trajectory error against OpenLORIS ground truth, as part of picking the library and as a regression check.
- Real time on the Pixel alongside the project 1 pipeline.

**On the devices**
- Glasses: camera, encoder and IMU at each stream setting, with achieved rates recorded.
- The recording message.
- The link to the Pixel, with clock sync converging.
- An end-to-end capture of a real room with Logging on, then replaying its `stream.bin` from the Mac.

**Regression:** project 1's tests and replay keep passing; `phone-receiver` still builds. (It no longer gets video from the glasses: the new `glass-transmitter` only starts its camera on a `StartCapture`, which Part A's `phone-receiver` never sends. Part A's measurements now come from `phone-reconstruction`'s run logs, with Record only.)

## Suggested build order

1. **ORB-SLAM3 spike.** Build it for Android arm64 and the Mac (without its Pangolin viewer). Run monocular-inertial mode on a converted OpenLORIS office sequence: accuracy against ground truth, and speed on the Pixel alongside the project 1 pipeline. If it can't be made to work in real time, stop and report before porting another library.
2. **Stream additions:** return channel, clock sync, golden bytes.
3. **Glasses app:** camera 0 and IMU on Start, settings, timing and stats, display states.
4. **Phone:** Bluetooth input, session control, calibration store, VIO integration, settings.
5. **Calibration tool,** then calibrate these glasses at 640×480 (and the other resolutions).
6. **Run logger and the Logging switch;** log validator.
7. **OpenLORIS converter** and the Part B replay path.
8. **End-to-end** on the glasses and the Pixel, and a replay of a recorded glasses session.

## Risks

| Risk | Mitigation |
|---|---|
| ORB-SLAM3 on Android is a large port (Eigen, OpenCV, bundled DBoW2/g2o/Sophus; no Pangolin), and must run in real time next to depth and fusion | The spike comes first and includes timing on the Pixel; ORB-SLAM3 has known community Android builds to learn from. If it fails, report before switching (OpenVINS and VINS-Fusion are the GPL fallbacks) |
| ORB-SLAM3's vocabulary file is large (the text version is about 145 MB) | Ship a binary-converted vocabulary or fetch it like the depth model (checksummed, not in git); measure the APK and startup cost in the spike |
| The colour camera is rolling-shutter with a consumer IMU, which hurts VIO accuracy | Calibration includes the time offset; log enough to diagnose; prefer a VIO that models rolling shutter if available |
| VIO needs motion to initialise | The screen says "Walk a few steps slowly to start tracking" until it's ready (changed on 2026-11-02 from "Move your head slowly to start tracking": pure head rotation cannot initialise monocular-inertial tracking, which needs the camera to translate). Capture procedure: walk or side-step slowly for 20–30 s at the start, and avoid head turns faster than about 60°/s until the model starts growing (tools/replay/CAPTURING.md) |
| Bluetooth bandwidth at higher settings | That's what the experiments will measure; settings include lower options |
| Glasses CPU or heat at 1280×720 and 30 fps | Logged in `GlassesStats`; the experiments will show the limits |
| Clocks drift apart during long captures | Continuous pings, all logged |
| No full-reference encode quality (no raw frames anywhere) | Log everything else. In the experiments phase, options include short calibration-style captures with a raw-frame side channel, or no-reference metrics |
| OpenLORIS access (form) and licence terms are unknown | User action; TUM-VI is a fallback for pose accuracy only (greyscale, no depth) |
| Shared glasses | Install under our own package; never touch other apps |

## Left to the builder

**How ORB-SLAM3 is built and integrated:**
- which ORB-SLAM3 version or fork, and how it's built with the NDK (OpenCV from the existing Android package, Eigen, its bundled DBoW2/g2o/Sophus, Boost serialization only if map saving is used);
- how frames and IMU samples are handed to it (JNI, threading), and its settings file generated from our calibration;
- whether its own loop closure stays on (it changes past poses; project 1's fusion uses each pose once, so a loop closure would not correct already-fused geometry — note what the builder chooses).

**Also left to the builder:**
- byte layouts of the new messages;
- IMU batch size;
- the clock-sync filter;
- `GlassesStats` sampling details;
- log file formats (CSV or NDJSON; one file per kind is fine);
- the ChArUco board size;
- encoder options beyond bitrate and keyframe interval;
- how the calibration file is installed (`adb push` into the app's files is fine);
- names of classes and files.
