# Project 1: room reconstruction on the phone, fed by simulated glasses — design

**Date:** 2026-10-23
**Status:** Draft, written after the brainstorming conversation. It has been through a
builder review; the open question (larger rooms) is answered. Waiting for the user's approval.

## Why this exists

The glasses-to-phone video link works: `glass-transmitter` streams H.264 over Bluetooth to
`phone-receiver`. The bigger goal is a smart-glasses app that builds a 3D model of a room on the
phone and sends it back to the Inmo Air 2, where the wearer sees it registered to the real room.

That goal is split into three projects, done in this order:

| Project | What it delivers | Needs the glasses? |
|---|---|---|
| **P1 (this document)** | The phone builds a room model from a stream that looks exactly like what the glasses will send: video, camera poses and lens data. The model grows on screen while you capture. | No: a recorded dataset is replayed from the Mac over USB |
| P2 | The real glasses send that stream: camera video, the Inmo SDK's 6-DoF pose, lens calibration, and a "video is being recorded" message on the glasses | Yes |
| P3 | The finished model goes back to the glasses and is shown in AR, registered to the room | Yes |

The user has no glasses right now and asked to **see the phone reconstruction first**. P1 is
built so that P2 only has to replace the source of the stream, and P3 only has to send the
finished model on.

### The milestones, updated

The original eight milestones still hold. This is how they map onto the projects.

| # | Milestone | Where |
|---|---|---|
| 1 | Capture video | P1: simulated by dataset replay. P2: glasses camera |
| 2 | Estimate the camera pose on the glasses | P1: dataset ground truth, optionally with simulated drift. P2: Inmo SDK pose |
| 3 | Stream video, poses and lens data | P1: Mac → USB → phone. P2: glasses → Bluetooth → phone |
| 4 | Monocular depth per keyframe (Metric3D small) | P1, phone |
| 5 | Align depth scale to triangulated points using the metric poses | P1, phone |
| 6 | Fuse into a TSDF volume | P1, phone |
| 6b | Extract a point cloud and show it growing; save it | P1, phone (added) |
| 7 | Stream the model back to the glasses | P3 |
| 8 | Display the model in AR on the glasses | P3 |

## What success looks like for P1

1. On the Pixel 8a, with a recording replaying from the Mac, you press **Start** and watch the
   room's point cloud grow, with the camera's path drawn through it. **Pause**, **Resume** and
   **Stop** work. After Stop, the model is saved as a PLY file.
2. The model is **metric** and sits in the **stream's world frame**, the frame the poses use.
   P3 depends on this: on the glasses, that frame is the one the AR display uses.
3. On the TUM office recording, the model is good enough to recognise the room: walls are flat
   and in the right place, and furniture is recognisable. It is also **measured** against the
   dataset's reference geometry, so changes can be shown to help or hurt. Larger rooms are
   tested after P1 (decided by the user).
4. `glass-transmitter`'s code is unchanged, and the existing glasses-to-phone video link still
   works.

## Goals, non-goals and anti-goals

**Goals**
- Geometry quality and robustness come first. Speed only has to be good enough to watch the
  model grow during a capture. Optimisation comes later, if it's needed.
- One room at a time, from a small office to a large classroom or auditorium.
- Everything heavy runs on the phone. The Mac only plays the recording.
- The stream format is the contract that P2 and P3 build on.

**Non-goals for P1**
- Real glasses, the recording notice on the glasses, Inmo SDK pose, camera calibration (all P2).
- Sending the model to the glasses, AR display (P3). The Done screen shows **Send to glasses**,
  greyed out.
- Correcting the poses. P1 trusts the poses it receives: no loop closure, no pose refinement.
- Meshes. The output is a coloured point cloud.
- Multiple rooms, outdoor scenes, reopening old models in the app.
- Performance work beyond "watchable".

**Anti-goals: things that would make P1 a failure even if it runs**
- Any change to `glass-transmitter`'s code.
- A pipeline that only works because the input is a dataset. The phone must never use the
  dataset's depth images, and it must tolerate imperfect poses, because the glasses won't
  provide either.
- A model that looks plausible but has the wrong scale or sits in the wrong place. P3 needs it
  metric and in the poses' world frame.
- A UI that stutters or freezes while fusion runs.
- Losing a capture silently. A crash, a dropped input or a failed save must never throw away
  a model without saying so.

## Decisions

"You" means decided by the user in conversation. "My call" means Claude decided it, and it is
open to change.

| Topic | Decision | Who |
|---|---|---|
| Where reconstruction runs | On the phone (depth, scale alignment, fusion) | You |
| Phone | Pixel 8a | You |
| Fixed hardware | Only the Inmo Air 2. Every tool and library is chosen on merit | You |
| Controls | Settings before capture; Start, Pause, Resume, Stop at runtime; all on the phone | You |
| What the phone shows | The model growing during capture | You |
| Room scale | One room, from small office to classroom or auditorium | You |
| Priority | Geometry quality and robustness over speed | You |
| Glasses for now | Simulated | You |
| Order | P1 first, then P2, then P3 | You |
| P1 input | A recorded dataset replayed from the Mac over USB. It needs no `glass-transmitter` changes, and it comes with ground-truth poses and reference geometry to measure against | My call, using your rule |
| Phone layout | **C**: full-screen model with the camera path and a small camera inset | You |
| Screen states and settings | As in the walkthrough you approved (see *Phone app*) | You |
| Output | Coloured point cloud | My call (you suggested it; both were allowed) |
| Depth model | Metric3D v2 ViT-Small through **LiteRT** (the TFLite runtime). Start from an existing LiteRT export, verified here | My call, from your list |
| Scale alignment | Triangulate sparse feature points between keyframes using the received metric poses, then scale each depth map to them. This combines both options in milestone 5 | My call |
| Fusion | TSDF with voxel hashing, in portable C++ on the CPU, multi-threaded. GPU (OpenCL or Vulkan) only if measured too slow | My call |
| Dataset | TUM RGB-D `fr3/long_office_household` | My call |
| When P1 is done | Once it works and is measured on the office recording. Larger rooms are tested later | You |
| New app | A new module, `phone-reconstruction`. `phone-receiver` stays as it is, as the video-only receiver | My call |
| Protocol changes | New message types are added to `stream-core`. Existing messages and the protocol version stay unchanged | My call |
| Saving | Auto-save as PLY plus a JSON sidecar, on by default | My call, shown in the walkthrough |

## Constraints

**Hardware and platform (surveyed over adb)**
- Pixel 8a: Tensor G3, Mali-G715 GPU, 7.4 GB RAM.
  - Vulkan 1.4 compute and GLES 3.2 are available.
  - OpenCL is loadable by apps: `libOpenCL.so` and `libOpenCL-pixel.so` are listed in
    `/vendor/etc/public.libraries.txt`.
  - The Edge TPU libraries are listed there too, but whether LiteRT can use them on this
    chip is unproven (see *Risks*).
- `phone-receiver` uses minSdk 31. `stream-core` uses minSdk 28 and targets Java 1.8, because
  the glasses run SDK 28. AGP 9.4, compileSdk 37.

**Inmo Air 2 facts that shape P1's contract (used in P2 and P3)**
- `ArServiceSession.getPose()` gives a 6-DoF pose in a world frame: position, plus a quaternion
  in w, x, y, z order. The rate and timestamp clock are undocumented, and there is no loop
  closure.
- The RGB camera opens with `Camera.open(0)`. Its intrinsics and its offset from the tracked
  head are unknown until P2 calibrates them.
- The glasses are weak (2 GB RAM, quad-core 1.8 GHz), so all reconstruction stays on the phone.
- Bluetooth Classic gives roughly 1–2 Mbps, so video quality over Bluetooth will be lower than
  over USB.

**`glass-transmitter` must not change.** `stream-core` can change only in ways that leave the
glasses app building and behaving as it does now.

**Mac tooling found on this machine (2026-10-23)**
- Homebrew Python 3.14, CMake and Java 17 work.
- Homebrew `ffmpeg` is **broken**: it fails to load `libx265.215.dylib`. It needs
  `brew upgrade ffmpeg` (or reinstalling `x265` and `ffmpeg`) before the converter can
  encode video.
- The Android SDK has **no NDK and no CMake** installed. Install both with the SDK Manager.
- Node.js is not installed. Nothing here needs it.

## How it fits together

```
 Mac                                    Pixel 8a, app "phone-reconstruction"
 ───                                    ────────────────────────────────────
 TUM dataset ─► converter ─► .stream    TCP 127.0.0.1:<port> ◄── adb forward ◄── replay tool
 (RGB, ground-truth poses,  file of                │
  calibration)              stream-core            ▼
                            messages       StreamReader ─► H.264 decode ─► RGB frames ─► camera inset
                                                   │                            │
                                                   ▼                            ▼
                                            pose buffer ──► pose at frame time ─► keyframe selector
                                                                                │  (only while Capturing)
                                                                                ▼
                                          depth (Metric3D, LiteRT) ─► clean edges ─► scale alignment
                                                                                │
                                                                                ▼
                                            TSDF fusion (C++) ─► point cloud ─► 3D viewer (layout C)
                                                                                │
                                                                            on Stop ─► PLY + JSON
```

## Stream additions (`stream-core`)

The wire format stays as specified in `2026-09-17-bluetooth-streaming-design.md`: a 1-byte
type, a 4-byte big-endian length, then the payload. P1 adds three message types. Their meaning
is fixed here because P2 and P3 depend on it. Their byte layouts are left to the builder, who
should follow the existing style.

| Type | Message | Contents | When it's sent |
|---|---|---|---|
| 4 | `CameraIntrinsics` | fx, fy, cx, cy in pixels, for the encoded image size in `Config` (before display rotation); a distortion model (none, or Brown–Conrady k1 k2 p1 p2 k3) | After `Config`, before the first frame; again if it changes |
| 5 | `CameraPose` | timestamp in µs, on the **same clock as `Frame.presentationTimeUs`**; position in metres; orientation as a unit quaternion (w, x, y, z); tracking state (good, limited, lost) | As often as the source has poses, independent of the frame rate |
| 6 | `SessionInfo` | The world frame's up direction (a unit vector); a short description of the source, such as "TUM fr3/long_office_household" | Once, after `Config` |

**Pose convention.** A pose is **camera-to-world**. The world frame is right-handed, in metres.
The camera axes follow OpenCV: x right, y down, z forward. The sender converts to this
convention: the converter in P1, the glasses in P2.

**Compatibility**
- `StreamProtocol.VERSION` stays at 1, because no existing message changes. A rebuilt
  `glass-transmitter` sends exactly the bytes it sends today.
- `StreamReader` changes from throwing on an unknown type to **skipping it** (its length is
  known) and logging it. Newer senders can then add messages without breaking readers.
  The deployed `phone-receiver` build still throws, which is fine because nothing new talks
  to it.
- A stream with no poses or no intrinsics, such as today's glasses, still shows video in the
  new app. Start stays disabled, with the reason given (see *Error handling*).

**Recording files.** A `.stream` file is simply the messages exactly as they go over the wire,
back to back. The replay tool paces itself by the timestamps inside `Frame` and `CameraPose`.
One format then serves the wire, the dataset recordings and, later, recordings of real glasses
sessions.

**Golden bytes.** A checked-in file of example messages is written by the Kotlin tests and read
by the Python tests, so the two implementations of the format cannot drift apart.

## Mac side: `tools/replay/` (Python)

| Tool | What it does |
|---|---|
| `convert_tum.py` | Reads a TUM RGB-D sequence and writes a `.stream` file. **Video:** resizes if asked and encodes H.264 with ffmpeg (no B-frames, keyframe every second, as the glasses do). **Poses:** sends the ground-truth poses at their own rate, converted to the pose convention, with timestamps relative to the first frame. **Other messages:** `Config` (rotation 0), `CameraIntrinsics` (TUM fr3: fx 535.4, fy 539.2, cx 320.1, cy 247.6, already undistorted) and `SessionInfo`. **Options:** resolution, bitrate and frame rate, so glasses-like streams (320×240 at 400 kbps) can be compared against 640×480; simulated pose drift and tracking dropouts (see *Evaluation*). |
| `replay.py` | Runs `adb forward`, connects to the phone, and streams a `.stream` file in real time. Options: `--speed`, `--loop`. It closes the connection at the end. |
| `evaluate.py` | Compares a saved model with reference geometry (see *Evaluation*) |

- Datasets and `.stream` files live outside git, or in git-ignored folders.
- TUM RGB-D is CC BY 4.0. Credit it in the README.
- Converting the TUM ground truth to the pose convention needs two things. First, reorder the
  quaternion: TUM writes qx qy qz qw. Second, find the world's up direction. TUM's ground truth
  describes the colour camera's optical centre, so it is already in OpenCV camera axes.
  The builder picks how to find the up direction, for example by averaging the cameras'
  −y axes over the sequence.

## Phone app: `phone-reconstruction` (new module)

- Kotlin UI and pipeline control; C++ (NDK, CMake) for fusion and point extraction.
- minSdk 31, arm64-v8a only. That ABI covers the Pixel 8a and Apple Silicon emulators.
- Its own application ID, so it installs alongside `phone-receiver`.

### Input

- The app listens on a TCP port bound to **127.0.0.1 only**, so it is reachable through
  `adb forward` but not over Wi-Fi. The Mac connects in the glasses' role.
- Input sits behind an interface, so P2 can add a Bluetooth input next to it.
  `BluetoothReceiver` in `phone-receiver` shows the pattern.
- **Decoding:** H.264 decodes to images the CPU and GPU can read. The existing `H264Decoder`
  only renders to a `Surface`, so it needs an image-output variant.
- **Pose at frame time:** a buffer holds the timestamped poses. The pose for a frame is
  interpolated at the frame's timestamp: linear for position, slerp for rotation. A frame with
  no pose close enough on both sides, or with a lost tracking state, is never used as a keyframe.
- **Camera inset:** the inset shows every decoded frame whenever input is connected, in Ready,
  Capturing and Done. While Paused it freezes on the last frame, dimmed, as in the mockup.
- **Image frame:** the pipeline works in the encoded image, the one `CameraIntrinsics`
  describes. `Config`'s rotation only affects how the inset is displayed. If the intrinsics
  carry distortion, frames are undistorted before depth. TUM has none, but P2's camera will
  (my call).
- **Permission:** the app needs `INTERNET` to open the TCP socket, even though it only listens
  on 127.0.0.1.

### Reconstruction pipeline (runs only while Capturing)

**1. Keyframe selection**
- A frame becomes a candidate when the camera has moved or turned enough since the last
  keyframe, and the image isn't badly blurred. The builder sets the thresholds.
- One worker thread runs steps 2–5 for one keyframe at a time. When it is free, it takes the
  newest candidate. Incoming video never waits for the pipeline.
- Skipped candidates are counted in the session log.

**2. Depth: Metric3D v2 ViT-Small on LiteRT**
- **Starting model:** the community export
  [`mlboydaisuke/Metric3D-v2-LiteRT`](https://huggingface.co/mlboydaisuke/Metric3D-v2-LiteRT).
  - ViT-S, 448×448 input, FP16, 78 MB, output is metric depth.
  - Licensed BSD-2-Clause (Metric3D), with the DINOv2 backbone under Apache-2.0.
  - Its card reports full GPU residency and about 44 ms on a Pixel 8a. That is a claim to
    verify, not a fact.
- **Focal length is where metric depth usually goes wrong.** Metric3D predicts depth for a
  canonical camera (focal 1000). The output must be rescaled by the real focal length *after*
  any crop, pad or resize: fx × (448 / side used) / 1000. The builder chooses padding (keeps
  the full view) or cropping (loses the sides).
- **"Depth model runs on":** the options are Automatic, GPU, Accelerator and CPU.
  - **Automatic** tries the accelerator, then the GPU, then the CPU. On first run it checks each
    choice's output against the CPU on a bundled test image, and keeps the fastest one that
    matches.
- **Model file:** 78 MB is too big for git. A fetch script downloads it into the app's assets
  and checks its SHA-256. The build fails with a clear message if the file is missing.
- **Fallbacks, if verification fails**
  - Export Metric3D ourselves with LiteRT's PyTorch converter. That also allows a larger input
    size, if quality needs it and speed allows.
  - Depth Anything V2 Small with metric fine-tuning. Check the licence of the exact checkpoint.

**3. Depth clean-up**
- Remove "flying pixels" at depth edges, where monocular depth smears foreground into
  background.
- Drop depth outside the room preset's range, and nearer than about 0.3 m.

**4. Scale alignment**
- Choose an earlier keyframe with enough baseline and overlap.
- Detect and match ORB features (OpenCV). Reject matches that disagree with the **known**
  relative pose.
- Triangulate the matches using the known metric poses. Keep points with enough parallax and
  low reprojection error.
- The keyframe's scale is the median ratio of triangulated depth to predicted depth, over at
  least a minimum number of points.
- The scale actually applied is a robust running estimate over recent keyframes. It falls back
  to that running estimate when a keyframe has too few points, and to 1.0 before there is any
  estimate.
- **Scale only, no shift**, because Metric3D is already metric. The alignment corrects its
  remaining error.
- A developer switch turns alignment off, to measure how much it helps.

**5. Fusion (C++)**
- A TSDF with voxel hashing: blocks of 8³ voxels in a hash map, allocated along the rays of each
  depth map. Each voxel stores signed distance, weight and colour.
- Voxel size and depth range come from the room preset.
- Weights should trust near depth more than far depth. The builder chooses the weighting, the
  truncation distance and the memory budget.
- Builds and is unit-tested on the Mac, as well as on the phone.

**6. Point extraction**
- After each fusion step, extract surface points at the TSDF's zero crossings, only in the
  blocks that changed. Each point has a position, colour and normal.
- Points need a minimum weight (enough observations), so one bad depth map doesn't add
  floating noise.
- The viewer gets a fresh snapshot without blocking fusion.

### Room-size presets

The room-size presets are my call. Values can be overridden in Settings, as the walkthrough
showed.

| Preset | Point spacing (voxel size) | Depth range |
|---|---|---|
| Office | 2 cm | up to 5 m |
| Classroom (default) | 2 cm | up to 8 m |
| Auditorium | 4 cm | up to 12 m |

A rough estimate puts each preset's model at about 100–200 MB at most. If a capture reaches the
memory budget, the model stops growing and the app says so. It keeps what it has, and Stop still
saves.

### Screens (layout C)

The full-screen 3D view shows the point cloud on a faint grid.
- **Camera:** the camera path is a blue line and the current camera is a frustum.
- **Inset:** a small camera inset sits in the top-left corner. Tapping it swaps the inset and
  the model.
- **Navigation:** drag to rotate, pinch to zoom. Until you touch the view, it keeps the whole
  model framed; double-tap returns to that framing.
- **Top bar:** a status chip on the left and the settings gear on the right.
- **Stats:** a stats line above the buttons.

The mockups are in `.superpowers/brainstorm/mockups/phone-states.html`.

| State | What you see | Buttons |
|---|---|---|
| **Ready** | Empty grid; "Press Start to build a model of the room."; an input banner such as "Input: Mac recording over USB · connected" | **Start**, enabled only when the input is connected and sends poses and intrinsics. Gear enabled |
| **Capturing** | Red chip "Capturing 0:42"; the cloud grows; path and frustum; live inset; "86 keyframes · 412 k points" | **Pause**, **Stop**. Gear disabled |
| **Paused** | Amber chip; model and inset frozen and dimmed. Incoming frames are ignored | **Resume** (adds to the same model), **Stop**. Gear disabled |
| **Done** | Green chip "Done · 1:58"; the full model and path; "Saved on the phone as room-2026-10-23-1432.ply" | **Send to glasses** (greyed out until P3), **New capture** (clears the model and returns to Ready) |

**Settings sheet:** opens from the gear; locked during Capturing and Paused.

| Setting | Options |
|---|---|
| Input | Mac recording over USB. Glasses over Bluetooth is listed but disabled until P2 (my call) |
| Room size | Office, Classroom, Auditorium |
| Detail | Point spacing; set by room size, can be overridden |
| Depth range | Set by room size, can be overridden |
| Depth model runs on | Automatic, GPU, Accelerator, CPU |
| Save each model | On or Off. When Off, Done shows a **Save** button instead of the saved-file line (my call) |

The app stores settings and reuses them on the next launch.

**Developer launch extras.** These follow the existing `test_frames` pattern and do not appear
in the UI.
- `autostart`: capture starts at the first frame that has a pose, and stops automatically when
  the input closes. It also makes keyframe selection queue every candidate in order instead of
  taking the newest one, so the same recording always gives the same keyframes. If the queue
  grows too long, replay at a slower `--speed`. Evaluation runs need this so they are
  repeatable (my call).
- A switch to turn scale alignment off.
- A switch to save each keyframe's depth map for evaluation.

### Saved files

Files go to the app's own external storage, `Android/data/<app id>/files/models/`, so no storage
permission is needed. They come off the phone with `adb pull`.

- **`room-YYYY-MM-DD-HHMM.ply`**: binary little-endian PLY. Each point has x y z (metres, world
  frame), nx ny nz and red green blue. It opens in MeshLab, CloudCompare and Open3D.
- **`room-YYYY-MM-DD-HHMM.json`**:
  - settings and the source description;
  - intrinsics and the world's up direction;
  - keyframe timestamps and poses;
  - the scale applied per keyframe;
  - stage timings and app version.

  P3 uses the frame information in it to place the model; `evaluate.py` uses the rest.

## Error handling

| Situation | What happens |
|---|---|
| No input connected | Start disabled. The banner says it's waiting and names the replay command |
| Input has video but no poses or intrinsics (for example, today's glasses) | The video shows in the inset. Start disabled with "This input doesn't send camera poses" |
| Input lost during a capture | Capture keeps its model. The chip shows "Input lost". Capture carries on when input returns (same world frame assumed). Stop still saves. With `autostart`, the input closing means Stop |
| Tracking lost or limited in a pose | Those frames are not used as keyframes. Shown in the chip if it lasts more than a couple of seconds |
| Depth model fails on the chosen processor | Automatic falls back to the next processor and logs it. An explicit choice shows an error and suggests Automatic |
| Memory budget reached | The model stops growing; the message says to Stop and save |
| App goes to the background during a capture | The capture pauses. Coming back shows Paused |
| Save fails | Done shows the error and a **Retry** button. The model stays in memory until New capture |
| The process is killed | An unsaved model is lost. Accepted for P1 |

## Threading

**Threads**
- One input thread reads the socket.
- The decoder runs on its own thread.
- One pipeline worker runs depth, alignment and fusion. The C++ fusion uses several threads
  inside each step.
- A GL render thread draws the view.

**Shared state**
- The pipeline publishes point snapshots and the path, double-buffered, to the renderer.
- The UI only reads state and sends commands: start, pause, resume, stop.
- The session state machine is plain Kotlin with no Android dependencies, so it can be
  unit-tested.

## Evaluation

TUM provides ground-truth poses and Kinect depth, so the work can be measured on the Mac
(`evaluate.py`).

**Reference geometry**
- Fuse the Kinect depth with the ground-truth poses into a reference point cloud, using an
  independent tool such as Open3D, not our own fusion code.

**Metrics for each run**
- **Accuracy:** median and 90th-percentile distance from our points to the reference.
- **Completeness:** the share of the reference within 5 cm of our points.
- **Depth error** per keyframe (AbsRel and δ<1.25) against Kinect depth, before and after
  scale alignment. This needs the developer switch that saves depth maps.

**Comparisons to run once and report**
1. Scale alignment on versus off.
2. 640×480 versus glasses-like 320×240 at 400 kbps. This tells P2 what it needs from Bluetooth.
3. Ground-truth poses versus poses with simulated drift (for example, 1% of distance travelled)
   and short tracking dropouts. This shows how much the model degrades with Inmo-like poses.

**Targets**
- The first full run sets the baseline. Later changes must not make it worse.
- A provisional bar for the office sequence (my call, revisit after the first measurement):
  median accuracy under 5 cm and completeness over 70% at 5 cm.
- The bar is **measured and reported, not must-pass**. When the baseline and the three
  comparisons are done, the builder reports them to the user. If the model misses the bar, the
  user decides whether to spend time on quality (larger depth input, the fallback models,
  different weighting and filtering) before moving on (my call).

**Datasets**
- **P1 is tested only on TUM `fr3/long_office_household` (office scale).** The user decided
  that P1 is done once it works and is measured on this recording.
- **Classroom and auditorium scale are tested later**, not in P1, for example by recording a
  real classroom or lecture hall with the glasses in P2.
  - The Classroom and Auditorium presets still ship in P1, but untested.
  - ScanNet remains an option for true-geometry numbers on larger rooms; it needs the user
    to accept its terms.

## Testing

**JVM unit tests**
- New message round trips and golden bytes; skipping unknown types.
- Pose interpolation.
- Keyframe selection.
- The session state machine.
- The scale estimator, on synthetic points with known scale and outliers.
- Preset mapping.
- The PLY writer.

**C++ tests on the Mac (CMake host build)**
- Fusing synthetic depth maps of planes and boxes from known poses gives points within
  tolerance of the true surfaces.
- Block allocation and hashing.
- Extraction only touching changed blocks.
- The flying-pixel filter.

**Python tests**
- Converter output matches the golden bytes.
- The TUM pose conversion, against hand-checked frames.

**Instrumented tests on the Pixel 8a**
- The depth model runs on each available processor and matches the CPU within tolerance.
- The decoder produces correct RGB images for a known stream.

**Manual, on the Pixel 8a**
- Replay TUM over USB and walk through every state and setting.
- Check that the saved PLY opens.
- Run the evaluation comparisons.

**Regression**
- `glass-transmitter` and `phone-receiver` still build, and their existing tests pass.

## Suggested build order

The builder can reorder, but this shows the phone reconstruction as early as possible.

1. **Spike.**
   - Run the Metric3D LiteRT file on the Pixel 8a on each processor; time it.
   - Check its metric depth against Kinect depth on a few TUM frames.
   - Decide the model, input size and default processor.
2. **Stream and replay.** New messages, converter, replay tool, and the new app showing the
   inset and the camera path from received poses.
3. **First model.** Depth and fusion with ground-truth poses, without alignment. The cloud
   grows on screen.
4. **Quality.** Depth clean-up, scale alignment, evaluation tools and baseline numbers.
5. **Finish.** All states and settings, saving, error handling, and the drift and bitrate
   comparisons.

## Risks

| Risk | Mitigation |
|---|---|
| The Metric3D export is wrong, slow or inaccurate on device | The spike comes first. Fallbacks: our own export, then Depth Anything V2 |
| Focal-length handling gives the wrong metric scale | Check against Kinect depth in the spike; scale alignment corrects what's left |
| Monocular depth errors blur or double surfaces | Edge clean-up, scale alignment, distance-based weights, a minimum observation count; measured each run |
| Real Inmo poses drift (no loop closure), doubling walls in big rooms | P1 measures this with simulated drift. Correcting poses (for example, aligning each depth map to the model) is future work if needed |
| Bluetooth bandwidth limits P2's video quality | P1 measures quality at glasses-like bitrates |
| Large rooms: depth accuracy falls off beyond about 8 m; few public large-room datasets | The Auditorium preset uses coarser voxels and down-weights far depth. Larger rooms are tested after P1 |
| LiteRT can't use the Edge TPU on Tensor G3 | GPU is the expected default; Automatic handles it |
| Mac tooling: broken ffmpeg; no NDK or CMake in the SDK; Open3D may lack Python 3.14 wheels | Fix ffmpeg with Homebrew; install NDK and CMake with the SDK Manager; use a Python 3.12 virtual environment for evaluation if needed |

## Left to the builder

- Byte layouts of the new messages.
- The TCP port.
- Keyframe thresholds.
- TSDF details: truncation, weighting, block size, memory budget.
- Extraction thresholds.
- ORB and triangulation parameters.
- Pad versus crop for the depth model.
- How the viewer is drawn (GLES 3 is the natural fit).
- How the decoder hands images to the pipeline.
- How evaluation tooling and Python environments are managed.
- Names of internal classes.
