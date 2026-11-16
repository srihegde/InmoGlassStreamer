# Inmo tracking check on the glasses (P3 Task 1, 2026-11-15)

Glasses: Inmo Air 2 `YM00DEC8P06379`, Android 9, `com.arglasses.arservice` versionName 1.0.1
(versionCode 101), service version string `1.0.230417.2006`.
Code: `glass-transmitter/.../ar/ArSessionPort.kt` (`ArSessionPort`, `InmoArSession`),
`glass-transmitter/.../ar/TrackingCheckLayer.kt` (debug-only check), `MainActivity` (intent extra
`debug_tracking_check`, key and touch logging under the tag `TrackingInput`). Session tools:
`tools/glasses/tracking_check_session.sh`, `tools/glasses/analyse_tracking_session.py`.
Logs: `.superpowers/sdd/2026-11-15-ar-model-display/session-logs/` (git-ignored).

**Verdict: GO.** All the brief's criteria are met: (a) passes, (b) passes (phone-driven capture),
(c) gives a clear up axis (+Y), and the user confirmed both Step 4 behaviours, with caveats ("yes but…",
"Yes mostly. But it is jittery…"). The caveats are recorded below with measurements. The table Tasks 7
and 8 read is at the end. Interactions use the right temple only, by the controller's ruling (the left temple
fires system actions).

    adb -s YM00DEC8P06379 shell am start -S -n com.example.glass_transmitter/.MainActivity --ez debug_tracking_check true

Sent again with `--activity-single-top` instead of `-S`, the running app closes its tracking session and
starts a new one (`onNewIntent`). The check never opens during a capture, and a debug capture never starts
while the check is open (both refuse and log a warning), because that combination crashes Inmo's service.

## The SDK

- `com.inmo:inmo_arsdk:0.0.1` resolves from `https://gitee.com/inmolens/inmo-ar-sdk/raw/master`
  (the raw URL redirects to a signed `raw.giteeusercontent.com` URL; Gradle follows it). Not vendored.
  AAR SHA-256 `8759d916ad4929c2b4aaac34d95ab3f6b9d506ef2c46c8bf2f749e23da1d5651`, 7,826 bytes,
  identical to the copy fetched on 2026-10-30.
- **Licence: none stated.** The POM has no `<licenses>`; the AAR holds only `classes.jar`, `R.txt`,
  `proguard.txt`, the manifest and `META-INF/com/android/build/gradle/aar-metadata.properties`; the Gitee
  repo `inmolens/inmo-ar-sdk` ("INMO AR sdk AAR") has no licence (Gitee API `license: null`, no
  `LICENSE` file). Inmo's sample app repo `inmolens/inmo-ar-sdk-sample` is Apache-2.0. The SDK's classes
  are compiled into our (MIT) glasses APK; their redistribution terms are unknown.
- What the bytecode does (`javap -c`):
  - `ArServiceSession(context)` calls `ArServiceUtil.isArServiceApkReady(context)` itself.
  - `isArServiceApkReady` returns `SERVICE_APK_STATUS_OK` (1) when the device has a camera, `Build.MODEL`
    is `Air2` or `Air3`, `com.arglasses.arservice` is installed and its versionCode ≥ 101. Otherwise it
    shows an androidx `AlertDialog` (Chinese text) with the context it was given, so pass an Activity.
    Other codes: 0 unknown, 2 not installed, 3 device not capable, 4 APK too old.
  - `create()` only calls `bindService(action com.arglasses.arservice.Start, package
    com.arglasses.arservice, BIND_AUTO_CREATE)` and returns its result. The connection is asynchronous
    (54–230 ms here). Until it connects, `getPose()` returns 7 zeros and `getViewMatrix()` /
    `getProjectionMatrix()` 16 zeros. On connection the SDK calls the service's start method.
  - Every getter swallows `RemoteException` and returns its zero array, so all zeros also means "service
    gone" (read from the bytecode; not seen happen).
  - `pause()` / `resume()` are binder calls and do nothing before the connection, so a `resume()` straight
    after `create()` (as in Inmo's sample, and here) is a no-op. `destroy()` is `unbindService`.
- After connecting, the first non-zero view matrix is briefly the identity; the check anchors its cube on
  the first view that is neither zero nor identity.

## 3(a) create() and the pose rate — PASS (glasses still on a desk)

`create()` returned true in every run. Nobody was wearing the glasses, so these are rates with the head
still; the human check of motion is in the guided session.

    06:56:45.709 D ContentValues: bindArService result = true
    06:56:45.709 I TrackingCheck: create() returned true
    06:56:45.763 D ContentValues: onServiceConnected:ComponentInfo{com.arglasses.arservice/com.arglasses.arservice.ArService}
    06:56:47.731 I TrackingCheck: stats fps=59.8 distinct=466 rate=316.2 polls=351.1 pose=[-0.00071,0.00035,0.00015,0.26029,-0.00145,-0.00039,0.96553] ...
    06:56:51.738 I TrackingCheck: stats fps=60.0 distinct=1752 rate=294.9 polls=325.9 ...
    06:56:58.790 I TrackingCheck: stats fps=59.8 distinct=3486 rate=253.4 polls=285.3 ...

- Over 19 s: distinct poses 260/s mean (149 min, first partial second; 333 max). Render 59–60 fps.
- The poller calls `getPose()` every ~1 ms plus the binder call: 255–370 polls/s. 86–88% of polls return
  a new pose, so the rate measured is close to the poll rate. Either the service predicts a pose per call
  or it updates faster than we poll; the spike's "about 140 per second" was a lower bound of the same kind.
  It passes ≥ 100/s with room either way.
- Still on the desk, the position wandered by under 3 mm over 19 s.

## 3(b) Tracking after a capture in the same process — PASS (in-process and phone-driven)

At first the phone (Pixel 8a `45221JEKB01860`) was not attached to this Mac, so the capture came from the app's
debug capture (`--ei debug_capture_seconds 30`), which runs the same `CaptureController` →
`Camera2Source` path on camera 0 as a phone-started capture, without the Bluetooth link.

**Variant 1 (the brief's order): capture, then the check.** One process (pid 11507) throughout.

    06:57:57.837 Start proc 11507:com.example.glass_transmitter ...
    06:58:27.976 I MainActivity: GlassesStats {...}; CAPTURING, sent so far: 865 frames, 1739 IMU batches
    06:58:28.724 I CaptureController: Capture debug-188081794 stopped
    06:58:33.937 START u0 {flg=0x30000000 ...} result:START_DELIVERED_TO_TOP
    06:58:33.972 I TrackingCheck: create() returned true
    06:58:35.995 I TrackingCheck: stats fps=59.9 distinct=455 rate=322.4 polls=360.4 ...
    06:58:46.022 I TrackingCheck: stats fps=57.9 distinct=3181 rate=244.7 polls=267.6 ...

Poses came back at 240–320/s, as before the capture.

**Variant 2: the check opened at the same moment as a capture** (`-S` with both extras) — this crashed
Inmo's service. See *Incident*. The session that was open during the capture froze (distinct stayed 2) and
did not recover after the capture stopped. A new session (new intent) connected, but camera 1 was broken by
then.

**Phone-driven run (after the glasses were restarted): PASS** (`check-b-phone-full.log`). The glasses app
ran normally (pid 2713). The phone app (`com.example.inmoglassstreamer.reconstruction`, "Input: Glasses
over Bluetooth · connected") ran Start → Stop. Camera 0 was open from 15:58:02 to 15:58:46; the phone
said "Done · 0:44" and saved `room-2026-11-15-1058.ply` (0 keyframes, since the glasses lay still). The
check opened only after the glasses reported the capture stopped and the camera closed:

    15:58:45.914 2713 I CaptureController: Capture 20261115-105810-af4f stopped
    15:58:46.265  332 I CameraService: disconnect: Disconnected client for camera 0 for PID 2713
    15:59:02.874 2713 I TrackingCheck: create() returned true
    15:59:04.905 2713 I TrackingCheck: stats fps=59.9 distinct=379 rate=270.8 polls=380.7 ...
    15:59:17.918 2713 I TrackingCheck: stats fps=59.8 distinct=3417 rate=236.3 polls=331.0 ...

Same process, poses at 217–271/s.

## 3(d) The projection matrix — width and height only set the aspect ratio

    projection w=640  h=400 near=0.05 far=50.0 m=[5.32037,0,0,0, 0,8.51259,0,0, 0,0,-1.00200,-1.00000, 0,0,-0.10010,0]
    projection w=1280 h=800 near=0.05 far=50.0 m=[5.32037,0,0,0, 0,8.51259,0,0, 0,0,-1.00200,-1.00000, 0,0,-0.10010,0]
    projection w=640  h=480 near=0.05 far=50.0 m=[6.38445, ... 8.51259 ...]
    projection w=400  h=640 near=0.05 far=50.0 m=[13.62015, ... 8.51259 ...]
    projection w=640  h=400 near=0.2  far=20.0 m=[5.32037, ... 8.51259, ..., -1.02020,-1.00000, ..., -0.40404,0]

- A standard symmetric OpenGL perspective, column-major: `m[5] = 8.51259` always (vertical field of view
  13.40°), `m[0] = m[5] × height / width` (21.29° horizontal at 640×400), `m[10] = −(f+n)/(f−n)`,
  `m[14] = −2fn/(f−n)`, `m[11] = −1`. No off-centre terms.
- So 640×400 and 1280×800 give the same matrix. Use `projection(640, 400, near, far)`.
- The values were identical in every run, so the matrix can be fetched once after the connection. It
  arrived 0.1–0.8 s after `create()`.

## The view matrix and the pose

- `getViewMatrix()` is a world-to-eye OpenGL view matrix (column-major; the eye looks down −z, y up).
  The projection's `m[11] = −1` confirms the −z convention. **Its world is Y-up** (3(c) below).
- **`getPose()` is the same pose in a Z-up convention**, world and body alike. Position = Rx(+90°)·eye,
  i.e. pose (x, y, z) = (eye x, −eye z, eye y). Rotation: R_q = Rx(90°)·R_cw·Rx(−90°), so the body axes are
  x right, y forward, z up, quaternion w last. Over the session's motion cues the two agree within 6 mm
  and 1.0° (median 0.1 mm); they're sampled at slightly different moments. Compared as if they shared
  one frame, they differ by up to 0.77 m and 71°.
- The accelerometer's axes are getPose()'s body axes: z reads +g with the head level (hold_still accel ≈
  (0, 0, +9.8)). The desk run's "+Z" came from assuming eye axes; with the right axes, the desk data also
  gives +Y.
- After connecting, the view is briefly all zeros, then the identity. In the first second it repeats a lot
  (32 of 57 frames in the phone-run session) and jumps once by 44.6° as the tracker initialises. So the
  check's cube got anchored on a not-yet-initialised view (at (0, 0, −1.2) exactly in the guided session).
  Fixed after the review (see the next section). **For Task 8:** don't anchor or preview against the
  first second of poses.

## Incident: Inmo's tracking service crashed and camera 1 stopped delivering frames

Variant 2 started a tracking session while the debug capture opened camera 0. `com.arglasses.arservice`
aborted twice, and Android showed its "Application Error" crash dialog on the glasses (dismissed with Back):

    06:59:00.253 F libc: Fatal signal 6 (SIGABRT) ... pid 11235 (asses.arservice)
    06:59:00.363 F DEBUG: Abort message: 'NDKCamera call failed with code: 0xffffd8e6, ACAMERA_ERROR_CAMERA_IN_USE'
    06:59:00.369 F DEBUG:     #02 pc 000215f7  /system/priv-app/INMO-ARService/lib/arm/libndk_camera.so (NDKCamera::NDKCamera()+322)
    06:59:02.628 F libc: Fatal signal 6 (SIGABRT) ... pid 11813 (asses.arservice)
    06:59:03.525 W ActivityManager: Scheduling restart of crashed service com.arglasses.arservice/.ArService in 1800000ms
    dumpsys media.camera: REJECT device 1 client ... Blocked by existing device 0 client for package com.example.glass_transmitter

So **the service aborts if it starts a session while camera 0 is open**. (The P2 spike saw the other
order: a capture started during tracking evicted camera 1 and froze the poses, without a crash.)

Since then the service (restarted by our bind, pid 11875) gets almost no frames from camera 1: about one
every 2 s (`Frames produced` 13 → 17 in 8 s, 5 → 8 in 6 s) against a requested 33 ms frame duration with
2.7 ms exposure, so it isn't darkness. The camera HAL logged `Camera 1: waitUntilDrainedLocked: Error
waiting for HAL to drain: Connection timed out`. The tracker logs `getOutputInfo timeout!` every second and
`Reset because image data is unsteady!` every ~2 s, and the pose's position sits at exactly 0,0,0, with
30–70 new poses every other second. It was still like this after 10 minutes, after stopping our app for 30 s,
and after opening and closing camera 0 again. Camera 0 works normally. Most likely the glasses need a
restart; that's for the user to decide on the shared device. **Resolved:** the user restarted the glasses,
and tracking was healthy again (220–250 poses/s through the guided session).

**For Task 8:** never start a tracking session while camera 0 is open, and don't let a capture start while
the viewer's session is open (or close the session first). A pose whose position is exactly 0,0,0 again and
again means the tracker is resetting.

## Guided session (2026-11-15, the user wearing the glasses)

Log: `session-logs/tracking-session-20261115-104347.log`, with `...-answers.txt` and `...-getevent.txt`.
The system's own log for the same period: `glasses-logcat-after-session.txt`. The health check read 66.8
poses/s at 8 s (start-up); after that every cue ran at 220–250/s (per-cue minimum 203/s, except one 114/s
second at the refocus). Render was 60 fps.

### Step 4 — the user's answers, verbatim

- Does the cube stay put in the room when you turn your head? **"yes but it stays at a fixed distance from the viewer"**
- Does the cube stay put in the room when you walk around it? **"Yes mostly. But it is jittery and sometimes goes out of the field of view"**

### 3(c) Which way is up — +Y

    eye's up while holding level:                         (+0.009, +1.000, -0.029)   1.7° from +Y
    rotation axis while turning (yaw):                    (-0.030, +0.995, -0.092)   5.5° from +Y
    accelerometer's up (IMU axes x right, y fwd, z up):   (+0.008, +1.000, -0.003)   0.5° from +Y
    yaw: largest swing of the eye's right 28.0°, up 2.9°, forward 27.9°
    nod: largest swing of the eye's right 2.1°, up 14.0°, forward 14.1°

The eye's up stayed fixed under yaw and its right stayed fixed under nod, as they should if world up is +Y.
Gravity is −Y in Inmo's view-matrix world: **INMO_UP = (0, 1, 0)**. In getPose()'s frame, up is +Z.
While walking, eye height stayed at 0.45–0.53 m above the tracking origin, with head bob. The user was
higher than at hold_still (0.01 m), probably standing up between cues, and lower again at the end.

### 3(e) Gestures → events

Every gesture that arrives comes as a key down and up together (one timestamp in getevent, repeat 0), at
the end of the gesture. No touch MotionEvents reached the app for any gesture, and the captured part of
getevent has no EV_ABS: in this mode the touchpads send only Inmo gesture keys, not the raw positions the
spec mentions. "System" means WindowManager logged the key; it logs every key it sees.

| Gesture | Right temple: KeyEvent (keyCode, scanCode, kernel key) | Left temple |
|---|---|---|
| One-finger tap | `KEYCODE_ENTER` (66, scan 659, `KEY_INMO_S_SCLICK_R`) | `KEYCODE_INMO_S_SCLICK_L` (314, scan 658) |
| Double tap | `KEYCODE_BACK` (4, scan 661, `KEY_INMO_S_DCLICK_R`) | Never reaches the app: the system opens Inmo's Control Center (`com.arglasses.controlcenter`, action `airglass.action.controll_center`), which takes focus (kernel `KEY_INMO_S_DCLICK_L`, scan 660) |
| Long press | `KEYCODE_INMO_S_LCLICK_R` (289, scan 663) | `KEYCODE_UNKNOWN` (0, scan 662): usable only by scanCode |
| Swipe forward (towards the eyes) | `KEYCODE_DPAD_RIGHT` (22, scan 672, `KEY_INMO_S_LTOR_R`) | `KEYCODE_VOLUME_UP` (24, scan 670). Passed on, the system raised the media volume (0→1→2 in the session) |
| Swipe back (towards the ear) | `KEYCODE_DPAD_LEFT` (21, scan 674, `KEY_INMO_S_RTOL_R`) | Nothing: the system saw no key |
| Swipe up | `KEYCODE_DPAD_UP` (19, scan 678, `KEY_INMO_S_DTOU_R`) | Nothing |
| Swipe down | `KEYCODE_DPAD_DOWN` (20, scan 676, `KEY_INMO_S_UTOD_R`) | Nothing |
| Two-finger long press | `KEYCODE_INMO_S_LCLICK_R` (289, scan 663), then 2.1 s later `KEYCODE_INMO_D_LCLICK_R` (290, scan 669) | Nothing |

- Cue 14 (left double tap) was the focus loss: at 15:49:35.549 the system started the Control Center
  (`START u0 {act=airglass.action.controll_center ...} from uid 1000`), paused our activity and took input
  focus at 15:49:36.473. The script brought the check back at 15:49:36.597.
- The left swipe back/up/down and the two-finger long press produced no key that the system saw. The
  getevent capture can't confirm what the kernel sent: it ran without a terminal, buffered 4 KiB, and lost
  everything after the left double tap (fixed: the script now runs it with `adb shell -tt`).
- Right double tap is `KEYCODE_BACK`, which by default finishes the activity. The check swallowed it while
  open; the viewer must too.
- A two-finger long press on the right first delivers the one-finger long press. A viewer that uses both
  will see the one-finger action first.
- **The controller's ruling (not the user's): use the right temple only for all interactions, since the
  left temple fires system actions.** The right temple gives a distinct event for all eight gestures.

### "Stays at a fixed distance from the viewer": world-locked, not head-locked

The cube is drawn from a fixed world point with each frame's view matrix, and the data show it behaved
world-locked:
- Turning (yaw): the eye-to-cube distance in the world stayed 1.49–1.53 m. A pure head turn doesn't change
  the distance to a fixed point. Meanwhile the cube moved up to 29.8° away from the gaze (median 12°), which
  is outside the display's 21.3° × 13.4° field of view. Head-locked content would have stayed at a fixed
  angle in view.
- Walking: the eye-to-cube distance varied 1.15–1.58 m as the user moved 0.98 m sideways and turned up to
  ~53° to keep the cube in view. The cube was up to 17.3° off the gaze, past the 10.6° half-width, which
  matches "sometimes goes out of the field of view". Head-locked content can't leave the view.
- So the remark most likely describes perceived depth: both eyes see the same image, focused at the
  optics' fixed distance, so the only depth cue is the cube's size (±16% over 1.15–1.58 m). Under pure
  head turns the distance really is constant.

### Where the gate session's cube was anchored (found in review, now fixed)

The check's identity guard compared exactly with 1 and 0. The service's init views were within float noise
of the identity, so they got through, and the cube was anchored at `[-0.00000,-0.00000,-1.20000]`: 1.2 m
ahead of the tracker's origin, not ahead of where the head pointed once tracking had started. The tracker
then jumped to the real pose. That doesn't change whether the cube was world-locked: it was fixed at a
world point either way, as the measurements above show. But it put the cube off to one side of where the
wearer started looking (at hold_still it was 1.52 m away), which plausibly explains part of "sometimes goes
out of the field of view". The guard now uses a tolerance (`isNearIdentity`, 1e-3) and anchors only after
1.5 s of uninterrupted real, changing views (`AnchorGate`, with JVM tests). The human session wasn't re-run
(controller ruling): the GO verdict doesn't depend on where the anchor was.

### "Jittery": measurements and likely cause

- Tracker noise is too small to see. With the glasses lying still (after the phone run), the view matrix
  changed between frames by 0.03 mm and 0.0014° on average, at most 0.14 mm and 0.010°, about 0.3 px at
  the display's ~30 px per degree (400 px over 13.40°). At hold_still on the head, the once-a-second
  samples stayed within 2 mm and 0.5°, which includes real head micro-motion.
- The view matrix sometimes repeats: 1.2% of frames still (10 of 841), 1.9% while handheld (25 of 1,322)
  were identical to the previous frame. During head motion that frame holds the cube to the head, and the
  next one jumps twice as far.
- `getViewMatrix()` is a binder call on the render thread taking up to 12–18 ms (the per-second maximum is
  typically 6–8 ms), against a 16.7 ms frame. A slow call makes the frame late and its pose older.
- Nothing predicts the pose: the view is read when drawing starts and shown at the next refresh or later,
  at least 16.7 ms on. At a 30°/s head turn that's ≥ 0.5° (≈ 15 px) of lag, which springs back when the
  head stops. Walking with head bob turns this into continuous wobble.
- In the handheld run single-frame steps reached 8.45 mm and 1.87°. Without ground truth, real motion
  can't be told from tracker corrections.

Likely cause: latency with no prediction, plus occasional repeated frames and slow binder calls on the
render thread, not sensor noise. Per-frame tracker corrections while walking weren't measured; the check
now logs per-frame steps (`frames=[repeats,steps,maxStepMm,meanStepMm,maxStepDeg,meanStepDeg,maxCallMs]`),
so a future session can. No threshold was set for any of this.

## Verdict: GO

Per the brief: (a) passes; (b) passes (in-process and phone-driven); (c) gives a clear up axis (+Y, three
estimates within 5.5°); and the user confirmed both behaviours: turning "yes but it stays at a fixed
distance from the viewer", walking "Yes mostly. But it is jittery and sometimes goes out of the field of
view". The caveats are reported above: the distance remark fits world-locked rendering, and the jitter
most likely comes from latency rather than tracking noise. Neither is a criterion failure. It's the user's
call if "mostly" should count against it.

## Table for Tasks 7 and 8

| Fact | Value |
|---|---|
| `INMO_UP` (view-matrix world) | `(0, 1, 0)`; gravity is −Y. getPose() world: up is +Z |
| Render with | `viewMatrix()` (Y-up world). `pose()` = the same pose in Z-up form: position = Rx(+90°)·eye, R_q = Rx(90°)·R_cw·Rx(−90°) |
| Projection | `projection(640, 400, near = 0.05 f, far = 50 f)`. Only the aspect ratio of width/height matters; fetch once after connecting (constant). Vertical FOV 13.40°, horizontal 21.29° |
| Tracking not ready | Getters return all zeros until connected (54–230 ms), then the identity briefly; the first second repeats and jumps (init) |
| Never | Start a session while camera 0 is open (arservice aborts), or start a capture while the viewer's session is open |
| Gesture → event (right temple only; controller ruling: the left temple fires system actions) | tap = `KEYCODE_ENTER` (66); double tap = `KEYCODE_BACK` (4), consume it; long press = keyCode 289 (`KEYCODE_INMO_S_LCLICK_R`, scan 663); swipe forward = `KEYCODE_DPAD_RIGHT` (22); swipe back = `KEYCODE_DPAD_LEFT` (21); swipe up = `KEYCODE_DPAD_UP` (19); swipe down = `KEYCODE_DPAD_DOWN` (20); two-finger long press = 289 then 290 (`KEYCODE_INMO_D_LCLICK_R`, scan 669). Each arrives as down + up at the end of the gesture; use `device.name == "goodix_ts_right"` or the scanCode to tell the side |
| Left temple (avoid) | tap 314, long press keyCode 0 / scan 662, swipe forward = VOLUME_UP (changes the volume unless consumed), double tap opens the system Control Center, other gestures send nothing |
