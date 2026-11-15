# Glasses capture results: Inmo Air 2 → Pixel 8a (2026-11-14)

Project 2 (plan `docs/superpowers/plans/2026-10-30-glasses-capture.md`, spec
`docs/superpowers/specs/2026-10-30-glasses-capture-design.md`, amended by
`docs/superpowers/specs/2026-11-02-camera-only-tracking-amendment.md`). The Inmo Air 2 glasses stream H.264 video
and IMU over Bluetooth RFCOMM to a Pixel 8a. The phone tracks the camera with ORB-SLAM3, takes metric scale from
project 1's Metric3D depth model, and fuses the keyframes' depth into a TSDF model.

**Status:**
- A live room capture built a model: 105 keyframes fused, 268,092 points, about 4 × 4 m (run
  `20261114-203618-ba4a`).
- Tracking is ORB-SLAM3 **camera only** (monocular) with the depth model's scale. Monocular-inertial, the
  original design, never initialised on head-worn motion (see *Why camera only*).
- Replaying that capture's stream from the Mac builds a model each time (2 of 2) with the same settled scale, but a
  smaller and less coherent one (31 and 90 keyframes against 105).
- Open items for project 3 are listed at the end. The largest is the depth scale, which swings from run to run.

All figures below come from the run folders and the reports in `.superpowers/sdd/2026-10-30-glasses-capture/`
(the ledger `progress.md`, `camonly-report.md`, `merge-report.md`, `room-diagnosis-report.md`,
`task13-wrapup-report.md`). Time columns and file meanings are in `tools/replay/RUN_FOLDER.md`.

## Files

| What | Where |
|---|---|
| Live room capture (run folder, model, views) | `~/captures/20261114-203618-ba4a/` (`room-2026-11-14-2036.ply`, `model-views.png`) |
| Earlier glasses captures (no model live; replayed later) | `~/captures/20261102-001432-ba6c`, `20261102-073822-7223`, `20261102-081718-2e27`, `20261102-114142-7d9a` |
| Installed calibration | `~/calibration/f2f8ee60c0a70d5d_640x480.json` (on the phone in the app's `files/calibration/`) |
| Calibration captures and tool output | `~/calibration/board4-640x480/` (`intrinsics.json`), `~/calibration/still/` (`imu-noise.json`) |
| Capture procedure | `tools/replay/CAPTURING.md` (see the note under *Capture procedure*) |
| Run-folder reference, KPIs | `tools/replay/RUN_FOLDER.md` |
| Tools | `tools/calibration/` (`calibrate.py`, `install.sh`), `tools/replay/validate_run.py`, `replay.py`, `stream_to_euroc.py`, `trajectory.py` |

## Calibration (640×480)

Installed file `f2f8ee60c0a70d5d_640x480.json`, made with `calibrate.py intrinsics`, `imu-noise` and `combine`
from two Record-only captures over Bluetooth.

**Intrinsics** (board capture 4, run `20261101-235407-59ca`, 81 s at 30 fps, ChArUco 30 mm squares, 60 views used):

| | Value | Std |
|---|---|---|
| fx, fy | 447.1, 451.0 px | ±6.2 px each (1.4 %) |
| cx, cy | 310.2, 212.4 px | ±1.5, ±1.7 px |
| k1, k2 | −0.0074, −0.0711 | ±0.0044, ±0.0089 |
| p1, p2 | −0.0071, −0.0065 | ±0.0006, ±0.0007 |
| k3 | 0 (held) | |
| Reprojection error | **0.52 px** (target < 0.5 px: just missed) | |

- k3 was held at 0 because the board coverage had gaps: the top-left and bottom-left image corners held 1.3 % and
  1.8 % of the corners. Fitting k3 on this coverage gave k2 −0.54 / k3 +0.52 (overfit).
- Fits stayed consistent across 60 and 150 views: fx 446–449, fy 450–453, cx 310–313, cy 211–212.
- Earlier attempts: capture 1 failed the camera–IMU step (gyro correlation 0.48, from per-frame board-pose jitter;
  fixed in the tool by measuring camera rates over a ~0.15 s baseline); capture 3 gave 0.65 px with the top row and
  left column nearly empty.

**Camera–IMU** (same board capture):
- Time offset (IMU time − camera time): **11.2 ± 1.7 ms**.
- Rotation camera → IMU: **93.2°**, about an axis close to the IMU's −x (−0.996, −0.056, 0.067). Gyro correlation
  0.969, gyro residual 0.056 rad/s.
- Translation not estimated (its std would be 2.2–2.6 cm); left at 0.

**IMU noise** (still capture `20261101-234311-282c`, 215.8 s, 468 Hz, no dropped samples):

| | Noise density | Random walk |
|---|---|---|
| Gyro | 4.21e-4 rad/s/√Hz | 4.21e-7 rad/s²/√Hz (not resolvable in 3.6 min: the tool's floor, 1e-3 × density) |
| Accelerometer | 4.24e-4 m/s²/√Hz (≈ 43 µg/√Hz) | 8.13e-5 m/s³/√Hz |

In camera-only mode only the intrinsics are used. The camera–IMU rotation also sets the model's up direction. The
IMU noise figures matter only for the Camera + motion sensors mode.

**Not done:** intrinsics at 320×240 and 1280×720.

## Link figures (live run 20261114-203618-ba4a)

640×480, 15 fps, 1 Mbps, keyframe interval 0.5 s, IMU requested 400 Hz; 210.6 s of video; Bluetooth RFCOMM; the
wearer walking around the room; the full pipeline running on the phone.

| KPI | Value |
|---|---|
| Frames received | 3142 of 3159 expected at 15 fps (99.5 %); 14.9 fps mean; 1 s windows 6–19 frames |
| Frames lost before sending | 18 (glasses send-queue drops); 3 pts steps over 1.5 frame periods |
| IMU | 98,833 gyro + 98,814 accelerometer samples, 468.1 Hz each (requested 400 Hz; the sensor runs at its own rate); max gap 2.5 ms, none over 20 ms |
| Uplink throughput | median 1164 kbit/s per 1 s period (p5 937, p95 1393); downlink 136 bit/s |
| Video bitrate | achieved 986 kbit/s median (p5 919, p95 1104) against 1 Mbps target; frames 8.3 kB mean (IDR 18.6 kB, 452 of them; delta 6.6 kB) |
| Inter-arrival (jitter) | mean 67.0 ms, sd 50.8 ms, p5 23.5, p95 180.6 ms (sensor step sd 12.4 ms) |
| Stalls | 234 gaps over 2 periods (133 ms), 129 over 200 ms, max 569 ms; no 1 s period without a frame; no disconnects |
| Latency, sensor → phone received | median 111 ms, p95 259 ms, max 842 ms (sd 73 ms) |
| of which | camera 26.9, encoder 5.5, send queue 5.3 (p95 42.9), batch write 10.7 (p95 75.2, max 560), link 45.5 (p95 165) ms medians |
| Clock RTT | median 48.0 ms (p10 13.4, p90 107.8, min 10.4, max 375.8); 211 pings; final estimate RTT 11.8 ms |
| Clock offset | the estimate stays within about 1.5 ms of its final value after 30 s; the low-RTT offsets trend by about −0.6 ms/min (~10 ppm clock drift between the devices) |
| Glasses load | app CPU 13 % of all cores; 115 MB; battery 84 → 81 %; 20.1 → 25.8 °C |

- The stalls are bunched deliveries, not lost frames: the glasses' batch write blocks (p95 75 ms, max 560 ms), and
  frames then arrive together. A static Record-only run at 30 fps / 1 Mbps (Task 9 fix round 4) had 6 gaps over
  200 ms a minute; this walking run had 37 a minute.
- Link history: before the glasses coalesced their writes (one flush per batch), the link carried only 11–16 fps at
  640×480 with gaps up to 0.6 s; it was bounded by ~85–94 writes per second, not bytes. With coalescing,
  0.5 and 1 Mbps carry the full 30 fps; 1.5 Mbps exceeds the link's ~188 kB/s and drops frames. The default
  bitrate is 1 Mbps.

## Tracking and stage timings on the Pixel 8a

Live run (camera only, 15 fps, depth on the GPU, fusion running):

| Stage | Median | p95 | Max |
|---|---|---|---|
| received → decoded | 11.7 ms | 22.4 | 220 |
| decoded → tracker in (queue) | 1.7 ms | 44.9 | 177 |
| Tracking (trackMs, all frames) | 28.8 ms (mean 31.6) | 54.5 | 112 |
| Tracking, TRACKING frames only | mean 30.8 ms | 52.3 | |
| keyframe → depth done (Metric3D) | 646 ms | 698 | 798 |
| fusion (aligned → fused) | 32.3 ms | 51.0 | 128 |
| fused → shown | 17.7 ms | 32.1 | 37 |
| received → shown (keyframe) | 798 ms | 1059 | 6200 (keyframes held while the scale settled) |
| camera sensor → shown | 942 ms | 1208 | 6268 |

- At 15 fps the tracker's 66.7 ms budget holds: 2 frames dropped by the tracker queue in 3142.
- Phone app CPU 2.5 cores mean (max 3.6); thermal status 0 throughout (headroom min 0.42); app memory (PSS)
  724 MB at start, 1963 MB peak, 1443 MB at the end.
- Frames: 2741 TRACKING, 138 LOST, 247 NOT_INITIALISED, 3 NEW_MAP, 3 INITIALISING.

For comparison (from the ledger): NativeSlamTest on EuRoC 752×480, camera only: trackMs mean 33–37 ms, p95
50–56 ms, TRACKING from 1.65 s. Camera + motion sensors: TRACKING from ~18 s (after ORB-SLAM3's second inertial
BA). EuRoC V1_01 camera only with depth and fusion at 20 fps: mean 54.5, p95 94.5 ms, 15 % dropped by the queue.
ORB-SLAM3 on the Mac: ~8–14 ms per frame.

## Why camera only replaced monocular-inertial

The design used ORB-SLAM3 monocular-inertial (VIO). On EuRoC V1_01 it tracked well on the phone: ATE 0.039 m,
scale 0.989, fusion open at 21.7 s. On the glasses it never produced a model.

1. **First room capture** (`20261102-001432-ba6c`, 114 s, 30 fps): never TRACKING. 43 new maps; 34 "Fail to track
   local map!" followed by an IMU-not-initialised map reset; 12 "Not enough motion for initializing"; 9 bad-IMU
   resets; 3 "scale too small". Frames were sharp and textured (Laplacian variance median 359).
2. **Diagnosis on the Mac** (53 replays of that capture through the host ORB-SLAM3): the Mac reproduced the failure
   with the phone's settings (36–46 maps). Before inertial BA2 ORB-SLAM3 resets on any lost frame and needs
   ~15–25 s of uninterrupted translating motion. The capture had (a) few corners: 747 FAST corners per frame vs
   EuRoC's 1415 at the same threshold; (b) little translation: median camera speed 0.05–0.15 m/s, gravity-free
   acceleration 0.35 m/s² RMS, mostly head rotation. Ruled out: IMU noise ×10 / ×100, default random walks, other
   calibrations, time offset 0 or −11 ms, frame drops alone. More features (2000, FAST 10/5) let 8 of 21 Mac runs
   reach TRACKING, all during the stretch where the user walked. That extractor setting and an every-other-frame
   schedule above 20 fps were adopted.
3. **Three more captures** with the fixed build, including a controlled walk at 15 fps (`073822-7223`,
   `081718-2e27`, `114142-7d9a`): never TRACKING (16–60 new maps).
4. **Measured on the four captures vs EuRoC** (from the amendment):

   | | Glasses captures | EuRoC |
   |---|---|---|
   | Frame-to-frame RANSAC inliers (median) | 500–810 | 840 |
   | Rotation speed (median) | 8–17 °/s | 13 °/s |
   | Linear acceleration (median, high-passed) | 0.16–0.40 m/s² | 1.17 m/s² |

   The images were comparable; the head gave 3–7× less acceleration than EuRoC's drone. Monocular-inertial
   initialisation needs that acceleration to observe scale.
5. **Camera only on the same four captures** (Mac, monocular, 2000/10/5): 70–80 % of frames tracked, unbroken
   stretches of 30–45 s, 4–9 maps per capture.

The user chose camera-only tracking with depth scale on 2026-11-02. Camera + motion sensors stays as a Settings
option; it still tracks EuRoC (ATE 0.059 m in the camera-only acceptance run).

## Camera-only and merge-resume results

**Camera-only device acceptance** (2026-11-13; replays from the Mac at 1×):
- EuRoC V1_01: fusion opens at 8.9 s; ATE after SE(3) 0.52 m; scale error 10.5 % (target 10 %: missed). Map-unit
  tracking alone (Sim3-aligned) has ATE 0.09 m.
- The four glasses captures: a model in 4 of 4 (11–38 keyframes), but each covered only the first map, since fusion
  stayed paused after that map was lost.

**Merge-resume** (addendum, 2026-11-13): after a loss ORB-SLAM3 starts a new map; fusion now resumes when ORB-SLAM3
merges that map back into the model's map (the wearer returns to a scanned place). Device replays (2026-11-14):

| Capture | Merges | Resumes | Keyframes fused (after 1st loss) | Points | Final scale |
|---|---|---|---|---|---|
| 001432-ba6c | 2 | 1 | 9 (1) | 27,756 | 1.49 |
| 073822-7223 | 2 | 2 | 112 (28) | 134,366 | 0.205 |
| 073822-7223, 2nd run | 1 | 0 | 43 (18, relocalised) | 98,583 | 0.586 |
| 081718-2e27 | 2 | 0 | 7 (0) | 16,549 | 1.82 |
| 081718-2e27, 2nd run | 3 | 3 | 82 (61) | 102,786 | 10.73 |
| 114142-7d9a | 1 | 1 | 24 (9) | 55,137 | 1.15 |
| EuRoC V1_01 | 0 | 0 | 433 | 1,082,537 | 1.95 (ATE 0.551 m, scale factor 0.870) |

- Fusion resumed in 5 of 7 runs, across all four captures.
- The carry-over case (the model's own map merged into an older one, with its scale gate) did not occur on the
  device in this round; it is tested on the JVM only.
- 7223's first run shows several nearly parallel layers along its long walls; whether that is doubling across a
  resume or depth spread is unresolved.

**Depth-scale variability.** The scale rule (5 samples within 10 % MAD/median, then a running median of the last 20)
was kept by the user's decision. Metric3D's scale changes from view to view:
- On EuRoC the true map scale stays at 2.09–2.24 m per unit, but the keyframe samples' 10 s medians run from 1.26 to
  2.29. The first 5 samples agreed near 1.0, so the scale settled at about half the truth (1.02, 0.988, 1.016 in
  three runs) and then drifted toward 1.85–1.95.
- On the glasses captures, the same capture replayed twice ended at 1.82 vs 10.7 (2e27) and 0.205 vs 0.586 (7223),
  depending on which map lineage the scale settled on. One capture (7d9a run 1) never settled (29 samples spanning
  0.76–2.29).
- In the live run the scale settled at 1.551 after 5 samples (7.2 s) and moved within 1.405–1.599, ending at 1.424
  after 51 samples. A replay of the same capture swung to 8.1 inside one map (see *Live capture*).

## Live capture

Run `20261114-203618-ba4a`, 2026-11-14 20:36, about 3.5 min (211 s), camera only, 640×480 / 15 fps / 1 Mbps,
Logging on. `validate_run.py`: exit 0, no dropped log entries.

| | |
|---|---|
| Scale settled / fusion open | 7.24 s / 7.26 s after Start (1.551 after 5 samples) |
| Maps | 4 (0–3; 3 new maps) |
| Timeline | lost at 94.1 s, new maps at 97.1, 115.3, 138.8 s; ORB-SLAM3 merged map 3 into map 0 at 141.0 s and fusion resumed; a 0.2 s loss at 200.8 s |
| Keyframes | 105 fused (44 after the first loss), 31 skipped |
| Model | 268,092 points, `room-2026-11-14-2036.ply`, about 4 × 4 m |
| Final scale | 1.424 (51 samples) |

`model-views.png` (top and two side views): a closed ring of walls around the walked area. Walls are thick and
fuzzy (about 0.5 m), with no gross duplication. The amendment's acceptance item "a new live room capture builds a
model" is met.

**Replay of the live capture.** Its `stream.bin` was replayed from the Mac to the Pixel over USB at 1× (Input Mac
over USB, Tracking Camera only, Logging on, `autostart`), twice. Both runs validate (exit 0) and build a model, but
neither reproduces the live model's closed ring:

| | Live | Replay 1 (`20261114-204445-5ba9`) | Replay 2 (`20261114-204842-c893`) |
|---|---|---|---|
| Scale settled (at) | 1.551 (7.2 s) | 1.556 (6.2 s) | 1.463 (6.5 s) |
| First loss | 94.1 s | 14.0 s | 93.4 s |
| New maps / merges / resumes | 3 / 1 / 1 | 4 / 3 / 2 | 4 / 1 / 1 |
| Keyframes fused (after 1st loss) / skipped | 105 (44) / 31 | 31 (16) / 0 | 90 (17) / 0 |
| Points | 268,092 | 60,333 | 179,895 |
| Extent (x × y × z, m) | 4.0 × 3.2 × 4.2 | 3.4 × 1.8 × 2.1 | 4.6 × 3.4 × 3.3 |
| Applied scale range / final | 1.405–1.599 / 1.424 | 1.343–1.617 / 1.511 | 1.168–8.10 / 1.223 |
| trackMs mean / p95 | 31.6 / 54.5 | 34.3 / 59.9 | 33.2 / 55.3 |
| Model | closed ring of walls | one corner and two walls | fragments with offset slabs |

- The settled scale agrees across the three runs (1.46–1.56). ORB-SLAM3's maps, losses and merges differ from run to
  run on the same frames, as the merge-resume replays already showed. Replay 1 lost its first map 80 s earlier
  than the live run.
- In replay 2 the map's running scale climbed from 1.46 to 8.1 between 65 and 83 s, still in map 0. In that stretch
  the live poses show the wearer almost still (metric speed under 0.02 m/s), and the live run's scale held at 1.41.
  ORB-SLAM3 took keyframes there in the replay, and their depth samples pulled the median up. Keyframes fused in
  that stretch used the inflated scale, which matches the offset slabs in replay 2's model. After the merge at
  200 s the scale returned to about 1.27.

## Capture procedure

What worked in the live capture, and what the replays show:

1. Calibrate at the capture resolution and connect; Settings: Tracking Camera only, Input Glasses, 640×480 / 15 fps
   / 1 Mbps.
2. Press Start, then **walk a few steps** (or step side to side) facing a textured part of the room. Monocular
   initialisation needs sideways motion; turning the head on the spot doesn't initialise. The banner says "Walk a
   few steps slowly to start tracking", then "Measuring scale: keep moving" until the scale settles (7 s in the
   live run).
3. Keep moving and turn smoothly. Plain walls, windows and blinds give few corners.
4. After a loss the banner says "Tracking lost: go back to a place you already scanned". **Walk back to a place the
   model already has**: when ORB-SLAM3 recognises it, it merges the new map into the model's and fusion resumes
   (the live run resumed this way at 141 s). If it reads "Tracking lost: press Stop to save", fusion can't resume.
5. Stop saves the model at any time.

`tools/replay/CAPTURING.md` still describes the monocular-inertial start-up (20–30 s of walking before tracking);
with camera only, the scale settles about 7–9 s after Start.

## Regression

On 2026-11-14, working tree `9dd6eb2` (the build installed on the Pixel):

| Check | Result |
|---|---|
| `./gradlew build` | BUILD SUCCESSFUL; unit tests stream-core 84, glass-transmitter 42, phone-receiver 1, phone-reconstruction 602, 0 failures |
| Host ctest, `build/host-cpp` (recon) | 13/13 |
| Host ORB-SLAM3, `build/host-slam` | builds; it has no ctest tests |
| pytest `tools/replay/tests` + `tools/calibration/tests` | 498 passed |
| Project 1 `recordings/fr3_office_640.stream` (ground-truth poses) on the Pixel | 217 keyframes fused, 0 skipped, 213,549 points (`room-2026-11-14-2053.ply`); no tracker log lines; `validate_run.py` exit 0. Same as Task 8 (217 keyframes) |

## Open items for project 3

1. **The depth-scale rule swings.** The settled scale depends on which 5 samples agree first: about half the truth
   on EuRoC (ATE 0.52–0.58 m, scale error 10–16 %), and 0.205 vs 0.586 or 1.82 vs 10.7 between replays of the same
   glasses capture. After settling, nothing limits how fast the running median moves: a replay of the live capture
   went 1.46 → 8.1 in 18 s while the wearer stood nearly still, and fused keyframes at that scale. Options: a longer
   window, a stricter settle rule, outlier rejection, a limit on how fast the scale may change, skipping samples from
   low-parallax keyframes, or rescaling at the end.
2. **Carry-over is untested on the device.** When the model's own map merges into an older map, fusion carries on
   in its frame through the merge's Sim3, gated by 3 new depth samples within 25 %. No device run produced this
   case; it is covered on the JVM only.
3. **Parallel wall layers in 7223.** Doubling across a resume vs the depth model's spread is unresolved. A
   per-keyframe check (save depth, compare overlapping surfaces before and after a resume) would settle it.
4. **Intrinsics at 320×240 and 1280×720 are not done.** Only 640×480 is calibrated; the 640×480 fit also missed the
   0.5 px target (0.52 px) with corner-coverage gaps.
5. **Native memory grows.** ORB-SLAM3 never frees culled keyframes and map points: about 0.6–0.8 MB per tracked
   second. The live run's app memory went 724 → 1963 MB (peak). Long sessions with several captures will grow.
6. Smaller: the IMU random-walk floor (gyro 4.2e-7) is far below ORB-SLAM3's defaults and only matters for the
   Camera + motion sensors mode; walking stalls on the Bluetooth link (37 gaps over 200 ms a minute while walking).
