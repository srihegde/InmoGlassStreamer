# ORB-SLAM3 spike on the Mac: EuRoC V1_01_easy, monocular-inertial (2026-10-30)

**Status: the build reproduces ORB-SLAM3's published accuracy, so the gate passes as written. Two
concerns for the phone: world-frame jumps, and an upstream crash (now patched).**

- **ORB-SLAM3's own end-of-run trajectory:** ATE RMSE 0.035–0.056 m and scale 0.982–0.994 over 15
  complete runs. The gate needs ≤ 0.10 m and [0.95, 1.05]. The paper reports a few centimetres on
  V1_01.
- **Trajectory as tracked live (what the phone gets):** every run has world-frame jumps in its first
  minute, while ORB-SLAM3 refines its IMU initialisation. The largest jump in a run ranged from 0.2 m
  to 151 m.
  - Over the whole run, this trajectory fails the gate in 14 of 15 runs (ATE 0.08–47 m).
  - After the last jump it passes in every run: ATE 0.037–0.065 m, scale 0.977–0.992.
  - In a throwaway experiment, re-anchoring each pose at the map's first keyframe removed the jumps
    (see *Option 2, tried*).
- **Crash:** one run in 14 aborted in loop closing (`Sim3Solver`, a NaN rotation). Patch 0005 fixes the
  cause. Six runs since have had no crash.
- **Tracking:** after visual initialisation, every frame is tracked in runs without a map reset (2799 of
  2912). Runs where Tracking reset the map lose 3–10 frames around the reset (2789–2796 tracked OK).
  At most one frame was ever reported lost. The mean tracking time per frame is 7.9–8.2 ms (p95
  12–14 ms) on an M4 Pro, running alone.

## Source

| | |
|---|---|
| Repository | https://github.com/UZ-SLAMLab/ORB_SLAM3 |
| Commit | `4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4` (master, 10 Feb 2022: V1.0 of 22 Dec 2021 plus a docs change) |
| Archive | `https://github.com/UZ-SLAMLab/ORB_SLAM3/archive/<commit>.tar.gz`, 599,777,562 bytes, SHA-256 `b69fe1809588a8610580db1d5e6b77c63b5e4b5b47abc16ed839e93fbc7e7ddf` (downloaded twice, same hash) |
| Patches | `tools/third_party/orbslam3-patches/0001`–`0005`: no Pangolin viewer, Boost serialization optional (off), binary vocabulary, C++17/clang fixes, and the `Sim3Solver` NaN fix. `tools/third_party/README.md` describes each |
| Vocabulary | `ORBvoc.bin`, 48,693,272 bytes (971,814 words, 1,082,072 nodes, as in `ORBvoc.txt`), SHA-256 `ec1816864a6df4699364f390b458c8d7194cea808e49e3d69a961c039f81faf6`. Converting twice gave the same hash. Loading takes 0.09 s, against 3.6 s for `ORBvoc.txt` (145 MB) |
| Licence | GPL-3.0. `tools/third_party/orbslam3-patches/` is GPL-3.0 too, as changes to ORB-SLAM3: an exception to the repository's MIT licence |

**Fork or patches.** At this commit the upstream code builds with C++17 and clang after small
patches, so no fork is used. The C++17/clang fixes in patch 0004 are:
- `<cstdint>` in place of GCC's `<stdint-gcc.h>`;
- `std::` in place of g2o's `std::tr1::`;
- a static `g2o/config.h`;
- `LoopClosing::mnFullBAIdx` as `int` instead of `bool`. This is an upstream bug: C++17 rejects `++`
  on a bool, and the field is a counter.

Patch 0005 fixes the crash described under *Crash in loop closing*.

**The phantom vocabulary node.** `ORBvoc.txt` ends with a newline, and upstream's text loader
(`while(!f.eof())`) turns the empty last line into an extra node off the root. That node is built from
failed reads, so its leaf flag and descriptor are uninitialised; here it came out as a 971,815th word.

Patch 0003 makes the text loader skip blank lines, so the text and binary vocabularies both have the
file's 971,814 words. The runs before this fix used the old `ORBvoc.bin` (SHA-256 `61d95e83…`, with the
phantom). One re-run with the fixed file (`fix1`, under *Results*) tracks the same.

**Serialization.** With `-DORBSLAM3_WITH_SERIALIZATION=ON`, the library also builds, against Boost
1.92 and OpenSSL 4.1. Saving and loading an atlas weren't run.

## Host build

| | |
|---|---|
| Machine | MacBook, Apple M4 Pro (12 cores), macOS 26.7.2 |
| Compiler, build | Apple clang 21.0.0, CMake 4.1.1, Unix Makefiles |
| Eigen | 3.4.1, Homebrew `eigen@3` (keg-only) |
| OpenCV | 4.14.0, Homebrew `opencv@4` (keg-only, deprecated formula). This is the same version as Android's `org.opencv:opencv` |

Homebrew's unversioned `eigen` and `opencv` are now 5.0.1 and 5.0.0. On Apple hosts the slam
`CMakeLists.txt` adds the `eigen@3` and `opencv@4` kegs to `CMAKE_PREFIX_PATH`. It asks for Eigen 3.4
and OpenCV 4.

```sh
brew install eigen@3 opencv@4
tools/third_party/fetch_orbslam3.sh       # sources, patches, ORBvoc.bin (builds bin_vocabulary first)
cmake -S phone-reconstruction/src/main/cpp/slam -B build/host-slam -DCMAKE_BUILD_TYPE=Release
cmake --build build/host-slam -j          # 44 s from clean
```

- **Targets:** `orbslam3_dbow2`, `orbslam3_g2o` and `orbslam3_core` are static, position-independent
  libraries. They have no Pangolin, no Boost and no OpenSSL, and need OpenCV core, imgproc,
  features2d and calib3d.
- **Android:** Task 4 added the Android branch (see *Android: Pixel 8a* below). The
  `org.opencv:opencv` 4.14.0 AAR's prefab exposes only `opencv_java4`, with no CMake version file, so it
  is found without a version as `OpenCV::opencv_java4`; Eigen 3.4.1 comes through FetchContent.
- **Host-only tools:** `bin_vocabulary` and `run_euroc_mono_inertial`.
- **Warnings:** the upstream sources build with `-w`. Our runner builds with `-Wall -Wextra` and has
  no warnings.

## Dataset

The original ETH server is retired. EuRoC is now on the ETH Research Collection:
https://doi.org/10.3929/ethz-b-000690084 (handle 20.500.11850/690084). Its licence is "In Copyright -
Non-Commercial Use Permitted". The record has one zip per environment.

`V1_01_easy.zip` is stored deflated inside `vicon_room1.zip`. That outer zip is 6,042,263,426 bytes
(MD5 `5ce06b405827e453a82523d3ca9c2fd0`), at
`https://www.research-collection.ethz.ch/server/api/core/bitstreams/02ecda9a-298f-498b-970c-b7c44334d880/content`.

`tools/datasets/fetch_euroc.sh` downloads only the member's byte range (1,540,401,978–2,689,937,329)
and inflates it. It checks CRC-32 `1abe6a0d` and SHA-256
`a920fe5b5e69a6ad19b32f1cfaf90ac2f59d45dfd1ca18cc9722e07684ba45fa` (1,149,702,102 bytes), then
extracts to `~/datasets/euroc/V1_01_easy`.

The sequence has 2912 cam0 frames (752×480, 20 Hz, 145.5 s), IMU at 200 Hz, and ground truth for
143.6 s. The site's servers rate-limit (HTTP 429) after a few quick requests; waiting half a minute
clears it.

## Run

```sh
build/host-slam/run_euroc_mono_inertial phone-reconstruction/src/main/assets/ORBvoc.bin \
    phone-reconstruction/src/main/cpp/slam/third_party/ORB_SLAM3/Examples/Monocular-Inertial/EuRoC.yaml \
    ~/datasets/euroc/V1_01_easy /tmp/slam-runs/v101.txt
tools/replay/.venv/bin/python tools/replay/trajectory.py --est /tmp/slam-runs/v101_final.txt \
    --gt ~/datasets/euroc/V1_01_easy/mav0/state_groundtruth_estimate0/data.csv --gt-format euroc
```

**Settings:** ORB-SLAM3's stock `Examples/Monocular-Inertial/EuRoC.yaml`, unchanged:
- 1000 ORB features, 8 levels, scale 1.2;
- `Camera.newWidth/newHeight` 600×350, so `System` resizes every frame to 600×350 before tracking;
- IMU noise as EuRoC's.

**Pacing:** frames go in at 20 Hz, each when it is due; reading the image counts against its time.
A run takes 146 s for 145.5 s of data. IMU samples are fed as in the upstream example.

**Outputs.** Both files are TUM format, camera-to-world, seconds.
- **`v101.txt` (online):** each frame as tracked, when the state is OK and the IMU has initialised.
- **`v101_final.txt`:** ORB-SLAM3's `SaveTrajectoryEuRoC` after `Shutdown`. That is every frame
  tracked in the largest map, expressed through its optimised keyframes and re-anchored at the first
  keyframe. The runner converts it from body poses to camera poses with `IMU.T_b_c1`.

**Scoring with `trajectory.py --gt-format euroc`.** The ground truth is the body (IMU) pose, so it is
turned into the cam0 pose with `T_BS` from `mav0/cam0/sensor.yaml`. Without this, cam0's 7 cm lever arm
would count as error.

In runs without a reset, the two outputs pair 2737 and 2780 poses with the ground truth. The last 0.9 s of frames have no ground
truth.

## Results

**With patches 0001–0004: eight complete runs, plus one that crashed.**
- `run1`: the first run, before the pacing fix; pacing was then slightly slower than real time.
- `solo1`, `solo2`: alone on the machine.
- `rep1`–`rep5`: five at once, for spread.
- `final_check`, the crash, is described under *Crash in loop closing*.

RPE is over 1 s. The ATE uses an SE(3) alignment; the scale is reported, not applied.

| Run | Final ATE (m) | Final scale | Final RPE (m, °) | Online ATE, whole (m) | Online jump | Online ATE after jump (m) | Online scale after jump |
|---|---|---|---|---|---|---|---|
| run1 | 0.0447 | 0.9850 | 0.0446, 0.483 | 19.91 | 54.85 m at 29.9 s (and 0.27 m at 44.9 s) | 0.0647 | 0.977 |
| solo1 | 0.0406 | 0.9873 | 0.0438, 0.480 | 0.274 | 0.84 m at 27.7 s | 0.0426 | 0.986 |
| solo2 | 0.0395 | 0.9873 | 0.0437, 0.485 | 12.66 | 41.60 m at 23.7 s (and 0.22 m at 33.9 s) | 0.0567 | 0.987 |
| rep1 | 0.0380 | 0.9890 | 0.0436, 0.484 | 0.238 | 0.67 m at 22.6 s | 0.0372 | 0.988 |
| rep2 | 0.0350 | 0.9935 | 0.0436, 0.481 | 0.546 | 1.79 m at 24.7 s | 0.0373 | 0.992 |
| rep3 | 0.0463 | 0.9821 | 0.0441, 0.479 | 0.285 | 0.69 m at 33.3 s | 0.0484 | 0.980 |
| rep4 | 0.0367 | 0.9902 | 0.0435, 0.483 | 3.30 | 11.40 m at 23.3 s | 0.0449 | 0.991 |
| rep5 | 0.0406 | 0.9867 | 0.0438, 0.481 | 0.150 | 0.20 m at 26.7 s | 0.0419 | 0.986 |

**With all five patches (the final build): six runs at once, `p5_1`–`p5_6`.** The online jump column
lists every jump; "reset" marks a run where Tracking reset the map (see the race below).

| Run | Final ATE (m) | Final scale | Final RPE (m, °) | Online ATE, whole (m) | Online jumps | Online ATE after last jump (m) | Online scale after it |
|---|---|---|---|---|---|---|---|
| p5_1 (reset) | 0.0557 | 0.9869 | 0.0580, 0.457 | 1.24 | 1.27 m at 11.2 s, 1.94 m at 13.6 s, 3.26 m at 33.6 s | 0.0441 | 0.985 |
| p5_2 (reset) | 0.0436 | 0.9862 | 0.0455, 0.457 | 0.305 | 1.33 m at 11.8 s, 0.65 m at 14.6 s, 0.30 m at 29.8 s | 0.0441 | 0.986 |
| p5_3 | 0.0414 | 0.9862 | 0.0439, 0.481 | 0.188 | 0.43 m at 22.5 s | 0.0413 | 0.985 |
| p5_4 (reset) | 0.0519 | 0.9833 | 0.0537, 0.451 | 0.744 | 1.21 m at 15.4 s, 0.35 m at 17.8 s, 1.39 m at 34.6 s | 0.0480 | 0.982 |
| p5_5 | 0.0401 | 0.9868 | 0.0438, 0.483 | 0.0835 | 0.34 m at 16.4 s | 0.0645 | 0.984 |
| p5_6 | 0.0368 | 0.9898 | 0.0438, 0.482 | 46.69 | 0.32 m at 7.9 s, **150.75 m at 23.3 s**, 0.37 m at 33.4 s, 1.03 m at 47.1 s, 0.68 m at 58.2 s | 0.0396 | 0.986 |

Times are from the first frame. A jump is a step of more than 0.2 m between consecutive 20 Hz poses.

**p5_5** is the only run whose whole-run online ATE (0.0835 m) is under 0.10 m: its one jump was small
(0.34 m at 16.4 s). Its ATE after that jump, 0.0645 m, is among the highest of the runs, though well
inside the gate.

**fix1** is the re-run, alone, after the vocabulary fix (the final build and the final `ORBvoc.bin`):
- final trajectory: ATE 0.0373 m, scale 0.9900, RPE 0.0436 m and 0.478°;
- online: jumps of 0.44 m at 7.9 s and 3.44 m at 24.4 s, whole-run ATE 1.12 m, ATE after the last jump
  0.0373 m (scale 0.989);
- 2799 frames tracked OK; tracking mean 7.9 ms, median 7.0, p95 13.7, max 33.4.

Tracking is unchanged by the fix.

**The same in every run:**
- **Initialisation:** the first frame is tracked (visual initialisation) 5.65 s after the first frame.
  The IMU has initialised, and the first online pose is written, at 7.80 s.
- **Frames:** 2789–2799 of 2912 are tracked OK; the 113 not tracked at the start are the first 5.65 s.
  At most one frame was lost or recently lost.
- **Runs with a reset:** fewer frames are in the final trajectory (2580–2663 against 2780), and the
  final ATE is a little higher (0.044–0.056 m).
- **Maps:** each run ends with one map of 294–334 keyframes. No loop closure was seen
  (`MapChanged()` never true in an instrumented run).

| Tracking time per frame (`TrackMonocular`, M4 Pro) | mean | median | p95 | max |
|---|---|---|---|---|
| solo1 | 8.2 ms | 7.5 | 12.8 | 26.1 |
| solo2 | 8.0 ms | 7.2 | 12.0 | 26.1 |
| rep1–rep5 (5 runs at once) | 7.8–8.0 ms | 7.3–7.5 | 10.3–11.0 | 24–44 |
| p5_1–p5_6 (6 runs at once, final build, old vocabulary) | 8.0–8.4 ms | 7.4–7.8 | 10.7–12.2 | 26–33 |
| fix1 (alone, final build and vocabulary) | 7.9 ms | 7.0 | 13.7 | 33.4 |

- **Memory:** peak resident memory is 950–980 MB on the Mac (`/usr/bin/time -l`, solo runs). Most of it
  is probably the vocabulary held in memory. Check this on the Pixel in Task 4.
- **Loading:** vocabulary plus setup takes 0.07–0.09 s with `ORBvoc.bin` (0.09 s in the Source table's check).

**Ground truth caveat:** the OpenVINS docs note that V1_01_easy's ground-truth orientation is
inaccurate, so the RPE rotation (about 0.48°) partly measures the ground truth.

## Gate

**The criterion:** ATE RMSE ≤ 0.10 m and scale within [0.95, 1.05], compared with ORB-SLAM3's published
few centimetres.

**Verdict: pass.** The published figure comes from the end-of-run trajectory. Ours, scored the same
way, is 0.035–0.056 m with scale 0.982–0.994 in all 15 complete runs. The build is not inaccurate.

**The live trajectory over the whole run fails, because of the jumps below:** 14 of 15 runs exceed
0.10 m. After the last jump it meets the criterion with margin in every run.

## World-frame jumps

**What happens.** In the runs without a reset:
- The largest jump comes 16–34 s into the run: 16.4 s in p5_5, 22–34 s in the rest.
- Smaller jumps can follow as late as 58 s: run1 at 44.9 s, p5_6 at 47.1 and 58.2 s.
- Sometimes there is also a small jump right after the IMU initialises (2 of 12 runs): 0.3–0.4 m at
  7.9 s in p5_6 and fix1.

The whole map moves at once, and every later pose comes out in the moved frame. Evidence:
- The jump is mostly a translation, of 0.2–151 m, with a few degrees of rotation. In the first eight
  runs the jump step turns 1.7–11°, against 0.4–1.8° for the step before it.
- The tracked map points move with the camera. In an instrumented run they moved 0.41 m when the
  camera jumped 0.28 m.
- After the jump, tracking is as accurate as before.

**Why.** This matches ORB-SLAM3's IMU initialisation schedule in `LocalMapping::Run` (upstream line
numbers).

**The clock.** `mTinit` is the schedule's clock. `InitializeIMU` sets it to the time since the map's
first keyframe, about 2 s at the first IMU initialisation. After that it adds each keyframe interval
in which the camera moved more than 5 cm.

**What runs when:**

| When | What runs |
|---|---|
| `mTinit` > 5 s | `InitializeIMU` again: VIBA 1 |
| `mTinit` > 15 s | `InitializeIMU` again: VIBA 2 |
| 0.5-s windows at `mTinit` 25, 35 and 45 s | `ScaleRefinement` |

- **Windows not reached:** the code also lists windows at 55, 65 and 75 s, but the whole block runs
  only while `mTinit < 50 s` (`:200`), so those never come.
- **Keyframe limit:** scale refinement also needs the map to hold ≤ 200 keyframes (`:231`). These
  maps end with 294–334, but the logs don't show whether they passed 200 before `mTinit` reached 45.
  In a capture dense with keyframes, the limit could skip later refinements.
- **Missed windows:** `mTinit` advances in keyframe steps, so a 0.5-s window can be missed.
- **When it stops:** refinement stops for good once `mTinit` passes 50 s, or once the map holds more
  than 200 keyframes (then only the scale refinements stop). In these runs that was by about 60 s
  into the sequence; the last jump seen was at 58.2 s.

**Two kinds of map move:**
- **VIBA 1 and 2 (gauge drift).** `InitializeIMU`'s full inertial bundle adjustment
  (`Optimizer::FullInertialBA` with `bFixLocal = false`) fixes no keyframe. Translation and yaw are
  unobservable in visual-inertial BA, so the optimisation can drift along them, and the result is
  written back to every keyframe and map point. The size of the drift varies from run to run: thread
  timing changes the BA's inputs. This is the big jump.
- **Scale refinement (rescaling about the world origin).** It doesn't run a BA. It re-estimates scale
  and gravity and applies them to the whole map with `ApplyScaledRotation`, about the world origin.
  After a large gauge drift the map sits far from that origin, so a small rescale moves it visibly:
  - run1: 57 m from the origin, 0.27 m jump at 44.9 s, about a 0.5% rescale;
  - p5_6: 147–149 m from the origin, 1.03 m and 0.68 m jumps at 47.1 and 58.2 s, about 0.5–0.7%.

**What re-anchoring cancels.** Re-anchoring at the first keyframe cancels both kinds, except for the
rescale of the camera's offset from that keyframe: (s − 1) × a few metres, so centimetres here.
Waiting for VIBA 2 settles most of the scale change, but re-anchoring is what removes the jumps.

**Initialised early.** `InitializeIMU` calls `SetImuInitialized()` (`:1296–1301`) before its first
`FullInertialBA` (`:1305–1309`). So `GetTimeFromIMUInit() > 0`, which is the runner's online test,
turns on while a map-moving BA is still running. The 0.3–0.4 m jumps at 7.9 s, just after the first
online pose at 7.80 s, are most likely that BA landing.

For Task 4, the `INITIALISING` state must last until VIBA 2 is done, not just until the IMU is
initialised.

ORB-SLAM3's own trajectory export hides the jump because it re-anchors every pose at the first keyframe
(`SaveTrajectoryEuRoC`). Published evaluations use that export.

**Upstream race.** LocalMapping sometimes prints "Not enough motion for initializing. Reseting...". It
was seen in 12 of all 21 runs (counting the instrumented, crashed and experiment runs): run1, debug,
solo1, rep3, rep5, anc1, anc2, anc3, p5_1, p5_2, p5_4 and p5_5. Then one of two things happens:
- **No reset** (run1, debug, solo1, rep3, rep5, anc1, anc2, p5_5): LocalMapping resets its motion
  clock and drops its queue of new keyframes and recently added map points (`ResetIfRequested`).
  Tracking carries on with every frame OK; apparently `mbBadImu` is cleared before Tracking reads it.
  The IMU schedule restarts, so VIBA 2 and scale refinement come later.
- **Reset** (anc3, p5_1, p5_2, p5_4): Tracking sees the flag ("TRACK: Reset map because local mapper
  set the bad imu flag"). It resets the active map at about 10–15 s and initialises again, and the
  live trajectory jumps.

The race doesn't explain the biggest jumps: solo2 (41.6 m), rep4 (11.4 m) and p5_6 (151 m) had no such
message.

**What it means for the phone (Tasks 4 and 8).** Project 1's fusion uses each pose once, in one world
frame. A jump would put the next keyframes' geometry in the wrong place: 151 m in the worst run here. Options, for the controller and user to choose from:

1. **Wait out initialisation.** Treat the tracker as initialising, not tracking, until VIBA 2 is done;
   don't fuse before then. This settles most of the scale change, but scale refinement still moves
   the map until `mTinit` passes 50 s: jumps came as late as 58.2 s here. The race can also delay the
   schedule. On its own this isn't enough. It needs an accessor for the map's `GetIniertialBA2()` (a
   small patch).
2. **Re-anchor the output** at the current map's first keyframe, as `SaveTrajectoryEuRoC` does. Use
   only its translation and yaw, so the world stays gravity-aligned. Gauge drift then cancels, because
   the first keyframe moves with everything else. This needs a small accessor patch, and keeps fusion
   running throughout.
3. **Fix the gauge in VIBA:** fix the first keyframe in `FullInertialBA`. This changes ORB-SLAM3's
   optimisation itself, and would need its accuracy re-checked here.

Option 2 seems the least invasive, together with option 1's wait for VIBA 2; see *Design
consequences*.

## Crash in loop closing (fixed by patch 0005)

**The crash.** One run in 14 with patches 0001–0004 aborted at about 110 s: `final_check`. The 14 are
the eight complete runs in the first table, `final_check` itself, three `anc` runs and two instrumented runs. The message was
`Sophus ensure failed ... SO3::exp failed! omega: nan nan nan`.

**Where.** The macOS crash report puts it in the loop-closing thread:
`LoopClosing::Run → NewDetectCommonRegions → DetectCommonRegionsFromBoW → Sim3Solver::iterate →
Sim3Solver::ComputeSim3`.

**Cause.** `ComputeSim3` turns the quaternion eigenvector into an axis-angle as `2·ang·vec/|vec|`. When
the two point sets differ by no rotation, `|vec|` is 0, and 0/0 gives a NaN. The same happens when the
eigen solver gives no finite vector. Sophus then aborts the process, and on the phone that kills the app.

**Fix.** Patch 0005 uses the identity rotation in those cases: the RANSAC inlier check rejects the
hypothesis if it's wrong.

**After the fix:** six runs (`p5_*`), no crash, and the same accuracy. That doesn't prove the crash is
gone, since it is rare, but the path that aborted can no longer produce a NaN.

### Option 2, tried

These runs used the build with patches 0001–0004.

A throwaway runner was built in `/tmp`; it isn't shipped, and reached `System`'s private atlas with a
`#define private public` hack. For each online pose it also wrote `A⁻¹ · T_wc`, where `A` is the
current map's origin keyframe (`Map::GetOriginKF()`) reduced to its translation and its yaw (the
azimuth of its optical axis; world z is up after IMU initialisation). Three runs:

| Run | Online, as tracked | Online, re-anchored | Final |
|---|---|---|---|
| anc1 | jump 0.88 m at 26.5 s; whole-run ATE 0.266 m | no jumps; ATE 0.042 m, scale 0.985 | 0.041 m |
| anc2 | jump 7.19 m at 29.4 s; whole-run ATE 2.47 m | no jumps; ATE 0.049 m, scale 0.982 | 0.045 m |
| anc3 | jumps at 12.1, 14.3, 18.1 and 29.0 s; whole-run ATE 0.275 m | jumps at 12.1 and 14.3 s only; ATE 0.218 m (0.061 m after 14.3 s) | 0.045 m |

**anc1 and anc2.** Re-anchoring removes the gauge jumps completely, and the whole live trajectory
passes the gate.

**anc3.** The race went the other way this time: "TRACK: Reset map because local mapper set the bad imu
flag". Tracking reset the map at about 10 s, initialised again, and the new map's IMU initialised and
then rescaled. Re-anchoring can't hide a reset or a scale change. Those need the tracking-loss and
new-map handling, with fusion paused until the new map's IMU is settled.

So the phone needs both: option 2 for the gauge, and a reset or new-map signal. That signal could be
a change of map or of origin keyframe, plus `GetTimeFromIMUInit() == 0`.

## Design consequences (controller's ruling for Tasks 4 and 8)

- **Accessor patches** to ORB-SLAM3 expose:
  - the IMU-initialisation stage of the current map: initialised, VIBA 1 done, VIBA 2 done;
  - the atlas map id;
  - the current pose of the map's first keyframe.
- **Poses out of the tracker are re-anchored at the first keyframe:** translation and yaw only, so the
  world stays gravity-aligned. This cancels the gauge drift and most of the scale refinements' effect.
- **Fusion waits until VIBA 2 is done.** The tracker reports initialising until then, even though
  `GetTimeFromIMUInit() > 0` turns on earlier. A map reset or a new map (a new map id) goes back to
  initialising.
- **Loop closure stays on** (it keeps the map consistent, and the app has no other drift correction).
  A loop correction moves the map's keyframes, and with them every later pose, relative to the geometry
  already fused from earlier poses; re-anchoring at the first keyframe doesn't cancel that, because the
  correction bends the map rather than moving it whole. On a loop, surfaces fused before and after it can
  come out doubled by the size of the correction. Fusing already-fused geometry again is out of scope.

## Other notes for Task 4

- **Shutdown:** `System::Shutdown()` asks the threads to finish but doesn't wait for or join them;
  upstream commented that out. There is no `System` destructor either. `NativeSlam.close()`, and
  creating a second instance (`closeReleasesNativeState`), will need a patch that joins the
  local-mapping and loop-closing threads.
- **What the library prints:** it writes to `stdout`, which logcat doesn't show. The welcome banner,
  the settings dump and "start VIBA" go there.
- **Frame drawer:** `System` keeps the frame drawer (OpenCV only). Each frame, it copies the image and
  the keypoints for a viewer that no longer exists. It could be dropped if the Pixel's timing needs it.
- **Knowing the IMU has initialised:** `GetTimeFromIMUInit()` is 0 until the current map's IMU is
  initialised, and the runner uses that as its test, which needed no patch. It turns on before the
  first inertial BA has finished, though (see *Initialised early*), so Task 4 needs the stage
  accessor instead.
- **New maps:** a "new map" state (Task 4's `NEW_MAP`) needs the atlas map id, one of the accessors
  above.

## Android: Pixel 8a (Task 4)

**Status: it runs in real time once tracking, with little margin. The gate's p95 of 50 ms is met by the
tracked frames (46–48 ms from the first pose, 47–50 ms for `TRACKING` frames) but not by the whole
segment (59–64 ms), because the 2 s before ORB-SLAM3's visual initialisation take about 100 ms a
frame.** The re-anchored poses have no jumps, and score ATE 0.020–0.030 m against the ground truth.

### Build

- **Library:** `liborbslam3_jni.so`, from the app's CMake build (`add_subdirectory(slam)` under
  `if(ANDROID)`). OpenCV is `OpenCV::opencv_java4` from the package's prefab (`buildFeatures.prefab`).
  Eigen 3.4.1 is fetched by FetchContent from the archive Homebrew's `eigen@3` uses (same SHA-256), headers
  only. arm64-v8a only, as the module already was.
- **C++ runtime:** the prefab requires `c++_shared`, so the module now builds with
  `-DANDROID_STL=c++_shared` (`librecon.so` too). AGP warns that two `libc++_shared.so` are found, the
  NDK 30 one and the OpenCV AAR's (NDK 27), and packages the app's (NDK 30).
- **Optimisation:** the module's `RelWithDebInfo` (`-O2`). A build with `-O3`, as upstream uses, made
  no measurable difference (runs 4 and 5 below), so it isn't kept.
- **Patches 0006 and 0007** add the active map's status (id, VIBA stage, first keyframe's pose) and a
  shutdown that joins the threads plus a `System` destructor (`tools/third_party/README.md`).
- **Patch 0008** (Task 8) puts the frame's own pose in that status, read under the map's update lock
  with the first keyframe's. One of `InitializeIMU`'s `UpdateFrameIMU` calls still writes the current
  frame outside that lock (upstream), but the pose and origin the status holds are read together. The
  patch also sets the VIBA 1/2 "finished" flags only when `InitializeIMU` finished. A VIBA that returned
  early (reset requested, too few keyframes, too short a span, scale too small) has its "started" flag
  cleared, so local mapping tries it again at a later keyframe; upstream never retried it.
  - A retry that ends in "scale too small" has already rewritten the keyframes' velocities and biases
    inside `Optimizer::InertialOptimization`, before `InitializeIMU` checks the scale. Upstream's first
    IMU initialisation does the same when it fails that check.
  - There is no retry cap. Upstream runs the VIBA block only while `mTinit < 50 s`, so retries are
    bounded at one per new keyframe in that window. A cap that gave up would leave the map initialising
    for good.
  - When loop closing merges maps (`MergeLocal2`) into a map whose IMU initialisation hasn't finished,
    it initialises it itself and marks both VIBAs started; the patch marks them finished there too.

  The Mac runner still builds with it.
- **Patch 0009** (camera-only tracking, 2026-11-02) adds, when asked, the frame's tracked map points to
  that status (undistorted keypoint and depth in the frame's camera, at most 1000), for the depth scale.
  `slam_jni.cpp` runs ORB-SLAM3 in monocular mode (`System::MONOCULAR`, no IMU) for Camera only. All nine
  patches apply with `-F0`; the Mac runner still builds, and its monocular-inertial EuRoC V1_01 run gave
  ATE 0.0376 m, scale 0.989 (final trajectory) after it.
- **Patch 0010** (resume fusion on a map merge, 2026-11-13) adds loop closing's latest merge to that status:
  merges started, whether the latest finished, the two map ids, and the earlier map's first keyframe's pose.
  Upstream's monocular `MergeLocal` keeps the earlier map's object and first keyframe and gives it the
  active map's id (`ChangeId`), so the id doesn't change at a merge; only the first keyframe does (the
  interpreter used to read that as a reset). The merge takes a few frames: the active map switches frame
  when `MergeLocal` swaps maps, then the welding bundle adjustment and the move of the rest of the map
  shift the poses a little more (on the Mac: one step of 0.2–1.3 map units at the swap, then 0.01–0.3 at
  the finish, then steady). The interpreter reports those frames as INITIALISING and the merge once it has
  finished. On the Mac (`diag_runner --mono`, phone settings, every other frame, paced), the four glasses
  captures merged 3, 1, 3 and 2 times (ba6c, 7223, 2e27, 7d9a), each time into the map before (ids chain:
  1 into 0, 2 into 1, ...), except 7223's map 5 into map 1. All ten patches apply with `-F0`. In fix round
  1 the patch also reports the merge's change of units and the active map's first keyframe, and both first
  keyframes wherever they are, so that the model's map merged into an older one carries on in its own frame
  and units (`Tracker.keepFrameOf`), and anchors follow live keyframes.
- **Logging:** `slam_jni.cpp` replaces `std::cout`'s and `std::cerr`'s stream buffers with one that writes
  each line to logcat (tag `ORB_SLAM3`; cerr at WARN), on the printing thread. No extra thread.

| | |
|---|---|
| APK size increase | +36.5 MB (compressed entries): `ORBvoc.bin` 34.2 MB deflated (48.7 MB), `liborbslam3_jni.so` 2.4 MB, `libc++_shared.so` +0.13 MB, `librecon.so` −0.18 MB (now on the shared runtime) |
| Vocabulary copy to `filesDir` | 380 ms, once (atomic rename; later starts check the size) |
| Vocabulary load + setup (`NativeSlam` constructor) | 431–594 ms (Mac: 0.07–0.09 s) |
| Native heap | +443 MB after the constructor (mostly the vocabulary), +517–542 MB at the end of the 40 s segment |
| Peak memory | VmHWM 721–740 MB for the whole test process (ART and the test included) |
| After `close()` | native heap back to 9 MB (7 MB before); a second instance starts again at map 0 |

### Test segment

`tools/replay/make_slam_test_assets.py`: V1_01_easy, **40 s from 4 s in** (800 frames, full 752x480:
ORB-SLAM3's `EuRoC.yaml` without `Camera.newWidth/newHeight`, since `SlamSettingsWriter` doesn't
resize either). 20 s can't reach `TRACKING` under the rule that it waits for VIBA 2: on the Mac, VIBA 2
finished 25.2–25.7 s after the start for any start from 0 to 5 s, and 26.0 s on this segment; on the
Pixel 17.7–18.2 s. Starting at 4 s puts the first pose 1.65 s (Mac) and 1.95 s (Pixel) in, inside the
test's 5 s. The test feeds frames at 20 Hz, each when it is due (decoding the PNG counts against its
time), with the IMU as ORB-SLAM3's EuRoC example does.

### Results

`trackMs` is the whole `NativeSlam.track` call. Runs 1 and 2 are the build as kept; 4 and 5 used `-O3`.
"Step 2" fed every other frame (10 Hz, `Camera.fps: 10`).

| Run | First pose | `TRACKING` from | `TRACKING` after that | trackMs, all frames: mean, p95 | From the first pose: mean, p95 | `TRACKING` frames: mean, p95 | Before the first pose (39 frames): mean, p95 | ATE, scale (`TRACKING` poses) | Largest step |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 1.95 s | 18.15 s | 100% | 37.1, 59.2 ms | 33.4, 46.2 | 33.7, 46.5 | 108.1, 155.8 | 0.020 m, 0.989 | 0.037 m |
| 2 | 1.95 s | 17.95 s | 100% | 36.0, 58.8 | 34.2, 48.2 | 34.4, 49.7 | 72.2, 101.2 | 0.023 m, 0.985 | 0.043 m |
| 4 (`-O3`) | 1.95 s | 17.70 s | 100% | 37.5, 62.8 | 34.4, 47.8 | 35.3, 49.6 | 99.1, 134.6 | 0.026 m, 0.982 | 0.033 m |
| 5 (`-O3`) | 1.95 s | 17.70 s | 100% | 36.5, 64.1 | 33.3, 46.3 | 34.0, 46.7 | 98.3, 131.1 | 0.030 m, 0.976 | 0.033 m |
| Step 2 (10 Hz) | 2.10 s | 21.20 s | 100% | 53.7, 121.7 | 50.1, 87.2 | 45.5, 77.6 | 118.5, 159.8 (32 frames) | 0.022 m, 0.981 | 0.074 m |

- **Before the first pose** ORB-SLAM3 extracts 5000 features a frame (its initialisation extractor),
  and those frames take 72–118 ms on average. They are 39 of the 800 frames, just under 5%, so the
  whole-segment p95 lands at their edge; a shorter segment would make it worse, a longer one better.
- **Decimated, each frame takes longer** (`TRACKING` mean 45.5 ms against 34). The likeliest cause is the
  CPU governor running the cores slower at half the load; it wasn't investigated. At 10 Hz the budget is
  100 ms, so the p95 (87 ms from the first pose) fits; 15 fps (66.7 ms) would not.
- **Step 2 also reset its map twice** in the first 4 s ("lost soon after initialisation"): the
  tracker reported `NEW_MAP` both times (same map id, new first keyframe), then initialised again.
- **No jumps:** the largest step between consecutive `TRACKING` poses is 3.3–4.3 cm at 20 Hz, about the
  camera's own motion in 50 ms (Mac: 4.2 cm on the same segment).
- **ATE** is over the `TRACKING` poses only (21.8–22.2 s of ground truth), SE(3)-aligned, scale
  reported: 0.020–0.030 m, scale 0.976–0.989.

### Gate

**The criterion:** p95 tracking time ≤ 50 ms at 640x480-equivalent input. EuRoC is 752x480, 18% more
pixels, and ORB-SLAM3 tracked it at full size.

**Verdict: met while tracking, not over the whole segment.** From the first pose on, p95 is 46.2–48.2 ms
(`TRACKING` frames 46.5–49.7 ms) in four runs, so the margin is small. Over all 800 frames it is
58.8–64.1 ms, because of the 2 s before visual initialisation. For the user to decide before Task 8:
whether that start-up cost counts (Task 8's queue of 3 frames would drop frames then; ORB-SLAM3 should
still initialise, somewhat later, but that wasn't tested), and whether the small margin is enough next to depth and fusion,
which this test didn't run.


## Task 8: tracking in the app (Pixel 8a, 2026-10-31)

**Status: EuRoC V1_01 replayed at 1× through the whole app (tracker, depth and fusion together) scores
ATE 0.039 m, scale 0.989, on the poses it fused, with no jumps. OpenLORIS office1-5 never gets through
ORB-SLAM3's IMU initialisation, on the phone or on the Mac, so it gives no score.**

Setup: the app as built after Task 8 fix round 2 (8 patches), Input "Mac recording over USB", default
stream settings, Logging off. `replay.py` at 1×. The app was launched with `--ez autostart true`, so the
capture starts once the replay's frame rate is measured and stops and saves when the replay ends. Every
keyframe candidate is fused in order. Figures come from the per-frame `TrackingPipeline` log lines.

### EuRoC V1_01_easy, 1×

| | |
|---|---|
| Settings ORB-SLAM3 got | the stream's calibration, `Camera.fps: 20` (measured from the stream), 752×480, radtan distortion |
| Banner | "Move your head slowly to start tracking" from Start (screenshot at 0:07: 0 keyframes), gone once fusion opened |
| First tracked frame / first OPEN | 1.75 s / 21.65 s into the stream: VIBA 2 ended 6 ms before the first OPEN |
| ORB-SLAM3 events | one map reset before IMU initialisation ("IMU is not or recently initialized"; reported as NEW_MAP while the gate was still WAITING_INIT); VIBA 1 and VIBA 2 once each; no timestamp jump, no merge, no early VIBA return |
| Frames tracked / fused | 2819 tracked: 2436 TRACKING, all with the gate OPEN, 1 LOST, 310 INITIALISING, 71 NOT_INITIALISED. One map (0) |
| Queue | at most 3 frames waiting; 58 dropped by the queue (2%), 0 without IMU, 0 IMU readings trimmed |
| trackMs, all tracked frames | mean 38.9, median 36.0, p95 61.9, max 124.9 ms |
| trackMs, TRACKING frames (depth and fusion running) | mean 39.3, median 36.6, p95 60.4, max 91.6 ms |
| ATE of the fused poses vs ground truth (`trajectory.py --gt-format euroc`) | **0.0393 m**, scale **0.9891**, RPE 0.0450 m / 0.449° over 1 s; 2417 of 2436 poses paired (122.9 s) |
| Largest step between consecutive fused poses | 9.8 cm over 100 ms (across a dropped frame) |
| Model | 443 keyframes, 0 skipped, 1.29 M points, `world_up` [0, 0, 1] from the tracker; saved as `room-2026-10-31-0927.ply` (the depth queue took 4 min to drain after the replay, since autostart fuses every candidate) |
| Memory | VmHWM 2.23 GB for the whole app (tracker, depth, fusion and a 1.2 M point model); VmRSS 1.7 GB after the tracker closed |

The ATE meets the Task 8 bound (≤ 0.074 m, twice the Mac's 0.037 m) and matches the Mac's own runs
(0.035–0.056 m). With depth and fusion running, the tracker's p95 is about 60 ms, more than the 50 ms a
20 Hz frame allows. The queue absorbs that by dropping 2% of the frames, and tracking is unaffected.

### NativeSlamTest (Task 4's segment, tracker alone)

All 3 tests pass. On the 40 s segment, TRACKING starts at 17.95 s and is 100% after that.
- trackMs, all frames: mean 45.0, p95 100.1 ms.
- From the first pose: mean 39.7, p95 62.6 ms.
- **TRACKING frames only (441): mean 39.5, p95 58.1 ms.**
- Creating the tracker took 903 ms.
- `closeReleasesNativeState`, with a populated map (120 frames, 66 with poses): native heap 34 MB before,
  504 MB open, 47 MB after close. The second instance starts again at map 0.

These ran after about 20 minutes of heavy replays (thermal status 1, LITTLE cores at 69 °C). Task 4's
cold runs gave a TRACKING p95 of 46–50 ms and creation in 0.4–0.6 s.

### OpenLORIS office1-5 (848×480, 30 fps, IMU noise defaults)

| Replay | Frames tracked | States | Queue drops / no IMU | trackMs mean, p95 | ORB-SLAM3 |
|---|---|---|---|---|---|
| 1× | 1394 of 1589 | 569 INITIALISING, 811 NOT_INITIALISED, 7 LOST, 7 NEW_MAP, no TRACKING | 147 (9%) / 2 | 31.3, 55.4 ms | about 6 map resets "Fail to track local map! IMU is not or recently initialized", 1 "Not enough motion"; VIBA 1 once, near the end |
| 0.5× (no queue pressure) | 1575 | 683 INITIALISING, 882 NOT_INITIALISED, 5 NEW_MAP, no TRACKING | 2 / 2 | 37.1, 61.4 ms | resets, 5 "Not enough motion", 1 "scale too small" at the first IMU initialisation; VIBA 1 once |

The gate never opened, so nothing was fused and there are no poses to score against
`openloris_office1-5.stream.gt.txt`. Two checks show this is not the app:
- At half speed the queue drops nothing, and the outcome is the same.
- On the Mac, the same ORB-SLAM3 build with the phone's own settings file fails the same way (2 runs
  on an EuRoC-layout copy of the sequence, accelerometer interpolated at the gyroscope's times): 14
  resets "Not enough motion for initializing", "scale too small", only 465 of 1589 frames tracked, VIBA
  2 never reached.

The likely causes are the sequence's slow, planar robot motion, which excites the IMU too little for
monocular-inertial initialisation, and the default (datasheet) IMU noise in its calibration. The
host-only runner also aborted once, in its end-of-run `SaveTrajectoryEuRoC` on an empty map ("mutex lock
failed"). The phone never calls that.

### Capture lifecycle on the phone (EuRoC, manual Start)

**Pause and Resume.** During an 8 s Pause the tracker kept tracking: 199 lines, all `state=TRACKING map=0
gate=OPEN`. Two screenshots 8 s apart were identical: "Paused 0:47", dimmed, "42 keyframes · 186 k
points". Resume kept the same tracker (still one open, no shutdown), and fusion carried on (61 keyframes
at Stop). The view's path draws one straight segment across the pause.

**Stop, New capture, Start.** One `Shutdown` at Stop and one new "Tracking with…" at the next Start.
Native heap (allocated):

| Moment | Native heap |
|---|---|
| READY before Start | 208 MB |
| tracking and fusing | 802 MB, then 1031 MB |
| after Stop (tracker closed, fusion volume kept) | 501 MB |
| after New capture | 272 MB |
| second capture, tracker open | 739 MB |
| after its Stop and New capture | 300 MB |

So each tracked capture leaves about 0.6–0.8 MB per second of tracking: about 64 MB after 84 s, and 28 MB
more after the second capture. Patch 0007 already documents that ORB-SLAM3 never frees keyframes and map
points culled during a run (upstream behaviour), and NativeSlamTest's +13 MB after 6 s agrees. Long
sessions with many captures will grow by that much.

**Project 1 replay (`fr3_office_640.stream`).** Unchanged: no tracking banner, 217 keyframes, 0
skipped, saved as `room-2026-10-31-0944.ply`, and zero `TrackingPipeline`, `CaptureTracking` or `ORB_SLAM3`
log lines.
