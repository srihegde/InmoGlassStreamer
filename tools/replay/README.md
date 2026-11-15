# Replay tools

These Mac tools turn a public dataset into a `.stream` recording in the glasses' wire format, then
play it to the Room Reconstruction app on the phone in real time. The Mac plays the glasses' role, so
the app can be tried and measured without the glasses. A TUM RGB-D sequence gives video and camera
poses (project 1); EuRoC and OpenLORIS-Scene give video and IMU, with ground truth to score the
phone's own tracking against (project 2). For captures with the glasses themselves, their run folders and
replaying them, see [Glasses runs](#glasses-runs).

```
TUM sequence ───► convert_tum.py ────────┐
EuRoC sequence ─► convert_euroc.py ──────┼─► .stream ─► replay.py ─► adb forward ─► phone, 127.0.0.1:8765
OpenLORIS ──────► convert_openloris.py ──┘
```

## Setup

Python 3.10 or newer, and ffmpeg (the converter uses it to encode H.264):

```sh
brew install ffmpeg
python3 -m venv tools/replay/.venv
tools/replay/.venv/bin/pip install -r tools/replay/requirements.txt
```

Fetch the downloads. All are kept out of git, and each skips the download when the file is already there:

```sh
tools/datasets/fetch_tum.sh     # TUM fr3/long_office_household, into ~/datasets/tum (or $TUM_DIR)
tools/datasets/fetch_euroc.sh   # EuRoC V1_01_easy, into ~/datasets/euroc (or $EUROC_DIR)
tools/models/fetch_metric3d.sh  # the depth model, into phone-reconstruction/src/main/assets
```

OpenLORIS-Scene is downloaded by hand, see [Streams with an IMU](#streams-with-an-imu-euroc-and-openloris-scene).

Run the tests with `tools/replay/.venv/bin/pytest tools/replay/tests -q`.

## Converting

```sh
tools/replay/.venv/bin/python tools/replay/convert_tum.py \
    ~/datasets/tum/rgbd_dataset_freiburg3_long_office_household recordings/fr3_office_640.stream
```

The file holds the config, the camera intrinsics, a session description with the up direction, the
H.264 codec config, then every frame and every ground-truth pose in time order. Next to it,
`fr3_office_640.stream.json` records how it was made. Options: `--width`, `--height`, `--fps`
(default 30) and `--bitrate`. For glasses-like video, about what Bluetooth can carry, use
`--width 320 --height 240 --bitrate 400000`.

`--no-poses` leaves out the intrinsics and every pose, which is what the glasses send today. Replay
that file to check that the app shows "This input doesn't send camera poses".

## Replaying

1. Start Room Reconstruction on the phone. It listens on port 8765, on the loopback interface only.
2. Run the replay:

   ```sh
   tools/replay/.venv/bin/python tools/replay/replay.py recordings/fr3_office_640.stream
   ```

It runs `adb forward tcp:8765 tcp:8765`, connects, and sends each message at its recorded time.
If the app isn't listening yet it prints "Waiting for the phone app to listen on port 8765…" and
retries until it is, so starting the app a little late is fine. When the recording ends it prints
"Sent N frames in T s" and closes the connection.

| Option | Meaning |
|---|---|
| `--port 8765` | The port, on the Mac and on the phone. The app only listens on 8765. |
| `--speed 1.0` | Playback speed. 2.0 is twice as fast. |
| `--loop` | Repeat the frames, poses and IMU batches until Ctrl-C. Their timestamps keep counting up, and the setup messages are sent once. |
| `--no-adb-forward` | Skip `adb forward`, for a port that is already reachable. |

Ctrl-C stops a replay and prints the summary. The tool looks for adb in `$ADB`, then the PATH, then
`$ANDROID_HOME/platform-tools/adb`, then `~/Library/Android/sdk/platform-tools/adb`. With more than
one device attached, adb refuses to forward; unplug the others.

## Streams with an IMU (EuRoC and OpenLORIS-Scene)

These make the streams the glasses will send in project 2: video, IMU and the camera calibration, so
the phone's ORB-SLAM3 can be run and scored without the glasses.

```sh
tools/replay/.venv/bin/python tools/replay/convert_euroc.py \
    ~/datasets/euroc/V1_01_easy recordings/euroc_v101.stream
tools/replay/.venv/bin/python tools/replay/convert_openloris.py \
    ~/datasets/openloris/office1-1 recordings/openloris_office1-1.stream
```

The file holds `DeviceInfo`, `Config`, `CameraIntrinsics`, `CalibrationInfo` and `CodecConfig`, then the
frames and the IMU in batches of 10 ms, merged in time order (a batch is timed by its first reading). A
gyroscope reading and an accelerometer reading are separate samples, each at its own time (EuRoC's two
share a row, so share a time; OpenLORIS' gyroscope runs at 400 Hz and its accelerometer at 250 Hz).
Options: `--seconds N` keeps the first N seconds of frames, with the IMU around them (handy for a short
test stream); `--bitrate` (default 2 Mbps). Replay them as above, the phone needs no calibration file
because the stream carries one.

**Clock.** The stream uses the dataset's own clock: a frame's pts is its camera timestamp in
microseconds, an IMU sample's time is in nanoseconds, as in the dataset. A pose the phone reports at a
frame's pts is therefore at that time in the ground truth, with no offset to apply, and `t0` in the
sidecar (the first frame's time) is only for reference. This is also what the glasses do with their
`elapsedRealtime` clock.

**Sidecar.** `<out>.json` holds `dataset`, `sequence`, `t0`, `t0_ns`, `width`, `height`, `fps`, `bitrate`,
`seconds`, `frames`, `imuSamples` and `groundtruth`: `{path, format, frame}` (OpenLORIS adds `source`,
`sourceFrame` and `T_base_cam`), or `null` if the sequence has none. Score the phone's trajectory (a TUM
file in seconds, from the poses log) with `trajectory.py`:

```sh
tools/replay/.venv/bin/python tools/replay/trajectory.py --est phone_poses.txt \
    --gt ~/datasets/euroc/V1_01_easy/mav0/state_groundtruth_estimate0/data.csv --gt-format euroc
tools/replay/.venv/bin/python tools/replay/trajectory.py --est phone_poses.txt \
    --gt recordings/openloris_office1-1.stream.gt.txt
```

**Calibration.** `CalibrationInfo` is the JSON of `calibration_json.py` (the schema is in its docstring;
the phone's `Calibration` class reads the same keys). `T_imu_cam` maps points in the camera's frame to
the IMU's frame; `timeOffsetS` is 0. For OpenLORIS that is an assumption: the dataset gives no
camera-IMU time offset, and a scan of the gyroscope's rates against the ground truth's suggests the
gyroscope runs about 10 ms late (+10 ms), which is not applied.
- *EuRoC* (752x480 grayscale, 20 Hz; radial-tangential distortion, k3 = 0; IMU noise from `imu0/sensor.yaml`,
  `isDefault` false): `T_imu_cam` = `inv(T_BS of imu0) * T_BS of cam0`. T_BS is the sensor's pose in the body
  frame, and imu0's is the identity, so this is cam0's `T_BS` as written, which is also ORB-SLAM3's
  `IMU.T_b_c1`. Grayscale frames are encoded as H.264 with neutral chroma (U = V = 128).
- *OpenLORIS-Scene* (D435i colour camera, 848x480, about 30 Hz; the D435i IMU): `sensors.yaml` lists a
  camera's intrinsics as fx, cx, fy, cy; `trans_matrix.yaml`'s matrix for a parent and a child frame maps
  child points into the parent, so `T_imu_cam` is the inverse of its colour-to-gyroscope matrix. The
  dataset has no IMU noise (all zero), so the calibration carries defaults for a D435i's BMI055 with
  `isDefault: true`: noise densities from the datasheet, random walks typical of such chips. The IMU text
  files are used as they are, because they are already corrected with the intrinsics. The script's
  docstring has the evidence for each of these readings.

**OpenLORIS ground truth.** `groundtruth.txt` is the pose of the robot's `base_link` in the OptiTrack
world. The dataset doesn't name the frame; `base_link` is inferred from the data (the robot drives along
its x axis, and gravity comes out along the world's z), and the sidecar's `sourceFrame` says so. The converter moves it to the colour camera with the dataset's `base_link` to colour matrix and
writes camera-to-world poses (TUM format, OpenCV axes) to `<out>.gt.txt`, which the sidecar points to. With
`--gt-poses` the stream also carries these as `CameraPose` messages and a `SessionInfo`, as the TUM
streams do, with the IMU and calibration left in.

**Getting OpenLORIS.** From the OpenLORIS-Scene page
(https://lifelong-robotic-vision.github.io/dataset/scene.html) download `office1-1_7-package.tar` (it holds
one `.7z` per sequence) and `groundtruth.zip` into `~/datasets/openloris`. The data is downloaded content:
unpack each sequence into a folder of its own, don't run anything from it, and keep the scripts elsewhere.
Each sequence's own `groundtruth.txt` is the same file as `per-sequence/<name>/groundtruth.txt` in the zip.

```sh
cd ~/datasets/openloris && mkdir -p _pkg office1-1_x
tar -xf office1-1_7-package.tar -C _pkg office1-1.7z
7zz x -ooffice1-1_x _pkg/office1-1.7z        # brew install sevenzip, for 7zz
mv office1-1_x/office1-1 office1-1 && rmdir office1-1_x && rm -r _pkg
```

Pass the folder that holds `color.txt`. `office1-1` is 27 s long, 809 frames.

**Licences.** OpenLORIS-Scene is CC BY-ND 4.0: no derivatives may be shared. The converted streams and
ground-truth files are derivatives, so they go only under `recordings/` (git-ignored) and must never be
committed or copied anywhere else. EuRoC is "In Copyright - Non-Commercial Use Permitted". See
[Attribution](#attribution).

**What replay sends.** A batch of IMU readings is timed by its first reading. `DeviceInfo`,
`CalibrationInfo`, `FrameTiming`, `GlassesStats` and the rest have no time: each goes out right after the
message before it, in file order. Whatever the phone sends back (clock pings, commands) is read and
dropped, so the connection can't stall on it, and the end of the replay closes the connection after the
phone has read everything. With `--loop` the IMU repeats with the frames, shifted by the same amount;
the point where a pass restarts is a jump the tracker sees.

## Glasses runs

**Capturing.** Face a textured surface, press Start and walk a few steps slowly; keep moving until "Measuring
scale: keep moving" clears (about 7–9 s), and avoid fast head turns. Turning on the spot can't start monocular
tracking. See [CAPTURING.md](CAPTURING.md) for the rest, including what to do after "Tracking lost".

**Run folders.** With Logging on, the phone writes a folder per capture (`runs/<runId>/`): the stream as
received, the phone's timing per frame, the link, clock, poses, model updates, utilization and events.
[RUN_FOLDER.md](RUN_FOLDER.md) describes every file, column, clock and run.json key, and how to compute the
Part A KPIs (throughput, latency, stalls, jitter, bitrate, decoder starvation, derived from the received →
decoded gaps) and the Part B frame–IMU sync error from them. Check a pulled folder with

```sh
tools/replay/.venv/bin/python tools/replay/validate_run.py recordings/runs/<runId>   # --json for the report as JSON
```

It exits 0 when the run is complete and consistent, 1 with failures (listed), 2 when the folder is missing.

**Replaying a run to the phone.** A run's `stream.bin` is a `.stream` file: `replay.py <run>/stream.bin` plays
it to the app like the glasses (the phone's own calibration for the glasses' `deviceId` is used, at the
stream's size).

**Replaying a run on the Mac's ORB-SLAM3.** `stream_to_euroc.py` turns a run into a EuRoC-layout folder and
the settings file the phone writes for the camera + motion sensors mode, so the host runner
(`tools/third_party/README.md`) tracks what that mode's tracker saw, for diagnosing tracking without the
phone. Camera-only runs, the default, are not reproduced exactly (see below):

```sh
tools/replay/.venv/bin/python tools/replay/stream_to_euroc.py recordings/runs/<runId> /tmp/run-euroc \
    --calibration ~/calibration/<deviceId>_640x480.json
build/host-slam/run_euroc_mono_inertial phone-reconstruction/src/main/assets/ORBvoc.bin \
    /tmp/run-euroc/orbslam3.yaml /tmp/run-euroc /tmp/run-euroc/trajectory.txt
```

It decodes every frame with ffmpeg, times each one on the IMU clock as the phone does (pts plus the
calibration's `timeOffsetS`), builds the IMU rows as `ImuSync` does (accelerometer interpolated at each gyro
time, with its hole rules), leaves out the frames `ImuSync` would drop, and, like the phone, keeps every
other frame of a stream over 20 fps; `--tracked-frames <run>/phone-timing.csv` keeps exactly the frames the
phone's tracker got. For the camera + motion sensors mode, `orbslam3.yaml` is what `SlamSettingsWriter` writes
for that calibration and frame rate, except for a calibration with k1 = 0 and another distortion
coefficient set (below). Options for experiments (more or fewer features, IMU noise scales, another time
offset, bias subtraction, a frame step) and the details are in the script's docstring; `conversion.json` records
what was done. Runs logged before 2026-11-02 were tracked with EuRoC's extractor: add
`--n-features 1000 --ini-th-fast 20 --min-th-fast 7` to replay them as they were.

**Where camera-only runs differ.** The phone tracks a camera-only run in ORB-SLAM3's monocular mode with no
IMU; the Mac recipe doesn't. `orbslam3.yaml` always has the IMU block, and doesn't apply `SlamSettingsWriter`'s
rule that writes a k1 of 0 as a tiny value when another distortion coefficient is set, so for such a
calibration ORB-SLAM3's undistortion differs from the phone's. The converter leaves out the
frames `ImuSync` would drop, which camera-only mode still tracks. And the host runner
(`run_euroc_mono_inertial`) runs monocular-inertial only, which doesn't start on head motion, as the phone's
camera + motion sensors mode didn't. So it can fail to track a capture that the phone tracked camera-only.
Depth scale, fusion and merge-resume aren't reproduced either. To check what a camera-only capture did, use the
run folder or replay its `stream.bin` to the phone.

## Simulating a tracker

TUM's poses are motion-capture ground truth. To see how the model degrades with poses like a real
tracker's, the converter can add drift and dropouts (see `drift.py`):

```sh
tools/replay/.venv/bin/python tools/replay/convert_tum.py \
    ~/datasets/tum/rgbd_dataset_freiburg3_long_office_household recordings/fr3_office_drift.stream \
    --drift-percent 1 --yaw-drift-deg-per-m 0.5 --dropout-every-s 20 --dropout-length-s 1
```

| Option | Meaning |
|---|---|
| `--drift-percent 0` | Position drift: s × percent / 100 along one random direction, where s is the path travelled so far. |
| `--yaw-drift-deg-per-m 0` | Heading drift: each pose turns s × this many degrees about the up direction, around the first position. |
| `--dropout-every-s 0`, `--dropout-length-s 0` | Tracking is lost for poses in [k × every + every / 2, + length), k = 0, 1, … |
| `--seed 7` | Picks the drift direction. |

The values go into the `drift` field of the `.stream.json` (`null` when no drift is applied).

## Evaluating a model

`evaluate.py` measures a model saved by the app against TUM's own geometry.

1. Launch the app so it captures the whole replay by itself and saves each keyframe's depth:

   ```sh
   adb shell am start -n com.example.inmoglassstreamer.reconstruction/com.example.reconstruction.MainActivity \
       --ez autostart true --ez save_depth true    # add --ez align_scale false to turn scale alignment off
   ```

   With `autostart` the capture starts at the first frame with a pose, every keyframe candidate is
   fused in order, and the capture stops and saves when the replay ends. It arms itself only while
   the app is ready, so to evaluate again after a capture is done, press New capture (or
   force-stop the app and launch it again) before the next replay. The depth model takes a few
   seconds to load: start the replay after logcat shows `The depth model runs on …`
   (`adb logcat -s MainActivity`), or the capture misses the first frames.
2. Replay the recording, wait for "Saved on the phone as …", then pull the models folder (the
   trailing `/.` stops adb from nesting it):

   ```sh
   adb pull /sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/models/. recordings/models/
   ```
3. Evaluate:

   ```sh
   tools/replay/.venv/bin/python tools/replay/evaluate.py \
       --tum ~/datasets/tum/rgbd_dataset_freiburg3_long_office_household \
       --model recordings/models/room-….ply --stream-json recordings/fr3_office_640.stream.json \
       --sidecar recordings/models/room-….json --depth-dir recordings/models/room-…-depth
   ```

It prints a table and writes `room-….eval.json` next to the model.

### On the emulator

The app has no real-time budget there (the depth model runs on the CPU), so replay slowly, for
example `replay.py … --speed 0.25`. On an Apple-silicon Mac the emulator's kernel advertises SVE that
the host lacks, and the app dies at launch in OpenCV unless the SVE shim is on. See
`tools/emulator/svehide/README.md`:

```sh
export ANDROID_SERIAL=emulator-5554
tools/emulator/svehide/enable.sh
adb shell am force-stop com.example.inmoglassstreamer.reconstruction   # then launch the app afresh
# … replay, pull the models …
tools/emulator/svehide/disable.sh
```

The same shim is needed for `./gradlew :phone-reconstruction:connectedDebugAndroidTest`. A real
phone needs none of this.

- **Reference:** every 10th Kinect depth image (kept within 0.3–4.0 m), back-projected with the
  ground-truth pose interpolated at its time and thinned to one point per 1 cm voxel. This uses
  only the dataset, none of the app's code.
- **Accuracy:** the median and 90th percentile of the distance from each of our points to the
  nearest reference point. Only points inside the reference's bounding box, grown by 10 cm, count.
- **Completeness:** the share of reference points within 5 cm of one of ours.
- **Keyframes** (`--sidecar`): how many were fused and skipped, the mean time of each stage, and the
  scales applied.
- **Depth** (`--depth-dir`): each keyframe's depth map against the Kinect image nearest in time
  (within 20 ms), sampled at the Kinect pixels. "raw" is the depth as the model gave it, "aligned"
  is that times the scale the app applied. AbsRel and δ<1.25 are means over keyframes.
  "Kinect/ours" is the median ratio, above 1 when our depth reads too close: the median of the
  per-keyframe medians, and in brackets the median over all compared pixels pooled.

A drifted recording is still evaluated against the ground truth. Note that nearest-point distances
miss displacement along a surface, so they understate drift.

To see where a model misses the reference, run `coverage_bands.py`:

```sh
tools/replay/.venv/bin/python tools/replay/coverage_bands.py \
    --tum ~/datasets/tum/rgbd_dataset_freiburg3_long_office_household \
    --model recordings/models/room-….ply [--map coverage.png]
```

It sorts the reference points into three classes, by the distance to our nearest point: covered
(within 5 cm, what completeness counts), near miss (a model point 5–15 cm away) and absent (nothing
within 15 cm). It prints the classes for bands of distance from the camera path, with each band's
share of the miss.

A near miss can be a surface in the wrong place or the fringe of a gap, and the distance alone can't
tell which. So the script also splits the near misses by the direction to the model point, measured
against the reference's local normal from a patch about 15 cm in radius:
- **along normal:** likely displaced;
- **gap edge:** sideways, next to an absent point;
- **unclear:** the rest, including neighbourhoods that aren't planar.

`--map` draws all the classes seen from above.

## Attribution

- **Dataset:** EuRoC MAV, Burri et al., "The EuRoC micro aerial vehicle datasets", IJRR 2016
  (https://doi.org/10.3929/ethz-b-000690084), "In Copyright - Non-Commercial Use Permitted". The
  recordings are made from its `V1_01_easy` sequence.
- **Dataset:** OpenLORIS-Scene, Shi et al., "Are We Ready for Service Robots? The OpenLORIS-Scene
  Datasets for Lifelong SLAM", ICRA 2020, CC BY-ND 4.0 (https://lifelong-robotic-vision.github.io/dataset/scene.html).
  The recordings are made from its `office1-1` sequence. They are derivatives, so they stay under
  `recordings/` and are not shared.
- **Dataset:** TUM RGB-D benchmark, Sturm et al., IROS 2012, CC BY 4.0
  (https://cvg.cit.tum.de/data/datasets/rgbd-dataset). The recordings are made from its
  `freiburg3_long_office_household` sequence.
- **`phone-reconstruction/src/main/assets/depth-check.png`** is one frame from that TUM sequence
  (CC BY 4.0), kept as the image for checking the depth model on the phone.
- **Depth model:** Metric3D v2 (BSD-2-Clause) on a DINOv2 backbone (Apache-2.0). The LiteRT export
  is by mlboydaisuke (https://huggingface.co/mlboydaisuke/Metric3D-v2-LiteRT).
