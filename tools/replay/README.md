# Replay tools

These Mac tools turn a TUM RGB-D sequence into a `.stream` recording in the glasses' wire format,
then play it to the Room Reconstruction app on the phone in real time. The Mac plays the glasses'
role, so the app can be tried and measured without the glasses.

```
TUM sequence ─► convert_tum.py ─► .stream ─► replay.py ─► adb forward ─► phone, 127.0.0.1:8765
```

## Setup

Python 3.10 or newer, and ffmpeg (the converter uses it to encode H.264):

```sh
brew install ffmpeg
python3 -m venv tools/replay/.venv
tools/replay/.venv/bin/pip install -r tools/replay/requirements.txt
```

Fetch the two downloads. Both are kept out of git, and both skip the download when the file is
already there:

```sh
tools/datasets/fetch_tum.sh     # TUM fr3/long_office_household, into ~/datasets/tum (or $TUM_DIR)
tools/models/fetch_metric3d.sh  # the depth model, into phone-reconstruction/src/main/assets
```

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
| `--loop` | Repeat the frames and poses until Ctrl-C. Their timestamps keep counting up, and the setup messages are sent once. |
| `--no-adb-forward` | Skip `adb forward`, for a port that is already reachable. |

Ctrl-C stops a replay and prints the summary. The tool looks for adb in `$ADB`, then the PATH, then
`$ANDROID_HOME/platform-tools/adb`, then `~/Library/Android/sdk/platform-tools/adb`. With more than
one device attached, adb refuses to forward; unplug the others.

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

- **Dataset:** TUM RGB-D benchmark, Sturm et al., IROS 2012, CC BY 4.0
  (https://cvg.cit.tum.de/data/datasets/rgbd-dataset). The recordings are made from its
  `freiburg3_long_office_household` sequence.
- **`phone-reconstruction/src/main/assets/depth-check.png`** is one frame from that TUM sequence
  (CC BY 4.0), kept as the image for checking the depth model on the phone.
- **Depth model:** Metric3D v2 (BSD-2-Clause) on a DINOv2 backbone (Apache-2.0). The LiteRT export
  is by mlboydaisuke (https://huggingface.co/mlboydaisuke/Metric3D-v2-LiteRT).
