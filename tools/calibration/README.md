# Glasses calibration

A one-time calibration of the Inmo glasses' colour camera and IMU, done on the Mac from two Record-only
captures made with the glasses. It finds:

- the camera's **intrinsics and radtan distortion** (from a ChArUco board), with the reprojection error;
- the **camera-to-IMU rotation and time offset**, by matching the gyro against the rotation seen in the video;
- the **camera-to-IMU translation**, if the board capture pins it down (otherwise `[0, 0, 0]`, and the
  calibration says so);
- the **IMU noise** (noise density and bias random walk of gyro and accelerometer) from a recording with the
  glasses lying still. Without it the phone uses conservative default figures, marked `isDefault: true`.

The result is the calibration JSON that the phone app loads (schema 1, see `tools/replay/calibration_json.py`).
`install.sh` copies it to the phone. The phone app keeps one file per glasses and resolution:
`<deviceId>_<w>x<h>.json`. Intrinsics belong to one resolution, so repeat steps 2, 3 and 5 for each resolution
that will be used (640x480 by default); the noise capture in step 4 does not depend on the resolution, so it is
done once per pair of glasses and its `imu-noise.json` is combined into each resolution's calibration.

**The device id depends on how the glasses app was signed.** `deviceId` is the glasses app's `ANDROID_ID`,
and since Android 8 that is different for each app signing key. Building `glass-transmitter` on another
machine (another debug key) or with a release key gives the same glasses a new `deviceId`, and the phone
then finds no calibration for them ("Calibrate these glasses at 640×480 first"). Recalibrate, or copy the
calibration JSON with its `deviceId` changed to the new one and save it under the name
`calibrate.py name` prints for it (the phone checks that the name and the contents agree), then install it.

## Setup

The tools use the Mac replay environment (`tools/replay/.venv`, ffmpeg) plus OpenCV:

```sh
brew install ffmpeg
python3 -m venv tools/replay/.venv
tools/replay/.venv/bin/pip install -r tools/replay/requirements.txt   # includes opencv-contrib-python
```

Run everything from the repository root. Tests: `tools/replay/.venv/bin/pytest tools/calibration/tests -q`.

## 1. The board

The board is fixed: **7 x 5 squares, 30 mm squares, 22 mm markers, `DICT_5X5_100`** (OpenCV's ChArUco board).

- **Printed (best).** Print `tools/calibration/board.pdf` on A4 at **100 % / "actual size"** (not "fit to page"),
  and stick it on something flat and stiff (a clipboard, a piece of card). Check the scale: the bar under the
  board must measure 100 mm with a ruler. A wavy sheet or a shiny finish hurts accuracy.
- **On the laptop screen.** `tools/replay/.venv/bin/python tools/calibration/calibrate.py board --out board.png`,
  open it full screen, turn the screen brightness up and avoid reflections. Screens differ in size, so measure
  the 100 mm bar on the screen with a ruler and note the squares' real size: 30 mm x measured / 100. Pass it
  as `--square-mm` in step 3. (The intrinsics do not depend on the board's size, but the metric lever arm does.)

`calibrate.py board --out tools/calibration/board.pdf` regenerates the PDF.

## 2. Capture the board, about a minute

Turn **Logging** on in the phone's Settings, connect the glasses, and choose the resolution to calibrate. Tap
**Record only**. For about 60 seconds, with the board in view the whole time:

- **Bring the board into every part of the view.** The lens distortion is only known where the board was
  seen, and a capture that keeps the board in the middle of the picture leaves the focal length and the
  corners of the lens poorly fixed. Move so that the board reaches **each corner and each edge** of the
  frame in turn (top, bottom, left, right, and the four corners), and bring it **closer, so that it fills a
  third or more of the frame**, as well as further away (about 25 cm to 60 cm for the printed board). Tilt it
  too, up to about 45 degrees. Cover the whole picture, then repeat once more;
- rotate the glasses **about all three axes** (nod, shake, tilt your head) at about 20 to 40 degrees per
  second, back and forth, so the gyro and the video both see clear rotation about each axis. Slower
  than about 10 degrees per second the board's pose jitter (about half a degree per frame) hides the motion,
  and the time offset becomes uncertain by many milliseconds;
- keep it sharp: no motion blur, good light. Quick head shakes (about 1 Hz) with a few centimetres of sway
  give the translation fit the acceleration it needs; they are not required.

Tap Done. The capture is `stream.bin` in the run's folder on the phone (`Saved the log as ...` names it),
under `/sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/runs/`. Pull it:

```sh
~/Library/Android/sdk/platform-tools/adb pull \
  /sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/runs/<runId> ~/calibration/board-640x480
```

## 3. Solve the intrinsics and the camera-IMU alignment

```sh
tools/replay/.venv/bin/python tools/calibration/calibrate.py intrinsics ~/calibration/board-640x480/stream.bin
# on a screen that shows 33 mm squares: add --square-mm 33
```

It decodes the video with ffmpeg, finds the board in every frame, picks up to 60 well-spread frames with at
least 12 corners for the intrinsics, and writes `intrinsics.json` next to the stream. The last line it prints
shows the intrinsics, the reprojection error, the time offset (with its uncertainty) and whether the
translation was estimated. Before it, it prints **where the corners were seen** (a grid of 4 columns by
3 rows over the image, as a share of all corners) and **OpenCV's standard deviations** of the intrinsics
(`coverage` and `intrinsicsStd` in `intrinsics.json`), and it **warns** when
any cell on the grid's border (the 4 corner cells and the 6 other edge cells) has under 2% of the corners, or
when fx or fy is uncertain by more than 1%. A low reprojection error does not mean a good calibration: a
board seen only in the middle of the picture fits well there and says nothing about the rest of the lens. On
a warning, capture again with the board in every part of the frame (step 2).

**k3.** The distortion's highest radial term, k3, is **fitted only when the coverage has no gaps** (no "Few corners" warning for
a corner or edge cell). With gaps (a board kept in one part of the picture) k3 trades off against k1 and k2 and the distortion overfits
(on a real capture k1, k2, k3 came out as 0.10, -0.54, +0.52 against a stable 0.01, -0.12 with k3 fixed).
Then k3 is held at 0 (`cv2.CALIB_FIX_K3`), which the tool says on screen, and `intrinsics.json` has
`"k3Fixed": true` and `k3Reason`. `--fit-k3` and `--fix-k3` override the choice either way.

- **Reprojection error: aim for under 0.5 px** (a good capture gives 0.1 to 0.3 px). Above that it warns. Look
  at the board's flatness and sharpness, and capture again with more distances and angles.
- **`timeOffsetS`** is the calibration's convention: *IMU time = camera time + offset*. A positive value means
  the IMU's time stamps run ahead of the camera's. Both are on the glasses' clock; the offset is what is left
  (a frame is stamped at the start of its exposure, so the picture is of about half an exposure later, and
  sensor latency), typically some milliseconds to a few tens. It is found over +-100 ms, first from where
  the camera's and the gyro's angular speeds match best, then sharpened, within +-30 ms of that, by the
  mismatch of the angular velocity vectors, with the camera's rate taken over about 0.15 s (5 frames), not
  frame to frame, because the board pose jitters by half a degree per frame. `timeOffsetStdS` is its
  uncertainty: a slow capture leaves it at several milliseconds (the tool prints it as `+- x ms`); a lively one
  under one. **A missing `+-` means the offset was not refined**: the printed line says `(not refined)`,
  `timeOffsetStdS` is `null`, `timeOffsetRefined` is `false` and `timeOffsetNote` says why (the mismatch was
  lowest at the edge of the +-30 ms window, or had no clear minimum), so the offset is only the first
  estimate, from the speeds, with no uncertainty: rotate faster (20 to 40 degrees per second) and record again.
  The tool refuses a result at the +-100 ms window's edge.
- **Rotation.** `T_imu_cam` carries points from the camera frame to the IMU frame, so its 3x3 part R satisfies
  `omega_imu = R * omega_cam`.
- **Translation** (the camera's origin in the IMU frame) comes from a linear least-squares fit of the
  accelerometer to the board's motion. It is believed only if every axis is within 5 mm, the lever arm is
  under 15 cm, and the angular acceleration stands well above the gyro's noise. The uncertainty it reports
  (`translationStdM` in `intrinsics.json`) is the fit's 1-sigma **multiplied by 3**: the fit assumes white
  residuals, but the board poses' errors follow the motion, and on rendered test captures the error was up to
  3 times the plain 1-sigma. So the 5 mm limit is on that inflated figure. Quick head shakes (about 1 Hz,
  a few centimetres of sway) give the fit what it needs; slow turns do not. A calm capture
  usually fails this: the translation is then `[0, 0, 0]`, `translationEstimated` is `false` in
  `intrinsics.json`, and the calibration's `source` text says so. The glasses' camera and IMU are a few
  centimetres apart, which is small against what the phone's tracking needs, so zero is a fair fallback.
- IMU samples whose time stamp repeats an earlier one are dropped (the glasses pass the sensor's stamps
  through as they come); the tool says how many on screen, and `intrinsics.json` keeps the counts in
  `droppedImuSamples`. If the translation fit itself fails, the rotation and offset stand, the translation is
  0, and `translationFailure` says why.
- If it says the camera and gyro angular speeds "do not match", the board was lost for long stretches or the
  clocks differ by more than 100 ms. If it says the camera turned about one axis only, capture again with
  rotation about all three.

## 4. IMU noise, from a still recording (optional, recommended)

Put the glasses on a table (not on something that vibrates), leave them for **at least 3 minutes**, and make a
second **Record only** capture, then pull it the same way. Do not touch the table.

```sh
tools/replay/.venv/bin/python tools/calibration/calibrate.py imu-noise ~/calibration/still/stream.bin
```

This writes `imu-noise.json`: the gyro's and accelerometer's noise density (`rad/s/sqrt(Hz)`,
`m/s^2/sqrt(Hz)`) and bias random walk (`rad/s^2/sqrt(Hz)`, `m/s^3/sqrt(Hz)`), from an Allan-variance fit
(the line of slope -1/2 at tau = 1 s, and of slope +1/2 at tau = 3 s). Three minutes cannot show a very small
random walk; it is then reported as 0.1 % of the noise density (never exactly 0, which ORB-SLAM3 cannot use).
Without this step the defaults are used: gyro noise
1.7e-3, gyro walk 2e-5, accelerometer noise 2e-2, accelerometer walk 3e-3, marked `isDefault: true`.

## 5. Combine and install

```sh
tools/replay/.venv/bin/python tools/calibration/calibrate.py combine \
  --intrinsics ~/calibration/board-640x480/intrinsics.json \
  --noise ~/calibration/still/imu-noise.json \
  --out ~/calibration/            # leave --noise out to use the defaults
tools/calibration/install.sh ~/calibration/<deviceId>_640x480.json
```

`combine` takes the device id, width and height from the board capture (its `DeviceInfo` and `Config`),
refuses a noise file made with other glasses (the device ids must match), and writes `<deviceId>_<w>x<h>.json`,
a valid calibration (the same checks as the phone's parser). Its `source` names the capture files and says if
the noise is default and whether the translation was estimated.

`combine` also **repeats the intrinsics step's warnings** (on screen, and as a `warnings: ...` list in the
calibration's `source` text) and still writes the file: gaps in the coverage, fx or fy uncertain by over 1%,
k3 held at 0, and a time offset that was not refined. Read them before installing: a calibration with warnings
works, but its intrinsics or time offset are less certain than the numbers look.

`install.sh` checks the file, then runs

```sh
adb -s 45221JEKB01860 shell mkdir -p /sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/calibration
adb -s 45221JEKB01860 push <json> .../files/calibration/<deviceId>_<w>x<h>.json
adb -s 45221JEKB01860 shell ls -l .../files/calibration/<deviceId>_<w>x<h>.json
```

and compares the sizes. It always pushes under the name the phone looks for. Set `ADB_SERIAL` to use another
phone, or `ADB` for another adb binary. The phone's Settings then lists the calibrated resolution, and Start
is enabled for these glasses at that resolution. The phone app should have run once, so its folder exists.

**Next step: capture a room.** Face a textured surface, press Start and walk a few steps slowly, and keep
moving until "Measuring scale: keep moving" clears; turning the head on the spot doesn't start tracking. See
[tools/replay/CAPTURING.md](../replay/CAPTURING.md).

## What is in here

| File | What it does |
|---|---|
| `calibrate.py` | The command line: `board`, `intrinsics`, `imu-noise`, `combine`, `name` |
| `capture.py` | Reads a `stream.bin` (device id, size, frames, IMU) and decodes its video with ffmpeg |
| `charuco.py` | The board, finding it, intrinsics and distortion, the board's pose per frame |
| `board_sheet.py` | The printable `board.pdf` and the on-screen PNG |
| `imu_align.py` | Camera-to-IMU rotation, time offset and (if well conditioned) translation |
| `imu_noise.py` | Allan-variance noise figures, and the default figures |
| `install.sh` | Pushes a calibration to the phone |
| `board.pdf` | The board at true scale on A4 (generated by `calibrate.py board`) |
