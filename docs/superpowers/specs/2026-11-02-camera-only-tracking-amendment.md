# Amendment to the glasses-capture design: camera-only tracking with depth scale

Date: 2026-11-02. Amends `2026-10-30-glasses-capture-design.md` ("VIO" in the phone app section).

## Why

Every real glasses capture so far built no model. ORB-SLAM3's monocular-inertial mode never got past start-up:
it lost each new map within seconds, or rejected the motion as too little. Measured on four captures against
EuRoC, which tracks fine on the phone:

| | Glasses captures | EuRoC |
|---|---|---|
| Frame-to-frame RANSAC inliers (median) | 500–810 | 840 |
| Rotation speed (median) | 8–17 °/s | 13 °/s |
| Linear acceleration (median) | 0.16–0.40 m/s² | 1.17 m/s² |

A head moving gently while walking gives 3–7× less acceleration than EuRoC's drone. Monocular-inertial
start-up needs that acceleration, so it fails. The images themselves are fine. On the same four captures,
ORB-SLAM3's camera-only (monocular) mode tracked 70–80 % of frames, with unbroken stretches of 30–45 s.

**Decided by the user (2026-11-02):** track with the camera only, and take metric scale from the depth model.

## What changes

**Tracking mode.** A new Settings row, *Tracking*, with two choices: *Camera only* (the default) and *Camera +
motion sensors* (the existing monocular-inertial path, kept for experiments). In camera-only mode, ORB-SLAM3
runs in MONOCULAR mode. No IMU goes into it. The ORB settings stay as they are (2000 features, FAST 10/5). In
camera-only mode the tracker keeps the every-other-frame schedule above 20 fps.

**Metric scale from depth.** A monocular map has an unknown scale. For each candidate keyframe, the depth model
(project 1's Metric3D) gives metric depth. A new JNI accessor returns, for the current frame, the pixel and
camera-frame depth of every tracked map point. The keyframe's scale sample is the median of
(model depth at the point's pixel) ÷ (map-point depth). The map's scale is the running median of its samples.
It counts as *settled* once there are at least 5 samples and their spread (median absolute deviation divided by
the median) is under 10 %. Output poses are the re-anchored ORB-SLAM3 poses with their translation multiplied
by the map's scale. A new map starts a new scale.

**Fusion gate.** WAITING_INIT lasts until the map is tracked *and* its scale has settled. While the scale is
settling, keyframes go through depth, and their depth and pose are kept, up to 20 of them. When the scale
settles, the kept keyframes are fused with the settled scale, then fusion continues live. PAUSED_LOST and
PAUSED_NEW_MAP are unchanged, with one exception: a new map that appears before anything was fused simply
becomes the map. In camera-only mode, project 1's triangulation-based ScaleAligner is not used, because the
poses now take their scale from the same depth (it would be circular). It stays in use for stream-pose replays.

**Up direction.** Monocular maps have no gravity. The world's up vector, used for the viewer and the saved
model, is the mean accelerometer direction over the first second of the map. It is rotated into the camera
frame with the calibration's camera–IMU rotation, then into the world frame with that frame's pose. If there
is no IMU, the first camera's −y axis is used.

**Copy.** The init banner "Walk a few steps slowly to start tracking" stays (monocular start-up still needs some
sideways motion). While the scale settles, the banner says "Measuring scale: keep moving". This is new copy.

**Logging.** run.json `tracker` gains `mode` ("camera" | "camera+imu"), `scaleSamples`, `scaleSettledS` (null if
never) and the final scale per map. poses.csv carries the metric (scaled) pose; a new column `scale` holds the
map scale applied (empty before it settled). The validator accepts the new column.

**Unchanged.** The glasses app, the protocol, calibration (only the intrinsics matter in camera-only mode; the IMU
figures are kept for the other mode), logging of the raw stream and IMU, and Record only.

## Risks and what's left to the builder

- **Monocular scale drift** over a long capture: the running median follows slowly. Fused geometry already in
  the model isn't rescaled. The notes should record how scale moves over a capture.
- **Depth model error**: Metric3D's own scale error goes straight into the poses. Project 1 measured it on TUM.
  EuRoC (with ground-truth poses) measures the combined result.
- **The builder decides**: the exact accessor patch shape (a 0009 patch exposing the current frame's tracked
  map points), how pixel lookup in the depth map handles undistortion and the model's framing, and the minimum
  number of points per scale sample (P1's ScaleEstimator uses 30).

## Acceptance

- EuRoC V1_01 replay on the Pixel in camera-only mode: fusion opens. Report the ATE after SE(3) alignment, and
  the scale error of the metric poses without any scale alignment (target: scale within 10 %).
- The four existing glasses captures replayed on the phone from their stream.bin: a model is built in at least
  three of them.
- A new live room capture builds a model.
- All JVM, pytest and host tests pass. The Camera + motion sensors mode still tracks EuRoC as before.

## Addendum (2026-11-13): resume fusion when maps merge

**Decided by the user (2026-11-13), after the device acceptance:**

- **The scale rule stays as written above.** It needs 5 samples within 10 %. On EuRoC this settled at about half the true scale, because Metric3D's scale changes from view to view. The results notes record that.
- **Fusion resumes when maps merge.** After tracking is lost, ORB-SLAM3 starts a new map. Fusion stays paused (PAUSED_NEW_MAP) until ORB-SLAM3 merges that map back into the map fusion was using, which it does when the wearer revisits a place already seen. Fusion then resumes in the fused map's frame and with its scale; no geometry already fused is moved. A merge applies a Sim3, so it can change scale; that change must not be applied twice.
- **New banner.** While paused on a new map, the banner reads "Tracking lost: go back to a place you already scanned". It replaces "Tracking lost: press Stop to save". Stop still saves at any time.
- **Logging.** events.csv records each merge (`map_merged,<from>,<into>`), and run.json `tracker` records `mapMerges` and `fusionResumes`.
- **Acceptance.** A replayed glasses capture fuses keyframes after its first loss, provided ORB-SLAM3 merges the maps. If no capture merges, report this; it is not a failure.
