# Reconstruction results: TUM fr3/long_office_household (2026-10-23)

The baseline run and the three comparisons from the spec's *Evaluation* section, measured with
`tools/replay/evaluate.py` against TUM's Kinect depth and ground-truth poses.

**Status:**
- **Run (a), the baseline, meets the provisional accuracy bar but misses the completeness bar.**
  The median distance to the reference is 2.2 cm (the bar is under 5 cm). Completeness at 5 cm is
  45.5% (the bar is over 70%).
- The bar is reported, not must-pass. The stop condition (a median over 10 cm) was not hit.
- **The completeness miss is mostly near misses, and their cause is not settled.**
  - 59% of the missed reference is a near miss (a model point 5–15 cm away); 41% has nothing within
    15 cm.
  - The reference beyond 2 m of the camera path, where the model has nothing at all, is only 9% of
    the miss.
  - The distance alone can't tell a surface the model put in the wrong place from the edge of a gap,
    so the near misses were split by the direction to the model point.
  - Run (a)'s near misses split into 24% along the reference normal (likely displaced), 5% sideways
    beside an absent region (likely gap edges) and 71% unclear. Most of the unclear ones lie where
    the reference isn't planar enough to have a normal.
  - Where a normal exists, likely-displaced outnumbers likely-gap-edge about 5 to 1. But 41% of all
    near misses lie within 10 cm of an absent region.

  See *Why completeness is low*.

## How the runs were made

**Device:** the arm64 emulator `emulator-5554` (`StreamCore_Test_API_36`, API 36), not the Pixel 8a,
which was unplugged.
- The depth model ran on the **emulator's CPU**: Automatic chose CPU, since the emulator has no
  usable GPU.
- Its depth is the same as the Pixel's: the Pixel's GPU FP32 path differs from the CPU by 0.13%.
  So the accuracy numbers below should carry over to the Pixel. The **timings do not**: they are
  emulator CPU times (about 2.1 s per keyframe). For Pixel timings see
  `docs/superpowers/notes/2026-10-23-depth-spike.md` (GPU FP32: depth 757 ms mean, fuse 68 ms,
  extract 47 ms per keyframe).
- The app needs the SVE shim on this Mac's emulator (`tools/emulator/svehide/`). It was enabled for
  the runs and disabled afterwards.

**Replay:** every run replayed its recording in full at **0.25×** (87.2 s of video in 349 s), so all
four runs are comparable. The brief says 0.5×; the slower speed was chosen so that the emulator's
CPU, at about 2.1 s per keyframe, keeps up.

**App:**
- A fresh install with default settings: room size Classroom (2 cm voxels, 8 m maximum depth),
  processor Automatic (chose CPU), framing PAD.
- Launched with `--ez autostart true --ez save_depth true`, plus `--ez align_scale false` for run (b).
- With autostart the capture starts at the first frame with a pose and queues every keyframe
  candidate in order. The replay began only after the depth model had opened, so every run captured
  from 0.54 s to about 86.5 s of the recording.
- The emulator kept up at 0.25×, so no candidate was skipped in any run.

**Recordings** (made by `convert_tum.py`; the `.stream` files are in `recordings/`, which git
ignores):

| Recording | Video | Poses |
|---|---|---|
| `fr3_office_640` | 640×480, 2 Mbps | ground truth |
| `fr3_office_320` | 320×240, 400 kbps | ground truth |
| `fr3_office_drift` | 640×480, 2 Mbps | `--drift-percent 1 --yaw-drift-deg-per-m 0.5 --dropout-every-s 20 --dropout-length-s 1 --seed 7` |

The drifted poses:
- The path is 22.2 m long, summed over the 100 Hz ground truth. TUM quotes 21.5 m; the difference
  is motion-capture jitter.
- The heading drifts 11° by the end.
- The position error is 0.27 m at the end, 0.46 m at most and 0.27 m on average.
- Tracking is lost in four 1 s windows, starting at 10, 30, 50 and 70 s.

**Reference geometry:**
- Every 10th Kinect depth image: 251 images, of which 250 are within 20 ms of a ground-truth pose.
- Depth kept within 0.3–4.0 m and back-projected with the FR3 intrinsics and the interpolated
  ground-truth pose.
- Thinned to one point per 1 cm voxel: **2,823,581 points**.
- It is built with numpy in `metrics.py` and shares no code with the app. The spec suggested Open3D;
  the plan fixed this method instead.

**Command per run:**
```sh
tools/replay/.venv/bin/python tools/replay/evaluate.py --tum $TUM_DIR/rgbd_dataset_freiburg3_long_office_household \
    --model recordings/models/room-….ply --stream-json recordings/<recording>.stream.json \
    --sidecar recordings/models/room-….json --depth-dir recordings/models/room-…-depth
```

## Results

| Run | Recording | Alignment | Accuracy median | Accuracy p90 | Completeness at 5 cm | Raw AbsRel | Raw δ1 | Aligned AbsRel | Aligned δ1 | Kinect/ours, raw → aligned | Keyframes fused / skipped | depth | align | fuse | extract | Points |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| (a) Baseline | `fr3_office_640` | on | **2.2 cm** | 18.1 cm | **45.5%** | 0.116 | 0.871 | 0.094 | 0.926 | 1.075 → 1.008 | 151 / 0 | 2134 ms | 9.8 ms | 9.7 ms | 6.9 ms | 196,050 |
| (b) Alignment off | `fr3_office_640` | off | 2.5 cm | 18.9 cm | 40.5% | 0.115 | 0.878 | 0.115 | 0.878 | 1.069 → 1.069 | 145 / 0 | 2141 ms | 0.3 ms | 9.0 ms | 5.9 ms | 182,351 |
| (c) Glasses-like video | `fr3_office_320` | on | 3.9 cm | 20.6 cm | 38.2% | 0.176 | 0.640 | 0.114 | 0.880 | 1.171 → 1.001 | 130 / 0 | 2131 ms | 5.0 ms | 9.4 ms | 6.4 ms | 196,674 |
| (d) Drift and dropouts | `fr3_office_drift` | on | 4.3 cm | 21.3 cm | 36.7% | 0.112 | 0.885 | 0.098 | 0.922 | 1.064 → 1.011 | 133 / 0 | 2118 ms | 9.0 ms | 8.6 ms | 6.6 ms | 187,859 |

**How to read the columns:**
- **Accuracy:** the distance from each of our points to the nearest reference point. Only points
  inside the reference's bounding box, grown by 10 cm, count; that is all of them in (a) and (b),
  and all but 17 and 531 points in (c) and (d).
- **Completeness:** the share of reference points within 5 cm of one of ours.
- **Depth columns:** each keyframe's dumped depth map against the Kinect image nearest in time.
  - Keyframes compared: (a) 147, (b) 141, (c) 126, (d) 129. Four per run had no Kinect image
    within 20 ms.
  - AbsRel and δ1 are means over keyframes.
  - "Kinect/ours" is the median of the per-keyframe median ratios; above 1 means our depth reads too
    close.
  - The pooled median over all compared pixels, which is how the depth spike reported it, is a
    little higher. Raw → aligned: (a) 1.082 → 1.007, (b) 1.084, (c) 1.186 → 1.004,
    (d) 1.075 → 1.009.
  - "Aligned" multiplies the depth by the scale the app applied. The median applied scale was 1.069
    in (a), 1.198 in (c) and 1.065 in (d).
- **Stage timings:** means per fused keyframe, on the **emulator CPU at 0.25×** (see above).
  - **align includes writing the depth dump.** The dump exists only with `save_depth`, and Task 15
    counts its disk write in the align stage.
  - In run (b) alignment is off, so align is the dump write alone: 0.3 ms. The write is therefore
    negligible, and runs (a), (c) and (d) spend about 5–10 ms on alignment itself.
- **Keyframe counts** differ between runs (130–151) although the recordings have the same length.
  The keyframe choice depends on which decoded frames arrive. The likely cause is that the debug
  decoder drops some frames, a known behaviour accepted in Task 7.

## The provisional bar

The bar for the office sequence (spec, *Targets*) is a median accuracy under 5 cm and completeness
over 70% at 5 cm. It is measured and reported, not must-pass.

| Run | Median < 5 cm | Completeness > 70% |
|---|---|---|
| (a) Baseline | **yes** (2.2 cm) | **no** (45.5%) |
| (b) Alignment off | yes (2.5 cm) | no (40.5%) |
| (c) Glasses-like video | yes (3.9 cm) | no (38.2%) |
| (d) Drift and dropouts | yes (4.3 cm) | no (36.7%) |

**Run (a) misses the bar on completeness, not by a wide margin on accuracy.** The plan's stop rule
(report before Phase E if the median is over 10 cm) does not apply. Whether to spend time on
completeness before moving on is the user's call (spec: "the user decides").

## The comparisons

**1. Scale alignment on (a) against off (b).**
- Alignment brings the depth scale to Kinect's: the Kinect/ours median goes from 1.075 to 1.008.
  AbsRel falls from 0.116 to 0.094, and δ1 rises from 0.871 to 0.926.
- In the model, it gives a slightly lower median (2.2 against 2.5 cm) and higher completeness
  (45.5% against 40.5%).
- At 640×480 alignment is a modest gain, because the focal-length formula already gets the scale
  within about 7–8%.

**Run (b) is the out-of-sample check of the 616/448 focal factor.** The factor was calibrated on 5
frames of this sequence (depth spike). With no alignment, run (b) measures it on 141 keyframes spread
over the whole recording:

| | Kinect/ours, pooled over all pixels | Kinect/ours, median of per-frame medians | AbsRel | δ1 |
|---|---|---|---|---|
| Spike, 5 frames, PAD (CPU) | 1.080 | 1.094 | 0.090 | 0.957 |
| Run (b), 141 keyframes | 1.084 | 1.069 | 0.115 | 0.878 |

- **The scale holds out of sample.** Pooled the same way as the spike's figure, the ratio is 1.084
  against 1.080, so depth still reads about 8% too close.
  - The spike's per-frame medians were 1.167, 1.020, 0.997, 1.106 and 1.094.
  - The two statistics differ because the pooled one gives more weight to frames with more valid
    pixels.
- The per-pixel error is larger than on the 5 spike frames, so those frames were easier than the
  sequence as a whole.
- The remaining 7–8% is what alignment removes: the applied scale settles near 1.07 in (a).
- Caveat: this is the same sequence, so it says nothing about classrooms or auditoriums, where the
  spike notes warn the factor may drift.

**2. 640×480 at 2 Mbps (a) against glasses-like 320×240 at 400 kbps (c).** This tells P2 what it
needs from Bluetooth.
- **Without alignment the low-quality video's depth is much worse.** It reads 17% too close
  (Kinect/ours 1.171 against 1.075), with AbsRel 0.176 and δ1 0.640.
  - The network's scale changes with the input. At 320×240 the frame is enlarged 1.4× into the
    448 input; at 640×480 it is shrunk 0.7×.
  - This run cannot tell how much of that comes from the resolution and how much from the bitrate.
- **Scale alignment recovers it.** The applied scale has a median of 1.198, and the aligned depth
  (AbsRel 0.114, δ1 0.880, Kinect/ours 1.001) is as good as run (b)'s at full quality.
- **The model degrades but stays under the accuracy bar:** median 3.9 cm against 2.2 cm,
  completeness 38.2% against 45.5%.
- **For P2:**
  - 320×240 at 400 kbps gives a usable model, but only with scale alignment on.
  - It also needs poses good enough for alignment to triangulate. In this run 125 of 130 keyframes
    got a scale measurement.
  - More resolution or bitrate buys accuracy (3.9 → 2.2 cm median) and some completeness.

**3. Ground-truth poses (a) against drift and dropouts (d).**
- **Drift costs accuracy:** the median roughly doubles (2.2 → 4.3 cm), and completeness falls from
  45.5% to 36.7%.
  - The model is still under the 5 cm bar, with poses whose error reaches 0.27 m by the end
    (0.46 m at most) and whose heading turns 11°.
  - **This understates the drift.** Accuracy and completeness use the nearest reference point. So
    a surface displaced along itself still scores as close: a wall slid sideways, or a floor shifted
    within its plane. Only displacement across surfaces counts. That is part of why a 0.27 m position
    error shows up as a median of only 4.3 cm.
- **Depth and alignment are almost unaffected:** aligned AbsRel 0.098 against 0.094. Alignment
  triangulates between nearby keyframes, whose relative poses barely drift.
- **Dropouts were handled as designed:** no keyframe was fused inside any of the four lost-tracking
  windows. Run (a) fused 5 keyframes in those same intervals.
- **For P2:**
  - With drift of about 1% of the distance travelled, this room's model stays under the 5 cm
    median bar.
  - Because the metric hides displacement along surfaces, that is a lower bound on the harm, not
    proof that such drift is tolerable.
  - Judging that needs a drift-sensitive check, for example the distances between matched
    landmarks or the model's alignment to the ground-truth frame.

## Why completeness is low

These are observations, to help the user decide; nothing in the app was changed.

`tools/replay/coverage_bands.py` puts each reference point into one of three classes, by the distance
to our nearest point:
- **covered:** within 5 cm, which is what completeness counts;
- **near miss:** a model point 5–15 cm away;
- **absent:** nothing within 15 cm.

It also splits the reference into bands by distance from the ground-truth camera path, and gives each
band's share of all missed points (near misses plus absent). Run (a):

```
Distance from path    Share of ref    < 5 cm   5-15 cm   > 15 cm  Share of miss
all                         100.0%     45.5%     32.3%     22.2%         100.0%
0-1 m                        17.8%     56.2%     41.1%      2.7%          14.3%
1-1.5 m                      48.9%     54.9%     35.6%      9.5%          40.5%
1.5-2 m                      28.5%     30.5%     26.5%     43.0%          36.3%
2+ m                          4.9%      0.0%      0.1%     99.9%           8.9%
```

**Most of the miss is near misses.**
- 32.3% of the reference is near misses and 22.2% absent, so 59% of the missed reference has a model
  point 5–15 cm away.
- Within 1.5 m of the path, where two thirds of the reference lies, the misses are mostly near
  misses: 41% and 36% of those bands, against 3% and 10% absent.

**The far-range cutoff is a secondary effect.**
- No model point is more than about 2.2 m from the path, so the 4.9% of the reference beyond 2 m is
  all absent.
- That is 8.9% of the miss. Covering all of it would lift completeness only to about 50%.
- The 1.5–2 m band is mixed: 26.5% near misses and 43.0% absent.

The other runs show the same split:

| Run | Covered | Near miss | Absent | Share of the miss beyond 2 m |
|---|---|---|---|---|
| (a) Baseline | 45.5% | 32.3% | 22.2% | 8.9% |
| (b) Alignment off | 40.5% | 31.3% | 28.2% | 8.2% |
| (c) Glasses-like video | 38.2% | 36.0% | 25.8% | 7.9% |
| (d) Drift and dropouts | 36.7% | 38.2% | 25.1% | 7.7% |

- Lower-quality video (c) and drift (d) lose 7–9 points of covered reference against (a):
  - (c) splits the loss between near misses (+3.7) and absent (+3.6);
  - (d) loses it mostly to near misses (+5.9, against +2.9 absent).
- Turning alignment off (b) mostly loses the 1.5–2 m band: 61.6% of it is absent, against 43.0%.
- But (b) beats (a) close to the path: 67.6% of the 0–1 m band is covered, against 56.2%.
  - One possibility is that the depth model's scale error changes with distance. A single scale
    per keyframe would then help far surfaces and hurt near ones.
  - This was not checked.

**What a near miss is.** A model point 5–15 cm away fits two different failures, and the distance
alone can't tell them apart:
- a surface the model has, but in the wrong place;
- the fringe of a region the model doesn't have, where the nearest model point is the edge of the
  surface next to the gap.

So `coverage_bands.py` also splits each near miss by the direction from the reference point to that
model point, compared with the local normal of the reference:
- **along normal** (likely displaced): |cos| > 0.8, within about 37° of the normal;
- **gap edge** (likely the fringe of a gap): |cos| < 0.5, mostly sideways, and within 10 cm of an
  absent reference point;
- **unclear:** the rest. That is neighbourhoods not planar enough to have a normal (planarity below
  0.5), angles in between, and sideways offsets with no absent point nearby.

**How the normal is measured.**
- The normal and the planarity, (λ2 − λ3)/λ1, come from the 80 nearest points of the reference
  thinned to 5 cm voxels: a patch about 15 cm in radius.
- That scale is needed because **the reference is a shell a few centimetres thick**, from Kinect
  noise and small pose errors across 250 views. In 20 cm patches at floor height, its spread along
  the normal has a median σ of 2.5 cm.
- At the 1 cm scale (40 nearest points, about 2 cm radius), a patch has σ ≈ 1 cm in all three
  directions, so its "normal" is noise. A first check at that scale gave a median |cos| of 0.60,
  close to the 0.5 that random directions give.
- At 11–18 cm radius, the split among planar points is stable: about 55% along the normal and about
  11% gap edge.

Run (a), as shares of each band's near misses ("Planar": neighbourhood planarity ≥ 0.5; "By absent":
within 10 cm of an absent point, whatever the direction):

```
Distance from path    Near misses  Along normal  Gap edge   Unclear    Planar  By absent
all                         32.3%         24.2%      4.6%     71.1%     43.6%      41.3%
0-1 m                       41.1%         15.6%      1.7%     82.7%     25.3%      43.0%
1-1.5 m                     35.6%         24.5%      4.5%     71.1%     43.0%      41.3%
1.5-2 m                     26.5%         32.1%      7.9%     60.1%     62.9%      39.6%
2+ m                         0.1%         90.8%      0.0%      9.2%     90.8%     100.0%
```

All four runs, as shares of their near misses:

| Run | Near misses (share of reference) | Along normal | Gap edge | Unclear | Planar | By absent |
|---|---|---|---|---|---|---|
| (a) Baseline | 32.3% | 24.2% | 4.6% | 71.1% | 43.6% | 41.3% |
| (b) Alignment off | 31.3% | 33.6% | 4.1% | 62.3% | 48.8% | 44.5% |
| (c) Glasses-like video | 36.0% | 22.7% | 5.6% | 71.7% | 44.3% | 41.0% |
| (d) Drift and dropouts | 38.2% | 17.8% | 10.0% | 72.2% | 43.3% | 54.0% |

**Most near misses can't be classified.**
- In (a), 56% of them sit in neighbourhoods that aren't planar at the 15 cm scale. Judging by the
  map, these are mostly the desk with its clutter, and object edges.
- Close to the path it is worse: only 25% are planar in the 0–1 m band.
- So the split describes the planar parts of the room and says little about the clutter.

**Where the reference is planar, the near misses look mostly displaced.** Of (a)'s planar near
misses, 55% are offset along the normal (24.2 of 43.6) and 11% are gap edges (4.6 of 43.6).

**Gaps still play a part.**
- 41% of (a)'s near misses lie within 10 cm of an absent point, whatever the direction.
- The map below shows a ring of near misses round the whole model, mostly unclear, with a thin
  gap-edge rim on the outside.

**A check that the split sees what it should:** with alignment off (b), along normal rises from
24.2% to 33.6%. There, depth is consistently about 8% too close, and a scale error moves surfaces
along the viewing direction. Drift (d) moves the near misses towards gaps: 10.0% gap edge, and 54%
within 10 cm of an absent point.

![Run (a) from above, coloured by class](img/2026-10-23-results-coverage-a.png)

*Run (a) seen from above (`coverage_bands.py --map`). Each 1 cm column is coloured by the class most
of its reference points have: grey covered, blue along normal (likely displaced), orange gap edge,
pale yellow unclear near miss, red absent.*
- *Blue patches lie near the model's outer edge.*
- *A ring of mostly unclear near misses, with a thin orange rim, runs round the whole model, and
  unclear near misses fill the desk clutter.*
- *The view exaggerates the red periphery, which is sparse, distant points spread over a large
  area. Absent points are 22% of the reference, and those beyond 2 m of the path only 4.9%.*

**Each keyframe disagrees with the fused model.** For every 5th keyframe of (a), I back-projected its
aligned depth and checked which of its pixels land within 5 cm of the saved model:

| Predicted depth | Share of pixels | Within 5 cm of the model |
|---|---|---|
| 0.3–1 m | 11% | 64% |
| 1–2 m | 55% | 54–57% |
| 2–3 m | 22% | 44–50% |
| 3–4 m | 5% | 16% |
| 4–8 m | 6% | 1% |

Even at 0.3–2 m, a third to almost half of a keyframe's own pixels are more than 5 cm from the
surface the fusion made from all keyframes. This compares views with each other through the fused
model. AbsRel against Kinect does not: it measures each view's error, and an error shared by all
views would displace the model without making views conflict.

**Possible causes, by kind of miss.** These are hypotheses from reading the fusion code
(`tsdf_volume.cpp`, `depth_filter.cpp`), not tested. The along-normal / gap-edge split above is
itself only a likely reading of each near miss.

1. **Displaced surfaces.** These are the along-normal near misses: 24% of (a)'s near misses, and 55%
   of the planar ones. *Lever: depth consistency and the fusion band.*
   - Each keyframe's aligned depth is off by about 9% against Kinect (AbsRel 0.094). That is roughly
     14 cm at 1.5 m, against a truncation band of ±8 cm (4 voxels of 2 cm).
   - How much of that error differs from view to view was not measured directly. The per-keyframe
     check above suggests much of it does.
   - **Small disagreements (under 8 cm) shift the surface.** The views' signed distances are
     averaged within the band, so the zero crossing lands between them, away from the true surface.
   - **A shared scale error shifts it too.** Run (b) shows this: along-normal near misses rise from
     24% to 34% without alignment.
2. **Gap edges and absent regions.** These are the gap-edge near misses (5% of (a)'s near misses, but
   41% of them lie within 10 cm of an absent point) and the 22% of the reference that is absent.
   *Lever: coverage, the integration weights and extraction.*
   - **Disagreements larger than the band erase the nearer surface.**
     - In `update_block` (lines 184–192), each voxel of a block the view touches takes a signed
       distance of min(1, sdf / trunc), where sdf is the view's depth minus the voxel's depth. That
       is +1, free space, for every voxel more than 8 cm in front of the view's surface.
     - A view touches the blocks within the band of its own surface (the allocation pass, lines
       72–90). A block is 16 cm across, so voxels up to roughly 24 cm in front of that surface can
       be in a touched block.
     - So a view that sees a surface 8–24 cm farther than another view writes free space over the
       other view's zero crossing, which leaves holes.
   - **Far surfaces rarely pass the extraction weight.** Each view adds a weight of min(1, 1/z²), and
     a voxel needs at least 0.5 (`min_extract_weight`) to be extracted. That is 2 consistent views at
     2 m, 5 at 3 m and 8 at 4 m. This fits the cutoff near 2 m from the path.
   - **The flying-pixel filter** drops pixels next to depth jumps of more than 8%, which removes
     edges and thin structures.
3. **Unclear near misses** (71% of (a)'s near misses). These can't be attributed with this method,
   because the reference around them isn't planar at the 15 cm scale. Telling them apart would need
   a cleaner reference (for example a fused Kinect mesh) or a per-object analysis.

**Levers:**
- The spec's levers target the depth itself: a larger depth input, the fallback models, and
  different weighting and filtering.
- For displaced surfaces, the fusion could also change: a wider truncation band, or rejecting views
  that disagree with the volume.
- For gap edges and absent regions: lower or distance-aware extraction weights, and a limit on how
  far in front of its surface a view may carve free space.
- The cheapest test of the depth-consistency hypothesis is to measure the disagreement between
  overlapping keyframes' depth maps directly.

**The p90 of about 18–21 cm in every run** is a tail of points far from any reference surface. In
(a), points within 1 m of the camera path have a median error of 3.6 cm but a p90 of 42 cm. This was
not investigated further. The candidates are surfaces the Kinect does not measure (closer than about
0.5 m, dark or shiny materials) and depth-model halos at object edges.

## Files

The models were pulled from the emulator into `recordings/models/`, which git ignores. Each run has
`room-….ply`, `room-….json`, `room-…-depth/` (the depth dump) and `room-….eval.json` (the evaluation).
The names use the emulator's clock, which is UTC, hence 10-24.

| Run | Model |
|---|---|
| (a) | `recordings/models/room-2026-10-24-0238.ply` |
| (b) | `recordings/models/room-2026-10-24-0245.ply` |
| (c) | `recordings/models/room-2026-10-24-0251.ply` |
| (d) | `recordings/models/room-2026-10-24-0257.ply` |

![The Done screens of runs (a) to (d), left to right](img/2026-10-23-results-done-screens.png)

*The Done screens of runs (a), (b), (c) and (d), left to right.* Each shows "Saved on the phone as
room-….ply", the keyframe and point counts, and the model of the office desk with the camera path.
In (d) the model and the path are visibly turned by the heading drift.

## Caveats

- **One run per condition.** Run-to-run variation was not measured, and the keyframe sets differ
  slightly between runs (see *Keyframe counts*). Treat differences of a few tenths of a centimetre or
  a few points of completeness as noise.
- **The reference is Kinect depth.** Its noise grows with range, to several centimetres at 4 m. It
  misses dark and shiny surfaces, and it stops at 4 m while the app fuses out to 8 m.
- **Emulator CPU at 0.25×.** On the Pixel at 1×, the keyframe worker cannot keep up (about 0.9 s per
  keyframe). With autostart every candidate is still fused in order, so the model should match;
  only the timings change. This should be confirmed on the Pixel in Task 18.

## Pixel 8a confirmation run (2026-10-24)

Run (a) repeated on the Pixel 8a (`45221JEKB01860`, Android 17), to confirm the emulator baseline
on the real phone (Task 18). Nothing in the app was changed.

**How it was made**
- Clean install: `adb shell pm clear com.example.inmoglassstreamer.reconstruction`, then
  `./gradlew :phone-reconstruction:installDebug`. Default settings: room size Classroom (2 cm
  voxels, 8 m), processor Automatic, framing PAD.
- **Processor: GPU** (FP32). Automatic's trial on the first launch logged
  `Chose GPU from [ACCELERATOR available=false, GPU … 528.7 ms, CPU … 4494.7 ms]`.
  - Opening the model on that first launch took 27 s (process start 01:17:51.3 to
    `The depth model runs on GPU` at 01:18:18.6). A second clean launch took 28 s. With the choice
    cached, it took 3.0 s.
  - "Preparing the depth model…" shows above a disabled Start while the model opens, once a stream
    is connected. With no stream connected, the "waiting" banner outranks it, as `StatusText.banner`
    intends.
- **Point budget:** `Capture started; the model may hold up to 4026531 points`. That is 3/5 of the
  512 MiB large heap at 80 bytes per point. This run used 212,630 points, 5.3% of it.
- Launched with `--ez autostart true --ez save_depth true`. The replay started after
  `The depth model runs on GPU`, at **1×**, no loop: "Sent 2585 frames in 87.2 s".
- **Conditions:** charging, Stay awake on, no other app playing media. Thermal status stayed 0
  (none) for the whole run, polled every 10 s. The Task 13 milestone run was throttled (status 2)
  and had YouTube playing in picture-in-picture; this run had neither.

**Results** (the emulator's run (a) repeated from *Results* for comparison):

| Run | Device | Accuracy median | Accuracy p90 | Completeness at 5 cm | Raw AbsRel | Raw δ1 | Aligned AbsRel | Aligned δ1 | Kinect/ours, raw → aligned | Keyframes fused / skipped | depth | align | fuse | extract | Points |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| (a) Baseline | emulator, CPU, 0.25× | 2.2 cm | 18.1 cm | 45.5% | 0.116 | 0.871 | 0.094 | 0.926 | 1.075 → 1.008 | 151 / 0 | 2134 ms | 9.8 ms | 9.7 ms | 6.9 ms | 196,050 |
| (a) Pixel | Pixel 8a, GPU, 1× | 2.6 cm | 22.0 cm | 44.5% | 0.118 | 0.860 | 0.093 | 0.931 | 1.076 → 1.001 | 217 / 0 | 587 ms | 32 ms | 37 ms | 21 ms | 212,630 |

- 207 keyframes were compared with Kinect depth; 10 had no Kinect image within 20 ms.
- Pooled over all compared pixels, Kinect/ours goes from 1.081 to 1.001 (emulator 1.082 → 1.007).
- Applied scale: median 1.075 (0.936–1.273); emulator 1.069. Per-keyframe scale: median 1.078
  (0.885–1.446), measured on 205 of 217 keyframes. Two keyframes had no partner (the first two) and
  10 got no scale measurement.

**Timings** (logcat tag `Pipeline`, all 217 keyframes; the sidecar gives the same means):

| Stage | Mean | Median | Min | Max |
|---|---|---|---|---|
| depth | 587 ms | 585 ms | 561 ms | 850 ms |
| (model inference, within depth) | 545 ms | 545 ms | 526 ms | 601 ms |
| align (includes the depth dump write) | 32 ms | 30 ms | 7 ms | 107 ms |
| fuse | 37 ms | 36 ms | 19 ms | 115 ms |
| extract | 21 ms | 18 ms | 3 ms | 107 ms |
| total | 677 ms | 671 ms | | |

- The depth, model and fuse maxima are all on the first keyframe after launch.
  - Align's maximum is on keyframe 3, the first one with a scale measurement.
  - Extract's is on keyframe 200, in the drain. Keyframes 198–203 were all a little slower.
- No drift over the run: model inference averaged 548 ms over the first half and 541 ms over the
  second.
- **The worker does not keep up at 1×:** keyframes came about every 0.4 s of recording, and each
  took 0.68 s. With autostart every candidate was queued and fused in order (0 skipped), so the drain
  ran on for **62 s after the replay ended** (input lost at 01:24:34.9, last keyframe at
  01:25:36.9).
  - During the drain the chip read "Done · 1:26" with "Saving…", and the model kept growing.
  - Saving took 0.8 s.
- This confirms the expectation in *Caveats*: every candidate is fused, and only the timings change.
  The keyframe time is 0.68 s, not the 0.9 s that was expected; that figure came from the throttled
  milestone run.
- Against the depth spike's Pixel GPU figures (depth 757 ms, fuse 68, extract 47, from the warm,
  throttled milestone run), this cool run is faster in every stage.
- **Logcat:** no crash, no out-of-memory and no app error.
  - One warning: `FrameDecoder: Decoder has no free input buffer; skipping to the next keyframe`, 0.5 s
    after the stream connected (see the first keyframe below).
  - The only E line in the app's process is the framework's
    `ConsumerBase: [ImageReader-640x480…] abandonLocked`, at the moment the input disconnected and
    the decoder's surface was released.

**Why the keyframe counts differ (217 against 151)**
- The Pixel's hardware decoder delivers the frames that the emulator's decoder drops (see
  *Keyframe counts*), so more candidates pass the keyframe selector.
- The capture starts later: the first keyframe is at 1.07 s of the recording, against 0.54 s on the
  emulator. At connect the decoder had no free input buffer and skipped to the next IDR frame. The
  recording has one every second (GOP 30). So about 0.5 s of video at the start was not captured.

**Coverage** (`coverage_bands.py`):

```
Distance from path    Share of ref    < 5 cm   5-15 cm   > 15 cm  Share of miss
all                         100.0%     44.5%     34.4%     21.2%         100.0%
0-1 m                        17.8%     53.8%     41.1%      5.2%          14.8%
1-1.5 m                      48.9%     52.6%     39.7%      7.7%          41.7%
1.5-2 m                      28.5%     32.3%     26.8%     40.9%          34.7%
2+ m                          4.9%      0.0%      0.3%     99.7%           8.8%
```

| Run | Covered | Near miss | Absent | Share of the miss beyond 2 m | Near misses: along normal | Gap edge | Unclear | Planar | By absent |
|---|---|---|---|---|---|---|---|---|---|
| (a) emulator | 45.5% | 32.3% | 22.2% | 8.9% | 24.2% | 4.6% | 71.1% | 43.6% | 41.3% |
| (a) Pixel | 44.5% | 34.4% | 21.2% | 8.8% | 27.9% | 4.4% | 67.6% | 44.1% | 49.8% |

![Pixel run (a) from above, coloured by class](img/2026-10-24-pixel-coverage-a.png)

*Pixel run (a) from above (`coverage_bands.py --map`), with the same colours as the emulator's map above.*

**Where the accuracy difference lies.** The model's points were sorted by their distance from the
ground-truth camera path:

| Distance from path | Emulator: share of points, median, p90, > 15 cm | Pixel: share of points, median, p90, > 15 cm |
|---|---|---|
| 0–1 m | 24.7%, 3.6 cm, 42.4 cm, 28.0% | 23.7%, 5.8 cm, 47.1 cm, 36.2% |
| 1–1.5 m | 53.4%, 1.6 cm, 13.1 cm, 8.3% | 52.3%, 1.9 cm, 12.8 cm, 7.4% |
| 1.5–2 m | 21.8%, 3.1 cm, 13.7 cm, 6.6% | 24.1%, 2.9 cm, 13.1 cm, 6.9% |

**Judgement: consistent with the emulator baseline.** One run each, with different keyframe sets.
- **Depth and scale are within noise:** AbsRel 0.118 against 0.116 raw, and 0.093 against 0.094
  aligned. The applied scale is 1.075 against 1.069. This fits the depth spike's finding that the
  GPU's FP32 depth matches the CPU's within 0.13%.
- **Completeness is within noise:** 44.5% against 45.5%, with the same split into covered, near
  miss and absent.
- **The median is at the edge of noise:** 2.6 cm against 2.2 cm. It is still well under the 5 cm
  bar.
- **The p90 is worse than any emulator run:** 22.0 cm, against 18.1 cm, with 18.1–21.3 cm across runs
  (a)–(d).
  - The increase is confined to points within 1 m of the camera path: the share over 15 cm goes from
    28% to 36%.
  - From 1 m outwards the Pixel model is as accurate as the emulator's, or slightly better.
  - That near-path tail is the one *Caveats* already flags (p90 42 cm within 1 m in the emulator's
    run).
  - A likely cause is the 44% more keyframes, each adding close-range points the Kinect reference
    lacks. This was not tested.
- **The provisional bar is unchanged:** the median is under 5 cm (yes), and completeness is over 70% (no).

![Pixel run (a): early, mid, draining, done](img/2026-10-24-pixel-run-a-screens.png)

*Pixel run (a), left to right:*
- *Capturing 0:10 (15 keyframes, 54 k points).*
- *Capturing 0:49 (72 keyframes, 116 k points).*
- *After the replay ended: "Done · 1:26" with "Saving…" while the queue drains (168 keyframes,
  183 k points).*
- *Done: "Saved on the phone as room-2026-10-24-0123.ply", 217 keyframes, 212 k points.*

![Preparing the depth model, then Ready](img/2026-10-24-pixel-preparing.png)

*The first launch after a clean install, with a replay connected. Left: "Preparing the depth model…"
above a disabled Start, while Automatic tries the processors. Right: once the model is open, "Input:
Mac recording over USB · connected" and Start enabled.*

**Files:**
- The model is `recordings/models/room-2026-10-24-0123.ply`, with its `.json`, `-depth/` and
  `.eval.json`. The name uses the Pixel's local clock (EDT).
- Raw evidence is in `.superpowers/sdd/2026-10-23-phone-reconstruction/pixel-final-shots/`:
  logcat, the replay output, every screenshot and the outputs of `evaluate.py` and
  `coverage_bands.py`.
