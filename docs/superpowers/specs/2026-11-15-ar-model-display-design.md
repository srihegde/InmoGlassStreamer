# Project 3: send the room model to the glasses and show it in AR — design

**Date:** 2026-11-15
**Status:** Draft. It has been through a builder review; the user answered its two open questions on 2026-11-15. Waiting for the user's approval.
**Builds on:** `2026-10-23-phone-reconstruction-design.md` (P1), `2026-10-30-glasses-capture-design.md` (P2) and its amendment `2026-11-02-camera-only-tracking-amendment.md`, and `2026-09-17-bluetooth-streaming-design.md` (the link).

## Why this exists

P1 and P2 build a coloured, metric point cloud of a room on the Pixel 8a from what the Inmo Air 2 sees. P3 closes the loop. The wearer finishes scanning, sends the model back to the glasses, and sees it in AR as a small hologram on a table they choose. It stays put while they walk around it and look at it from every side.

## What the wearer does (agreed with the user, 2026-11-15)

1. **Send.** The wearer finishes a scan and the model is saved on the phone. On the Done screen they tap **Send to glasses**, a button P1 left greyed out for P3. The phone sends the model over the same Bluetooth RFCOMM link that carried the video. Both the phone and the glasses show progress.
2. **Look.** The glasses show "Look where you want the model · tap to place". A reticle sits in the middle of the view, and a see-through preview of the model follows the wearer's gaze.
3. **Tap to place.** A tap on the touchpad anchors the model in the room at the preview's position.
4. **Adjust with the touchpad.** Touchpad gestures change the model's height, distance, turn and size, then lock it in place.
5. **Walk around.** The model stays fixed to that spot in the room. The wearer can walk around it and view it from different sides.

A mockup of these screens is at `.superpowers/brainstorm/mockups/p3-placement-flow.html` (git-ignored). The user confirmed it on 2026-11-15.

## Facts that shape the design (checked 2026-10-30 and 2026-11-15)

**Inmo tracking on the glasses**
- `com.arglasses.arservice` version 1.0.1 is installed.
- It runs 6-DoF visual-inertial tracking on the monochrome fisheye camera (camera 1) at about 140 poses per second.
- The SDK is `com.inmo:inmo_arsdk:0.0.1` from Inmo's Gitee Maven repository: `https://gitee.com/inmolens/inmo-ar-sdk/raw/master`. Its class `com.arglasses.arsdk.ArServiceSession` has these methods:

  | Method | What it does |
  |---|---|
  | `create()`, `destroy()`, `pause()`, `resume()` | Session lifecycle |
  | `getPose()` | 7 floats: px, py, pz, qx, qy, qz, qw. No timestamp |
  | `getViewMatrix()` | 16 floats |
  | `getProjectionMatrix(width, height, near, far)` | 16 floats |
  | `getVersion()` | Service version |

  `ArServiceUtil.isArServiceApkReady(context)` checks that the service is present.
- Inmo's sample app renders world-locked content with plain GLES 2.0 in Java: it calls `getViewMatrix()` every frame and pairs it with a model matrix.
- The SDK has **no surface detection, hit test, tracking-state call or loop closure**.
- Tracking can't run while our app holds the colour camera (camera 0); the camera HAL treats the two as conflicting. P3 doesn't use the colour camera. In the P2 spike, a new tracking session reopened camera 1 after a capture.

**Display and input**
- The display is 640×400 at 60 Hz. Both eyes see the same image (no stereo).
- Black pixels are transparent on the see-through display.
- There is a touchpad on each temple: the input devices `goodix_ts_left` and `goodix_ts_right`.
- Each touchpad reports raw touch positions (640×400) and Inmo gesture key codes, `KEY_INMO_{S,D}_*`. S means one finger and D means two fingers. The gestures are:
  - single click, double click and long click;
  - swipes left→right, right→left, up→down and down→up;
  - each for the left (`_L`) or right (`_R`) touchpad.

**The glasses device**
- Android 9 (SDK 28), 32-bit only.
- Unisoc UWS6151, 2 GB RAM.
- The glasses app stays Kotlin with no native code (P2 constraint).

**The model**
- The phone saves a binary PLY: float xyz, float normals and uchar RGB, 27 bytes per point.
- It is in metres, in the capture's world frame.
- The world's up direction is known in memory at Done (`worldUp`, from P2's amendment) but is not written into the PLY.
- The last real room model has 268,092 points and is 7.2 MB.

**The link**
- Bluetooth Classic RFCOMM carries roughly 1–2 Mbps.
- The phone→glasses direction exists already (P2's return channel for control, settings and clock pings).
- `stream-core` readers skip unknown message types.

## Decisions

"You" means the user decided it. "My call" means Claude decided it, and it is open to change.

| Topic | Decision | Who |
|---|---|---|
| What is sent | The saved room point cloud, from the phone to the glasses, after scanning | You |
| Link | The same Bluetooth RFCOMM link and socket as P2 | You |
| What the wearer sees | The model in AR, placed where the wearer picks, fixed in the room while they walk around it | You |
| Tracking | On the glasses: Inmo's tracking through `ArServiceSession`. The phone isn't involved once the model has arrived | You |
| Placement | Look at the spot, tap to place, adjust with the touchpad | You |
| Scale | Starts at dollhouse scale, adjustable with Size up to life-size | You |
| Metrics | Transfer time and render frame rate | You |
| If Inmo tracking fails the device check | Hard go/no-go. The plan's first task is the on-glasses tracking check (does it start in our app, after a capture; are the world frame and projection usable; does a fixed test object stay put while turning the head and walking). If it fails, the builder stops and reports. Nothing else is built until the user decides another approach | You (2026-11-15) |
| "Stays on the table" | Judged by the user by eye. The notes record how far the model moved after one lap of the table. Inmo's poses are used as they are, with no extra smoothing or drift correction | You (2026-11-15) |
| Storage on the glasses | None. The model lives in memory only and is gone when the viewer closes | Carried over from P2 (you) |
| Logging | A phone setting, off by default. Everything is saved on the phone | Carried over from P2 (you) |
| Where the viewer lives | A new screen in `glass-transmitter`, which already holds the link. No second glasses app | My call |
| Where Send is | Only on the Done screen, for the model just saved. Reopening older models stays out of scope, as in P1 | My call |
| Size of what is sent | At most 100,000 points (a phone setting, *Points sent to glasses*, with choices 50k, 100k and 200k). The phone thins the model with a voxel grid, keeping one averaged point and colour per voxel and growing the voxel until the count fits | My call |
| Encoding | Normals dropped. Positions quantised to 16 bits per axis inside the model's bounding box. 8-bit RGB. That is 9 bytes per point, about 0.9 MB for 100k points, roughly 5–10 s at link rates. The whole payload is sent in chunks with a CRC-32 check | My call |
| Up direction | Sent with the model, so the model stands upright on the table | My call |
| Preview distance | 1.2 m along the gaze. The glasses can't sense the table, so the wearer corrects the height and distance after placing | My call |
| Starting size | The model's longest horizontal side is 40 cm. Size runs from 10 cm up to life-size (scale 1.0), in steps of about 10 % | My call |
| Starting orientation | Upright, with the model's front (the first camera's viewing direction in the scan) facing the wearer | My call |
| Gestures | See *Gestures* below | My call |
| Rendering | GLES 2.0 `GL_POINTS` on a black (transparent) background. Point size shrinks with distance. View and projection come from the SDK every frame. Mono: one image for both eyes | My call |
| Second send | A new send replaces the model on the glasses and returns to *Look* | My call |
| Which models can be sent | Any model on the Done screen (glasses capture or replay). Up is the capture's `worldUp` (P2's amendment; replays use the existing default). Front is the first camera's viewing direction, flattened onto the floor plane; if it is nearly vertical, the world x axis flattened is used instead. Record-only runs have no model and no Send | My call |
| Who owns the link | `phone-reconstruction` already owns the RFCOMM server (`StreamServer` / `GlassesLink`) in the same process as the Done screen, so Send goes over that session. The encoder and decoder live in `stream-core` (MIT, used by both apps); voxel thinning lives in `phone-reconstruction` | My call |
| Closing the viewer | A two-finger long click (`KEY_INMO_D_LCLICK_*`) on the glasses, or **Close on glasses** on the phone's Done screen. Either one discards the model and returns the glasses to their idle status screen. The phone's **New capture** / Start also closes the viewer first. A send can't start during a capture, because Send only exists on Done | My call |
| Tracking and capture in one app | The viewer is its own Activity in `glass-transmitter`. If the device check shows that Inmo tracking won't start in the same process after a capture used camera 0, the builder may run the viewer Activity in a separate process (`android:process`). It receives the model through the same socket's hand-off or, if that is impractical, the phone resends automatically once the viewer reports ready. The model still never touches storage | My call |

## Gestures (my call)

The gestures work on either touchpad, using one-finger codes. The builder confirms on the device which codes Android delivers to an app as key events. If the touchpads only reach apps as raw touch or as standard keys, the builder maps the same actions onto what arrives.

| State | Gesture | Action |
|---|---|---|
| Look | Single click | Place the model |
| Adjust | Single click | Next value: Height → Distance → Turn → Size → Height … |
| Adjust | Swipe forward / back (or up / down) | Increase / decrease the selected value. Height and distance move 2 cm per swipe; turn is 15°; size is about 10 % |
| Adjust | Double click | Done: lock the model and hide the adjust text |
| Locked | Double click | Back to Adjust |
| Adjust or Locked | Long click | Pick it up: back to Look |
| Any | Two-finger long click | Close the viewer (model discarded) |

Height and distance are measured along the gaze direction at the moment of placing. Height uses the world's up direction.

## Screens and copy

**Glasses.** The text is green, monospace and centred, at the top and bottom of the 640×400 view.
- Receiving: "Receiving model from phone… 45%"
- Look: "Look where you want the model · tap to place" at the top; "distance 1.2 m" at the bottom.
- Adjust: "ADJUST · Height · Distance · Turn · Size", with the selected value underlined, at the top; "swipe to change · tap: next · double-tap: done" at the bottom.
- Locked: no text; only the model.
- Tracking unavailable, when the AR service is missing or `create()` fails: "Head tracking unavailable". The model isn't shown.
- If the pose freezes or goes to zero while the model is shown, the glasses show "Tracking lost: look around slowly" and hide the model until poses move again (my call, since the SDK has no tracking-state call).
- Transfer failed (CRC mismatch or link dropped): "Model transfer failed. Send again from the phone."

**Phone (Done screen).** **Send to glasses** is enabled while the glasses are connected; otherwise it stays greyed out and reads "Glasses not connected". While sending, the line under the button reads "Sending to glasses… 45% · ~8 s left". Afterwards it reads "On glasses · 100,000 points · sent in 9.4 s". Further status from the glasses is shown on the same line:
- "Placing";
- "Placed";
- "Tracking lost";
- "Failed: <reason>".

## Protocol (`stream-core`, backward compatible)

The new message types are added the way P2 added its own. The exact layout is the builder's choice. What the messages must carry:

- **Phone → glasses: model header.**
  - Transfer id.
  - Point count and payload byte count.
  - The bounding-box min and max (for de-quantising).
  - The up vector, and the front direction for the starting orientation.
  - Encoding version.
  - The model's source file name.
- **Phone → glasses: model chunk.**
  - Transfer id, byte offset and bytes.
  - The chunk size is the builder's choice, small enough not to stall control messages.
- **Phone → glasses: model end.**
  - Transfer id and CRC-32 of the payload.
- **Glasses → phone: model status.**
  - Transfer id and state: receiving with bytes so far, received, placing, placed, tracking lost, or failed with a reason.
  - A glasses timestamp on each.
- **Glasses → phone: viewer stats, once a second while the viewer is open.**
  - Render frames per second over the last second.
  - Points drawn.
  - A glasses timestamp.

Clock pings continue as in P2, so glasses times can be converted to phone time.

## Logging (when Logging is on)

Each send gets its own folder next to the capture folders, with the same naming style, holding:
- `view.json`:
  - the transfer id;
  - the source model, its point count and the points sent;
  - payload bytes;
  - transfer time in ms;
  - mean throughput in kbps;
  - render-fps summary: median, p10 and min;
  - the settings used;
  - the clock-sync samples.
- `events.csv`: send started, first chunk, last chunk, glasses received (with the glasses time), placed, adjust done, tracking lost, failed and viewer closed.
- `render_fps.csv`: one row per viewer-stats message.

**Transfer time** is measured from the phone's tap on Send to the glasses' *received* status, which comes after the CRC check. It is also split into phone send time (first to last chunk written) and the glasses' report.

`tools/replay/validate_run.py` and `tools/replay/RUN_FOLDER.md` learn the new folder. Logging off costs nothing, as in P2.

## Goals, non-goals and anti-goals

**Goals**
- Send the model from the Done screen and see it on the glasses in AR, placed on a spot the wearer picks.
- The model stays fixed in the room as the wearer walks around it.
- Transfer time and render frame rate are logged on the phone.

**Non-goals**
- Registering the model to the real room it came from, at life-size (the user chose free placement instead).
- Reopening or sending older saved models.
- Stereo rendering, meshes, occlusion by real objects, or surface detection.
- Sharing the model between several glasses.
- Correcting Inmo's drift. There is no loop closure; the drift is noted, not fixed.
- AR registration accuracy metrics beyond transfer time and render fps.

**Anti-goals: things that would make P3 a failure even if it runs**
- Anything written to the glasses' storage, including caches of the model.
- Logging on by default, or the glasses saving logs.
- Touching other people's apps on the shared glasses (serial YM00DEC8P06379).
- Breaking P1/P2: captures, replays, their tests, or the existing stream format.
- A model that visibly swims or slides when the wearer simply turns their head.

## Constraints

- `glass-transmitter` stays Kotlin, minSdk 28 and 32-bit, with no native code.
- The Inmo SDK comes from Inmo's Gitee Maven repository. Repositories are declared in `settings.gradle.kts`, with `FAIL_ON_PROJECT_REPOS`. If that repository is unreachable at build time, the builder vendors the AAR into the repo; the builder checks the SDK's licence first.
- Memory on the glasses: 200k points at 9 bytes, plus GPU buffers, is a few MB. That is fine within about 1.4 GB available.
- `phone-reconstruction` is GPL-3.0 (ORB-SLAM3). The rest of the repo is MIT.

## What's left to the builder

- Message layouts and the chunk size.
- The voxel-thinning details.
- Point-size rules.
- How to detect frozen poses.
- How Done-screen state is wired.
- Confirm on the device:
  - which touchpad codes reach the app;
  - the axis convention of Inmo's world frame (which way is up), so the model's up vector maps to Inmo's up;
  - that `ArServiceSession` starts tracking in `glass-transmitter` after a capture in the same app process has closed camera 0.
- If GLES rendering of 100k points can't hold 30 fps on the glasses, measure and report it. Lowering the default point count is then a ruling the builder records.

## Acceptance

1. JVM and pytest tests cover the following, and every existing P1/P2 test still passes:
   - encode/decode round-trip, including quantisation error under 1/65535 of the box per axis;
   - chunking and CRC failure;
   - voxel thinning to the target count;
   - the placement maths: preview at 1.2 m along the gaze, and the height, distance, turn and size steps;
   - the gesture state machine;
   - the new log folder in the validator.
2. On the Pixel 8a and the glasses, a real room model is sent from the Done screen:
   - It arrives, and the transfer time is logged.
   - The wearer places it on a table, adjusts it, and walks all the way around it. It stays on the table (judged by the user).
   - Render fps is logged; the target is ≥ 30 fps at 100k points.
3. After the viewer closes, the glasses app has written no files: its data and cache folders are unchanged.
4. A P2 capture still works in the same app session before and after a send.

## Risks

- **Inmo drift.** Over a long walk the model may slide slowly. The notes record how far it moves after one lap of the table.
- **GPU speed** on the Unisoc chip for `GL_POINTS`. The fallback is fewer points.
- **Undocumented SDK.** The world-frame axes, the projection matrix's match to the optics, and the absence of a tracking state are checked on the device first. That spike is the plan's first task.
- **Gesture codes may not reach apps.** The system may consume them. The fallback is raw touch input on the touchpads.
