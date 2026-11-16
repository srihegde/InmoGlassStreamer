# AR model display results: Pixel 8a → Inmo Air 2 (2026-11-16)

Project 3 (plan `docs/superpowers/plans/2026-11-15-ar-model-display.md`, spec
`docs/superpowers/specs/2026-11-15-ar-model-display-design.md`). The phone sends a saved room model (a thinned point
cloud) to the glasses over the existing Bluetooth link. The glasses draw it in place on a table and hold it there with the
Inmo SDK's own tracking. Nothing is written on the glasses.

This is the acceptance run on the devices (Task 11), on 2026-11-16 (the phone's clock; the glasses' clock is UTC).

**Status:** the model is sent, shown, adjusted, locked, replaced and closed as designed. Render fps is about 60 (the
display's rate) at 91,131 points. The user judged the model stable ("mostly stays at the table") and estimated it
"might have moved by 2-3cm". One defect found: a stale "Failed: Glasses disconnected" status on the phone after
reconnecting (see *Edge cases*).

Raw material is in `.superpowers/sdd/2026-11-15-ar-model-display/session-logs/` (`pulled/` holds the phone's `views/`,
the three capture `runs/` and the two models; the logcat captures; the storage listings). Per-folder meanings are in
`tools/replay/RUN_FOLDER.md`.

## Tests (Step 1)

| Check | Result |
|---|---|
| `:stream-core:testDebugUnitTest` | 116 tests, 0 failures |
| `:glass-transmitter:testDebugUnitTest` | 125 tests, 0 failures |
| `:phone-reconstruction:testDebugUnitTest` | 696 tests, 0 failures |
| `:glass-transmitter:lintDebug` | 0 errors, 3 warnings (the first is an Overdraw on `activity_main.xml`) |
| `pytest tools/replay` | 392 passed |
| `pytest tools/replay tools/calibration` (as in P2) | 542 passed |
| Host C++ `ctest --test-dir build/host-cpp` (as in P2) | 13/13 |
| ORB-SLAM3 patches 0001–0010 | all apply in order with `patch -p1 -F0` on a clean extract of the pinned archive, as `fetch_orbslam3.sh` does (`git apply` has no `-F0`) |

The three Gradle counts come from the XML results after a forced `--rerun`.

## Device settings (Step 2)

| Setting | Value |
|---|---|
| Phone | Pixel 8a `45221JEKB01860`, package `com.example.inmoglassstreamer.reconstruction` |
| Glasses | Inmo Air 2 `YM00DEC8P06379`, package `com.example.glass_transmitter` only |
| Input | Glasses over Bluetooth |
| Tracking | Camera only |
| Logging | on |
| Points sent to glasses | 100k |
| Stream | 640×480, 15 fps, 1 Mbps, keyframe interval 0.5 s (left as they were) |
| Other | Room size Office, detail 2 cm points, depth range up to 5 m, depth model Automatic, Save each model on |

The settings are the same at the end of the run (checked on screen, Step 9). The phone's Bluetooth was off at install; I
allowed the app's "turn on Bluetooth" prompt.

## Captures

| Run | Length (phase CAPTURING to DONE) | Notes |
|---|---|---|
| `20261116-072527-b23c` | 88.5 s | Scale settled 0.70 after 14 samples. Model `room-2026-11-16-0725.ply`: 112,415 points. |
| `20261116-074822-8ff0` | 61.5 s | Scale settled 0.65 after 5 samples. One loss and map merge, then a second loss before Stop. Model `room-2026-11-16-0748.ply`: 51,950 points. |
| `20261116-075750-3379` | 35.5 s | The 30 s capture after the sends (acceptance #4). Scale settled 1.66 after 5 samples. Model `room-2026-11-16-0757.ply`. |

`validate_run.py` passes on all three (exit 0, no failures).

**Acceptance #4 (a capture still works after a send).** The 30 s capture `…075750-3379` ran after the sends of 07:54–07:57
and settled its scale (1.66 after 5 samples, fusion gate OPEN). It was the same phone process as the earlier sends:
a live `pidof`/`ps` check at 08:05 showed the app as PID 29644, started 07:17:51 (47 min earlier). That check's output
wasn't saved, so this figure rests on it alone. The phone logcat can't show this directly, because it stops at 07:42:36
(see *Logs*); the one process start time is the evidence.

## Sends (Steps 3, 4, 8)

**What was confirmed.** The user confirmed placing the model, walking the lap and the verdicts below. Using each adjust
value and locking were not separately confirmed: the only `placed` events in the logs are `…072734-412b` and `…075417-1746`,
and the user's account covers the overall flow.

Seven send folders under `views/`. All pass `validate_run.py` (exit 0, no failures, no warnings). Figures are from each
`view.json`. `prepareMs` is the phone's time to thin the model and build the payload. `throughputKbps` is as recorded
by the app.

| Send | Source (points) | Sent | Payload (bytes) | prepareMs | transferMs | phoneSendMs | glassesReceiveMs | Kbps | Render fps median / p10 / min | Outcome |
|---|---|---|---|---|---|---|---|---|---|---|
| `…072734-412b` | 0725 (112,415) | 91,131 | 820,179 | 942 | 5,094 | 3,568 | 4,104 | 1,580 | 59.83 / 58.93 / 55.85 | placed |
| `…074323-e22d` | 0725 (112,415) | 91,131 | 820,179 | 737 | 4,934 | 3,466 | 4,135 | 1,563 | 59.68 / 59.54 / 55.60 | closed |
| `…074338-1034` | 0725 (112,415) | 91,131 | 820,179 | 726 | 5,506 | 4,229 | 4,731 | 1,373 | 59.80 / 59.57 / 58.85 | disconnected |
| `…074954-878f` | 0748 (51,950) | 51,950 | 467,550 | 160 | none | none | none | none | none | disconnected |
| `…075417-1746` | 0748 (51,950) | 51,950 | 467,550 | 140 | 4,021 | 2,551 | 3,852 | 964 | 59.81 / 58.87 / 54.97 | placed |
| `…075643-3d53` | 0748 (51,950) | 51,950 | 467,550 | 111 | 3,033 | 2,292 | 2,875 | 1,280 | 59.90 / 58.87 / 58.85 | closed |
| `…075738-3126` | 0748 (51,950) | 51,950 | 467,550 | 117 | 3,017 | 2,054 | 2,872 | 1,290 | 59.90 / 59.88 / 59.88 | closed |

- **Payload is 9 bytes per point.** 91,131 × 9 = 820,179; 51,950 × 9 = 467,550.
- **How the times add up.** `transferMs` = `prepareMs` + the link window (send start to the glasses' confirmation, the
  `transferMs` in the `glasses_received` event). Example: 5,094 = 942 + 4,152. The other sends match the same way (4,934 =
  737 + 4,197; 5,506 = 726 + 4,780; 4,021 = 140 + 3,881; 3,033 = 111 + 2,922; 3,017 = 117 + 2,900).
  `throughputKbps` is payload × 8 over the link window only (820,179 × 8 / 4,152 ms = 1,580 kbps), so it leaves out thinning.
- **Transfer time.** The 91k-point model takes 4.9–5.5 s in total, of which 4.2–4.8 s is on the link and 0.7–0.9 s is
  thinning. The 52k-point model takes 3.0–4.0 s in total, of which 2.9–3.9 s is on the link and 0.1–0.2 s is thinning. The user read "Sent in 3s"
  on the phone, which is consistent with the 3.0 s sends of the 52k-point model; the logs don't say which send the user read it from.
- **Thinning cost (`prepareMs`).**
  - 112,415 points down to 91,131 cost 726–942 ms (first send slowest, 942 ms).
  - The 51,950-point model needed no reduction (sent as is) and cost 111–160 ms.
  - So thinning is a one-off cost of under one second per send. Before this run it was untimed.
- **Why 91,131 and not 100,000.** The source model has 112,415 points; thinning to the cap lands at 91,131. The setting is
  an upper limit, not an exact count.
- **Render fps.** The median is 59.7–59.9 and the lowest single reading is 54.97, so the target of 30 is met with a wide
  margin. Sixty is the display's refresh rate, so this is the cap, not a measure of spare capacity. The evidence rests
  mainly on `…072734-412b` (about 9.5 min of viewing, 569 one-second rows) and `…075417-1746` (98 rows, about 1.6 min).
  The other sends have 3–37 rows each (`…074954-878f` has none), too few to mean much on their own.
- **Failed send.** `…074954-878f` has `send_started`, `first_chunk` and then `failed, Glasses disconnected` 1.19 s later. It is
  the Bluetooth-off-mid-send case (see Edge cases). It has no `view.json` timings or fps by design.

## Step 7: fps ruling

Six sends have fps readings. The ruling rests on the three 91k-point sends, which are the ones that come close to the
100k setting (`…412b`, `…e22d`, `…1034`; medians 59.68, 59.83 and 59.80). The three 52k-point sends (medians 59.81–59.90)
are not "at 100k" and are not used for the ruling. A median of about 60 is above 30, so the rule does not apply:
**the default stays at 100k.** No 50k rerun was made. A send of the full 100,000 points was not made (the source model
thinned to 91,131), so the 100k figure is an upper bound, not a measured 100k.

## User verdicts (verbatim)

- Stays on the table: "Yes the point cloud mostly stays at the table but the it might have moved by 2-3cm."
- Jitter: "The viewing is not that jittery and seemed stable."
- Text readable: "Yes I can read the on screen text."
- Transfer time: "The app says Sent in 3s."
- Edge cases: "1. Yes I see the expected behavior. 2. I see both the messages (both on phone and glasses). When I turn the bluetooth back on the phone app still says the "Failed: Glasses disconnected" even when the glasses are connected again about after a minute or 2. However the send to glasses button becomes active though but without the glasses are connected again message. 3. Working as expected. 4. Working as expected. 5. Working as expected."

## Edge cases (Step 5)

| # | Case | Result |
|---|---|---|
| 1 | Send again while the model is shown | Works as expected, by the user's report ("Yes I see the expected behavior"). The logs back it only in that the earlier sends ended `closed`. |
| 2 | Bluetooth off on the phone mid-send | "Failed: Glasses disconnected" appears on the phone and the glasses (both messages seen). `…074954-878f` shows `failed, Glasses disconnected` 1.19 s after `send_started`. **The "within 10 s" requirement is unverified:** the time from switching Bluetooth off to the message was not measured, so 1.19 s is only the time from the send start. **Defect, see below.** |
| 3 | Close on glasses (from the phone) | Works as expected. |
| 4 | Two-finger long press | Works as expected. |
| 5 | New capture, then a 30 s capture, after a send | Works as expected (run `…075750-3379`, 35.5 s, scale settled). |

I cannot tell from the logs which send folder belongs to which edge case beyond this: the `closed` sends are the ends of
shown models (the replacement in 1, Close on glasses in 3, the long press in 4), and the two `disconnected` ones are the
Bluetooth-off cases (`…074338-1034` was a completed transfer, the link dropped 37 s later; `…074954-878f` dropped
mid-send).

**Defect (logged for the final fix wave, not fixed here).** After Bluetooth is turned back on and the glasses reconnect
(a minute or two later), the phone's status line still reads "Failed: Glasses disconnected". The **Send to glasses**
button does become active again, but the status line does not change to a "glasses connected again" message. The status
should clear or update on reconnect.

## No storage on the glasses (Step 6)

`run-as com.example.glass_transmitter ls -laR files cache` plus the app root, `shared_prefs`, `databases`, `code_cache` and
`no_backup`, taken before Step 3 and after Step 5 (`session-logs/storage-before.txt`, `storage-after.txt`):

- **Identical** once the lines are sorted. (A plain `diff` shows only the order of one `ls: files: No such file or
  directory` line, which comes from stderr.)
- The app root holds only `cache` and `code_cache`, both empty. `files`, `shared_prefs`, `databases` and `no_backup` do not
  exist, so the model is not stored in the app's private storage.
- **Scope.** Only the app-private directories were listed above. After the run I also listed the app's external directory
  on the glasses, `ls -laR /sdcard/Android/data/com.example.glass_transmitter`: "No such file or directory", so nothing is
  kept there either. Other shared storage was not searched.

## Logs

- Phone logcat `acceptance-phone-logcat.txt` (27,873 lines): buffer cleared at 07:18. **The capture ends at 07:42:36**
  (probably when adb restarted as the glasses were re-plugged), so it does not cover the sends after that or the later
  captures (the run is 07:25–07:58). No `FATAL` or `ANR` lines in the part it holds.
- Glasses logcat `acceptance-glasses-logcat.txt` (9,051 lines): taken with `logcat -d` at the end. The glasses dropped off
  USB right after the install, so the buffer was not cleared at the start, and it begins at 2026-11-15 17:07 (UTC). No
  `FATAL` or `ANR` lines.

## Known limitations

- **Drift.** After one full lap around the table the user said the model "mostly stays at the table" and "might have
  moved by 2-3cm". That is their estimate; no measurement was made. The model is held by the Inmo SDK's own tracking.
- **Mono display.** The Inmo Air 2 shows a single image (no stereo), so the model has no binocular depth cue. The user
  found it stable and readable on screen.
- **The SDK is unlicensed.** The glasses' tracking relies on the Inmo SDK, which is unlicensed. (Interpretation: that limits
  how far this project can depend on it.)
- **Send time.** A 91k-point model takes about 4.2 s on the link (4.2–4.8 s across the three sends), plus 0.7–0.9 s to thin
  it. The cost is the link, not the render.
- **Stale status after reconnect** (the defect above).
