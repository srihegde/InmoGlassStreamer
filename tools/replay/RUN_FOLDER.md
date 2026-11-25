# Run folder reference

With **Logging** on in the phone app's Settings, every capture (and every Record-only capture) writes a run
folder on the phone: `/sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/runs/<runId>/`.
Pull it with

```sh
adb pull /sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/runs/<runId> recordings/runs/
tools/replay/.venv/bin/python tools/replay/validate_run.py recordings/runs/<runId>
```

`validate_run.py` checks that every file below is there with its header and that the counts and orderings
the KPIs rely on hold. This page says what each file and column is, so the Part A and Part B KPIs can be
computed from them.

Each model sent to the glasses (Part B's AR display) writes a second kind of folder, `views/<transferId>/`,
next to `runs/`; see *Send folders* below. `validate_run.py` takes either: it treats a folder that has a
`view.json` as a send folder.

## Clocks

Two clocks appear, and every time column says which:

| Clock | What | Columns |
|---|---|---|
| **Phone** | the phone's `SystemClock.elapsedRealtimeNanos()`, in ns | every `phoneNs`, `phoneRecvNs`, `phoneSendNs`, and run.json's `start.phoneNs` / `end.phoneNs` |
| **Glasses** | the glasses' `SystemClock.elapsedRealtimeNanos()`, in ns. The camera's `SENSOR_TIMESTAMP` (timestamp source REALTIME, checked when the camera opens) and the IMU's `SensorEvent.timestamp` are on it too | `ptsUs` (in µs: a frame's sensor timestamp / 1000), every `FrameTiming` time, every IMU sample time, `glassesRecvNs`, `glassesSendNs` |

The two are joined through the clock offset: **glasses = phone + offset**. `clock.csv` has each ping's own
offset, and run.json's `clock.finalOffsetNs` is the phone's estimate at the end of the run (the median offset
of the quarter of the last 32 round trips with the shortest round trip). A glasses time `g` is at phone time
`g - offset`. Over a long capture the clocks drift apart by microseconds a minute; for that, fit the offset
against time from the low-RTT rows of `clock.csv` instead of using one value. A replay from the Mac
(`"input": "mac"`) has no glasses clock: its pts are the dataset's, and it has no clock rows.

Wall time appears only in run.json (`start.wallClock`, `end.wallClock`, ISO 8601 with offset, to the ms).

## Files

| File | What |
|---|---|
| `run.json` | What the run was: its id, settings, devices, calibration, start and end, and at the end a summary |
| `stream.bin` | Every message received from the glasses (or the replay), in the wire format: a `.stream` file `replay.py` plays |
| `stream-index.csv` | One row per message in `stream.bin`, in file order |
| `phone-timing.csv` | When each frame passed each stage on the phone |
| `link.csv` | About once a second: what crossed the link both ways, and how far apart frames arrived |
| `clock.csv` | Every ping round trip |
| `poses.csv` | The phone tracker's result for every frame it tracked |
| `model-updates.csv` | Every keyframe fused into the model |
| `utilization.csv` | About once a second: the phone app's CPU, memory and thermal state |
| `events.csv` | Everything else that happened: connections, phases, the glasses' capture status, the fusion gate, failures |
| `scale-samples.csv` | Camera-only: every keyframe's depth-scale sample and what it did (other runs have only the header; absent before 2026-11-22, and the validator checks it only when present) |

A file only gets rows from the run's Start until its log ends (after the last keyframes are fused, a little
after Stop). The exception is the start of `stream.bin`: the connection's set-up messages that arrived before
Start (the latest Config, CodecConfig, CameraIntrinsics, SessionInfo, DeviceInfo and CalibrationInfo; for
glasses, only the DeviceInfo and CalibrationInfo, since they send a new Config and CodecConfig with each
capture) come first, with their own arrival times, so the stream replays on its own.

### run.json

Written at Start, and rewritten whole at the end with the summary keys added.

| Key | What |
|---|---|
| `runId` | The run's id, also the folder name and the id in `StartCapture` and `CaptureStatus` |
| `recordOnly` | true for a Record-only capture: no tracker, depth, fusion or model, so `poses.csv` and `model-updates.csv` stay empty and frames pass only `received` and `decoded` |
| `input` | `glasses` (Bluetooth) or `mac` (a replay over USB) |
| `source` | The replay's SessionInfo description, or null |
| `start`, `end` | `{wallClock, phoneNs}` at Start (just before StartCapture went out) and at the end of the log |
| `settings` | Every setting at Start: `input`, `trackingMode` (`CAMERA` or `CAMERA_IMU`; absent in runs before camera-only tracking), `roomSize`, `voxelSizeM`, `maxDepthM`, `voxelOverrideM`, `depthRangeOverrideM`, `processor`, `saveEachModel`, `logging`, and `stream`: `{width, height, fps, bitrateBps, keyframeIntervalMs, imuRateHz}` |
| `deviceInfo` | The glasses' DeviceInfo JSON (see below) at Start; at the end, the run's latest one, which has the capture's figures |
| `calibration` | The tracker's calibration (the keys of `calibration_json.py`), `"stream"` when the replay brought its own, or null (Record only, stream poses) |
| `appVersion`, `orbSlam3Commit` | The phone app's version, and the ORB-SLAM3 commit it is built from (plus `tools/third_party/orbslam3-patches`) |
| `utilization` | What each `utilization.csv` column is, and what Android doesn't let an app measure (the total CPU, the NPU) |
| `clock` | At the end: `{finalOffsetNs, rttNs, samples}`: the offset and round-trip estimate (ns, null without 3 round trips) and how many round trips were logged |
| `tracker` | At the end, for a capture tracked on the phone (null otherwise): `framesSkippedBySchedule` (above 20 fps the tracker takes every other frame), `framesDroppedNoImu` (dropped by ImuSync for want of IMU), `framesDroppedByQueue` (dropped by the tracker's 3-frame queue, or too late to be placed in order), `imuReadingsTrimmed` (IMU readings of dropped frames beyond the 1 s carried to the next tracked frame), `newMaps` (ORB-SLAM3's NEW_MAP results: new maps and map resets), `mapMerges` (ORB-SLAM3 merged the map it tracked into an earlier one, which it does when the camera comes back to a place that map has seen; each is a `map_merged` event; when the model's own map is merged into an earlier one, fusion carries on in its frame and scale), `fusionResumes` (fusion opened again after a merge of a new map into the model's map; each is a `fusion_resumed` event), `carryoversRejected` (`camera`: the model's map was merged into an earlier one and carried over in its own frame, but the depth-scale samples after it disagreed with the carried scale, so fusion stopped for good; each is a `carryover_rejected` event; absent before fix round 2), `trackerRestarts` (the tracker closed and opened again because the glasses' clock jumped back: they rebooted), `timeToFirstOpenS` (seconds from `start.phoneNs` to fusion first opening; null if it never did), `mode` (`camera`: ORB-SLAM3 monocular with the depth model's scale; `camera+imu`: monocular-inertial), and for `camera` (null for `camera+imu`): `scaleSamples` (keyframe scale samples over every map), `scaleSettledS` (seconds from `start.phoneNs` to the map's depth scale settling, which opens fusion; null if it never did) and `finalScalePerMap` (each map followed, in order: `{mapId, samples, finalScale}`, the scale in metres per map unit at the end, null if it never settled; the model's map shows the id it had last: a later map merged into it goes on under the later map's id, with the same scale). With `camera`, `framesDroppedNoImu` counts frames ImuSync couldn't give IMU, which are still tracked (the IMU only gives the world's up direction). `mode` and the scale keys are absent in runs before camera-only tracking, `mapMerges` and `fusionResumes` in runs before 2026-11-13 |
| `keyframes` | At the end, for a capture that built a model (null otherwise; absent in runs before 2026-11-13): `fused` (keyframes fused into the model) and `skippedCandidates` (every keyframe chosen and never fused, as the model's `skipped_candidates`: replaced while waiting, failed (each also a `keyframe_failed` event), left when Stop came, or with `camera` tracking dropped while the map's scale settled, including those still held when the capture ended before it settled; when the log ends without Stop, at New capture or when the app closes, also those still waiting or in progress). So `fused + skippedCandidates` is every keyframe chosen |
| `droppedEntries` | Log entries dropped because the logger's queue was full (0 normally): the logs then have gaps, and `stream-index.csv`'s `seq` skips |
| `stoppedForStorage` | true if the free space fell below 500 MB and logging stopped early (the capture carried on) |
| `loggingError` | Why a file couldn't be written, if one couldn't (the logs then end early); null when all was written |
| `counts` | Each file's number of data rows |

### stream.bin

The messages exactly as they arrived, framed as on the wire: a type byte, a 4-byte big-endian payload
length, the payload (`streamwire.py` reads them: `read_messages`). From the glasses:

| Type | Message | Contents |
|---|---|---|
| 1 | `Config` | Video width, height, rotation; sent at each capture's start |
| 2 | `CodecConfig` | The H.264 SPS/PPS |
| 3 | `Frame` | `ptsUs` (the camera sensor timestamp, glasses clock, µs), keyframe flag, the H.264 access unit |
| 7 | `DeviceInfo` | JSON: `model`, `deviceId` (the glasses app's ANDROID_ID), `appVersion`, `cameraId`, `imu` (true if motion data is sent). Once per capture, after the first frame and a second of IMU, again with `runId`, the configured `width`, `height`, `fps`, `imuRequestedHz` and the achieved `gyroHz`, `accelHz` (null without IMU) |
| 8 | `ImuBatch` | Up to 512 samples, each a kind (gyro or accelerometer), a timestamp (glasses clock, ns) and x, y, z in the glasses' sensor axes: gyro in rad/s, accelerometer in m/s². Batches go out every 15 ms or 64 samples; each sensor's samples are in time order |
| 9 | `FrameTiming` | One per frame sent, keyed by `ptsUs`, all on the glasses clock in ns: `sensorNs` (the camera sensor timestamp), `arrivalNs` (the image reached the app), `encodeInNs` (queued into the encoder), `encodeOutNs` (the encoder gave it out), `enqueueNs` (queued for sending), `writeStartNs` (its own bytes began to be written), `writeEndNs` (the flush of the batch it went out in returned: the glasses write what is queued in batches, one socket write each, so frames of a batch share it); `sizeBytes` (the encoded frame), `keyframe`. It goes out with a later batch, so it follows its frame |
| 10 | `GlassesStats` | JSON, once a second while connected (see below) |
| 11 | `ClockPong` | The answer to a ping: `pingId`, the ping's `phoneSendNs`, and `glassesRecvNs`, `glassesSendNs` (taken once the writer was free and any half-written batch flushed) |
| 12 | `CaptureStatus` | The capture's state (`IDLE`, `STARTING`, `CAPTURING`, `PAUSED`, `ERROR`), the run id, a message (an error's reason, at most 256 bytes) |

A replay from the Mac can also hold `CameraIntrinsics` (4), `CameraPose` (5), `SessionInfo` (6) and
`CalibrationInfo` (13). What the phone sends to the glasses (`StartCapture`, `PauseCapture`, `ResumeCapture`,
`StopCapture`, `ClockPing`) is not in `stream.bin`; it is counted in `link.csv`, and the pings are in `clock.csv`.

**GlassesStats** keys:

| Key | Unit | What |
|---|---|---|
| `cpuApp` | fraction of all cores, 0–1 | The glasses app's CPU time over the last interval, divided by the wall time and the number of cores (0.25 on a 4-core device is one core busy). **Not the phone's unit**: `utilization.csv`'s `cpuApp` is in cores |
| `cpuTotal` | fraction of all cores, 0–1, or null | The whole device's busy share from `/proc/stat`; null where Android closes `/proc/stat` to apps (Android 8 and later normally do) |
| `memApp` | bytes | The app's resident memory (VmRSS) |
| `tempC` | °C, or null | The battery temperature (Android 9 gives apps no other) |
| `battery` | % | Battery level (-1 if unknown) |
| `charging` | | true while plugged in |
| `queueDepth` | frames | Frames waiting in the send queue |
| `queueDrops` | frames | Frames the send queue has dropped on this connection, cumulative (it drops to stay live on a slow link, then asks for a keyframe) |
| `bytesSent` | bytes | Bytes written to the socket on this connection, cumulative |
| `targetBitrate`, `achievedBitrate` | bit/s | The encoder's target, and what it produced over the last interval |

### stream-index.csv

`seq,type,phoneRecvNs,bytes`: the message's sequence number (one per message logged: a gap means the
logger dropped entries), its wire type, when the phone received it (phone clock: as the input read it, before
anything else was done with it), and its size on the wire, header included. Rows follow `stream.bin`'s order.

### phone-timing.csv

`ptsUs,stage,phoneNs`: frame `ptsUs` (glasses clock, µs: it names the frame) reached `stage` at `phoneNs`
(phone clock). The stages, in the order a frame passes them:

| Stage | When |
|---|---|
| `received` | Its message arrived (the same time as its `stream-index.csv` row) |
| `decoded` | The phone's decoder gave it out |
| `tracker_in`, `pose_out` | The tracker started on it and finished. Only for the frames the tracker got: above 20 fps every other frame (the schedule), and not the frames the queue dropped, nor, with `camera+imu` tracking, the frames ImuSync dropped (`camera` tracking still tracks those) |
| `keyframe` | It was chosen as a keyframe |
| `depth_done`, `aligned`, `fused` | Its metric depth was ready, scale alignment had rescaled it, it was fused into the volume. With `camera` tracking there is no scale alignment, and a keyframe taken while the map's scale settled has `depth_done` when it was measured and `aligned`, `fused` (and `shown`) once the scale settled, or none of them if its map was given up on or more than 20 were waiting |
| `shown` | The model's points with it went to the 3D view |

A frame stops at the last stage it reached. Record only: `received` and `decoded` only.

### link.csv

`phoneNs,periodNs,upBytes,downBytes,frames,maxGapMs,gapsMs,upMsgs,downMsgs`, one row per period of about a
second (and a last, shorter one when the connection ends or the log does):

| Column | What |
|---|---|
| `phoneNs` | When the row was written (phone clock); the period ends about then |
| `periodNs` | The period's length, ns |
| `upBytes`, `downBytes` | Bytes received from the glasses and sent to them in the period, each message's wire size with its header |
| `frames` | Frames received in the period |
| `maxGapMs`, `gapsMs` | The longest, and every, gap between consecutive frames' arrivals within the period (ms, `;`-separated). A stall across a period boundary shows as a period with few or no frames |
| `upMsgs`, `downMsgs` | Messages by wire type, `type:count;…` |

### clock.csv

`pingId,phoneSendNs,glassesRecvNs,glassesSendNs,phoneRecvNs,rttNs,offsetNs`: every round trip of the run.
`phoneSendNs` is stamped as the ping is written; `rttNs = (phoneRecvNs - phoneSendNs) - (glassesSendNs -
glassesRecvNs)` (the time on the wire both ways); `offsetNs = ((glassesRecvNs - phoneSendNs) + (glassesSendNs
- phoneRecvNs)) / 2` (glasses = phone + offset, assuming equal delays each way). Pings go ten times a second
for the first second of a connection, then once a second.

### poses.csv

`ptsUs,state,mapId,tx,ty,tz,qx,qy,qz,qw,trackMs,scale`: the tracker's result for each frame it tracked. `state`
is `NOT_INITIALISED`, `INITIALISING` (tracked, but the map's IMU initialisation hasn't finished, or ORB-SLAM3 is
merging the map into an earlier one: not fused), `TRACKING`, `LOST` or `NEW_MAP`. `mapId` is ORB-SLAM3's map id (a
map reset in place keeps its id, and so does a map merged into an earlier one: from then on it is in that map's
frame, and its poses carry on that map's). The pose
is camera-to-world with OpenCV camera axes, its cells empty when there is none. With `camera+imu` tracking it
is in metres, re-anchored at the map's first keyframe (translation and yaw), with a gravity-aligned world. With
`camera` tracking it is re-anchored at the map's first keyframe's whole pose (the world is that camera's frame,
up is the saved model's JSON `world_up`, not z; run.json has no up, so a run whose model wasn't saved has none), and `scale` is the map's depth scale applied to its translation: the pose is
metric when `scale` is set, and in the map's own units when it is empty (before the scale settled, or in a map
that isn't the model's). `scale` is always empty with `camera+imu`. `trackMs` is how long tracking the frame
took on the phone. Runs before camera-only tracking have no `scale` column (11 columns); the validator accepts
both.

### model-updates.csv

`phoneNs,ptsUs,pointsAdded,pointsTotal`: when each keyframe's fusion reached the model (phone clock), its frame,
and the points it added (negative if fewer) and the model's total.

### scale-samples.csv

`phoneNs,ptsUs,mapId,points,sample,spread,travel,outcome,scale`: one row per keyframe of a camera-only capture, when
its depth was ready (phone clock). `ptsUs` is the keyframe's frame and `mapId` the map its sample counted for (empty
if none). `points` is how many tracked map points had a usable model depth, `sample` the median of model depth over
map depth at them (empty with fewer than 30), and `spread` the median absolute deviation of those ratios over
their median. `travel` is the camera's distance from its map's origin in map units (ORB-SLAM3 puts the origin at the
map's first keyframe). `scale` is the map's scale after the sample (empty until it settles). `outcome`:

| Outcome | What the sample did |
|---|---|
| `no_sample` | Too few points: no sample |
| `unreliable` | Under 100 points, or a spread over 0.25: not counted, and the keyframe goes on as one without a sample |
| `ignored` | Not the map being measured (or one given up on) |
| `waiting` | Taken under 0.5 map units from the map's origin, before the scale settled: not counted (early map points are triangulated over a short baseline and read low) |
| `measuring` | Counted toward settling the scale |
| `settled` | Settled it: 10 or more of the latest 20 counted samples, whose spread is under 10% (`scale_settled` in events.csv) |
| `agreed` | Within a factor of 1.5 of the settled scale: joined the samples whose median is the scale (every agreeing sample since it settled) |
| `disagreed` | Outside that: left out of the median, and the keyframe isn't fused |
| `uncertain` | The third disagreeing sample in a row: the scale is uncertain (`scale_uncertain`), so fusion waits |
| `restored` | The second agreeing sample in a row while uncertain: fusion goes on (`scale_restored`) |
| `carryover_check` | Taken while a carried-over map's scale is checked (see `carryover_checked`) |

### utilization.csv

`phoneNs,cpuApp,memAppBytes,thermalStatus,thermalHeadroom,gpu`: the phone app's CPU time over the time since
the previous row **in cores** (1.5 is one and a half cores busy; empty in the first row), its memory (PSS,
native included), PowerManager's thermal status (0 none to 6 shutdown) and headroom (1.0 is where throttling
starts), and the GPU's busy percentage where an app can read it, otherwise `unavailable`. Android doesn't let
apps read the total CPU or the NPU.

### events.csv

`phoneNs,event,detail` (phone clock; a detail with a comma is quoted):

| Event | Detail |
|---|---|
| `connected` | Who connected: the glasses' Bluetooth name, or `the Mac's replay` |
| `disconnected` | Why the connection ended: `the sender closed the stream`, the exception (`<class>: <message>`, e.g. a `ProtocolException` for a malformed stream or `IOException` for a broken link), `decoder failed: …`, `stream handling failed: …` (the phone's own handling of a message threw, not the decoder), or `downlink write failed: …` |
| `decoder_error` | The phone's video decoder failed (`<class>: <message>`); a `disconnected` follows |
| `phase` | The capture's phase: `READY`, `CAPTURING`, `PAUSED`, `DONE` |
| `capture_status` | A CaptureStatus from the glasses: `<state> <runId> <message>` |
| `fusion_gate` | The tracker's fusion gate: `WAITING_INIT`, `OPEN`, `PAUSED_LOST`, `PAUSED_NEW_MAP` (the tracker went on in a new map; it opens again if ORB-SLAM3 merges that map into the model's) |
| `scale_measuring` | Camera-only: `true` when a map is tracked and its depth scale is being measured (the gate stays `WAITING_INIT`; the banner says "Measuring scale: keep moving"), `false` when that ends |
| `scale_settled` | Camera-only: the map's depth scale settled, `<scale> after <n> samples`; its kept keyframes are fused and the gate opens |
| `scale_uncertain` | Camera-only: 3 keyframe samples in a row disagreed with the settled scale (by more than a factor of 1.5), `sample <s>, scale <scale>`. The gate goes to `WAITING_INIT` and the banner says "Measuring scale: keep moving"; keyframes are kept as while the scale settles (those whose own sample disagrees are dropped) (from 2026-11-22) |
| `scale_restored` | Camera-only: 2 samples in a row agreed with the scale again, `scale <scale>`; the kept keyframes are fused and the gate opens |
| `map_merged` | ORB-SLAM3 merged the map it tracks into an earlier map: `<from>,<into>` (quoted), the two maps' ids; the merged map goes on as `<from>` |
| `fusion_resumed` | Fusion opened again after a new map was merged into the model's map: `<mapId>`, the merged map's id, which is the model's map from then on |
| `carryover_checked`, `carryover_rejected` | Camera-only: the model's map was merged into an earlier map and carried over in its own frame (its scale converted through the merge's Sim3). Fusion was held, with keyframes kept as while the scale settles and the banner saying "Measuring scale: keep moving", until 3 new depth-scale samples came. `<ratio>` is their median over the carried scale. Within [0.8, 1.25] the carry-over stands (`carryover_checked`): the held keyframes are fused and fusion goes on. Otherwise (`carryover_rejected`) fusion stops for good and the held keyframes count as skipped |
| `fusion_stopped` | The gate is `PAUSED_NEW_MAP` for good: fusion can't resume in this capture (the model's map was reset in place, its frame couldn't be kept through a merge, a carry-over was rejected, or the tracker restarted after fusing); the banner says to press Stop to save |
| `tracker_failed` | Why the tracker couldn't start (Start went back to Ready) |
| `keyframe_failed` | Why a keyframe failed |
| `logging_stopped` | The free space ran low; nothing more is logged |
| `logging_error` | A file couldn't be written; nothing more is logged |

## Send folders

With **Logging** on when Send to glasses is pressed, that send writes a folder of its own, next to the capture
folders: `/sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/views/<transferId>/`. The
transfer id has the same form as a run id (`20261115-100000-a1b2`, made when the transfer starts). The setting
is read once, when the send starts: turning Logging off during a send doesn't cut its log short, and a send
started with Logging off writes nothing. Pull and check one the same way:

```sh
adb pull /sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/views/<transferId> recordings/views/
tools/replay/.venv/bin/python tools/replay/validate_run.py recordings/views/<transferId>
```

The folder is finished when the sender returns to Idle (the viewer was closed, or a new send replaced it) or
fails, or when the app closes; a send still shown when the next one starts is finished then (outcome `placed`
or `closed`). `view.json` is written last, whole, when the send ends; a folder without it (the app
was killed mid-send) has only the two CSVs and isn't recognised as a send folder. Times are on the phone's
clock (see *Clocks*) unless a column says glasses.

| File | What |
|---|---|
| `view.json` | The send: ids, sizes, times, throughput, render-fps summary, settings, clock samples, outcome |
| `events.csv` | The send's events, with the run folder's header `phoneNs,event,detail` |
| `render_fps.csv` | One row per ViewerStats message the glasses sent while the model was shown |

### view.json

| Key | What |
|---|---|
| `transferId` | The transfer's id, also the folder name and the id in `ModelHeader`, `ModelStatus` and `ViewerStats` |
| `sourceModel` | The saved model's file name (the model the points were thinned from); `unsaved` if it wasn't saved |
| `sourcePoints` | Points in the model before thinning |
| `pointsSent` | Points sent: the model thinned to at most Settings' *Points sent to glasses* (50k, 100k or 200k) |
| `payloadBytes` | Bytes of the point payload: 9 per point (the validator warns if it isn't) |
| `prepareMs` | From the phone's tap on Send to the sender's start (the header going out): the time spent thinning the model to *Points sent to glasses* and encoding it. Phone clock. Always a number |
| `transferMs` | The transfer time: from the phone's tap on Send to the glasses' RECEIVED status, which they send after checking the CRC. Phone clock; it includes `prepareMs`. null if the glasses never received the model |
| `glassesReceiveMs` | The glasses' own part: their RECEIVED time minus the time of their first RECEIVING status for this transfer (the first chunk in), both on the glasses' clock, so no clock sync is involved. null if either is missing |
| `phoneSendMs` | The phone's part of that: from the first chunk written to the last chunk written (ms, with decimals). null if the chunks never all went |
| `throughputKbps` | Mean link throughput: `payloadBytes × 8 / (transferMs − prepareMs)` (bits per ms is kbit/s), the payload over the link part only (the sender's start to RECEIVED), not the preparation. null without a `transferMs`, or when that part is 0 |
| `renderFps` | The glasses' render rate over every ViewerStats of the send: `{median, p10, min}` in frames per second (the median is the mean of the middle two for an even count; p10 is the nearest-rank 10th percentile: the value 10% of the rates are at or below). null if no stats arrived |
| `settings` | The phone's settings when the send started, as run.json's `settings`, plus `pointsToGlasses` |
| `clockSamples` | The clock-sync samples that arrived while the send was logged: `{pingId, phoneSendNs, glassesRecvNs, glassesSendNs, phoneRecvNs}`, the same figures as a row of `clock.csv` without its derived columns. Use them to put a glasses time (such as a `render_fps.csv` `glassesNs`) on the phone's clock: offset = `((glassesRecvNs - phoneSendNs) + (glassesSendNs - phoneRecvNs)) / 2` |
| `outcome` | `placed` if the glasses ever reported the model PLACED (whatever happened after); otherwise `failed` (a failure, such as a CRC mismatch or the glasses not answering for 10 s), `disconnected` (the link to the glasses went), or `closed` (the viewer was closed, or another send replaced it, without the model having been placed) |

So `transferMs = prepareMs + (the link part)`. The sender keeps at most 8 chunks of 16 KiB in flight and
refills on the glasses' acknowledgements, so `phoneSendMs` includes those waits too. What the link part adds
to it is the time before the first chunk (the header going out) and the wait after the last one for the final
acknowledgements and the CRC check. (The phone's Done screen shows "sent in X s" as the link part only, the
sender's start to RECEIVED, without the preparation.)

### events.csv (send folders)

`phoneNs,event,detail` (phone clock; a detail with a comma is quoted). Only these events appear here:

| Event | Detail |
|---|---|
| `send_started` | `points=<n> bytes=<n>`, the model about to go |
| `first_chunk` | The phone's clock in ns, when the first chunk was written |
| `last_chunk` | The phone's clock in ns, when the last chunk was written |
| `glasses_received` | `transferMs=<n> glassesNs=<n> firstReceivingGlassesNs=<n>`: the glasses have all the points and the CRC matched. `transferMs` is the link part (the sender's start to now, phone clock); `glassesNs` is the glasses' clock in the RECEIVED status and `firstReceivingGlassesNs` in their first RECEIVING status (left out if there was none), whose difference is `glassesReceiveMs` |
| `placed` | The wearer placed the model (the first time) |
| `adjust_done` | The wearer finished adjusting a placed model |
| `tracking_lost` | The glasses lost their tracking, so the model is hidden |
| `failed` | Why the send failed |
| `viewer_closed` | The viewer was closed (from the phone or the glasses) |

### render_fps.csv

`phoneNs,glassesNs,renderFps,pointsDrawn`: one row for each ViewerStats message, about one a second while the
model is shown. `phoneNs` is when it reached the phone (phone clock), `glassesNs` when the glasses made it
(glasses clock: join them through `clockSamples`), `renderFps` the frames per second they drew over the
last second and `pointsDrawn` the points in each frame. The render-fps target is at least 30 at 100k points.

## Part A KPIs

All from a glasses run (`"input": "glasses"`); Record only gives the link figures without the phone's
pipeline load. Part A's old `phone-receiver` app gets no video from the current glasses build (it never sends
`StartCapture`), so these logs are where Part A is measured.

| KPI | How |
|---|---|
| **Uplink throughput** | `link.csv`: `upBytes × 8 / (periodNs / 1e9)` bit/s per period, as the phone received it. The glasses' side: the change in GlassesStats `bytesSent` between consecutive stats over the time between them |
| **Downlink throughput** | `link.csv`: `downBytes × 8 / (periodNs / 1e9)` (pings and commands only, a few hundred bytes a second) |
| **Latency** | Per frame, from the camera sensor to the phone: `received.phoneNs - (FrameTiming.sensorNs - offset)`, with the offset at that time (see *Clocks*). The glasses' part splits by FrameTiming: camera (`arrivalNs - sensorNs`), encoder (`encodeOutNs - encodeInNs`), send queue (`writeStartNs - enqueueNs`), batch write (`writeEndNs - writeStartNs`); then the link (`received.phoneNs - (writeEndNs - offset)`) and the phone's stages from `phone-timing.csv` (decoder: `decoded - received`; tracker: `pose_out - tracker_in`; keyframe stages). The ping round trip itself is `clock.csv`'s `rttNs` |
| **Stalls and gaps** | `link.csv`'s `gapsMs` and `maxGapMs` (arrival gaps over, say, 2 frame periods are stalls) and periods with `frames` 0; gaps in the frame `ptsUs` sequence in `stream.bin` (a pts step over 1.5 frame periods is a frame lost before sending); GlassesStats `queueDrops` (frames the glasses dropped to stay live); `events.csv` `disconnected` / `connected` pairs (reconnects, with reasons) |
| **Jitter** | The spread of the inter-arrival gaps (`link.csv` `gapsMs`, or consecutive `received` times) around the frame period `1 / settings.stream.fps`: their standard deviation, or the 5th–95th percentile range. The sensor-to-received latency's spread is the jitter the link adds on top of the camera's own (`sensorNs` steps) |
| **Bitrate** | GlassesStats `targetBitrate` and `achievedBitrate`; per frame, FrameTiming `sizeBytes` (summed × 8 over a time window; split by `keyframe` for key and delta frame sizes) |
| **Decoder starvation** | Derived from the received → decoded gaps in `phone-timing.csv`: the decoder is starved when it has no frame to give out for longer than about 2 frame periods. Split by cause: if no frame was `received` in that stretch either, the link starved it; if frames were received but their `decoded` came late (a growing `decoded - received`), or never (a `received` row with no `decoded`, e.g. delta frames after a loss until the next keyframe), the decoder was the bottleneck |
| **Failures** | `events.csv`: `disconnected` reasons, `decoder_error`, `capture_status` `ERROR`, `tracker_failed`, `logging_error`; run.json `droppedEntries`, `stoppedForStorage`, `loggingError` |
| **Glasses load** | GlassesStats `cpuApp` (fraction of all cores), `cpuTotal`, `memApp`, `tempC`, `battery` against time; the phone's in `utilization.csv` (`cpuApp` in cores) |

## Part B: frame–IMU sync

Frames and IMU share the glasses' clock, so there is no network in the sync; what remains is the camera's
own delay relative to the IMU, which the calibration's `timeOffsetS` corrects (IMU time = frame pts +
`timeOffsetS`, run.json `calibration.timeOffsetS`).

- **Residual sync error:** take each tracked frame's rotation from `poses.csv` (at `ptsUs × 1000 +
  timeOffsetS × 1e9` on the IMU clock) and the gyro samples from `stream.bin`'s ImuBatches. Correlate the
  angular rate from consecutive poses with the gyro's, over a range of extra time shifts: the shift where they
  match best is the sync error left after the calibration (0 if `timeOffsetS` is right). `tools/calibration/
  imu_align.py` does this kind of fit for the board capture.
- **What the tracker lost to sync:** run.json `tracker.framesDroppedNoImu` (frames without a usable IMU
  reading after them, or in an accelerometer hole) and `imuReadingsTrimmed`.
- **IMU coverage:** the achieved rates (DeviceInfo `gyroHz`, `accelHz`), gaps between consecutive samples of
  each sensor (holes over 20 ms make ImuSync skip readings), and for each frame the nearest gyro samples
  before and after `ptsUs × 1000 + timeOffsetS × 1e9`.
- **Arrival skew:** how late IMU arrives at the phone relative to frames of the same glasses time
  (`stream-index.csv` `phoneRecvNs` of ImuBatch and Frame rows against their glasses timestamps): ImuSync waits
  up to 200 ms for the IMU after a frame before dropping it.
