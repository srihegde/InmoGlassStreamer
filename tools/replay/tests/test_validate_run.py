import json

import pytest

from streamwire import (
    CAPTURE_CAPTURING,
    IMU_ACCEL,
    IMU_GYRO,
    CalibrationInfo,
    CaptureStatus,
    ClockPong,
    Config,
    DeviceInfo,
    Frame,
    FrameTiming,
    GlassesStats,
    ImuBatch,
    ImuSample,
    encode,
)
from validate_run import main, validate

# The contract with the phone's RunLogger (Task 10): every file in a run folder and its first line.
HEADERS = {
    "stream-index.csv": "seq,type,phoneRecvNs,bytes",
    "phone-timing.csv": "ptsUs,stage,phoneNs",
    "link.csv": "phoneNs,periodNs,upBytes,downBytes,frames,maxGapMs,gapsMs,upMsgs,downMsgs",
    "clock.csv": "pingId,phoneSendNs,glassesRecvNs,glassesSendNs,phoneRecvNs,rttNs,offsetNs",
    "poses.csv": "ptsUs,state,mapId,tx,ty,tz,qx,qy,qz,qw,trackMs,scale",
    "model-updates.csv": "phoneNs,ptsUs,pointsAdded,pointsTotal",
    "utilization.csv": "phoneNs,cpuApp,memAppBytes,thermalStatus,thermalHeadroom,gpu",
    "events.csv": "phoneNs,event,detail",
}
STAGES = ["received", "decoded", "tracker_in", "pose_out", "keyframe", "depth_done", "aligned", "fused", "shown"]
FRAME_STEP_US = 33_333
KEYFRAME_EVERY = 5


def valid_messages(frames=10):
    """What a healthy glasses stream holds: setup, then frames with their timings and IMU, stats, pongs."""
    messages = [
        DeviceInfo('{"deviceId": "inmo-air2"}'),
        CalibrationInfo("{}"),
        CaptureStatus(CAPTURE_CAPTURING, "run1", ""),
        Config(640, 480, 0),
    ]
    for i in range(frames):
        pts = i * FRAME_STEP_US
        messages.append(Frame(i % KEYFRAME_EVERY == 0, pts, b"x" * (100 + i)))
        messages.append(
            FrameTiming(pts, *[1_000_000 * (i + 1) + 100_000 * k for k in range(7)], 100 + i, i % KEYFRAME_EVERY == 0)
        )
        t0 = 10_000_000 * i
        # Accelerometer readings, then gyro ones starting back at t0: timestamps only increase within a kind.
        messages.append(
            ImuBatch(
                [ImuSample(IMU_ACCEL, t0 + 2_500_000 * k, 0.0, 0.0, 9.8) for k in range(2)]
                + [ImuSample(IMU_GYRO, t0 + 2_500_000 * k, 0.0, 0.0, 0.1) for k in range(2)]
            )
        )
        if i % 5 == 4:
            messages.append(GlassesStats('{"cpu": 0.3}'))
    for ping_id in range(3):
        messages.append(ClockPong(ping_id, 10 * ping_id, 10 * ping_id + 3, 10 * ping_id + 4))
    return messages


def phone_timing_rows(messages, record_only):
    rows = []
    for m in messages:
        if not isinstance(m, Frame):
            continue
        stages = STAGES[:2] if record_only else (STAGES if m.is_keyframe else STAGES[:4])
        rows += [f"{m.pts_us},{stage},{m.pts_us * 1000 + 1_000_000 * k}" for k, stage in enumerate(stages)]
    return rows


def write_run(run_dir, messages=None, record_only=False, run_json=None):
    """Writes a valid run folder (or one whose stream is [messages]) and returns its path."""
    messages = valid_messages() if messages is None else messages
    run_dir.mkdir(parents=True, exist_ok=True)
    encoded = [encode(m) for m in messages]
    (run_dir / "stream.bin").write_bytes(b"".join(encoded))

    index = [f"{seq},{data[0]},{seq * 1_000_000},{len(data)}" for seq, data in enumerate(encoded)]
    frames = [m for m in messages if isinstance(m, Frame)]
    body = {
        "stream-index.csv": index,
        "phone-timing.csv": phone_timing_rows(messages, record_only),
        "link.csv": ["1000000000,1000000000,5000,40,30,40,,60,3"],
        "clock.csv": [f"{k},{k * 10},{k * 10 + 3},{k * 10 + 4},{k * 10 + 10},6,2" for k in range(3)],
        "poses.csv": [] if record_only else [f"{f.pts_us},2,0,0.1,0.2,0.3,0,0,0,1,12.5," for f in frames],
        "model-updates.csv": [] if record_only else [
            f"{f.pts_us * 1000},{f.pts_us},50,{50 * (k + 1)}" for k, f in enumerate(frames) if f.is_keyframe
        ],
        "utilization.csv": ["1000000000,0.35,200000000,0,1.1,unavailable"],
        "events.csv": ["1000000000,capture_started,"],
    }
    for name, header in HEADERS.items():
        (run_dir / name).write_text("\n".join([header, *body[name]]) + "\n")

    info = {
        "runId": "run1",
        "recordOnly": record_only,
        "droppedEntries": 0,
        "stoppedForStorage": False,
        "clock": {"finalOffsetNs": 2, "rttNs": 6, "samples": 3},
    }
    info.update(run_json or {})
    (run_dir / "run.json").write_text(json.dumps(info))
    return run_dir


def edit_csv(run_dir, name, edit):
    """Rewrites a CSV's lines (header first) with edit(lines) -> lines."""
    path = run_dir / name
    path.write_text("\n".join(edit(path.read_text().splitlines())) + "\n")


def edit_run_json(run_dir, edit):
    path = run_dir / "run.json"
    info = json.loads(path.read_text())
    edit(info)
    path.write_text(json.dumps(info))


def set_stage_time(run_dir, pts_us, stage, phone_ns):
    prefix = f"{pts_us},{stage},"
    edit_csv(
        run_dir,
        "phone-timing.csv",
        lambda lines: [prefix + str(phone_ns) if line.startswith(prefix) else line for line in lines],
    )


def assert_fails(report, fragment):
    assert not report["ok"]
    assert any(fragment in f for f in report["failures"]), report["failures"]


def test_valid_run_passes(tmp_path):
    report = validate(write_run(tmp_path / "run"))
    assert report["ok"], report["failures"]
    assert report["failures"] == []
    counts = report["counts"]
    assert counts["frames"] == 10
    assert counts["frameTimings"] == 10
    assert counts["imuBatches"] == 10
    assert counts["imuSamples"] == 40
    assert counts["glassesStats"] == 2
    assert counts["clockSamples"] == 3
    assert counts["messages"] == len(valid_messages())
    assert counts["droppedEntries"] == 0
    assert report["warnings"] == []


@pytest.mark.parametrize("name", ["run.json", "stream.bin", *HEADERS])
def test_missing_file_fails(tmp_path, name):
    run = write_run(tmp_path / "run")
    (run / name).unlink()
    assert_fails(validate(run), name)


def test_wrong_header_fails(tmp_path):
    run = write_run(tmp_path / "run")
    edit_csv(run, "poses.csv", lambda lines: ["ptsUs,state,mapId", *lines[1:]])
    assert_fails(validate(run), "poses.csv")


@pytest.mark.parametrize("pts", [[0, 100, 100], [0, 200, 100]], ids=["equal", "decreasing"])
def test_non_increasing_pts_fails(tmp_path, pts):
    messages = [Frame(i == 0, p, b"x") for i, p in enumerate(pts)]
    run = write_run(tmp_path / "run", messages)
    assert_fails(validate(run), "Frame pts are not strictly increasing")


def test_frame_timing_without_frame_fails(tmp_path):
    messages = valid_messages()
    messages.append(FrameTiming(999_999_999, 1, 2, 3, 4, 5, 6, 7, 100, False))
    assert_fails(validate(write_run(tmp_path / "run", messages)), "FrameTiming")


def test_stage_order_violation_fails(tmp_path):
    run = write_run(tmp_path / "run")
    set_stage_time(run, pts_us=0, stage="depth_done", phone_ns=1)  # earlier than the keyframe stage
    assert_fails(validate(run), "depth_done")


def drop_stage(run_dir, stage):
    edit_csv(run_dir, "phone-timing.csv", lambda lines: [line for line in lines if f",{stage}," not in line])


def test_missing_stage_is_not_a_failure(tmp_path):
    run = write_run(tmp_path / "run")
    drop_stage(run, "depth_done")
    assert validate(run)["ok"]


def test_stages_either_side_of_a_missing_one_are_still_compared(tmp_path):
    run = write_run(tmp_path / "run")
    drop_stage(run, "depth_done")
    set_stage_time(run, pts_us=0, stage="aligned", phone_ns=1)  # earlier than keyframe
    assert_fails(validate(run), "aligned")


def test_equal_stage_times_pass(tmp_path):
    run = write_run(tmp_path / "run")
    keyframe_ns = 4_000_000  # keyframe for pts 0 in write_run
    set_stage_time(run, pts_us=0, stage="depth_done", phone_ns=keyframe_ns)
    assert validate(run)["ok"]


def test_unknown_stage_name_fails(tmp_path):
    run = write_run(tmp_path / "run")
    edit_csv(run, "phone-timing.csv", lambda lines: [*lines, "0,warp,5000000"])
    assert_fails(validate(run), "phone-timing.csv")


@pytest.mark.parametrize("name", ["poses.csv", "model-updates.csv"])
def test_empty_pose_and_model_logs_are_warnings(tmp_path, name):
    run = write_run(tmp_path / "run")
    edit_csv(run, name, lambda lines: lines[:1])
    report = validate(run)
    assert report["ok"], report["failures"]
    assert any(name in w for w in report["warnings"])


def test_record_only_skips_pipeline_checks(tmp_path):
    run = write_run(tmp_path / "run")
    edit_csv(run, "poses.csv", lambda lines: [lines[0], "garbage"])
    edit_csv(run, "model-updates.csv", lambda lines: [lines[0], "garbage"])
    set_stage_time(run, pts_us=0, stage="pose_out", phone_ns=1)  # before tracker_in
    full = validate(run)
    assert_fails(full, "poses.csv")
    assert_fails(full, "model-updates.csv")
    assert_fails(full, "pose_out")

    # The same folder is fine once it says it is a record-only run: nothing past decoded is checked.
    edit_run_json(run, lambda info: info.update(recordOnly=True))
    report = validate(run)
    assert report["ok"], report["failures"]


def test_record_only_still_needs_files_and_received_decoded_order(tmp_path):
    run = write_run(tmp_path / "run", record_only=True)
    (run / "poses.csv").unlink()
    assert_fails(validate(run), "poses.csv")

    run = write_run(tmp_path / "run2", record_only=True)
    set_stage_time(run, pts_us=FRAME_STEP_US, stage="decoded", phone_ns=1)  # earlier than received
    assert_fails(validate(run), "decoded")


def set_cell(lines, row, column, value):
    cells = lines[row].split(",")
    cells[column] = str(value)
    return [*lines[:row], ",".join(cells), *lines[row + 1 :]]


INDEX_MUTATIONS = {
    "missing-row": lambda lines: lines[:-1],
    "extra-row": lambda lines: [*lines, "99,3,1,10"],
    "wrong-type": lambda lines: set_cell(lines, 3, 1, 99),
    "wrong-bytes": lambda lines: set_cell(lines, 3, 3, 1),
    "repeated-seq": lambda lines: set_cell(lines, 3, 0, 1),
}


@pytest.mark.parametrize("mutate", INDEX_MUTATIONS.values(), ids=INDEX_MUTATIONS.keys())
def test_stream_index_mismatch_fails(tmp_path, mutate):
    run = write_run(tmp_path / "run")
    edit_csv(run, "stream-index.csv", mutate)
    assert_fails(validate(run), "stream-index.csv")


@pytest.mark.parametrize(
    "timestamps", [[200_000_000, 200_000_000], [200_000_000, 199_000_000]], ids=["duplicate", "decreasing"]
)
def test_non_increasing_imu_timestamps_fail(tmp_path, timestamps):
    # One reading per batch, so the check has to follow a kind across batches.
    messages = valid_messages()
    messages += [ImuBatch([ImuSample(IMU_GYRO, t, 0.0, 0.0, 0.0)]) for t in timestamps]
    assert_fails(validate(write_run(tmp_path / "run", messages)), "IMU")


def test_too_few_clock_samples_fails(tmp_path):
    run = write_run(tmp_path / "run")
    edit_csv(run, "clock.csv", lambda lines: lines[:3])
    assert_fails(validate(run), "clock")


def test_missing_final_offset_fails(tmp_path):
    run = write_run(tmp_path / "run")
    edit_run_json(run, lambda info: info["clock"].pop("finalOffsetNs"))
    assert_fails(validate(run), "finalOffsetNs")


NO_CLOCK = {"clock": {"finalOffsetNs": None, "rttNs": None, "samples": 0}}


def write_run_without_clock(run_dir, **run_json):
    """A run whose clock.csv has no samples and whose run.json has no final offset."""
    run = write_run(run_dir, run_json={**NO_CLOCK, **run_json})
    edit_csv(run, "clock.csv", lambda lines: lines[:1])
    return run


def test_mac_input_turns_clock_failures_into_warnings(tmp_path):
    report = validate(write_run_without_clock(tmp_path / "run", input="mac"))
    assert report["ok"], report["failures"]
    assert any("clock.csv" in w for w in report["warnings"])
    assert any("finalOffsetNs" in w for w in report["warnings"])


def test_mac_input_still_needs_clock_csv_with_its_header(tmp_path):
    run = write_run_without_clock(tmp_path / "run", input="mac")
    edit_csv(run, "clock.csv", lambda lines: ["pingId,phoneSendNs"])
    assert_fails(validate(run), "clock.csv")
    (run / "clock.csv").unlink()
    assert_fails(validate(run), "clock.csv is missing")


@pytest.mark.parametrize(
    "run_json", [{"input": "glasses"}, {}, {"input": "usb"}], ids=["glasses", "missing", "unknown"]
)
def test_clock_failures_stay_strict_unless_the_input_is_mac(tmp_path, run_json):
    report = validate(write_run_without_clock(tmp_path / "run", **run_json))
    assert_fails(report, "clock.csv has 0 rows")
    assert_fails(report, "finalOffsetNs")


def test_truncated_stream_fails(tmp_path):
    run = write_run(tmp_path / "run")
    data = (run / "stream.bin").read_bytes()
    (run / "stream.bin").write_bytes(data[:-3])
    assert_fails(validate(run), "stream.bin")


def test_no_frames_fails(tmp_path):
    messages = [m for m in valid_messages() if not isinstance(m, (Frame, FrameTiming))]
    assert_fails(validate(write_run(tmp_path / "run", messages)), "no frames")


def test_malformed_csv_row_fails(tmp_path):
    run = write_run(tmp_path / "run")
    edit_csv(run, "clock.csv", lambda lines: [*lines, "1,2,three"])
    assert_fails(validate(run), "clock.csv")


def test_run_json_that_was_never_finalised_fails(tmp_path):
    run = write_run(tmp_path / "run")
    (run / "run.json").write_text(json.dumps({"runId": "run1", "recordOnly": False}))
    report = validate(run)
    assert_fails(report, "not finalised")
    assert len([f for f in report["failures"] if "run.json" in f]) == 1


def test_empty_run_json_object_was_never_finalised(tmp_path):
    run = write_run(tmp_path / "run")
    (run / "run.json").write_text("{}")
    assert_fails(validate(run), "not finalised")


def test_bad_run_summary_fields_say_what_they_held(tmp_path):
    run = write_run(tmp_path / "run", run_json={"droppedEntries": "many", "stoppedForStorage": 1})
    report = validate(run)
    assert_fails(report, "droppedEntries is missing or not a count (got 'many')")
    assert_fails(report, "stoppedForStorage is missing or not true or false (got 1)")

    edit_run_json(run, lambda info: info.pop("droppedEntries"))
    failures = validate(run)["failures"]
    assert any("droppedEntries is missing or not a count" in f for f in failures)
    assert not any("None" in f for f in failures)


def test_a_long_bad_value_is_cut_short_in_the_message(tmp_path):
    run = write_run(tmp_path / "run", run_json={"droppedEntries": "x" * 500})
    failure = next(f for f in validate(run)["failures"] if "droppedEntries" in f)
    assert len(failure) < 200
    assert "…" in failure


def test_a_logging_error_is_a_warning(tmp_path):
    run = write_run(tmp_path / "run", run_json={"loggingError": "No space left on device"})
    report = validate(run)
    assert report["ok"], report["failures"]
    assert any("No space left on device" in w for w in report["warnings"])
    assert not any("logging error" in w for w in validate(write_run(tmp_path / "ok", run_json={"loggingError": None}))["warnings"])


TRACKER = {
    "framesSkippedBySchedule": 410, "framesDroppedNoImu": 2, "framesDroppedByQueue": 37, "imuReadingsTrimmed": 0,
    "newMaps": 3, "trackerRestarts": 0, "timeToFirstOpenS": 24.7,
}  # fmt: skip


def test_the_trackers_counts_are_reported_when_present(tmp_path):
    report = validate(write_run(tmp_path / "run", run_json={"tracker": TRACKER}))
    assert report["ok"], report["failures"]
    assert report["counts"]["trackerFramesDroppedByQueue"] == 37
    assert report["counts"]["trackerTimeToFirstOpenS"] == 24.7

    # Optional: absent, null (no tracker), or a run that never opened fusion are all fine.
    for tracker in (None, {**TRACKER, "timeToFirstOpenS": None}):
        assert validate(write_run(tmp_path / f"run-{tracker is None}", run_json={"tracker": tracker}))["ok"]
    assert validate(write_run(tmp_path / "absent"))["ok"]


def test_odd_tracker_counts_only_warn(tmp_path):
    report = validate(write_run(tmp_path / "run", run_json={"tracker": {**TRACKER, "framesDroppedNoImu": -1, "timeToFirstOpenS": "soon"}}))
    assert report["ok"], report["failures"]
    assert any("framesDroppedNoImu" in w for w in report["warnings"])
    assert any("timeToFirstOpenS" in w for w in report["warnings"])
    assert validate(write_run(tmp_path / "list", run_json={"tracker": [1, 2]}))["ok"]


CAMERA_ONLY = {
    **TRACKER, "mode": "camera", "scaleSamples": 14, "scaleSettledS": 9.5,
    "finalScalePerMap": [{"mapId": 0, "samples": 3, "finalScale": None}, {"mapId": 1, "samples": 11, "finalScale": 2.41}],
}  # fmt: skip


def test_the_camera_only_scale_is_reported(tmp_path):
    report = validate(write_run(tmp_path / "run", run_json={"tracker": CAMERA_ONLY}))
    assert report["ok"], report["failures"]
    assert not any("tracker" in w for w in report["warnings"])
    counts = report["counts"]
    assert counts["trackerMode"] == "camera"
    assert counts["trackerScaleSamples"] == 14
    assert counts["trackerScaleSettledS"] == 9.5
    assert counts["trackerScaleMaps"] == 2
    assert counts["trackerFinalScale"] == 2.41

    # With the IMU the scale fields are null; a run that never settled has a null time.
    imu = {**TRACKER, "mode": "camera+imu", "scaleSamples": None, "scaleSettledS": None, "finalScalePerMap": None}
    report = validate(write_run(tmp_path / "imu", run_json={"tracker": imu}))
    assert report["ok"] and not any("tracker" in w for w in report["warnings"])
    assert report["counts"]["trackerMode"] == "camera+imu"


def test_odd_scale_fields_only_warn(tmp_path):
    odd = {**CAMERA_ONLY, "mode": "lidar", "scaleSamples": 1.5, "scaleSettledS": -1, "finalScalePerMap": [{"mapId": 0}]}
    report = validate(write_run(tmp_path / "run", run_json={"tracker": odd}))
    assert report["ok"], report["failures"]
    for key in ("mode", "scaleSamples", "scaleSettledS", "finalScalePerMap"):
        assert any(f"tracker.{key}" in w for w in report["warnings"]), key


def test_map_merges_and_fusion_resumes_are_reported_and_match_events(tmp_path):
    merged = {**CAMERA_ONLY, "mapMerges": 2, "fusionResumes": 1}
    run = write_run(tmp_path / "run", run_json={"tracker": merged, "keyframes": {"fused": 31, "skippedCandidates": 4}})
    edit_csv(run, "events.csv", lambda lines: [*lines, '2000,map_merged,"1,0"', "2001,fusion_resumed,1", '3000,map_merged,"2,1"'])
    report = validate(run)
    assert report["ok"], report["failures"]
    assert report["warnings"] == []
    counts = report["counts"]
    assert (counts["trackerMapMerges"], counts["trackerFusionResumes"]) == (2, 1)
    assert (counts["keyframesFused"], counts["keyframesSkippedCandidates"]) == (31, 4)

    # Older runs have neither; with no tracker or no model they are null.
    assert validate(write_run(tmp_path / "old", run_json={"tracker": CAMERA_ONLY}))["warnings"] == []
    assert validate(write_run(tmp_path / "none", run_json={"tracker": None, "keyframes": None}))["warnings"] == []


def test_odd_merge_counts_and_events_only_warn(tmp_path):
    odd = {**CAMERA_ONLY, "mapMerges": 1, "fusionResumes": 2}
    run = write_run(tmp_path / "run", run_json={"tracker": odd, "keyframes": {"fused": -1}})
    edit_csv(run, "events.csv", lambda lines: [*lines, "2000,map_merged,1", "2001,fusion_resumed,1"])
    report = validate(run)
    assert report["ok"], report["failures"]
    warnings = " | ".join(report["warnings"])
    assert "fusionResumes (2) is more than tracker.mapMerges (1)" in warnings
    assert "malformed details" in warnings and "map_merged detail '1'" in warnings
    assert "events.csv has 1 fusion_resumed rows but run.json tracker.fusionResumes is 2" in warnings
    assert "keyframes.fused" in warnings and "keyframes.skippedCandidates" in warnings


def test_carry_over_checks_are_counted_against_the_rejections(tmp_path):
    tracker = {**CAMERA_ONLY, "mapMerges": 2, "fusionResumes": 0, "carryoversRejected": 1}
    run = write_run(tmp_path / "run", run_json={"tracker": tracker})
    edit_csv(run, "events.csv", lambda lines: [
        *lines, '2000,map_merged,"1,0"', "2001,carryover_checked,1.04", '3000,map_merged,"1,2"', "3001,carryover_rejected,0.5",
    ])
    report = validate(run)
    assert report["ok"], report["failures"]
    assert report["warnings"] == []
    assert report["counts"]["trackerCarryoversRejected"] == 1

    edit_csv(run, "events.csv", lambda lines: [*lines[:-1], "3001,carryover_checked,soon"])
    warnings = " | ".join(validate(run)["warnings"])
    assert "carryover_checked detail 'soon'" in warnings
    assert "0 carryover_rejected rows but run.json tracker.carryoversRejected is 1" in warnings


def test_merge_events_arent_compared_with_the_counts_when_the_logs_are_incomplete(tmp_path):
    merged = {**CAMERA_ONLY, "mapMerges": 1, "fusionResumes": 1}
    for flags in ({"droppedEntries": 3}, {"stoppedForStorage": True}, {"loggingError": "No space left on device"}):
        report = validate(write_run(tmp_path / str(len(list(tmp_path.iterdir()))), run_json={"tracker": merged, **flags}))
        assert report["ok"], report["failures"]
        assert not any("map_merged rows" in w or "fusion_resumed rows" in w for w in report["warnings"]), flags


def test_poses_scale_cells_are_empty_or_positive(tmp_path):
    run = write_run(tmp_path / "run")
    edit_csv(run, "poses.csv", lambda lines: [lines[0], *[line + "2.41" for line in lines[1:]]])
    assert validate(run)["ok"]
    edit_csv(run, "poses.csv", lambda lines: [lines[0], *[line.rsplit(",", 1)[0] + ",-1" for line in lines[1:]]])
    assert_fails(validate(run), "poses.csv")


def test_an_older_run_with_11_column_poses_still_validates(tmp_path):
    run = write_run(tmp_path / "run")
    old_header = "ptsUs,state,mapId,tx,ty,tz,qx,qy,qz,qw,trackMs"
    edit_csv(run, "poses.csv", lambda lines: [old_header, *[line.rsplit(",", 1)[0] for line in lines[1:]]])
    report = validate(run)
    assert report["ok"], report["failures"]
    # But not an 11-cell row under the new header, nor a 12-cell one under the old.
    edit_csv(run, "poses.csv", lambda lines: [HEADERS["poses.csv"], *lines[1:]])
    assert_fails(validate(run), "poses.csv")
    edit_csv(run, "poses.csv", lambda lines: [old_header, *[line + "," for line in lines[1:]]])
    assert_fails(validate(run), "poses.csv")


def test_unreadable_run_json_fails(tmp_path):
    run = write_run(tmp_path / "run")
    (run / "run.json").write_text("{not json")
    assert_fails(validate(run), "run.json")


def test_dropped_entries_and_storage_stop_are_warnings(tmp_path):
    run = write_run(tmp_path / "run", run_json={"droppedEntries": 7, "stoppedForStorage": True})
    report = validate(run)
    assert report["ok"], report["failures"]
    assert report["counts"]["droppedEntries"] == 7
    assert any("7 entries" in w for w in report["warnings"])
    assert any("storage" in w for w in report["warnings"])


def test_orphan_frame_timing_is_a_warning_when_entries_were_dropped(tmp_path):
    messages = valid_messages()
    messages.insert(-3, FrameTiming(1, 1, 2, 3, 4, 5, 6, 7, 100, False))
    dropped = write_run(tmp_path / "dropped", messages, run_json={"droppedEntries": 3})
    report = validate(dropped)
    assert report["ok"], report["failures"]
    assert any("FrameTiming" in w and "pts 1 " in w for w in report["warnings"]), report["warnings"]

    # With nothing dropped the same orphan is a failure.
    clean = write_run(tmp_path / "clean", messages)
    assert_fails(validate(clean), "FrameTiming")


def test_storage_stop_with_dropped_entries_warns_about_both_kinds_of_orphan(tmp_path):
    messages = valid_messages()
    messages.insert(-3, FrameTiming(1, 1, 2, 3, 4, 5, 6, 7, 100, False))  # inside the logged frames
    messages.append(FrameTiming(999_999_999, 1, 2, 3, 4, 5, 6, 7, 100, False))  # after the last one
    run = write_run(tmp_path / "run", messages, run_json={"droppedEntries": 2, "stoppedForStorage": True})
    report = validate(run)
    assert report["ok"], report["failures"]
    assert any("follow the last logged frame" in w for w in report["warnings"])
    assert any("pts 1 " in w for w in report["warnings"])


def test_storage_stop_tolerates_frame_timings_after_the_last_frame(tmp_path):
    messages = valid_messages()
    messages.append(FrameTiming(999_999_999, 1, 2, 3, 4, 5, 6, 7, 100, False))
    stopped = write_run(tmp_path / "stopped", messages, run_json={"stoppedForStorage": True})
    assert validate(stopped)["ok"]

    # A timing in the middle of the logged frames has no excuse, even then.
    messages = valid_messages()
    messages.insert(-3, FrameTiming(1, 1, 2, 3, 4, 5, 6, 7, 100, False))
    middle = write_run(tmp_path / "middle", messages, run_json={"stoppedForStorage": True})
    assert_fails(validate(middle), "FrameTiming")


def test_main_prints_a_report_and_exits_0(tmp_path, capsys):
    run = write_run(tmp_path / "run")
    assert main([str(run)]) == 0
    out = capsys.readouterr().out
    assert "OK" in out
    assert "frames" in out


def test_main_exits_1_and_lists_every_failure(tmp_path, capsys):
    run = write_run(tmp_path / "run")
    (run / "link.csv").unlink()
    (run / "events.csv").unlink()
    assert main([str(run)]) == 1
    out = capsys.readouterr().out
    assert "link.csv" in out
    assert "events.csv" in out


def test_main_json_emits_the_report(tmp_path, capsys):
    run = write_run(tmp_path / "run")
    assert main([str(run), "--json"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert set(report) >= {"ok", "failures", "warnings", "counts"}
    assert report["ok"] is True


def test_main_exits_2_when_the_folder_is_missing(tmp_path, capsys):
    assert main([str(tmp_path / "nope")]) == 2
    assert "nope" in capsys.readouterr().err


# A per-send view folder (views/<transferId>/), written by the phone's ViewLogger when Logging is on.
VIEW_HEADERS = {
    "events.csv": "phoneNs,event,detail",
    "render_fps.csv": "phoneNs,glassesNs,renderFps,pointsDrawn",
}


def write_view(view_dir, view_json=None, events=None, render_fps=None):
    """Writes a valid view folder and returns its path."""
    view_dir.mkdir(parents=True, exist_ok=True)
    info = {
        "transferId": view_dir.name,
        "sourceModel": "model-20261115-100000.ply",
        "sourcePoints": 150000,
        "pointsSent": 100000,
        "payloadBytes": 900000,
        "prepareMs": 450,
        "transferMs": 3450,
        "glassesReceiveMs": 2800.25,
        "phoneSendMs": 2900.5,
        "throughputKbps": 2400.0,
        "renderFps": {"median": 31.0, "p10": 28.0, "min": 25.0},
        "settings": {"pointsToGlasses": 100000, "logging": True},
        "clockSamples": [
            {"pingId": k, "phoneSendNs": k * 10, "glassesRecvNs": k * 10 + 3, "glassesSendNs": k * 10 + 4, "phoneRecvNs": k * 10 + 10}
            for k in range(3)
        ],
        "outcome": "placed",
    }
    info.update(view_json or {})
    (view_dir / "view.json").write_text(json.dumps(info))
    body = {
        "events.csv": events
        if events is not None
        else [
            "1000,send_started,points=100000 bytes=900000",
            "1100,first_chunk,1100",
            "2000,last_chunk,2000",
            "4000,glasses_received,transferMs=3000 glassesNs=9000000 firstReceivingGlassesNs=6199750",
            "5000,placed,",
            "6000,viewer_closed,",
        ],
        "render_fps.csv": render_fps if render_fps is not None else ["5100,9100,31.0,100000", "6100,10100,30.5,100000"],
    }
    for name, header in VIEW_HEADERS.items():
        (view_dir / name).write_text("\n".join([header, *body[name]]) + "\n")
    return view_dir


def test_valid_view_folder_passes(tmp_path):
    report = validate(write_view(tmp_path / "20261115-100000-a1b2"))
    assert report["ok"], report["failures"]
    assert report["warnings"] == []
    assert report["files"] == {"view.json": "ok", "events.csv": "ok", "render_fps.csv": "ok"}
    assert report["counts"] == {"eventRows": 6, "renderFpsRows": 2, "clockSamples": 3}


def test_a_failed_send_with_no_stats_passes(tmp_path):
    view = write_view(
        tmp_path / "20261115-100000-a1b2",
        view_json={
            "outcome": "failed", "transferMs": None, "glassesReceiveMs": None, "phoneSendMs": None,
            "throughputKbps": None, "renderFps": None,
        },
        events=["1000,send_started,points=100000 bytes=900000", "1100,failed,Glasses stopped answering"],
        render_fps=[],
    )
    report = validate(view)
    assert report["ok"], report["failures"]
    assert report["warnings"] == []


def test_view_missing_transfer_ms_fails(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2")
    info = json.loads((view / "view.json").read_text())
    del info["transferMs"]
    (view / "view.json").write_text(json.dumps(info))
    assert_fails(validate(view), "transferMs")


@pytest.mark.parametrize("key", ["prepareMs", "glassesReceiveMs"])
def test_view_missing_a_time_key_fails(tmp_path, key):
    view = write_view(tmp_path / "20261115-100000-a1b2")
    info = json.loads((view / "view.json").read_text())
    del info[key]
    (view / "view.json").write_text(json.dumps(info))
    assert_fails(validate(view), key)


def test_prepare_ms_is_never_null(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2", view_json={"prepareMs": None})
    assert_fails(validate(view), "prepareMs")


def test_a_transfer_time_under_the_prepare_time_only_warns(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2", view_json={"prepareMs": 5000})
    report = validate(view)
    assert report["ok"], report["failures"]
    assert any("prepareMs" in w for w in report["warnings"])


def test_a_placed_view_needs_its_transfer_time(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2", view_json={"transferMs": None})
    assert_fails(validate(view), "transferMs")


@pytest.mark.parametrize(
    "key,value",
    [
        ("outcome", "exploded"),
        ("transferMs", "slow"),
        ("transferMs", -1),
        ("prepareMs", "soon"),
        ("glassesReceiveMs", -2.5),
        ("pointsSent", 1.5),
        ("settings", []),
        ("renderFps", {"median": 30.0}),
        ("renderFps", {"median": "x", "p10": 1, "min": 1}),
        ("clockSamples", [{"pingId": 0}]),
        ("clockSamples", "none"),
    ],
)
def test_view_fields_of_the_wrong_kind_fail(tmp_path, key, value):
    view = write_view(tmp_path / "20261115-100000-a1b2", view_json={key: value})
    assert_fails(validate(view), key)


def test_view_missing_a_file_fails(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2")
    (view / "render_fps.csv").unlink()
    assert_fails(validate(view), "render_fps.csv is missing")


def test_view_bad_render_fps_header_fails(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2")
    edit_csv(view, "render_fps.csv", lambda lines: ["phoneNs,fps"] + lines[1:])
    assert_fails(validate(view), "render_fps.csv header")


def test_view_bad_events_header_fails(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2")
    edit_csv(view, "events.csv", lambda lines: ["time,event,detail"] + lines[1:])
    assert_fails(validate(view), "events.csv header")


def test_view_non_numeric_render_fps_rows_fail(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2", render_fps=["5100,9100,fast,100000", "6100,10100,30.5"])
    report = validate(view)
    assert_fails(report, "render_fps.csv has malformed rows")
    assert "line 2" in report["failures"][0] and "line 3" in report["failures"][0]


def test_view_unknown_event_name_fails(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2", events=["1000,send_started,", "1100,exploded,"])
    assert_fails(validate(view), "exploded")


def test_view_events_with_a_quoted_detail_pass(tmp_path):
    view = write_view(
        tmp_path / "20261115-100000-a1b2",
        view_json={"outcome": "failed", "transferMs": None, "glassesReceiveMs": None, "phoneSendMs": None, "throughputKbps": None},
        events=['1000,send_started,', '1100,failed,"Glasses, gone"'],
    )
    assert validate(view)["ok"]


def test_odd_but_usable_views_only_warn(tmp_path):
    view = write_view(
        tmp_path / "20261115-100000-a1b2",
        view_json={"transferId": "someone-else", "payloadBytes": 12, "renderFps": None},
    )
    report = validate(view)
    assert report["ok"], report["failures"]
    text = " ".join(report["warnings"])
    assert "transferId" in text
    assert "payloadBytes" in text
    assert "render_fps.csv" in text


def test_unreadable_view_json_fails(tmp_path):
    view = write_view(tmp_path / "20261115-100000-a1b2")
    (view / "view.json").write_text("{not json")
    # Without a readable view.json the folder is still a view folder: it has the file.
    assert_fails(validate(view), "view.json can't be read")


def test_main_validates_a_view_folder(tmp_path, capsys):
    view = write_view(tmp_path / "20261115-100000-a1b2")
    assert main([str(view)]) == 0
    out = capsys.readouterr().out
    assert "view folder" in out
    assert "OK" in out
    (view / "events.csv").unlink()
    assert main([str(view)]) == 1


def test_run_folders_still_validate(tmp_path):
    run = write_run(tmp_path / "run")
    assert not (run / "view.json").exists()
    report = validate(run)
    assert report["ok"], report["failures"]
    assert "view.json" not in report["files"]
    assert report["recordOnly"] is False
    assert validate(write_run(tmp_path / "rec", record_only=True))["ok"]


# scale-samples.csv (2026-11-22): one row per camera-only keyframe. Older runs don't have the file.
SCALE_SAMPLES_HEADER = "phoneNs,ptsUs,mapId,points,sample,spread,travel,outcome,scale"


def write_scale_samples(run_dir, rows):
    (run_dir / "scale-samples.csv").write_text("\n".join([SCALE_SAMPLES_HEADER, *rows]) + "\n")


def test_a_run_without_scale_samples_still_passes(tmp_path):
    report = validate(write_run(tmp_path / "run"))
    assert report["ok"], report["failures"]
    assert "scale-samples.csv" not in report["files"]


def test_scale_samples_are_checked_and_counted(tmp_path):
    run = write_run(tmp_path / "run")
    write_scale_samples(run, [
        "1000,33333,0,120,2.5,0.04,0.2,waiting,",
        "1500,50000,0,130,2.4,0.05,0.6,measuring,",
        "2000,66666,0,120,2.5,0.04,0.7,settled,2.5",
        "2500,83333,0,12,,,0.8,no_sample,2.5",
        "2700,90000,0,60,7.0,0.4,0.8,unreliable,2.5",
        "3000,99999,,80,2.0,0.1,0.3,ignored,",
    ])  # fmt: skip
    report = validate(run)
    assert report["ok"], report["failures"]
    assert report["files"]["scale-samples.csv"] == "ok"
    assert report["counts"]["scaleSampleRows"] == 6


def test_scale_samples_with_the_wrong_header_fail(tmp_path):
    run = write_run(tmp_path / "run")
    (run / "scale-samples.csv").write_text("phoneNs,ptsUs\n")
    assert_fails(validate(run), "scale-samples.csv header")


@pytest.mark.parametrize(
    "row",
    [
        "1000,33333,0,120,2.5,0.04,0.6,sideways,2.5",
        "1000,33333,0,120,2.5,0.04,0.6,settled",
        "1000,x,0,120,2.5,0.04,0.6,settled,2.5",
        "1000,33333,0,120,2.5,0.04,-1,settled,2.5",
        "1000,33333,0,120,2.5,0.04,,settled,2.5",
    ],
)
def test_a_malformed_scale_sample_fails(tmp_path, row):
    run = write_run(tmp_path / "run")
    write_scale_samples(run, [row])
    assert_fails(validate(run), "scale-samples.csv has malformed rows")
