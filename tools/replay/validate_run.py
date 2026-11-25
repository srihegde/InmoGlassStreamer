"""Checks that a phone run folder (written when Logging is on) is complete and self-consistent.

    python validate_run.py <run_dir> [--json]

A folder with a view.json is a per-send view folder (views/<transferId>/, written for each model sent to
the glasses) and is checked as one: see the end of this text.

The folder holds run.json, stream.bin (the glasses' raw messages in the wire format), stream-index.csv
and the CSV logs the phone's RunLogger writes. This checks every file is there with its header,
stream.bin parses, the counts and orderings the KPIs rely on hold (frame pts and IMU timestamps strictly
increasing, every FrameTiming matching a frame, phone stages in order per keyframe, at least 3 clock
samples and a final offset) and the index agrees with the stream. A record-only run (run.json
"recordOnly": true) has no tracker, depth, fusion or model, so poses.csv, model-updates.csv and the
stages past `decoded` are not checked for it. A replay from the Mac ("input": "mac") has no glasses
clock, so its clock checks only warn. run.json's "loggingError" (a file that couldn't be written) is a
warning, and its optional "tracker" counts (what the phone's tracker left out, the time to fusion, the map
merges, fusion resumes and rejected carry-overs, and for camera-only tracking the depth scale) and "keyframes" (fused and skipped)
are reported, with a warning for a value of the wrong kind. events.csv's map_merged, fusion_resumed and
carryover_rejected rows are checked against those counts (a mismatch warns, and only when the logs are complete).
poses.csv may have the 12-column header (with `scale`) or, from runs before camera-only tracking, the
11-column one. See RUN_FOLDER.md for every file and key.

A view folder holds view.json, events.csv (same header as a run's, with the send's events) and
render_fps.csv. This checks view.json's keys and their kinds (transferMs, glassesReceiveMs, phoneSendMs and
throughputKbps are numbers, or null for a send that never finished; a placed send has a transferMs;
prepareMs is always a number), the outcome, both CSVs' headers, every events.csv name, and that render_fps.csv's rows are numbers.

Exit status: 0 when the run is valid, 1 when it has failures, 2 when the folder doesn't exist.
"""

import argparse
import csv
import io
import json
import math
import sys
from pathlib import Path

from streamwire import (
    IMU_ACCEL,
    ClockPong,
    Frame,
    FrameTiming,
    GlassesStats,
    ImuBatch,
    read_messages,
)

RUN_JSON = "run.json"
STREAM_BIN = "stream.bin"
VIEW_JSON = "view.json"

# Each CSV's exact first line, as RunFiles/LogKind in the phone's logging package write it.
CSV_HEADERS = {
    "stream-index.csv": "seq,type,phoneRecvNs,bytes",
    "phone-timing.csv": "ptsUs,stage,phoneNs",
    "link.csv": "phoneNs,periodNs,upBytes,downBytes,frames,maxGapMs,gapsMs,upMsgs,downMsgs",
    "clock.csv": "pingId,phoneSendNs,glassesRecvNs,glassesSendNs,phoneRecvNs,rttNs,offsetNs",
    "poses.csv": "ptsUs,state,mapId,tx,ty,tz,qx,qy,qz,qw,trackMs,scale",
    "model-updates.csv": "phoneNs,ptsUs,pointsAdded,pointsTotal",
    "utilization.csv": "phoneNs,cpuApp,memAppBytes,thermalStatus,thermalHeadroom,gpu",
    "events.csv": "phoneNs,event,detail",
}
# CSVs a run folder may have: older runs don't. scale-samples.csv (2026-11-22): one row per camera-only keyframe.
OPTIONAL_CSV_HEADERS = {
    "scale-samples.csv": "phoneNs,ptsUs,mapId,points,sample,spread,travel,outcome,scale",
}
# What a scale sample did, as the phone's ScaleOutcome names it in scale-samples.csv.
SCALE_OUTCOMES = (
    "no_sample", "unreliable", "ignored", "waiting", "measuring", "settled", "agreed", "disagreed", "uncertain", "restored",
    "carryover_check",
)  # fmt: skip
# A view folder's CSVs: events.csv is the run folder's (see CSV_HEADERS), render_fps.csv is its own.
VIEW_CSV_HEADERS = {
    "events.csv": CSV_HEADERS["events.csv"],
    "render_fps.csv": "phoneNs,glassesNs,renderFps,pointsDrawn",
}
_VIEW_ROW_COUNT_KEYS = {"events.csv": "eventRows", "render_fps.csv": "renderFpsRows"}
# What events.csv names in a view folder, as ModelSender's listener reports them.
VIEW_EVENTS = (
    "send_started", "first_chunk", "last_chunk", "glasses_received", "placed", "adjust_done", "tracking_lost",
    "failed", "viewer_closed",
)  # fmt: skip
# view.json's keys; renderFps, transferMs, glassesReceiveMs, phoneSendMs and throughputKbps may be null.
_VIEW_KEYS = (
    "transferId", "sourceModel", "sourcePoints", "pointsSent", "payloadBytes", "prepareMs", "transferMs",
    "glassesReceiveMs", "phoneSendMs", "throughputKbps", "renderFps", "settings", "clockSamples", "outcome",
)  # fmt: skip
_VIEW_COUNTS = ("sourcePoints", "pointsSent", "payloadBytes")
# prepareMs (the tap on Send to the sender's start) is always known, so it is never null.
_VIEW_PREPARE = "prepareMs"
_VIEW_TIMES = ("transferMs", "glassesReceiveMs", "phoneSendMs", "throughputKbps")
_VIEW_FPS_KEYS = ("median", "p10", "min")
_VIEW_CLOCK_KEYS = ("pingId", "phoneSendNs", "glassesRecvNs", "glassesSendNs", "phoneRecvNs")
VIEW_OUTCOMES = ("placed", "failed", "closed", "disconnected")
# A model point is 9 bytes on the wire (3 x uint16 position, 3 bytes colour).
_BYTES_PER_POINT = 9

# Headers older runs have instead: poses.csv before its scale column (camera-only tracking, 2026-11-02).
LEGACY_CSV_HEADERS = {
    "poses.csv": "ptsUs,state,mapId,tx,ty,tz,qx,qy,qz,qw,trackMs",
}
_ROW_COUNT_KEYS = {
    "stream-index.csv": "streamIndexRows",
    "phone-timing.csv": "phoneTimingRows",
    "link.csv": "linkRows",
    "clock.csv": "clockSamples",
    "poses.csv": "poseRows",
    "model-updates.csv": "modelUpdateRows",
    "utilization.csv": "utilizationRows",
    "events.csv": "eventRows",
    "scale-samples.csv": "scaleSampleRows",
}

# The phone's timing stages for one frame, in the order a frame passes them.
STAGES = ("received", "decoded", "tracker_in", "pose_out", "keyframe", "depth_done", "aligned", "fused", "shown")
# A record-only run goes no further than decoding.
_RECORD_ONLY_STAGES = STAGES[:2]

# The run.json fields the logger writes at the end of a run.
_FINISH_KEYS = ("droppedEntries", "stoppedForStorage", "clock")
# run.json "input": where the stream came from. A Mac replay over USB has no glasses clock.
INPUT_GLASSES = "glasses"
INPUT_MAC = "mac"

MIN_CLOCK_SAMPLES = 3
# How many offending rows a failure quotes; the rest are only counted.
_MAX_EXAMPLES = 5
# How much of a bad value a message echoes.
_MAX_ECHO_CHARS = 80

# run.json "tracker" (optional; null without a tracker): counts, and the seconds to fusion (null if it never opened).
_TRACKER_COUNTS = (
    "framesSkippedBySchedule", "framesDroppedNoImu", "framesDroppedByQueue", "imuReadingsTrimmed", "newMaps",
    "trackerRestarts", "mapMerges", "fusionResumes", "carryoversRejected",
)  # fmt: skip
_TRACKER_TIME = "timeToFirstOpenS"
# Camera-only tracking's depth scale in "tracker" (all null with the IMU, absent in older runs).
_TRACKER_MODES = ("camera", "camera+imu")
_TRACKER_SCALE_SAMPLES = "scaleSamples"
_TRACKER_SCALE_SETTLED = "scaleSettledS"
_TRACKER_SCALE_MAPS = "finalScalePerMap"
# run.json "keyframes" (optional; null without a model, absent in older runs): fused, and never fused.
_KEYFRAME_COUNTS = ("fused", "skippedCandidates")
# events.csv rows for ORB-SLAM3's map merges ("<from>,<into>") and the fusion resumes after them ("<mapId>"),
# and the run.json "tracker" counts they add up to.
_MERGE_EVENTS = {"map_merged": ("mapMerges", 2), "fusion_resumed": ("fusionResumes", 1)}
# events.csv rows for a carry-over's check ("<ratio>"); the rejected ones add up to tracker.carryoversRejected.
_CARRYOVER_EVENTS = ("carryover_checked", "carryover_rejected")


def _stage(text):
    if text not in STAGES:
        raise ValueError(f"unknown stage {text!r}")
    return text


# The cells every row of a CSV must have, as the function that parses each one. A CSV that isn't listed
# is only counted. poses.csv is checked for its shape and time only: how the phone writes state and pose is its own.
_ROW_SCHEMAS = {
    "stream-index.csv": (int, int, int, int),
    "phone-timing.csv": (int, _stage, int),
    "clock.csv": (int,) * 7,
}


def _scale(text):
    """poses.csv's scale cell: empty (no scale applied) or a positive number."""
    if text == "":
        return text
    value = float(text)
    if not (math.isfinite(value) and value > 0):
        raise ValueError(f"scale {text!r} is not a positive number")
    return value


def _optional_int(text):
    """An integer cell that may be empty."""
    return text if text == "" else int(text)


def _optional_non_negative(text):
    """A number cell that may be empty, and is otherwise finite and not negative."""
    if text == "":
        return text
    value = float(text)
    if not (math.isfinite(value) and value >= 0):
        raise ValueError(f"{text!r} is not a number of at least 0")
    return value


def _non_negative(text):
    """A finite number of at least 0."""
    value = float(text)
    if not (math.isfinite(value) and value >= 0):
        raise ValueError(f"{text!r} is not a number of at least 0")
    return value


def _scale_outcome(text):
    if text not in SCALE_OUTCOMES:
        raise ValueError(f"unknown outcome {text!r}")
    return text


# The optional CSVs' rows, checked when the file is there.
_OPTIONAL_ROW_SCHEMAS = {
    "scale-samples.csv": (int, int, _optional_int, int, _scale, _optional_non_negative, _non_negative, _scale_outcome, _scale),
}

_PIPELINE_ROW_SCHEMAS = {
    "poses.csv": (int,) + (str,) * 10 + (_scale,),
    "model-updates.csv": (int,) * 4,
}
# The rows of a CSV that has its legacy header.
_LEGACY_ROW_SCHEMAS = {
    "poses.csv": (int,) + (str,) * 10,
}


class _Report:
    def __init__(self):
        self.failures = []
        self.warnings = []
        self.counts = {}
        self.files = {}
        self.legacy = set()  # the CSVs with their legacy header

    def fail(self, text):
        self.failures.append(text)

    def warn(self, text):
        self.warnings.append(text)

    def flag(self, text, strict):
        """A failure when [strict], otherwise a warning."""
        (self.failures if strict else self.warnings).append(text)

    def fail_each(self, summary, details):
        """One failure that names how many rows are wrong and quotes the first few."""
        if details:
            self.fail(_summarise(summary, details))


def _summarise(summary, details):
    shown = "; ".join(details[:_MAX_EXAMPLES])
    more = f"; and {len(details) - _MAX_EXAMPLES} more" if len(details) > _MAX_EXAMPLES else ""
    return f"{summary} ({len(details)}): {shown}{more}"


def validate(run_dir) -> dict:
    """Checks the run folder and returns {"ok", "failures", "warnings", "counts", "files", ...}."""
    run_dir = Path(run_dir)
    if (run_dir / VIEW_JSON).is_file():
        return _validate_view(run_dir)
    report = _Report()

    info = _read_run_json(run_dir, report)
    # A replay from the Mac has no glasses clock, so its clock logs may be empty.
    glasses_clock = info is None or info.get("input") != INPUT_MAC
    if info is None:
        info = {}
    else:
        _check_run_summary(info, glasses_clock, report)
    record_only = info.get("recordOnly") is True
    stopped_for_storage = info.get("stoppedForStorage") is True
    dropped = info.get("droppedEntries") if _is_count(info.get("droppedEntries")) else 0

    tables = {}
    for name in CSV_HEADERS:
        tables[name] = _read_csv(run_dir, name, report)
    for name in OPTIONAL_CSV_HEADERS:
        if (run_dir / name).exists():
            tables[name] = _read_csv(run_dir, name, report, OPTIONAL_CSV_HEADERS)
    _check_row_shapes(tables, record_only, report)

    entries = _read_stream(run_dir, report)
    if entries is not None:
        _check_stream(entries, stopped_for_storage, dropped, report)
        _check_index(tables["stream-index.csv"], entries, report)

    _check_clock(tables["clock.csv"], glasses_clock, report)
    _check_phone_timing(tables["phone-timing.csv"], record_only, report)
    if not record_only:
        _check_pipeline_logs(tables, report)
    complete_logs = not stopped_for_storage and not dropped and info.get("loggingError") is None
    _check_merge_events(tables["events.csv"], info.get("tracker"), complete_logs, report)

    return {
        "ok": not report.failures,
        "failures": report.failures,
        "warnings": report.warnings,
        "counts": report.counts,
        "files": report.files,
        "recordOnly": record_only,
        "stoppedForStorage": stopped_for_storage,
    }


def _validate_view(view_dir) -> dict:
    """Checks a view folder (views/<transferId>/): view.json, events.csv and render_fps.csv."""
    report = _Report()
    info = _read_json_object(view_dir, VIEW_JSON, report)
    tables = {name: _read_csv(view_dir, name, report, VIEW_CSV_HEADERS, _VIEW_ROW_COUNT_KEYS) for name in VIEW_CSV_HEADERS}
    if info is not None:
        _check_view_json(info, view_dir.name, report)
    _check_view_events(tables["events.csv"], report)
    _check_view_fps(tables["render_fps.csv"], info, report)
    return {
        "ok": not report.failures,
        "failures": report.failures,
        "warnings": report.warnings,
        "counts": report.counts,
        "files": report.files,
        "kind": "view",
        "recordOnly": False,
        "stoppedForStorage": False,
    }


def _read_json_object(folder, name, report) -> dict | None:
    """The folder's [name] as a dict, or None when it is missing or unusable (the failure is recorded)."""
    path = folder / name
    if not path.is_file():
        report.files[name] = "missing"
        report.fail(f"{name} is missing")
        return None
    try:
        info = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:  # UnicodeDecodeError and JSONDecodeError are ValueErrors
        report.files[name] = "unreadable"
        report.fail(f"{name} can't be read: {e}")
        return None
    if not isinstance(info, dict):
        report.files[name] = "unreadable"
        report.fail(f"{name} is not a JSON object")
        return None
    report.files[name] = "ok"
    return info


def _check_view_json(info, folder_name, report):
    missing = [key for key in _VIEW_KEYS if key not in info]
    if missing:
        report.fail(f"{VIEW_JSON} is missing {', '.join(missing)}")
    for key in _VIEW_COUNTS:
        if key in info and not _is_count(info[key]):
            report.fail(f"{VIEW_JSON} {key} must be a whole number, not {info[key]!r}")
    if _VIEW_PREPARE in info and not (_is_number(info[_VIEW_PREPARE]) and info[_VIEW_PREPARE] >= 0):
        report.fail(f"{VIEW_JSON} {_VIEW_PREPARE} must be a number of at least 0, not {info[_VIEW_PREPARE]!r}")
    for key in _VIEW_TIMES:
        value = info.get(key)
        if key in info and value is not None and not (_is_number(value) and value >= 0):
            report.fail(f"{VIEW_JSON} {key} must be a number of at least 0 or null, not {value!r}")
    for key in ("transferId", "sourceModel"):
        if key in info and not (isinstance(info[key], str) and info[key]):
            report.fail(f"{VIEW_JSON} {key} must be a name, not {info[key]!r}")
    if "settings" in info and not isinstance(info["settings"], dict):
        report.fail(f"{VIEW_JSON} settings must be an object, not {info['settings']!r}")
    if "renderFps" in info:
        _check_view_render_fps(info["renderFps"], report)
    if "clockSamples" in info:
        _check_view_clock_samples(info["clockSamples"], report)
    outcome = info.get("outcome")
    if "outcome" in info and outcome not in VIEW_OUTCOMES:
        report.fail(f"{VIEW_JSON} outcome must be one of {', '.join(VIEW_OUTCOMES)}, not {outcome!r}")
    if outcome == "placed" and info.get("transferMs") is None:
        report.fail(f"{VIEW_JSON} transferMs is null for a placed send: the glasses must have received the model")

    transfer, prepare = info.get("transferMs"), info.get(_VIEW_PREPARE)
    if _is_number(transfer) and _is_number(prepare) and transfer < prepare:
        report.warn(f"{VIEW_JSON} transferMs {transfer} is less than prepareMs {prepare}: it includes it")

    transfer_id = info.get("transferId")
    if isinstance(transfer_id, str) and transfer_id != folder_name:
        report.warn(f"{VIEW_JSON} transferId {transfer_id!r} is not the folder's name {folder_name!r}")
    sent, payload = info.get("pointsSent"), info.get("payloadBytes")
    if _is_count(sent) and _is_count(payload) and payload != sent * _BYTES_PER_POINT:
        report.warn(f"{VIEW_JSON} payloadBytes is {payload} for {sent} points, expected {sent * _BYTES_PER_POINT}")


def _check_view_render_fps(fps, report):
    if fps is None:
        return
    if not isinstance(fps, dict) or not all(_is_number(fps.get(k)) and fps[k] >= 0 for k in _VIEW_FPS_KEYS):
        report.fail(f"{VIEW_JSON} renderFps must be null or {{median, p10, min}}, all numbers of at least 0, not {fps!r}")


def _check_view_clock_samples(samples, report):
    if not isinstance(samples, list):
        report.fail(f"{VIEW_JSON} clockSamples must be a list, not {samples!r}")
        return
    bad = [
        f"#{i}" for i, s in enumerate(samples)
        if not isinstance(s, dict) or not all(isinstance(s.get(k), int) and not isinstance(s.get(k), bool) for k in _VIEW_CLOCK_KEYS)
    ]  # fmt: skip
    report.fail_each(f"{VIEW_JSON} clockSamples must each have whole numbers {'/'.join(_VIEW_CLOCK_KEYS)}", bad)
    report.counts["clockSamples"] = len(samples)


def _check_view_events(rows, report):
    if rows is None:
        return
    bad = []
    for line_number, cells in rows:
        if len(cells) != 3:
            bad.append(f"line {line_number} has {len(cells)} cells, expected 3")
            continue
        phone_ns, event, _ = cells
        if not _is_int_text(phone_ns):
            bad.append(f"line {line_number} has a bad phoneNs {phone_ns!r}")
        elif event not in VIEW_EVENTS:
            bad.append(f"line {line_number} has an unknown event {event!r}")
    report.fail_each("events.csv has malformed rows", bad)


def _check_view_fps(rows, info, report):
    if rows is None:
        return
    bad = []
    for line_number, cells in rows:
        problem = _row_problem(cells, (int, int, _fps, _count_text))
        if problem:
            bad.append(f"line {line_number} {problem}")
    report.fail_each("render_fps.csv has malformed rows", bad)
    if info is not None and "renderFps" in info and (info["renderFps"] is None) != (not rows):
        report.warn(
            f"{VIEW_JSON} renderFps is {'null' if info['renderFps'] is None else 'set'} but render_fps.csv has {len(rows)} rows"
        )


def _is_int_text(text) -> bool:
    try:
        int(text)
    except ValueError:
        return False
    return True


def _fps(text):
    """render_fps.csv's renderFps cell: a number of at least 0."""
    value = float(text)
    if not (math.isfinite(value) and value >= 0):
        raise ValueError(f"{text!r} is not a number of at least 0")
    return value


def _count_text(text):
    """render_fps.csv's pointsDrawn cell: a whole number of at least 0."""
    if int(text) < 0:
        raise ValueError(f"{text!r} is negative")


def _is_count(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _is_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _read_run_json(run_dir, report) -> dict | None:
    """run.json as a dict, or None when it is missing or unusable (the failure is recorded)."""
    path = run_dir / RUN_JSON
    if not path.is_file():
        report.files[RUN_JSON] = "missing"
        report.fail(f"{RUN_JSON} is missing")
        return None
    try:
        info = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:  # UnicodeDecodeError and JSONDecodeError are ValueErrors
        report.files[RUN_JSON] = "unreadable"
        report.fail(f"{RUN_JSON} can't be read: {e}")
        return None
    if not isinstance(info, dict):
        report.files[RUN_JSON] = "unreadable"
        report.fail(f"{RUN_JSON} is not a JSON object")
        return None
    report.files[RUN_JSON] = "ok"
    return info


def _got(value) -> str:
    """What a bad field held, for its failure message, cut to _MAX_ECHO_CHARS; nothing when it was absent."""
    if value is None:
        return ""
    text = repr(value)
    if len(text) > _MAX_ECHO_CHARS:
        text = text[: _MAX_ECHO_CHARS - 1] + "…"
    return f" (got {text})"


def _check_run_summary(info, glasses_clock, report):
    if "recordOnly" in info and not isinstance(info["recordOnly"], bool):
        report.fail(f"{RUN_JSON} recordOnly must be true or false, not {info['recordOnly']!r}")

    # The logger adds these when the run finishes; a run.json with none of them was never finalised.
    if not any(key in info for key in _FINISH_KEYS):
        report.fail(f"{RUN_JSON} was not finalised (the run didn't finish cleanly)")
        return

    dropped = info.get("droppedEntries")
    if not _is_count(dropped):
        report.fail(f"{RUN_JSON} droppedEntries is missing or not a count{_got(dropped)}")
    else:
        report.counts["droppedEntries"] = dropped
        if dropped:
            report.warn(f"{RUN_JSON} reports {dropped} entries dropped from the logger's queue; the logs have gaps")

    stopped = info.get("stoppedForStorage")
    if not isinstance(stopped, bool):
        report.fail(f"{RUN_JSON} stoppedForStorage is missing or not true or false{_got(stopped)}")
    elif stopped:
        report.warn("Logging stopped because the phone ran low on storage; the logs end early")

    logging_error = info.get("loggingError")
    if logging_error is not None:
        report.warn(f"{RUN_JSON} reports a logging error, so the logs end early: {str(logging_error)[:_MAX_ECHO_CHARS]}")

    input_ = info.get("input")
    if input_ is not None and input_ not in (INPUT_GLASSES, INPUT_MAC):
        report.warn(f"{RUN_JSON} input is {input_!r}, not {INPUT_GLASSES!r} or {INPUT_MAC!r}; checked as a glasses run")
    clock = info.get("clock")
    if not isinstance(clock, dict) or not _is_number(clock.get("finalOffsetNs")):
        report.flag(f"{RUN_JSON} has no clock.finalOffsetNs (the final clock offset)", strict=glasses_clock)

    _check_tracker_counts(info.get("tracker"), report)
    _check_keyframe_counts(info.get("keyframes"), report)


def _check_keyframe_counts(keyframes, report):
    """run.json's optional "keyframes": its counts go into the report; a value of the wrong kind only warns."""
    if keyframes is None:
        return
    if not isinstance(keyframes, dict):
        report.warn(f"{RUN_JSON} keyframes is not an object{_got(keyframes)}; its counts are left out")
        return
    for key in _KEYFRAME_COUNTS:
        if _is_count(keyframes.get(key)):
            report.counts["keyframes" + key[0].upper() + key[1:]] = keyframes[key]
        else:
            report.warn(f"{RUN_JSON} keyframes.{key} is missing or not a count{_got(keyframes.get(key))}")


def _check_tracker_counts(tracker, report):
    """run.json's optional "tracker": its counts go into the report; a value of the wrong kind only warns."""
    if tracker is None:
        return
    if not isinstance(tracker, dict):
        report.warn(f"{RUN_JSON} tracker is not an object{_got(tracker)}; its counts are left out")
        return
    for key in _TRACKER_COUNTS:
        if key not in tracker:
            continue
        if _is_count(tracker[key]):
            report.counts["tracker" + key[0].upper() + key[1:]] = tracker[key]
        else:
            report.warn(f"{RUN_JSON} tracker.{key} is not a count{_got(tracker[key])}")
    merges, resumes = tracker.get("mapMerges"), tracker.get("fusionResumes")
    if _is_count(merges) and _is_count(resumes) and resumes > merges:
        report.warn(f"{RUN_JSON} tracker.fusionResumes ({resumes}) is more than tracker.mapMerges ({merges})")
    if _TRACKER_TIME in tracker:
        value = tracker[_TRACKER_TIME]
        if _is_number(value) and value >= 0:
            report.counts["trackerTimeToFirstOpenS"] = value
        elif value is not None:
            report.warn(f"{RUN_JSON} tracker.{_TRACKER_TIME} is not a number of seconds or null{_got(value)}")
    _check_tracker_scale(tracker, report)


def _check_tracker_scale(tracker, report):
    """The tracker's mode and, camera-only, its depth scale: into the report, or a warning for a wrong kind."""
    if "mode" in tracker:
        mode = tracker["mode"]
        if mode in _TRACKER_MODES:
            report.counts["trackerMode"] = mode
        elif mode is not None:
            report.warn(f"{RUN_JSON} tracker.mode is not one of {', '.join(_TRACKER_MODES)}{_got(mode)}")
    if _TRACKER_SCALE_SAMPLES in tracker:
        value = tracker[_TRACKER_SCALE_SAMPLES]
        if _is_count(value):
            report.counts["trackerScaleSamples"] = value
        elif value is not None:
            report.warn(f"{RUN_JSON} tracker.{_TRACKER_SCALE_SAMPLES} is not a count or null{_got(value)}")
    if _TRACKER_SCALE_SETTLED in tracker:
        value = tracker[_TRACKER_SCALE_SETTLED]
        if _is_number(value) and value >= 0:
            report.counts["trackerScaleSettledS"] = value
        elif value is not None:
            report.warn(f"{RUN_JSON} tracker.{_TRACKER_SCALE_SETTLED} is not a number of seconds or null{_got(value)}")
    maps = tracker.get(_TRACKER_SCALE_MAPS)
    if maps is None:
        return
    if not isinstance(maps, list) or not all(_is_map_scale(m) for m in maps):
        report.warn(f"{RUN_JSON} tracker.{_TRACKER_SCALE_MAPS} is not a list of maps with mapId, samples and finalScale{_got(maps)}")
        return
    report.counts["trackerScaleMaps"] = len(maps)
    settled = [m["finalScale"] for m in maps if m["finalScale"] is not None]
    if settled:
        report.counts["trackerFinalScale"] = settled[-1]


def _is_map_scale(m) -> bool:
    """One entry of tracker.finalScalePerMap: {"mapId": count, "samples": count, "finalScale": positive or null}."""
    if not isinstance(m, dict) or not _is_count(m.get("mapId")) or not _is_count(m.get("samples")):
        return False
    scale = m.get("finalScale", "missing")
    return scale is None or (_is_number(scale) and scale > 0)


def _read_csv(run_dir, name, report, headers=CSV_HEADERS, count_keys=_ROW_COUNT_KEYS):
    """The CSV's data rows as (line number, cells), or None when it is missing or has the wrong header."""
    path = run_dir / name
    if not path.is_file():
        report.files[name] = "missing"
        report.fail(f"{name} is missing")
        return None
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except (OSError, UnicodeDecodeError) as e:
        report.files[name] = "unreadable"
        report.fail(f"{name} can't be read: {e}")
        return None
    header = lines[0].strip() if lines else ""
    if header == LEGACY_CSV_HEADERS.get(name):
        report.legacy.add(name)
    elif header != headers[name]:
        report.files[name] = "wrong header"
        report.fail(f"{name} header is {header!r}, expected {headers[name]!r}")
        return None
    report.files[name] = "ok"
    rows = []
    for line_number, line in enumerate(lines[1:], start=2):
        if line.strip():
            rows.append((line_number, next(csv.reader([line]))))
    report.counts[count_keys[name]] = len(rows)
    return rows


def _check_row_shapes(tables, record_only, report):
    """Every row of the CSVs that have a schema has its cells, each in its type."""
    schemas = dict(_ROW_SCHEMAS)
    schemas.update({name: schema for name, schema in _OPTIONAL_ROW_SCHEMAS.items() if name in tables})
    if not record_only:
        schemas.update(_PIPELINE_ROW_SCHEMAS)
        schemas.update({name: _LEGACY_ROW_SCHEMAS[name] for name in report.legacy if name in _LEGACY_ROW_SCHEMAS})
    for name, schema in schemas.items():
        rows = tables[name]
        if rows is None:
            continue
        bad = []
        for line_number, cells in rows:
            problem = _row_problem(cells, schema)
            if problem:
                bad.append(f"line {line_number} {problem}")
        report.fail_each(f"{name} has malformed rows", bad)


def _row_problem(cells, schema):
    if len(cells) != len(schema):
        return f"has {len(cells)} cells, expected {len(schema)}"
    for cell, parse in zip(cells, schema):
        try:
            parse(cell)
        except ValueError as e:
            return f"has a bad cell {cell!r}: {e}"
    return None


def _read_stream(run_dir, report):
    """stream.bin as a list of (message, type byte, framed size), or None when it is missing or doesn't parse."""
    path = run_dir / STREAM_BIN
    if not path.is_file():
        report.files[STREAM_BIN] = "missing"
        report.fail(f"{STREAM_BIN} is missing")
        return None
    try:
        data = path.read_bytes()
    except OSError as e:
        report.files[STREAM_BIN] = "unreadable"
        report.fail(f"{STREAM_BIN} can't be read: {e}")
        return None
    report.files[STREAM_BIN] = "ok"

    stream = io.BytesIO(data)
    entries = []
    start = 0
    try:
        # read_messages has read exactly one message when it yields, so tell() is where that message ends.
        for message in read_messages(stream):
            end = stream.tell()
            entries.append((message, data[start], end - start))
            start = end
    except ValueError as e:
        report.files[STREAM_BIN] = "does not parse"
        report.fail(f"{STREAM_BIN} does not parse after {len(entries)} messages: {e}")
        return None
    return entries


def _check_stream(entries, stopped_for_storage, dropped, report):
    messages = [m for m, _, _ in entries]
    frames = [m for m in messages if isinstance(m, Frame)]
    timings = [m for m in messages if isinstance(m, FrameTiming)]
    batches = [m for m in messages if isinstance(m, ImuBatch)]
    report.counts.update(
        messages=len(messages),
        frames=len(frames),
        frameTimings=len(timings),
        imuBatches=len(batches),
        imuSamples=sum(len(b.samples) for b in batches),
        glassesStats=sum(isinstance(m, GlassesStats) for m in messages),
        clockPongs=sum(isinstance(m, ClockPong) for m in messages),
    )

    if not frames:
        report.fail(f"{STREAM_BIN} has no frames")
    if not batches:
        report.warn(f"{STREAM_BIN} has no IMU samples")

    _check_frame_pts(frames, report)
    _check_frame_timings(frames, timings, stopped_for_storage, dropped, report)
    _check_imu_order(batches, report)


def _check_frame_pts(frames, report):
    bad = [
        f"frame {i} has pts {frame.pts_us} after {before.pts_us}"
        for i, (before, frame) in enumerate(zip(frames, frames[1:]), start=1)
        if frame.pts_us <= before.pts_us
    ]
    report.fail_each("Frame pts are not strictly increasing", bad)


def _check_frame_timings(frames, timings, stopped_for_storage, dropped, report):
    """Every FrameTiming is for a frame in the stream, matched by pts (never by arrival order)."""
    pts_values = {f.pts_us for f in frames}
    last_pts = max(pts_values, default=None)
    orphans = []
    tail = 0
    for t in timings:
        if t.pts_us in pts_values:
            continue
        # The frames stopped when the logs did; timings after the last logged frame are the cut-off tail.
        if stopped_for_storage and (last_pts is None or t.pts_us > last_pts):
            tail += 1
        else:
            orphans.append(t)
    if tail:
        report.warn(f"{tail} FrameTiming messages follow the last logged frame (the logs were cut short)")
    details = [f"pts {t.pts_us} has no frame" for t in orphans]
    if dropped and details:
        # The logger's full queue dropped entries, and a dropped Frame leaves its FrameTiming without one.
        report.warn(
            _summarise(f"FrameTiming messages without a frame, with {dropped} entries dropped by the logger", details)
        )
    else:
        report.fail_each("FrameTiming messages without a frame", details)


def _check_imu_order(batches, report):
    """Within each kind, timestamps strictly increase: ORB-SLAM3 divides by the gap between readings."""
    last = {}
    bad = []
    for batch_number, batch in enumerate(batches):
        for sample in batch.samples:
            before = last.get(sample.kind)
            if before is not None and sample.timestamp_ns <= before:
                kind = "accelerometer" if sample.kind == IMU_ACCEL else "gyroscope"
                bad.append(f"{kind} reading in batch {batch_number} at {sample.timestamp_ns} ns after {before} ns")
            last[sample.kind] = sample.timestamp_ns
    report.fail_each("IMU timestamps are not strictly increasing per kind", bad)


def _check_index(rows, entries, report):
    """stream-index.csv lists every message of stream.bin: its type byte and framed size, in order."""
    if rows is None:
        return
    name = "stream-index.csv"
    if len(rows) != len(entries):
        report.fail(f"{name} has {len(rows)} rows but {STREAM_BIN} has {len(entries)} messages")
        return
    bad = []
    previous_seq = None
    for position, ((line_number, cells), (_, type_byte, size)) in enumerate(zip(rows, entries)):
        try:
            seq, type_, _, nbytes = (int(c) for c in cells)
        except ValueError:
            continue  # reported as a malformed row
        if previous_seq is not None and seq <= previous_seq:
            bad.append(f"line {line_number} has seq {seq} after {previous_seq}")
        previous_seq = seq
        if type_ != type_byte:
            bad.append(f"line {line_number} says type {type_} but message {position} is type {type_byte}")
        if nbytes != size:
            bad.append(f"line {line_number} says {nbytes} bytes but message {position} is {size} bytes")
    report.fail_each(f"{name} disagrees with {STREAM_BIN}", bad)


def _check_clock(rows, glasses_clock, report):
    if rows is not None and len(rows) < MIN_CLOCK_SAMPLES:
        report.flag(
            f"clock.csv has {len(rows)} rows, at least {MIN_CLOCK_SAMPLES} clock samples are needed",
            strict=glasses_clock,
        )


def _check_phone_timing(rows, record_only, report):
    """For a frame the phone logged a `keyframe` row for, its stages are in time order.

    A stage may be missing (a keyframe can fail depth), but one present must not be earlier than the
    one before it. A record-only run has no keyframe stage; its frames are checked through `decoded`.
    """
    if rows is None:
        return
    stages_by_pts = {}
    duplicates = 0
    for _, cells in rows:
        try:
            pts, stage, phone_ns = int(cells[0]), _stage(cells[1]), int(cells[2])
        except (ValueError, IndexError):
            continue  # reported as a malformed row
        seen = stages_by_pts.setdefault(pts, {})
        if stage in seen:
            duplicates += 1
        else:
            seen[stage] = phone_ns
    if duplicates:
        report.warn(f"phone-timing.csv logs {duplicates} stages more than once for the same frame")

    order = _RECORD_ONLY_STAGES if record_only else STAGES
    bad = []
    checked = 0
    for pts, seen in stages_by_pts.items():
        if not record_only and "keyframe" not in seen:
            continue
        checked += 1
        previous = None
        for stage in order:
            if stage not in seen:
                continue
            if previous is not None and seen[stage] < previous[1]:
                bad.append(f"ptsUs {pts}: {stage} at {seen[stage]} ns is before {previous[0]} at {previous[1]} ns")
            previous = (stage, seen[stage])
    report.fail_each("Phone stages are out of time order", bad)
    if not record_only and not checked:
        report.warn("phone-timing.csv has no keyframe rows, so no stage order was checked")


def _check_pipeline_logs(tables, report):
    """A full run that tracked nothing is suspect but not invalid (it may have been stopped at once)."""
    for name, what in (("poses.csv", "pose"), ("model-updates.csv", "model update")):
        if tables[name] is not None and not tables[name]:
            report.warn(f"{name} has no rows: the run logged no {what}s")


def _check_merge_events(rows, tracker, complete_logs, report):
    """
    events.csv's map_merged and fusion_resumed rows: their details, and, when the logs are [complete_logs] (no
    entries dropped, no stop for storage, no logging error), their numbers against run.json's counts.
    """
    if rows is None:
        return
    seen = {name: 0 for name in _MERGE_EVENTS}
    rejected = 0
    bad = []
    for line_number, cells in rows:
        if len(cells) == 3 and cells[1] in _CARRYOVER_EVENTS:
            try:
                ratio = float(cells[2])
            except ValueError:
                ratio = math.nan
            if not (math.isfinite(ratio) and ratio > 0):
                bad.append(f"line {line_number} {cells[1]} detail {cells[2][:_MAX_ECHO_CHARS]!r}")
            rejected += cells[1] == "carryover_rejected"
            continue
        if len(cells) != 3 or cells[1] not in _MERGE_EVENTS:
            continue
        name, detail = cells[1], cells[2]
        seen[name] += 1
        ids = detail.split(",")
        if len(ids) != _MERGE_EVENTS[name][1] or not all(i.isdigit() for i in ids):
            bad.append(f"line {line_number} {name} detail {detail[:_MAX_ECHO_CHARS]!r}")
    if bad:
        report.warn(_summarise("events.csv has merge or carry-over events with malformed details", bad))
    if not isinstance(tracker, dict) or not complete_logs:
        return
    for name, (key, _) in _MERGE_EVENTS.items():
        count = tracker.get(key)
        if _is_count(count) and count != seen[name]:
            report.warn(f"events.csv has {seen[name]} {name} rows but {RUN_JSON} tracker.{key} is {count}")
    count = tracker.get("carryoversRejected")
    if _is_count(count) and count != rejected:
        report.warn(f"events.csv has {rejected} carryover_rejected rows but {RUN_JSON} tracker.carryoversRejected is {count}")


def format_report(run_dir, result) -> str:
    kind = "view folder" if result.get("kind") == "view" else "record-only run" if result["recordOnly"] else "full pipeline run"
    failures = result["failures"]
    status = "OK" if result["ok"] else f"FAILED ({len(failures)} failure{'s' if len(failures) != 1 else ''})"
    lines = [f"Run folder: {run_dir}", f"Run type:   {kind}", f"Result:     {status}", "", "Files:"]
    lines += [f"  {state:<12}{name}" for name, state in result["files"].items()]
    if result["counts"]:
        lines += ["", "Counts:"]
        width = max(18, *(len(key) + 2 for key in result["counts"]))
        lines += [f"  {key:<{width}}{value}" for key, value in result["counts"].items()]
    if result["warnings"]:
        lines += ["", "Warnings:"] + [f"  - {w}" for w in result["warnings"]]
    if failures:
        lines += ["", "Failures:"] + [f"  - {f}" for f in failures]
    return "\n".join(lines)


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run_dir", type=Path, help="a run folder, runs/<runId>/, or a view folder, views/<transferId>/")
    parser.add_argument("--json", action="store_true", help="print the report as JSON")
    args = parser.parse_args(argv)

    if not args.run_dir.is_dir():
        print(f"validate_run: {args.run_dir} is not a folder", file=sys.stderr)
        return 2
    result = validate(args.run_dir)
    print(json.dumps(result, indent=2) if args.json else format_report(args.run_dir, result))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
