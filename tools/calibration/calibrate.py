"""One-time calibration of the Inmo glasses' colour camera and IMU, from Record-only captures.

    calibrate.py board --out board.png                       the board to show on a screen (.pdf to print)
    calibrate.py intrinsics <stream.bin> [--out FILE]        intrinsics, distortion and camera-IMU alignment
    calibrate.py imu-noise <stream.bin> [--out FILE]         IMU noise from a still recording
    calibrate.py combine --intrinsics FILE [--noise FILE] --out <deviceId>_<w>x<h>.json
    calibrate.py name <calibration.json>                     the file name the phone looks for

`intrinsics` reads a capture of the ChArUco board (stream.bin from a Record-only run), decodes its video,
finds the board and solves the intrinsics and radtan distortion; it also matches the gyro against the
camera's rotation for the camera-to-IMU rotation and time offset, and fits the accelerometer for the
translation if the capture pins it down (else it is [0, 0, 0] and translationEstimated is false). It
writes one intermediate JSON. `imu-noise` reads a capture of the glasses lying still for 3 minutes or more
and writes the IMU noise figures. `combine` joins the two (the noise figures are the defaults, marked as
such, without --noise) into the calibration JSON of calibration_json.py, which install.sh puts on the
phone. See README.md.
"""

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

# calibration_json.py and streamwire.py live in tools/replay, and this is a plain script, not a package.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "replay"))

from calibration_json import IMU_KEYS, make_calibration, validate  # noqa: E402
from imu_noise import DEFAULT_IMU_NOISE  # noqa: E402
from quality import K3_ASKED, MAX_FOCAL_STD_SHARE  # noqa: E402

_INTRINSICS_KIND = "calibrate-intrinsics"
_NOISE_KIND = "calibrate-imu-noise"
_WARN_ERROR_PX = 0.5


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)

    board = commands.add_parser("board", help="write the calibration board as .png (screen) or .pdf (print)")
    board.add_argument("--out", required=True, type=Path)

    intrinsics = commands.add_parser(
        "intrinsics", help="intrinsics, distortion, camera-IMU rotation, offset, translation"
    )
    intrinsics.add_argument("stream", type=Path, help="stream.bin of a Record-only capture of the board")
    intrinsics.add_argument("--out", type=Path, help="default: intrinsics.json next to the stream")
    intrinsics.add_argument(
        "--square-mm", type=float, default=30.0, help="the squares' real size (30 for the printed board)"
    )
    k3 = intrinsics.add_mutually_exclusive_group()
    k3.add_argument(
        "--fit-k3", dest="fit_k3", action="store_true", default=None, help="fit k3 even if the coverage has gaps"
    )
    k3.add_argument(
        "--fix-k3", dest="fit_k3", action="store_false", help="hold k3 at 0 even if the coverage is good"
    )

    noise = commands.add_parser("imu-noise", help="IMU noise from a still recording")
    noise.add_argument("stream", type=Path, help="stream.bin of a Record-only capture with the glasses still")
    noise.add_argument("--out", type=Path, help="default: imu-noise.json next to the stream")

    combine = commands.add_parser("combine", help="write the calibration JSON the phone loads")
    combine.add_argument("--intrinsics", required=True, type=Path)
    combine.add_argument(
        "--noise", type=Path, help="without it the default noise figures are used (isDefault true)"
    )
    combine.add_argument("--out", type=Path, help="a file, or a folder for <deviceId>_<w>x<h>.json; default: here")

    name = commands.add_parser("name", help="print the file name the phone looks for, if the JSON is valid")
    name.add_argument("calibration", type=Path)

    args = parser.parse_args(argv)
    try:
        if args.command == "board":
            return _board(args)
        if args.command == "intrinsics":
            return _intrinsics(args)
        if args.command == "imu-noise":
            return _imu_noise(args)
        if args.command == "combine":
            return _combine(args)
        return _name(args)
    except (ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


def calibration_file_name(calibration: dict) -> str:
    """<deviceId>_<width>x<height>.json, which is how the phone's CalibrationStore finds a calibration.

    Raises ValueError if [calibration] is invalid or its deviceId could not be part of a file name there.
    """
    validate(calibration)
    device_id = calibration["deviceId"]
    if any(c in device_id for c in "/\\\0") or device_id.startswith("."):
        raise ValueError(f"deviceId {device_id!r} cannot be part of a file name")
    return f"{device_id}_{calibration['width']}x{calibration['height']}.json"


def _board(args) -> int:
    from board_sheet import write_sheet

    write_sheet(args.out)
    print(f"Wrote {args.out}")
    return 0


def _intrinsics(args) -> int:
    from capture import decode_frames, read_capture
    from charuco import BoardDetector, board_poses, calibrate_from_detections, camera_arrays, make_board
    from imu_align import align

    capture = read_capture(args.stream)
    if len(capture.gyro) == 0:
        raise ValueError(f"{args.stream} has no gyro samples: the capture needs the glasses' IMU")
    board = make_board(args.square_mm)
    detector = BoardDetector(board)
    detections = []
    for frame in decode_frames(capture):
        detections.append(detector.detect(frame))
    found = sum(d is not None for d in detections)
    print(f"{len(detections)} frames decoded, the board found in {found}", file=sys.stderr)
    _report_dropped(capture)

    result = calibrate_from_detections(detections, (capture.width, capture.height), board, args.fit_k3)
    _report_coverage(result)
    _report_k3(result, args.fit_k3)
    if result["reprojection_error_px"] > _WARN_ERROR_PX:
        print(
            f"warning: reprojection error {result['reprojection_error_px']:.2f} px is over {_WARN_ERROR_PX} px: "
            "check the board is flat and sharp, and capture it at more distances and angles",
            file=sys.stderr,
        )
    camera, distortion = camera_arrays(result)
    poses = board_poses(detections, board, camera, distortion)
    print(f"{len(poses.indices)} frames give a board pose", file=sys.stderr)
    alignment = align(
        capture.frame_times[poses.indices], poses.rotations, poses.positions,
        capture.gyro_times, capture.gyro, capture.accel_times, capture.accel,
    )  # fmt: skip

    if alignment["translationFailure"]:
        print(
            f"warning: the translation fit failed, so it is 0: {alignment['translationFailure']}", file=sys.stderr
        )
    if alignment["timeOffsetNote"]:
        print(
            f"warning: the time offset is only the first estimate, with no uncertainty: {alignment['timeOffsetNote']}; "
            "rotate the glasses faster (20 to 40 degrees per second) for a longer capture",
            file=sys.stderr,
        )
    gyro_rate = (len(capture.gyro_times) - 1) / (capture.gyro_times[-1] - capture.gyro_times[0])
    out = {
        "kind": _INTRINSICS_KIND,
        "deviceId": capture.device_id,
        "width": capture.width,
        "height": capture.height,
        "fx": result["fx"], "fy": result["fy"], "cx": result["cx"], "cy": result["cy"],
        "distortion": {"model": "radtan", **{k: result[k] for k in ("k1", "k2", "p1", "p2", "k3")}},
        "reprojectionErrorPx": result["reprojection_error_px"],
        "framesUsed": result["frames_used"],
        "intrinsicsStd": result["std"],
        "coverage": {"columns": 4, "rows": 3, "cornerCounts": result["coverage"]},
        "coverageWarnings": result["warnings"],
        "k3Fixed": result["k3_fixed"],
        "k3Reason": result["k3_reason"],
        "squareMm": args.square_mm,
        "T_imu_cam": alignment["T_imu_cam"],
        "timeOffsetS": alignment["timeOffsetS"],
        "timeOffsetStdS": alignment["timeOffsetStdS"],
        "timeOffsetRefined": alignment["timeOffsetStdS"] is not None,
        "timeOffsetNote": alignment["timeOffsetNote"],
        "translationEstimated": alignment["translationEstimated"],
        "translationStdM": alignment["translationStdM"],
        "translationFailure": alignment["translationFailure"],
        "gyroResidualRadPerS": alignment["gyroResidualRadPerS"],
        "correlation": alignment["correlation"],
        "imuRateHz": int(round(gyro_rate)),
        "droppedImuSamples": {"gyro": capture.dropped_gyro, "accel": capture.dropped_accel},
        "input": _describe(args.stream),
        "createdAt": _now(),
    }  # fmt: skip
    path = args.out or args.stream.parent / "intrinsics.json"
    _write_json(path, out)
    print(
        f"{result['fx']:.1f} {result['fy']:.1f} {result['cx']:.1f} {result['cy']:.1f} px, "
        f"reprojection {result['reprojection_error_px']:.2f} px from {result['frames_used']} frames; "
        f"{'k3 fixed at 0; ' if result['k3_fixed'] else ''}"
        f"time offset {_offset_text(alignment['timeOffsetS'], alignment['timeOffsetStdS'])}; "
        f"translation {'estimated' if alignment['translationEstimated'] else 'not estimated (0)'}; wrote {path}"
    )
    return 0


def _imu_noise(args) -> int:
    from capture import read_capture
    from imu_noise import imu_noise

    capture = read_capture(args.stream)
    if len(capture.gyro) == 0 or len(capture.accel) == 0:
        raise ValueError(f"{args.stream} needs both gyro and accelerometer samples")
    _report_dropped(capture)
    imu = imu_noise((capture.gyro_times, capture.gyro), (capture.accel_times, capture.accel))
    out = {
        "kind": _NOISE_KIND,
        "deviceId": capture.device_id,
        **imu,
        "durationS": float(capture.gyro_times[-1] - capture.gyro_times[0]),
        "droppedImuSamples": {"gyro": capture.dropped_gyro, "accel": capture.dropped_accel},
        "input": _describe(args.stream),
        "createdAt": _now(),
    }
    path = args.out or args.stream.parent / "imu-noise.json"
    _write_json(path, out)
    print(
        f"gyro {imu['gyroNoiseDensity']:.3g} rad/s/sqrt(Hz), walk {imu['gyroRandomWalk']:.3g}; "
        f"accel {imu['accelNoiseDensity']:.3g} m/s^2/sqrt(Hz), walk {imu['accelRandomWalk']:.3g}; wrote {path}"
    )
    return 0


def _combine(args) -> int:
    intrinsics = _read_json(args.intrinsics, _INTRINSICS_KIND)
    noise = _read_json(args.noise, _NOISE_KIND) if args.noise else None
    if noise is not None and noise.get("deviceId") is None:
        raise ValueError(
            f"{args.noise} doesn't say which glasses it is of (an imu-noise file from before it recorded the "
            f"deviceId): re-run imu-noise on the same still capture"
        )
    if noise is not None and noise["deviceId"] != intrinsics["deviceId"]:
        raise ValueError(
            f"{args.noise} is the noise of {noise['deviceId']!r}, but the intrinsics are of "
            f"{intrinsics['deviceId']!r}: make both captures with the same glasses"
        )
    if noise is None:
        imu = {**DEFAULT_IMU_NOISE, "rateHz": intrinsics.get("imuRateHz", DEFAULT_IMU_NOISE["rateHz"])}
        noise_text = "IMU noise: defaults, not measured"
    else:
        imu = {k: noise[k] for k in IMU_KEYS}
        noise_text = f"IMU noise: measured, {noise['input']}"
    translation_text = (
        "translationEstimated: true"
        if intrinsics["translationEstimated"]
        else "translationEstimated: false (translation left at 0)"
    )
    quality = _intrinsics_warnings(intrinsics)
    source = (
        f"calibrate.py: board capture {intrinsics['input']} "
        f"({intrinsics['framesUsed']} frames, {intrinsics['reprojectionErrorPx']:.2f} px); {noise_text}; {translation_text}"
    )
    if quality:
        source += f"; warnings: {', '.join(dict.fromkeys(tag for tag, _ in quality))}"
    for _, message in quality:
        print(f"warning: {message}", file=sys.stderr)
    calibration = make_calibration(
        device_id=intrinsics["deviceId"], width=intrinsics["width"], height=intrinsics["height"],
        fx=intrinsics["fx"], fy=intrinsics["fy"], cx=intrinsics["cx"], cy=intrinsics["cy"],
        distortion=intrinsics["distortion"], T_imu_cam=intrinsics["T_imu_cam"],
        time_offset_s=intrinsics["timeOffsetS"], imu_noise=imu,
        reprojection_error_px=intrinsics["reprojectionErrorPx"], source=source,
    )  # fmt: skip
    file_name = calibration_file_name(calibration)
    out = args.out or Path(file_name)
    if args.out is not None and (args.out.is_dir() or str(args.out).endswith(("/", "\\"))):
        out = args.out / file_name
    elif out.name != file_name:
        print(f"note: the phone looks for {file_name}; install.sh pushes it under that name", file=sys.stderr)
    _write_json(out, calibration)
    print(f"Wrote {out} ({'default' if noise is None else 'measured'} IMU noise)")
    return 0


def _intrinsics_warnings(intrinsics: dict) -> list[tuple[str, str]]:
    """What the intermediate file says against trusting the calibration, as (short tag, message): gaps in the
    coverage, a focal length uncertain by over MAX_FOCAL_STD_SHARE or whose uncertainty could not be computed
    (null), a k3 held at 0 for a gap in the coverage (not one held on request with --fix-k3), and a time
    offset that was not refined. Files from before these keys existed give none of them."""
    found = []
    warnings = intrinsics.get("coverageWarnings", [])
    found.extend(("coverage gaps", w) for w in warnings if w.startswith("Few corners"))
    std = intrinsics.get("intrinsicsStd", {})
    limit = f"{MAX_FOCAL_STD_SHARE * 100:.0f}%"
    for name in ("fx", "fy"):
        if name in std and std[name] is None:
            message = f"the uncertainty of {name} could not be computed, so it cannot be trusted"
        elif std.get(name) is not None and std[name] > MAX_FOCAL_STD_SHARE * intrinsics[name]:
            message = f"{name} is uncertain by {100.0 * std[name] / intrinsics[name]:.1f}% (+-{std[name]:.1f} px), over {limit}"
        else:
            continue
        found.append(("focal length uncertain", message))
    if intrinsics.get("k3Fixed") and intrinsics.get("k3Reason") != K3_ASKED:
        found.append(("k3 fixed at 0", f"k3 was held at 0, not fitted: {intrinsics.get('k3Reason')}"))
    if intrinsics.get("timeOffsetStdS", 0) is None:
        note = intrinsics.get("timeOffsetNote") or "the capture's motion did not pin it down"
        found.append(
            ("time offset not refined", f"the time offset was not refined, so it has no uncertainty: {note}")
        )
    return found


def _report_coverage(result: dict) -> None:
    """Prints where the board's corners were seen and how well the intrinsics are pinned, and warns."""
    counts = result["coverage"]
    total = sum(sum(row) for row in counts)
    print(
        "Corners seen per part of the image (columns left to right, rows top to bottom), % of all:",
        file=sys.stderr,
    )
    for row in counts:
        print("   " + "".join(f"{100.0 * n / total:6.1f}%" for n in row), file=sys.stderr)
    std = result["std"]

    def px(name: str) -> str:
        return "n/a" if std[name] is None else f"{std[name]:.1f}"

    def share(name: str) -> str:
        return "" if std[name] is None else f" ({100 * std[name] / result[name]:.1f}%)"

    print(
        f"Standard deviations: fx {px('fx')}{share('fx')}, fy {px('fy')}{share('fy')}, "
        f"cx {px('cx')}, cy {px('cy')} px",
        file=sys.stderr,
    )
    for warning in result["warnings"]:
        print(f"warning: {warning}", file=sys.stderr)


def _offset_text(offset_s: float, std_s) -> str:
    """The time offset in ms with its uncertainty; without one (not refined) it says so."""
    if std_s is None:
        return f"{offset_s * 1000:.1f} ms (not refined)"
    return f"{offset_s * 1000:.1f} +- {std_s * 1000:.1f} ms"


def _report_k3(result: dict, fit_k3) -> None:
    if result["k3_fixed"]:
        label = "note" if fit_k3 is False else "warning"
        how = " (--fix-k3)" if fit_k3 is False else ""
        print(
            f"{label}: k3 is held at 0, not fitted{how}: {result['k3_reason']}. The distortion is then k1, k2, p1, p2; "
            "capture the board in every part of the frame to have k3 fitted (or force it with --fit-k3)",
            file=sys.stderr,
        )
    else:
        why = "asked for with --fit-k3" if fit_k3 else "the coverage has no gaps"
        print(f"k3 is fitted ({why})", file=sys.stderr)


def _report_dropped(capture) -> None:
    if capture.dropped_gyro or capture.dropped_accel:
        print(
            f"note: dropped {capture.dropped_gyro} gyro and {capture.dropped_accel} accelerometer samples "
            "whose time stamp repeated an earlier one",
            file=sys.stderr,
        )


def _name(args) -> int:
    print(calibration_file_name(json.loads(args.calibration.read_text())))
    return 0


def _read_json(path: Path, kind: str) -> dict:
    try:
        d = json.loads(path.read_text())
    except json.JSONDecodeError as e:
        raise ValueError(f"{path} is not JSON: {e}") from None
    if not isinstance(d, dict) or d.get("kind") != kind:
        raise ValueError(f"{path} is not the output of calibrate.py {kind.removeprefix('calibrate-')}")
    return d


def _write_json(path: Path, d: dict) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(d, indent=2) + "\n")


def _describe(stream: Path) -> str:
    """A capture file's name with its folder's, since every capture's file is called stream.bin."""
    resolved = Path(stream).resolve()
    return f"{resolved.parent.name}/{resolved.name}"


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


if __name__ == "__main__":
    sys.exit(main())
