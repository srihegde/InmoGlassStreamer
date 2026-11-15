"""Turns a glasses run's stream.bin into a EuRoC-layout folder and an ORB-SLAM3 settings file, so the Mac
ORB-SLAM3 runner sees what the phone's camera + motion sensors tracker saw. It does not reproduce a
camera-only run (the phone's default): the host runner is monocular-inertial, and the settings keep the IMU
block (see orbslam3.yaml below, and the replay README).

    python stream_to_euroc.py <run_dir or stream.bin> <out_dir> --calibration <calibration.json>
        [--time-offset S] [--tracked-frames phone-timing.csv] [--images-from <earlier out_dir>]
        [--frame-step N] [--fps N] [--imu-noise-scale F] [--imu-walk-scale F] [--imu KEY=VALUE ...]
        [--gyro-bias X,Y,Z] [--accel-bias X,Y,Z]
        [--n-features N] [--ini-th-fast N] [--min-th-fast N] [--imu-noise-from <calibration.json>]

Then (see tools/third_party/README.md for the host build):

    build/host-slam/run_euroc_mono_inertial phone-reconstruction/src/main/assets/ORBvoc.bin \\
        <out_dir>/orbslam3.yaml <out_dir> <out_dir>/trajectory.txt

What it writes, under <out_dir>:

- mav0/cam0/data/<pts ns>.png: every video frame, decoded with ffmpeg (capture.decode_frames) to
  grayscale, distorted and unrotated, as the phone hands ORB-SLAM3 the decoder's luma. Files are named
  by the frame's camera-clock pts so that variants with another time offset can share them
  (--images-from symlinks an earlier conversion's folder instead of decoding again).
- mav0/cam0/data.csv: one row per frame the phone's tracker would get. The timestamp is the frame's time
  on the IMU clock, as TrackingPipeline computes it: pts (us) * 1000 + timeOffsetS * 1e9 ns, rounded half
  up as Kotlin's roundToLong does. Like TrackingPipeline, a stream faster than 20 fps keeps every other
  frame (frames 0, 2, 4, ... in arrival order), before the sync sees them; --frame-step N keeps every Nth
  instead (1 for every frame). The phone tracks every frame until it has measured the stream's rate, a
  few frames in, which this leaves out. The IMU stays complete, so each kept frame gets every reading
  since the previous one. Of those frames, the ones the phone's ImuSync would drop are left out (an
  accelerometer hole in the frame's IMU range, no new gyro sample since the previous frame, or no gyro
  sample after it). --tracked-frames keeps only the frames that have a `tracker_in` row in a run's
  phone-timing.csv, i.e. the frames the phone's tracker really got (the schedule and its queue left out
  the others), and then no further schedule is applied unless --frame-step asks for one.
- mav0/imu0/data.csv: one row per gyro sample, with the accelerometer linearly interpolated at the gyro's
  time, as link/ImuSync.kt builds ImuMeasurement: the two accelerometer samples around it, unless they
  are more than 20 ms apart (a hole: the gyro sample is skipped); before the first or after the last
  accelerometer sample, the nearest one if it is at most 10 ms away. Each sensor's samples are put in
  time order and a repeated time stamp is kept once (the first, as ImuSync's maps do), so stamps
  strictly increase. Rows start after the first frame's time less 100 ms, where ImuSync starts.
  --gyro-bias and --accel-bias (an experiment, not something the phone does) subtract a constant from
  every row, in the IMU frame (rad/s, m/s^2).
- orbslam3.yaml: the settings file, a Python port of tracking/SlamSettingsWriter.kt's camera + motion
  sensors settings (the same for the same calibration and fps, except that it lacks
  SlamSettingsWriter's rule that writes k1 = 0 as a tiny value when another distortion coefficient is
  set; the overrides change only their own lines). It is not camera-only mode's, the default: it
  always has the IMU block. Camera.fps is the stream's rate, as on the phone: the median interval between frames (--fps overrides it). The ORB
  extractor is the phone's: 2000 features, FAST thresholds 10 and 5 (runs logged before 2026-11-02 used
  EuRoC's 1000, 20 and 7: give --n-features 1000 --ini-th-fast 20 --min-th-fast 7 to replay them as
  they were). The --imu-* scales
  multiply the calibration's noise densities and random walks; --imu-walk-scale defaults to
  --imu-noise-scale. --imu KEY=VALUE replaces one of the calibration's imu values (gyroNoiseDensity,
  gyroRandomWalk, accelNoiseDensity, accelRandomWalk) before scaling.
- conversion.json: what was done, with counts.

The runner's IMU feeding differs from the phone's in one detail: it gives each frame the samples up to
the frame's time, where ImuSync also hands over the first sample after it. ORB-SLAM3 keeps that sample
queued for the next frame either way; the last ~2 ms before a frame are extrapolated from the previous
sample instead of interpolated.
"""

import argparse
import csv
import json
import math
import os
import sys
from dataclasses import dataclass, field
from decimal import Decimal
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "calibration"))

from capture import Capture, decode_frames  # noqa: E402  (tools/calibration)
from streamwire import IMU_ACCEL, IMU_GYRO, CodecConfig, Config, DeviceInfo, Frame, ImuBatch, read_messages  # noqa: E402

# link/ImuSync.kt's limits.
ACCEL_TOLERANCE_NS = 10_000_000
ACCEL_MAX_HOLE_NS = 20_000_000
FIRST_FRAME_HISTORY_NS = 100_000_000

# tracking/TrackingPipeline.kt: a stream faster than this is tracked every other frame.
SCHEDULE_ABOVE_FPS = 20
# capture/CaptureTracking.kt's frame rate: the median interval of at least this many, each within a second.
MIN_FRAME_INTERVALS = 5
MAX_FRAME_INTERVAL_US = 1_000_000

IMU_VALUES = ("gyroNoiseDensity", "gyroRandomWalk", "accelNoiseDensity", "accelRandomWalk")

# tracking/SlamSettingsWriter.kt's extractor (EuRoC.yaml's scale factor and levels, more features at lower
# FAST thresholds for the glasses' frames).
DEFAULT_ORB = {"nFeatures": 2000, "scaleFactor": 1.2, "nLevels": 8, "iniThFAST": 10, "minThFAST": 5}

_VIEWER = """Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -3.5
Viewer.ViewpointF: 500.0"""


@dataclass
class Stream:
    """A stream.bin's video and IMU. IMU arrays are as received: (n,) int64 ns and (n, 3) float32."""

    device_id: str | None
    width: int
    height: int
    codec_config: bytes
    pts_us: np.ndarray
    frame_data: list[bytes]
    gyro_ns: np.ndarray
    gyro: np.ndarray
    accel_ns: np.ndarray
    accel: np.ndarray


@dataclass
class ImuReadings:
    """One combined reading per gyro sample that has an accelerometer value (ImuSync's ImuMeasurement)."""

    t_ns: np.ndarray
    gyro: np.ndarray
    accel: np.ndarray
    # Every gyro sample (in order, repeats removed) and whether it is in an accelerometer hole (never built)
    # or waits for accelerometer data that never comes (the stream ended).
    all_gyro_ns: np.ndarray = field(default_factory=lambda: np.zeros(0, np.int64))
    unusable: np.ndarray = field(default_factory=lambda: np.zeros(0, bool))


def read_stream(path) -> Stream:
    """Reads the messages of a stream.bin. Raises ValueError without a Config or without frames."""
    config, codec_config, device_id = None, b"", None
    pts, frames = [], []
    imu = {IMU_GYRO: ([], []), IMU_ACCEL: ([], [])}
    with open(path, "rb") as f:
        for m in read_messages(f):
            if isinstance(m, Frame):
                pts.append(m.pts_us)
                frames.append(m.data)
            elif isinstance(m, ImuBatch):
                for s in m.samples:
                    if s.kind in imu:
                        imu[s.kind][0].append(s.timestamp_ns)
                        imu[s.kind][1].append((s.x, s.y, s.z))
            elif isinstance(m, Config):
                config = config or m
            elif isinstance(m, CodecConfig):
                codec_config = codec_config or m.data
            elif isinstance(m, DeviceInfo) and device_id is None:
                try:
                    device_id = json.loads(m.json).get("deviceId")
                except (json.JSONDecodeError, AttributeError):
                    pass
    if config is None:
        raise ValueError(f"{path} has no Config message")
    if not frames:
        raise ValueError(f"{path} has no video frames")

    def arrays(kind):
        return np.array(imu[kind][0], dtype=np.int64), np.array(imu[kind][1], dtype=np.float32).reshape(-1, 3)

    gyro_ns, gyro = arrays(IMU_GYRO)
    accel_ns, accel = arrays(IMU_ACCEL)
    return Stream(
        device_id, config.width, config.height, codec_config, np.array(pts, dtype=np.int64), frames,
        gyro_ns, gyro, accel_ns, accel,
    )  # fmt: skip


def increasing(times_ns: np.ndarray, values: np.ndarray) -> tuple[np.ndarray, np.ndarray, int]:
    """The samples in time order with each stamp once (the first received of a repeat), and how many were
    dropped. ImuSync keeps each sensor's samples in a map by time and ignores a repeat."""
    order = np.argsort(times_ns, kind="stable")
    times_ns, values = times_ns[order], values[order]
    keep = np.ones(len(times_ns), dtype=bool)
    keep[1:] = np.diff(times_ns) > 0
    return times_ns[keep], values[keep], int(len(keep) - keep.sum())


def combine_imu(gyro_ns, gyro, accel_ns, accel) -> ImuReadings:
    """ImuSync's readings: the accelerometer interpolated at each gyro time (see the module docstring).
    The inputs must be strictly increasing in time (increasing())."""
    gyro_ns = np.asarray(gyro_ns, dtype=np.int64)
    accel_ns = np.asarray(accel_ns, dtype=np.int64)
    n = len(accel_ns)
    floor = np.searchsorted(accel_ns, gyro_ns, side="right") - 1  # last accel at or before
    ceil = np.searchsorted(accel_ns, gyro_ns, side="left")  # first accel at or after
    has_floor, has_ceil = floor >= 0, ceil < n
    fi, ci = np.clip(floor, 0, max(n - 1, 0)), np.clip(ceil, 0, max(n - 1, 0))
    out = np.zeros((len(gyro_ns), 3), dtype=np.float64)
    usable = np.zeros(len(gyro_ns), dtype=bool)
    if n:
        both = has_floor & has_ceil
        span = accel_ns[ci] - accel_ns[fi]
        inner = both & (span <= ACCEL_MAX_HOLE_NS)
        with np.errstate(divide="ignore", invalid="ignore"):
            w = np.where(span > 0, (gyro_ns - accel_ns[fi]) / np.where(span > 0, span, 1), 0.0)
        a_lo, a_hi = accel[fi].astype(np.float64), accel[ci].astype(np.float64)
        out[inner] = a_lo[inner] + (a_hi[inner] - a_lo[inner]) * w[inner, None]
        usable |= inner
        before = ~has_floor & has_ceil & (accel_ns[ci] - gyro_ns <= ACCEL_TOLERANCE_NS)
        out[before] = a_hi[before]
        usable |= before
        after = has_floor & ~has_ceil & (gyro_ns - accel_ns[fi] <= ACCEL_TOLERANCE_NS)
        out[after] = a_lo[after]
        usable |= after
    return ImuReadings(
        gyro_ns[usable], np.asarray(gyro)[usable], out[usable].astype(np.float32), gyro_ns, ~usable
    )


def select_frames(frame_ns: np.ndarray, readings: ImuReadings) -> tuple[np.ndarray, dict]:
    """Which frames ImuSync passes to the tracker (a bool mask), and why the others were dropped.

    A frame's IMU range runs from the last gyro sample an earlier frame used up (100 ms before the first
    frame) to the first gyro sample at or after the frame. It is dropped if that range is empty, holds a
    gyro sample without an accelerometer value, or has no end (no gyro sample after the frame)."""
    g = readings.all_gyro_ns
    bad_cumulative = np.concatenate([[0], np.cumsum(readings.unusable)])
    keep = np.zeros(len(frame_ns), dtype=bool)
    reasons = {"noNewGyro": 0, "accelHole": 0, "noGyroAfter": 0}
    consumed = None
    for i, t in enumerate(frame_ns):
        end_index = int(np.searchsorted(g, t, side="left"))
        if end_index >= len(g):
            reasons["noGyroAfter"] += 1
            continue
        end = g[end_index]
        after = consumed if consumed is not None else t - FIRST_FRAME_HISTORY_NS
        if after >= end:
            reasons["noNewGyro"] += 1
            continue
        start_index = int(np.searchsorted(g, after, side="right"))  # strictly after
        if bad_cumulative[end_index + 1] - bad_cumulative[start_index] > 0:
            reasons["accelHole"] += 1
        else:
            keep[i] = True
        consumed = end if consumed is None else max(consumed, end)
    return keep, reasons


def stream_fps(pts_us: np.ndarray) -> int | None:
    """The stream's frame rate as CaptureTracking.streamFps measures it: 1 s over the median of the frame
    intervals within (0, 1 s], rounded; None with fewer than MIN_FRAME_INTERVALS of them."""
    intervals = np.diff(np.asarray(pts_us, dtype=np.int64))
    intervals = intervals[(intervals > 0) & (intervals <= MAX_FRAME_INTERVAL_US)]
    if len(intervals) < MIN_FRAME_INTERVALS:
        return None
    median = np.sort(intervals)[len(intervals) // 2]  # the upper median, as the Kotlin sorted()[size / 2]
    return max(1, int(math.floor(1e6 / median + 0.5)))


def phone_frame_step(fps: int | None) -> int:
    """TrackingPipeline's schedule: every other frame above SCHEDULE_ABOVE_FPS, else every frame."""
    return 2 if fps is not None and fps > SCHEDULE_ABOVE_FPS else 1


def round_half_up(x: float) -> int:
    """Kotlin's Double.roundToLong (Math.round): the nearest integer, halves rounded up."""
    return int(math.floor(x + 0.5))


def tracked_pts(phone_timing_csv) -> set[int]:
    """The pts of the frames a run's tracker got: phone-timing.csv's tracker_in rows."""
    with open(phone_timing_csv, newline="") as f:
        return {int(r["ptsUs"]) for r in csv.DictReader(f) if r["stage"] == "tracker_in"}


def java_double(x: float) -> str:
    """[x] as Kotlin's Double.toString writes it, with SlamSettingsWriter's lowercase exponent: the shortest
    digits that read back as x, plain for 1e-3 <= |x| < 1e7 (at least one decimal), else d.ddde-n."""
    x = float(x)
    if not math.isfinite(x):
        raise ValueError(f"Not a finite number: {x}")
    if x == 0.0:
        return "-0.0" if math.copysign(1.0, x) < 0 else "0.0"
    sign = "-" if x < 0 else ""
    _, digit_tuple, exponent = Decimal(repr(abs(x))).as_tuple()  # repr: the shortest round-trip digits
    all_digits = "".join(map(str, digit_tuple))
    digits = all_digits.rstrip("0")
    exponent += len(all_digits) - len(digits)
    point = len(digits) + exponent  # value = 0.<digits> * 10^point
    if 1e-3 <= abs(x) < 1e7:
        if point <= 0:
            text = "0." + "0" * -point + digits
        elif point >= len(digits):
            text = digits + "0" * (point - len(digits)) + ".0"
        else:
            text = digits[:point] + "." + digits[point:]
    else:
        text = digits[0] + "." + (digits[1:] or "0") + "e" + str(point - 1)
    return sign + text


def settings_yaml(calibration: dict, fps: int, noise_scale=1.0, walk_scale=None, orb=None) -> str:
    """SlamSettingsWriter.yaml(calibration, fps), with the IMU noise scaled and the extractor overridden."""
    if fps <= 0:
        raise ValueError(f"fps must be positive, got {fps}")
    walk_scale = noise_scale if walk_scale is None else walk_scale
    orb = {**DEFAULT_ORB, **(orb or {})}
    d = calibration["distortion"]
    model = d["model"]
    if model == "radtan":
        camera_type, names = "PinHole", ("k1", "k2", "p1", "p2", "k3")
    elif model == "equidistant":
        camera_type, names = "KannalaBrandt8", ("k1", "k2", "k3", "k4")
    else:
        raise ValueError(f"No ORB-SLAM3 camera model for {model}")
    t = calibration["T_imu_cam"]
    rows = ",\n          ".join(", ".join(java_double(t[r][c]) for c in range(4)) for r in range(4))
    imu = calibration["imu"]
    lines = [
        "%YAML:1.0", "", 'File.version: "1.0"', "", f'Camera.type: "{camera_type}"',
        f"Camera1.fx: {java_double(calibration['fx'])}", f"Camera1.fy: {java_double(calibration['fy'])}",
        f"Camera1.cx: {java_double(calibration['cx'])}", f"Camera1.cy: {java_double(calibration['cy'])}",
        *(f"Camera1.{k}: {java_double(d[k])}" for k in names),
        f"Camera.width: {calibration['width']}", f"Camera.height: {calibration['height']}",
        f"Camera.fps: {fps}", "Camera.RGB: 1", "",
        "# Camera to IMU: points in the camera frame to the IMU frame", "IMU.T_b_c1: !!opencv-matrix",
        "   rows: 4", "   cols: 4", "   dt: f", f"   data: [{rows}]", "",
        f"IMU.NoiseGyro: {java_double(imu['gyroNoiseDensity'] * noise_scale)}",
        f"IMU.NoiseAcc: {java_double(imu['accelNoiseDensity'] * noise_scale)}",
        f"IMU.GyroWalk: {java_double(imu['gyroRandomWalk'] * walk_scale)}",
        f"IMU.AccWalk: {java_double(imu['accelRandomWalk'] * walk_scale)}",
        f"IMU.Frequency: {java_double(float(imu['rateHz']))}", "",
        f"ORBextractor.nFeatures: {int(orb['nFeatures'])}", f"ORBextractor.scaleFactor: {java_double(orb['scaleFactor'])}",
        f"ORBextractor.nLevels: {int(orb['nLevels'])}", f"ORBextractor.iniThFAST: {int(orb['iniThFAST'])}",
        f"ORBextractor.minThFAST: {int(orb['minThFAST'])}", "", _VIEWER,
    ]  # fmt: skip
    return "\n".join(lines) + "\n"


def convert(
    stream_path, out_dir, calibration: dict, *, time_offset_s=None, tracked=None, images_from=None,
    noise_scale=1.0, walk_scale=None, orb=None, fps=None, frame_step=None, gyro_bias=None, accel_bias=None,
) -> dict:  # fmt: skip
    """Writes the EuRoC folder, orbslam3.yaml and conversion.json under [out_dir]; returns the summary.
    [frame_step] None is the phone's schedule (1 with [tracked]); [fps] None is the stream's own rate."""
    out_dir = Path(out_dir)
    stream = read_stream(stream_path)
    if (stream.width, stream.height) != (calibration["width"], calibration["height"]):
        raise ValueError(
            f"The stream is {stream.width}x{stream.height}, the calibration {calibration['width']}x{calibration['height']}"
        )
    offset_s = calibration["timeOffsetS"] if time_offset_s is None else time_offset_s
    offset_ns = round_half_up(offset_s * 1e9)  # CaptureTracking: (timeOffsetS * 1e9).roundToLong()

    gyro_ns, gyro, repeated_gyro = increasing(stream.gyro_ns, stream.gyro)
    accel_ns, accel, repeated_accel = increasing(stream.accel_ns, stream.accel)
    readings = combine_imu(gyro_ns, gyro, accel_ns, accel)
    if gyro_bias is not None:
        readings.gyro = (readings.gyro.astype(np.float64) - np.asarray(gyro_bias, dtype=np.float64)).astype(np.float32)
    if accel_bias is not None:
        readings.accel = (readings.accel.astype(np.float64) - np.asarray(accel_bias, dtype=np.float64)).astype(np.float32)
    frame_ns = stream.pts_us * 1000 + offset_ns
    if np.any(np.diff(stream.pts_us) <= 0):
        raise ValueError("Frame pts don't strictly increase")
    measured_fps = stream_fps(stream.pts_us)
    if frame_step is None:
        frame_step = 1 if tracked is not None else phone_frame_step(measured_fps)
    # The schedule picks frames by arrival before the sync sees them, as TrackingPipeline does.
    scheduled = np.zeros(len(frame_ns), dtype=bool)
    scheduled[::frame_step] = True
    keep = np.zeros(len(frame_ns), dtype=bool)
    keep[scheduled], dropped = select_frames(frame_ns[scheduled], readings)
    dropped["frameStep"] = int((~scheduled).sum())
    if tracked is not None:
        in_tracker = np.isin(stream.pts_us, np.fromiter(tracked, dtype=np.int64, count=len(tracked)))
        dropped["notTrackedOnPhone"] = int((keep & ~in_tracker).sum())
        keep &= in_tracker

    mav0 = out_dir / "mav0"
    images = mav0 / "cam0" / "data"
    (mav0 / "imu0").mkdir(parents=True, exist_ok=True)
    images.parent.mkdir(parents=True, exist_ok=True)
    names = [f"{p * 1000}.png" for p in stream.pts_us]
    if images_from is not None:
        source = (Path(images_from) / "mav0" / "cam0" / "data").resolve()
        missing = [n for n, k in zip(names, keep) if k and not (source / n).is_file()]
        if missing:
            raise ValueError(f"{source} lacks {len(missing)} of the frames, e.g. {missing[0]}")
        if images.is_symlink() or images.exists():
            if not (images.is_symlink() and images.resolve() == source):
                raise ValueError(f"{images} already exists")
        else:
            os.symlink(source, images)
    else:
        _write_pngs(stream, images, names)

    with open(mav0 / "cam0" / "data.csv", "w") as f:
        f.write("#timestamp [ns],filename\n")
        for t, name, k in zip(frame_ns, names, keep):
            if k:
                f.write(f"{t},{name}\n")
    start_ns = frame_ns[0] - FIRST_FRAME_HISTORY_NS
    rows = readings.t_ns > start_ns
    with open(mav0 / "imu0" / "data.csv", "w") as f:
        f.write(
            "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
            "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n"
        )
        for t, w, a in zip(readings.t_ns[rows], readings.gyro[rows], readings.accel[rows]):
            f.write(f"{t},{w[0]:.9g},{w[1]:.9g},{w[2]:.9g},{a[0]:.9g},{a[1]:.9g},{a[2]:.9g}\n")

    fps = fps or measured_fps or 30
    (out_dir / "orbslam3.yaml").write_text(settings_yaml(calibration, fps, noise_scale, walk_scale, orb))
    summary = {
        "stream": str(stream_path),
        "deviceId": stream.device_id,
        "frames": len(stream.pts_us),
        "framesWritten": int(keep.sum()),
        "framesDropped": dropped,
        "timeOffsetS": offset_s,
        "timeOffsetNs": offset_ns,
        "gyroSamples": len(stream.gyro_ns),
        "accelSamples": len(stream.accel_ns),
        "repeatedOrOutOfOrderStamps": {"gyro": repeated_gyro, "accel": repeated_accel},
        "gyroWithoutAccel": int(readings.unusable.sum()),
        "imuRowsWritten": int(rows.sum()),
        "imagesFrom": str(images_from) if images_from else None,
        "frameStep": frame_step,
        "biasSubtracted": {"gyro": None if gyro_bias is None else list(map(float, gyro_bias)),
                           "accel": None if accel_bias is None else list(map(float, accel_bias))},
        "imu": {k: calibration["imu"][k] for k in IMU_VALUES},
        "settings": {"fps": fps, "imuNoiseScale": noise_scale, "imuWalkScale": noise_scale if walk_scale is None else walk_scale,
                     "orb": {**DEFAULT_ORB, **(orb or {})}},
    }  # fmt: skip
    (out_dir / "conversion.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def _write_pngs(stream: Stream, images: Path, names: list[str]) -> None:
    import cv2

    images.mkdir(parents=True, exist_ok=True)
    capture = Capture(
        stream.device_id or "", stream.width, stream.height, stream.codec_config,
        stream.pts_us * 1e-6, stream.frame_data, np.zeros(0), np.zeros((0, 3)), np.zeros(0), np.zeros((0, 3)),
    )  # fmt: skip
    for name, image in zip(names, decode_frames(capture)):
        if not cv2.imwrite(str(images / name), image):
            raise OSError(f"Couldn't write {images / name}")


def _load_calibration(path: Path, imu_from: Path | None) -> dict:
    calibration = json.loads(Path(path).read_text())
    if imu_from is not None:
        calibration["imu"] = json.loads(Path(imu_from).read_text())["imu"]
    missing = [k for k in ("width", "height", "fx", "fy", "cx", "cy", "distortion", "T_imu_cam", "timeOffsetS", "imu")
               if k not in calibration]  # fmt: skip
    if missing:
        raise ValueError(f"{path} lacks {', '.join(missing)}" + (" (give --imu-noise-from)" if "imu" in missing else ""))
    return calibration


def _vector(text: str) -> tuple[float, float, float]:
    values = tuple(float(v) for v in text.split(","))
    if len(values) != 3:
        raise argparse.ArgumentTypeError(f"need X,Y,Z, got {text!r}")
    return values


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", type=Path, help="a run folder holding stream.bin, or a stream.bin")
    parser.add_argument("out", type=Path, help="the EuRoC-layout folder to write (holds mav0/)")
    parser.add_argument("--calibration", type=Path, required=True,
                        help="calibration JSON (schema 1), or calibrate.py's intrinsics.json with --imu-noise-from")
    parser.add_argument("--imu-noise-from", type=Path, help="take the 'imu' object from this calibration JSON")
    parser.add_argument("--time-offset", type=float, help="IMU time = camera time + this (s); default the calibration's")
    parser.add_argument("--tracked-frames", type=Path,
                        help="a phone-timing.csv: keep only the frames with a tracker_in row")
    parser.add_argument("--images-from", type=Path, help="an earlier conversion of the same stream: link its PNGs")
    parser.add_argument("--imu-noise-scale", type=float, default=1.0, help="multiplies the four IMU noise values")
    parser.add_argument("--imu-walk-scale", type=float, help="multiplies the two random walks instead")
    parser.add_argument("--imu", action="append", default=[], metavar="KEY=VALUE",
                        help=f"replace a calibration imu value ({', '.join(IMU_VALUES)})")
    parser.add_argument("--frame-step", type=int,
                        help="keep every Nth frame; default the phone's schedule (2 above 20 fps, else 1)")
    parser.add_argument("--gyro-bias", type=_vector, help="X,Y,Z rad/s subtracted from every gyro reading")
    parser.add_argument("--accel-bias", type=_vector, help="X,Y,Z m/s^2 subtracted from every accelerometer reading")
    parser.add_argument("--n-features", type=int)
    parser.add_argument("--ini-th-fast", type=int)
    parser.add_argument("--min-th-fast", type=int)
    parser.add_argument("--fps", type=int, help="Camera.fps in the settings; default the stream's rate, as on the phone")
    args = parser.parse_args(argv)

    stream_path = args.run / "stream.bin" if args.run.is_dir() else args.run
    calibration = _load_calibration(args.calibration, args.imu_noise_from)
    for item in args.imu:
        key, _, value = item.partition("=")
        if key not in IMU_VALUES:
            parser.error(f"--imu takes one of {', '.join(IMU_VALUES)}, got {key!r}")
        calibration["imu"] = {**calibration["imu"], key: float(value)}
    if args.frame_step is not None and args.frame_step < 1:
        parser.error("--frame-step must be at least 1")
    orb = {k: v for k, v in (("nFeatures", args.n_features), ("iniThFAST", args.ini_th_fast),
                             ("minThFAST", args.min_th_fast)) if v is not None}  # fmt: skip
    tracked = tracked_pts(args.tracked_frames) if args.tracked_frames else None
    summary = convert(
        stream_path, args.out, calibration, time_offset_s=args.time_offset, tracked=tracked,
        images_from=args.images_from, noise_scale=args.imu_noise_scale, walk_scale=args.imu_walk_scale,
        orb=orb, fps=args.fps, frame_step=args.frame_step, gyro_bias=args.gyro_bias, accel_bias=args.accel_bias,
    )  # fmt: skip
    print(
        f"Wrote {summary['framesWritten']} of {summary['frames']} frames (dropped: {summary['framesDropped']}) and "
        f"{summary['imuRowsWritten']} IMU rows to {args.out}; time offset {summary['timeOffsetNs']} ns"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
