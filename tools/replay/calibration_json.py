"""The camera and IMU calibration JSON that a CalibrationInfo message carries (schema 1).

The phone's Calibration class (Kotlin) and the calibration tool read the same keys:

    {"schema": 1, "deviceId": "...", "width": 640, "height": 480,
     "fx": 0, "fy": 0, "cx": 0, "cy": 0,
     "distortion": {"model": "radtan", "k1": 0, "k2": 0, "p1": 0, "p2": 0, "k3": 0},
     "T_imu_cam": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]],
     "timeOffsetS": 0.0,
     "imu": {"rateHz": 400, "gyroNoiseDensity": 0, "gyroRandomWalk": 0,
             "accelNoiseDensity": 0, "accelRandomWalk": 0, "isDefault": true},
     "reprojectionErrorPx": null, "source": "...", "createdAt": "ISO-8601"}

- distortion.model is "radtan" (k1, k2, p1, p2, k3) or "equidistant" (k1, k2, k3, k4).
- T_imu_cam is a rigid transform that maps points in the camera frame to the IMU frame.
- timeOffsetS: IMU time = camera time + this offset.
- The noise values are the usual continuous-time densities: rad/s/sqrt(Hz), rad/s^2/sqrt(Hz),
  m/s^2/sqrt(Hz) and m/s^3/sqrt(Hz). isDefault says they are guesses, not measured.

Unknown extra keys are allowed, so later tools can add to a calibration.
"""

import math
import re
from datetime import datetime, timezone

import numpy as np

from streamwire import CameraIntrinsics

SCHEMA = 1

_DISTORTION_KEYS = {
    "radtan": ("k1", "k2", "p1", "p2", "k3"),
    "equidistant": ("k1", "k2", "k3", "k4"),
}
IMU_KEYS = ("rateHz", "gyroNoiseDensity", "gyroRandomWalk", "accelNoiseDensity", "accelRandomWalk", "isDefault")
_ROTATION_TOLERANCE = 1e-3
_MAX_INT = 2**31 - 1  # the phone reads these keys into a Kotlin Int
# The form make_calibration writes, with Z allowed for +00:00: what java.time's OffsetDateTime.parse
# reads. datetime.fromisoformat takes much more (a space for the T, basic format, week dates, 24:00).
_CREATED_AT = re.compile(
    r"(\d{4})-(\d{2})-(\d{2})T(\d{2}):(\d{2}):(\d{2})(?:\.\d{1,9})?(?:Z|([+-])(\d{2}):(\d{2}))"
)
_MAX_OFFSET_MINUTES = 18 * 60  # java.time's ZoneOffset limit


def make_calibration(
    *, device_id, width, height, fx, fy, cx, cy, distortion: dict, T_imu_cam, time_offset_s,
    imu_noise: dict, reprojection_error_px=None, source: str,
) -> dict:  # fmt: skip
    """Builds a calibration dict with plain Python values, so json.dumps takes it as it is.

    [imu_noise] has the keys of the schema's "imu" object (IMU_KEYS). Raises ValueError, as validate
    does, if the result is not a valid calibration.
    """
    d = {
        "schema": SCHEMA,
        "deviceId": device_id,
        "width": _plain(width),
        "height": _plain(height),
        "fx": _plain(fx),
        "fy": _plain(fy),
        "cx": _plain(cx),
        "cy": _plain(cy),
        "distortion": {k: _plain(v) for k, v in distortion.items()},
        "T_imu_cam": [[_plain(v) for v in row] for row in T_imu_cam],
        "timeOffsetS": _plain(time_offset_s),
        "imu": {k: _plain(v) for k, v in imu_noise.items()},
        "reprojectionErrorPx": None if reprojection_error_px is None else _plain(reprojection_error_px),
        "source": source,
        "createdAt": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }
    validate(d)
    return d


def validate(d: dict) -> None:
    """Raises ValueError, naming the key, unless [d] is a calibration of schema 1.

    It is as strict as the phone's Kotlin parser (Calibration.fromJson), so a file that passes here loads
    there: schema is the integer 1, sizes and the IMU rate are integers that fit an Int, and createdAt
    has the form make_calibration writes.
    """
    if not isinstance(d, dict):
        raise ValueError("A calibration is a JSON object")
    if not _is_int(d.get("schema")) or d["schema"] != SCHEMA:
        raise ValueError(f"schema is {d.get('schema')!r}, expected the integer {SCHEMA}")
    for key in ("deviceId", "source"):
        if not isinstance(d.get(key), str) or not d[key]:
            raise ValueError(f"{key} must be a non-empty string")
    for key in ("width", "height"):
        if not _is_int(d.get(key)) or not 0 < d[key] <= _MAX_INT:
            raise ValueError(f"{key} must be a positive integer, got {d.get(key)!r}")
    for key in ("fx", "fy"):
        if not _is_finite(d.get(key)) or d[key] <= 0:
            raise ValueError(f"{key} must be a positive number, got {d.get(key)!r}")
    for key in ("cx", "cy", "timeOffsetS"):
        if not _is_finite(d.get(key)):
            raise ValueError(f"{key} must be a finite number, got {d.get(key)!r}")
    _validate_distortion(d.get("distortion"))
    _validate_transform(d.get("T_imu_cam"))
    _validate_imu(d.get("imu"))
    error = d.get("reprojectionErrorPx", ...)
    if error is ... or (error is not None and (not _is_finite(error) or error < 0)):
        raise ValueError(f"reprojectionErrorPx must be null or a non-negative number, got {error!r}")
    if not _is_created_at(d.get("createdAt")):
        raise ValueError(
            f"createdAt must be an ISO-8601 time like 2026-10-30T12:00:00+00:00, got {d.get('createdAt')!r}"
        )


def intrinsics_message(d: dict) -> CameraIntrinsics:
    """The pinhole intrinsics and radtan distortion of a calibration, as the stream's message.

    Raises ValueError for any other distortion model: the phone's project 1 undistortion is radtan only.
    """
    validate(d)
    distortion = d["distortion"]
    if distortion["model"] != "radtan":
        raise ValueError(f"The stream's intrinsics message holds radtan distortion, not {distortion['model']}")
    coefficients = tuple(float(distortion[k]) for k in _DISTORTION_KEYS["radtan"])
    return CameraIntrinsics(float(d["fx"]), float(d["fy"]), float(d["cx"]), float(d["cy"]), coefficients)


def _validate_distortion(distortion) -> None:
    if not isinstance(distortion, dict) or distortion.get("model") not in _DISTORTION_KEYS:
        raise ValueError(f"distortion.model must be one of {sorted(_DISTORTION_KEYS)}")
    for key in _DISTORTION_KEYS[distortion["model"]]:
        if not _is_finite(distortion.get(key)):
            raise ValueError(f"distortion.{key} must be a finite number, got {distortion.get(key)!r}")


def _validate_transform(t) -> None:
    ok = isinstance(t, list) and len(t) == 4 and all(isinstance(row, list) and len(row) == 4 for row in t)
    if not ok or not all(_is_finite(v) for row in t for v in row):
        raise ValueError("T_imu_cam must be a 4x4 matrix of finite numbers")
    m = np.array(t, dtype=np.float64)
    if m[3].tolist() != [0.0, 0.0, 0.0, 1.0]:
        raise ValueError(f"T_imu_cam's last row must be [0, 0, 0, 1], got {m[3].tolist()}")
    rotation = m[:3, :3]
    if np.abs(rotation @ rotation.T - np.eye(3)).max() > _ROTATION_TOLERANCE or np.linalg.det(rotation) < 0:
        raise ValueError("T_imu_cam's upper-left 3x3 must be a rotation")


def _validate_imu(imu) -> None:
    if not isinstance(imu, dict):
        raise ValueError("imu must be an object")
    if not _is_int(imu.get("rateHz")) or not 0 < imu["rateHz"] <= _MAX_INT:
        raise ValueError(f"imu.rateHz must be a positive whole number, got {imu.get('rateHz')!r}")
    for key in IMU_KEYS[1:5]:
        if not _is_finite(imu.get(key)) or imu[key] < 0:
            raise ValueError(f"imu.{key} must be a non-negative number, got {imu.get(key)!r}")
    if not isinstance(imu.get("isDefault"), bool):
        raise ValueError(f"imu.isDefault must be true or false, got {imu.get('isDefault')!r}")


def _is_int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _is_finite(v) -> bool:
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(v)
    except OverflowError:  # an int too big for a float
        return False


def _is_created_at(v) -> bool:
    match = _CREATED_AT.fullmatch(v) if isinstance(v, str) else None
    if match is None:
        return False
    year, month, day, hour, minute, second = (int(g) for g in match.groups()[:6])
    try:
        datetime(year, month, day, hour, minute, second)
    except ValueError:
        return False
    sign, offset_hours, offset_minutes = match.groups()[6:]
    if sign is None:  # Z
        return True
    total = int(offset_hours) * 60 + int(offset_minutes)
    # "-00:00" means an unknown offset in RFC 3339; make_calibration never writes it.
    return int(offset_minutes) < 60 and total <= _MAX_OFFSET_MINUTES and not (sign == "-" and total == 0)


def _plain(v):
    """A numpy number as the Python one; anything else unchanged."""
    return v.item() if isinstance(v, np.generic) else v
