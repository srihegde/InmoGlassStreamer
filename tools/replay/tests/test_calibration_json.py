import copy
import json
import math
from pathlib import Path

import numpy as np
import pytest

from calibration_json import intrinsics_message, make_calibration, validate
from streamwire import CameraIntrinsics

# The phone's Kotlin tests read this file, so what the Python tool accepts must include it.
KOTLIN_FIXTURE = (
    Path(__file__).resolve().parents[3]
    / "phone-reconstruction/src/test/resources/calibration/glasses-1_640x480.json"
)

IDENTITY = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
RADTAN = {"model": "radtan", "k1": -0.28, "k2": 0.07, "p1": 0.0002, "p2": 0.00002, "k3": 0.0}
IMU = {
    "rateHz": 200,
    "gyroNoiseDensity": 1.7e-4,
    "gyroRandomWalk": 1.9e-5,
    "accelNoiseDensity": 2.0e-3,
    "accelRandomWalk": 3.0e-3,
    "isDefault": False,
}


def calibration(**overrides):
    args = dict(
        device_id="test-cam", width=752, height=480, fx=458.6, fy=457.3, cx=367.2, cy=248.4,
        distortion=RADTAN, T_imu_cam=IDENTITY, time_offset_s=0.0, imu_noise=IMU, source="unit test",
    )  # fmt: skip
    args.update(overrides)
    return make_calibration(**args)


def test_make_calibration_has_the_schema_keys():
    d = calibration(reprojection_error_px=0.21)

    assert set(d) == {
        "schema", "deviceId", "width", "height", "fx", "fy", "cx", "cy", "distortion", "T_imu_cam",
        "timeOffsetS", "imu", "reprojectionErrorPx", "source", "createdAt",
    }  # fmt: skip
    assert d["schema"] == 1
    assert d["deviceId"] == "test-cam"
    assert (d["width"], d["height"]) == (752, 480)
    assert d["distortion"] == RADTAN
    assert d["imu"] == IMU
    assert d["reprojectionErrorPx"] == 0.21
    assert d["source"] == "unit test"
    assert d["createdAt"].startswith("20")


def test_reprojection_error_defaults_to_null():
    assert calibration()["reprojectionErrorPx"] is None


def test_make_calibration_output_is_plain_json():
    d = calibration(fx=np.float64(458.6), T_imu_cam=np.eye(4).tolist(), width=np.int64(752))

    assert json.loads(json.dumps(d)) == d
    validate(json.loads(json.dumps(d)))


def test_equidistant_model_takes_four_coefficients():
    d = calibration(distortion={"model": "equidistant", "k1": 0.1, "k2": 0.0, "k3": 0.0, "k4": 0.0})

    validate(d)


@pytest.mark.parametrize(
    "overrides, message",
    [
        (dict(device_id=""), "deviceId"),
        (dict(width=0), "width"),
        (dict(height=-480), "height"),
        (dict(fx=0.0), "fx"),
        (dict(fy=-1.0), "fy"),
        (dict(cx=math.nan), "cx"),
        (dict(distortion={"model": "fisheye", "k1": 0.0}), "distortion"),
        (dict(distortion={"model": "radtan", "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0}), "k3"),
        (dict(distortion={"model": "equidistant", "k1": 0.0, "k2": 0.0, "k3": 0.0}), "k4"),
        (dict(T_imu_cam=IDENTITY[:3]), "T_imu_cam"),
        (dict(T_imu_cam=[row[:3] for row in IDENTITY]), "T_imu_cam"),
        (dict(T_imu_cam=[*IDENTITY[:3], [0.0, 0.0, 0.5, 1.0]]), "T_imu_cam"),  # bottom row
        (dict(T_imu_cam=[[2.0, 0.0, 0.0, 0.0], *IDENTITY[1:]]), "T_imu_cam"),  # scaled, not a rotation
        (dict(T_imu_cam=[[-1.0, 0.0, 0.0, 0.0], *IDENTITY[1:]]), "T_imu_cam"),  # a mirror
        (dict(time_offset_s=math.inf), "timeOffsetS"),
        (dict(imu_noise={**IMU, "rateHz": 0}), "rateHz"),
        (dict(imu_noise={**IMU, "gyroNoiseDensity": -1.0}), "gyroNoiseDensity"),
        (dict(imu_noise={**IMU, "isDefault": 1}), "isDefault"),
        (dict(imu_noise={k: v for k, v in IMU.items() if k != "accelRandomWalk"}), "accelRandomWalk"),
        (dict(reprojection_error_px=-0.1), "reprojectionErrorPx"),
        (dict(source=""), "source"),
    ],
)  # fmt: skip
def test_make_calibration_refuses_what_validate_would(overrides, message):
    with pytest.raises(ValueError, match=message):
        calibration(**overrides)


def test_validate_names_the_missing_key():
    d = calibration()
    del d["imu"]

    with pytest.raises(ValueError, match="imu"):
        validate(d)


def test_validate_rejects_other_schema_versions_and_non_objects():
    d = calibration()
    d["schema"] = 2
    with pytest.raises(ValueError, match="schema"):
        validate(d)
    with pytest.raises(ValueError):
        validate([])


def test_validate_rejects_a_bad_timestamp():
    d = calibration()
    d["createdAt"] = "yesterday"

    with pytest.raises(ValueError, match="createdAt"):
        validate(d)


# The phone's Kotlin parser is stricter than a bare 1 == 1.0 == True: it wants an Int.
@pytest.mark.parametrize("schema", [1.0, True, "1", None])
def test_validate_wants_the_integer_one_as_schema(schema):
    d = calibration()
    d["schema"] = schema

    with pytest.raises(ValueError, match="schema"):
        validate(d)


@pytest.mark.parametrize("rate", [400.0, 400.5, True, "400", 2**31, 10**400])
def test_validate_wants_a_whole_int_imu_rate(rate):
    with pytest.raises(ValueError, match="rateHz"):
        calibration(imu_noise={**IMU, "rateHz": rate})


@pytest.mark.parametrize("key", ["width", "height"])
def test_validate_refuses_a_size_the_phone_cannot_hold_in_an_int(key):
    with pytest.raises(ValueError, match=key):
        calibration(**{key: 2**31})


@pytest.mark.parametrize(
    "created_at",
    [
        "2026-10-30T12:00:00+00:00",
        "2026-10-30T12:00:00Z",
        "2026-10-30T12:00:00-05:30",
        "2026-10-30T12:00:00.123456+01:00",
        "2026-10-30T12:00:00.5Z",
    ],
)
def test_validate_accepts_the_iso_times_java_time_reads(created_at):
    d = calibration()
    d["createdAt"] = created_at

    validate(d)


# Python's fromisoformat takes many forms that java.time's OffsetDateTime.parse refuses, or that
# carry no offset; only the form make_calibration writes (or the same with Z) may pass.
@pytest.mark.parametrize(
    "created_at",
    [
        "2026-10-30",  # a date only: the phone's parser takes it, this tool's files never have it
        "2026-10-30T12:00:00",  # no offset
        "2026-10-30 12:00:00+00:00",  # a space for the T
        "2026-10-30t12:00:00+00:00",
        "20261030T120000+0000",  # basic format
        "2026-10-30T12:00:00+0000",  # offset without a colon
        "2026-10-30T12:00:00+00",  # offset of hours only
        "2026-10-30T12:00+00:00",  # no seconds
        "2026-10-30T12:00:00,5Z",  # comma as the decimal sign
        "2026-10-30T12:00:00.Z",
        "2026-10-30T12:00:00.1234567890Z",  # more digits than java.time reads
        "2026-W44-5T12:00:00Z",  # week date
        "2026-10-30T24:00:00Z",
        "2026-13-30T12:00:00Z",
        "2026-10-30T12:00:00+19:00",  # beyond java's +-18:00
        "2026-10-30T12:00:00-00:00",
        " 2026-10-30T12:00:00Z",
        "2026-10-30T12:00:00Z\n",
        "",
        None,
        20261030,
    ],
)
def test_validate_wants_the_iso_form_make_calibration_writes(created_at):
    d = calibration()
    d["createdAt"] = created_at

    with pytest.raises(ValueError, match="createdAt"):
        validate(d)


def test_make_calibration_writes_a_time_validate_accepts():
    created_at = calibration()["createdAt"]

    assert created_at.endswith("+00:00") and "T" in created_at


def test_the_kotlin_fixture_validates():
    validate(json.loads(KOTLIN_FIXTURE.read_text()))


def test_validate_accepts_extra_keys_for_later_tools():
    d = calibration()
    d["translationEstimated"] = False

    validate(d)


def test_validate_does_not_change_its_argument():
    d = calibration()
    before = copy.deepcopy(d)

    validate(d)

    assert d == before


def test_intrinsics_message_carries_the_radtan_coefficients():
    msg = intrinsics_message(calibration())

    assert msg == CameraIntrinsics(458.6, 457.3, 367.2, 248.4, (-0.28, 0.07, 0.0002, 0.00002, 0.0))


def test_intrinsics_message_refuses_equidistant():
    d = calibration(distortion={"model": "equidistant", "k1": 0.0, "k2": 0.0, "k3": 0.0, "k4": 0.0})

    with pytest.raises(ValueError, match="radtan"):
        intrinsics_message(d)
