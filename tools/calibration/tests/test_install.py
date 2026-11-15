import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

from calibrate import main

INSTALL = Path(__file__).resolve().parents[1] / "install.sh"
DIR = "/sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/calibration"
PIXEL = "45221JEKB01860"

# A stand-in for adb that records its arguments and answers `shell stat` with $STUB_SIZE.
STUB_ADB = """#!/usr/bin/env bash
echo "$@" >> "$STUB_LOG"
if [ "$3" = shell ] && [ "$4" = stat ]; then echo "${STUB_SIZE}"; fi
if [ -n "${STUB_FAIL:-}" ] && [ "$3" = "$STUB_FAIL" ]; then exit 1; fi
exit 0
"""


@pytest.fixture
def calibration(tmp_path):
    intrinsics = tmp_path / "intrinsics.json"
    intrinsics.write_text(json.dumps({
        "kind": "calibrate-intrinsics", "deviceId": "glasses-1", "width": 640, "height": 480,
        "fx": 458.65, "fy": 457.3, "cx": 320.5, "cy": 240.25,
        "distortion": {"model": "radtan", "k1": -0.28, "k2": 0.07, "p1": 0.0002, "p2": 0.00002, "k3": 0.0},
        "reprojectionErrorPx": 0.21, "framesUsed": 48, "squareMm": 30.0,
        "T_imu_cam": [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        "timeOffsetS": 0.0123, "translationEstimated": False, "imuRateHz": 400, "input": "run-1/stream.bin",
    }))  # fmt: skip
    out = tmp_path / "whatever-name.json"
    assert main(["combine", "--intrinsics", str(intrinsics), "--out", str(out)]) == 0
    return out


@pytest.fixture
def adb(tmp_path):
    path = tmp_path / "adb"
    path.write_text(STUB_ADB)
    path.chmod(0o755)
    return path


def install(args, adb, tmp_path, size=None, **env):
    log = tmp_path / "adb.log"
    log.write_text("")
    environment = {k: v for k, v in os.environ.items() if k != "ADB_SERIAL"}
    environment.update(
        ADB=str(adb),
        PYTHON=sys.executable,
        STUB_LOG=str(log),
        STUB_SIZE=str(size if size is not None else ""),
        **env,
    )
    result = subprocess.run(
        ["bash", str(INSTALL), *map(str, args)], capture_output=True, text=True, env=environment
    )
    return result, log.read_text().splitlines()


def test_creates_the_folder_pushes_under_the_phones_name_and_verifies(calibration, adb, tmp_path):
    size = calibration.stat().st_size

    result, calls = install([calibration], adb, tmp_path, size=size)

    assert result.returncode == 0, result.stderr
    remote = f"{DIR}/glasses-1_640x480.json"  # from the JSON, not from the local file's name
    assert calls == [
        f"-s {PIXEL} shell mkdir -p {DIR}",
        f"-s {PIXEL} push {calibration} {remote}",
        f"-s {PIXEL} shell ls -l {remote}",
        f"-s {PIXEL} shell stat -c %s {remote}",
    ]
    assert "Installed glasses-1_640x480.json" in result.stdout


def test_a_size_mismatch_after_the_push_fails(calibration, adb, tmp_path):
    result, _ = install([calibration], adb, tmp_path, size=calibration.stat().st_size + 1)

    assert result.returncode == 1
    assert "did not complete" in result.stderr


def test_a_failing_adb_step_stops_the_script(calibration, adb, tmp_path):
    result, calls = install([calibration], adb, tmp_path, size=calibration.stat().st_size, STUB_FAIL="push")

    assert result.returncode != 0
    assert not any("stat" in c for c in calls)


def test_a_different_phone_can_be_chosen(calibration, adb, tmp_path):
    result, calls = install([calibration], adb, tmp_path, size=calibration.stat().st_size, ADB_SERIAL="OTHER123")

    assert result.returncode == 0
    assert all(c.startswith("-s OTHER123 ") for c in calls)


def test_an_invalid_calibration_is_not_pushed(tmp_path, adb):
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps({"schema": 1}))

    result, calls = install([bad], adb, tmp_path)

    assert result.returncode != 0
    assert calls == []
    assert "error" in result.stderr


def test_a_device_id_with_characters_unsafe_for_the_phones_shell_is_not_pushed(calibration, adb, tmp_path):
    d = json.loads(calibration.read_text())
    d["deviceId"] = "bad id; rm -rf"
    calibration.write_text(json.dumps(d))

    result, calls = install([calibration], adb, tmp_path)

    assert result.returncode == 1
    assert calls == []
    assert "not safe" in result.stderr


def test_usage_errors(adb, tmp_path):
    assert install([], adb, tmp_path)[0].returncode == 2
    result, calls = install([tmp_path / "missing.json"], adb, tmp_path)
    assert result.returncode == 2 and "No such file" in result.stderr and calls == []
