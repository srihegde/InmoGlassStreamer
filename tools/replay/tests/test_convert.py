import json
import math
import shutil
from pathlib import Path

import pytest
from PIL import Image

from convert_tum import convert, main
from streamwire import (
    TRACKING_GOOD,
    TRACKING_LOST,
    CameraIntrinsics,
    CameraPose,
    CodecConfig,
    Config,
    Frame,
    SessionInfo,
    read_messages,
)

FIXTURE = Path(__file__).parent / "fixtures" / "tum_mini"


def make_sequence(tmp_path):
    """A copy of the fixture with real 64x48 images for its three RGB entries."""
    root = tmp_path / "rgbd_dataset_mini"
    shutil.copytree(FIXTURE, root)
    (root / "rgb").mkdir()
    for i, line in enumerate(line for line in (root / "rgb.txt").read_text().splitlines() if line[0] != "#"):
        Image.new("RGB", (64, 48), (40 * i, 90, 200)).save(root / line.split()[1])
    return root


def read_all(path):
    with open(path, "rb") as f:
        return list(read_messages(f))


def timestamp(msg):
    return msg.t_us if isinstance(msg, CameraPose) else msg.pts_us


def test_convert_mini_sequence(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"

    assert main([str(root), str(out), "--width", "64", "--height", "48", "--bitrate", "200000"]) == 0

    msgs = read_all(out)
    config, intrinsics, session, codec = msgs[:4]
    assert config == Config(64, 48, 0)
    assert isinstance(intrinsics, CameraIntrinsics)
    assert intrinsics.fx == pytest.approx(53.54, rel=1e-6)  # 535.4 at 64 / 640
    assert intrinsics.cx == pytest.approx(31.56, rel=1e-6)  # (320.1 + 0.5) * 0.1 - 0.5
    assert intrinsics.cy == pytest.approx(24.31, rel=1e-6)  # (247.6 + 0.5) * 0.1 - 0.5
    assert isinstance(session, SessionInfo)
    assert session.description == "TUM mini"
    assert isinstance(codec, CodecConfig)

    frames = [m for m in msgs if isinstance(m, Frame)]
    poses = [m for m in msgs if isinstance(m, CameraPose)]
    assert [f.pts_us for f in frames] == [0, 33000, 66000]
    assert frames[0].is_keyframe
    # Three of the five ground-truth lines fall in [t0 - 0.1, t_last + 0.1].
    assert [p.t_us for p in poses] == [-50000, 33000, 100000]
    stamps = [timestamp(m) for m in msgs[4:]]
    assert stamps == sorted(stamps)
    # A pose goes before the frame with the same timestamp.
    kinds_at_33000 = [type(m) for m in msgs[4:] if timestamp(m) == 33000]
    assert kinds_at_33000 == [CameraPose, Frame]


def test_writes_sidecar(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"

    main([str(root), str(out), "--width", "64", "--height", "48", "--bitrate", "200000"])

    assert json.loads(Path(f"{out}.json").read_text()) == {
        "t0": 1000.0,
        "sequence": str(root),
        "width": 64,
        "height": 48,
        "fps": 30.0,
        "bitrate": 200000,
        "drift": None,
    }


def test_no_poses_flag(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"

    main([str(root), str(out), "--width", "64", "--height", "48", "--bitrate", "200000", "--no-poses"])

    msgs = read_all(out)
    assert not any(isinstance(m, (CameraIntrinsics, CameraPose)) for m in msgs)
    assert sum(isinstance(m, Frame) for m in msgs) == 3


def test_convert_returns_counts(tmp_path):
    root = make_sequence(tmp_path)

    frames, poses = convert(root, tmp_path / "mini.stream", width=64, height=48, fps=30, bitrate=200_000)

    assert (frames, poses) == (3, 3)


def test_drift_options_change_poses_and_fill_sidecar(tmp_path):
    root = make_sequence(tmp_path)
    plain, drifted = tmp_path / "plain.stream", tmp_path / "drift.stream"
    size = ["--width", "64", "--height", "48", "--bitrate", "200000"]
    main([str(root), str(plain), *size])

    main([str(root), str(drifted), *size, "--drift-percent", "50", "--yaw-drift-deg-per-m", "0.5",
          "--dropout-every-s", "0.1", "--dropout-length-s", "0.06", "--seed", "3"])

    assert json.loads(Path(f"{drifted}.json").read_text())["drift"] == {
        "drift_percent": 50.0,
        "yaw_drift_deg_per_m": 0.5,
        "dropout_every_s": 0.1,
        "dropout_length_s": 0.06,
        "seed": 3,
    }
    before = [m for m in read_all(plain) if isinstance(m, CameraPose)]
    after = [m for m in read_all(drifted) if isinstance(m, CameraPose)]
    assert [p.t_us for p in after] == [p.t_us for p in before]
    # The window [0.05, 0.11) s holds only the pose at 0.1 s.
    assert [p.tracking for p in after] == [TRACKING_GOOD, TRACKING_GOOD, TRACKING_LOST]
    assert after[0].position == pytest.approx(before[0].position, abs=1e-6)
    # 50% of the 0.0315 m travelled by the last pose; the 0.5 degrees per metre turn adds micrometres.
    end_error = math.dist(after[2].position, before[2].position)
    assert end_error == pytest.approx(0.5 * (math.sqrt(2) + math.sqrt(3)) * 0.01, abs=1e-4)
