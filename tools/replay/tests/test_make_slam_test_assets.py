import shutil
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from make_slam_test_assets import full_size_settings, main

FIXTURE = Path(__file__).parent / "fixtures" / "euroc_mini"
FRAME_NS = [1403715273262142976, 1403715273312143104, 1403715273362142976]

SETTINGS = """%YAML:1.0
File.version: "1.0"
Camera.width: 752
Camera.height: 480

Camera.newWidth: 600
Camera.newHeight: 350

Camera.fps: 20
"""


def make_sequence(tmp_path):
    """A copy of the fixture with grayscale images for its three cam0 entries, and a settings file."""
    root = tmp_path / "V1_mini"
    shutil.copytree(FIXTURE, root)
    (root / "mav0" / "cam0" / "data").mkdir()
    for i, t in enumerate(FRAME_NS):
        pixels = np.tile(np.arange(64, dtype=np.uint8) * 3 + 20 * i, (48, 1))
        Image.fromarray(pixels, mode="L").save(root / "mav0" / "cam0" / "data" / f"{t}.png", compress_level=0)
    settings = tmp_path / "EuRoC.yaml"
    settings.write_text(SETTINGS)
    return root, settings


def test_writes_the_segment_frames_imu_and_full_size_settings(tmp_path):
    root, settings = make_sequence(tmp_path)
    out = tmp_path / "assets"
    # From 50 ms after the first frame, for 0.1 s: the second and third frames.
    assert main([str(root), "--start", "0.05", "--seconds", "0.1", "--out", str(out), "--settings", str(settings)]) == 0

    frames = sorted(p.name for p in (out / "frames").iterdir())
    assert frames == [f"{t}.png" for t in FRAME_NS[1:]]
    for t in FRAME_NS[1:]:
        # Re-encoded, but the pixels are the same.
        original = np.asarray(Image.open(root / "mav0" / "cam0" / "data" / f"{t}.png"))
        written = Image.open(out / "frames" / f"{t}.png")
        assert written.mode == "L"
        assert np.array_equal(np.asarray(written), original)

    rows = [line.split(",") for line in (out / "imu.csv").read_text().splitlines() if not line.startswith("#")]
    times = [int(row[0]) for row in rows]
    # 0.1 s before the first frame of the segment (so from the sequence's start here) to its last frame.
    assert times[0] == FRAME_NS[0]
    assert times[-1] == FRAME_NS[2]
    assert all(len(row) == 7 for row in rows)
    assert rows[0][1:] == ["0.0000", "0.0000", "0.5000", "9.0000", "0.1000", "-3.5000"]

    written_settings = (out / "settings.yaml").read_text()
    assert "Camera.newWidth" not in written_settings
    assert "Camera.newHeight" not in written_settings
    assert "Camera.width: 752" in written_settings
    assert "Camera.fps: 20" in written_settings


def test_empties_the_output_first(tmp_path):
    root, settings = make_sequence(tmp_path)
    out = tmp_path / "assets"
    (out / "frames").mkdir(parents=True)
    (out / "frames" / "stale.png").write_bytes(b"old")
    assert main([str(root), "--start", "0", "--seconds", "0.05", "--out", str(out), "--settings", str(settings)]) == 0
    assert sorted(p.name for p in (out / "frames").iterdir()) == [f"{FRAME_NS[0]}.png"]


def test_a_non_empty_output_that_isnt_an_earlier_segment_is_refused(tmp_path, capsys):
    root, settings = make_sequence(tmp_path)
    out = tmp_path / "somewhere"
    out.mkdir()
    (out / "notes.txt").write_text("keep me")
    assert main([str(root), "--start", "0", "--seconds", "0.05", "--out", str(out), "--settings", str(settings)]) == 1
    assert "frames" in capsys.readouterr().err
    assert (out / "notes.txt").read_text() == "keep me"
    # An empty folder is fine.
    empty = tmp_path / "empty"
    empty.mkdir()
    assert main([str(root), "--start", "0", "--seconds", "0.05", "--out", str(empty), "--settings", str(settings)]) == 0


def test_a_segment_without_frames_fails(tmp_path, capsys):
    root, settings = make_sequence(tmp_path)
    assert main([str(root), "--start", "10", "--seconds", "1", "--out", str(tmp_path / "a"), "--settings", str(settings)]) == 1
    assert "No frames" in capsys.readouterr().err


def test_settings_without_the_resize_keys_are_refused():
    with pytest.raises(ValueError, match="Camera.newWidth"):
        full_size_settings("Camera.width: 752\nCamera.height: 480\n")
