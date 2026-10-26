import json
import struct

import numpy as np
import pytest
from PIL import Image

from evaluate import main, sample_prediction

# What the app's PAD framing gives for a 640 x 480 frame.
PAD_640 = {"scale": 0.7, "tx": 0.0, "ty": 56.0, "valid": [0, 56, 448, 392]}


def coded_map() -> np.ndarray:
    """A 448 x 448 map whose value says where it was read: row * 1000 + column + 1."""
    rows, cols = np.mgrid[0:448, 0:448]
    return (rows * 1000 + cols + 1).astype(np.float32)


def test_sample_pad_corners():
    sampled = sample_prediction(coded_map(), PAD_640, image_size=(640, 480), kinect_size=(640, 480))

    assert sampled.shape == (480, 640)
    assert sampled[0, 0] == 56 * 1000 + 0 + 1  # (0.35 - 0.5, 0.35 + 55.5) rounds to column 0, row 56
    assert sampled[479, 639] == 391 * 1000 + 447 + 1  # (447.15, 391.15)
    assert sampled[240, 320] == 224 * 1000 + 224 + 1  # (223.85, 223.85)


def test_sample_small_frame_maps_through_its_own_pixels():
    # A 320 x 240 frame padded to 448 covers the same model pixels as a 640 x 480 one.
    pad_320 = {"scale": 1.4, "tx": 0, "ty": 56, "valid": [0, 56, 448, 392]}

    sampled = sample_prediction(coded_map(), pad_320, image_size=(320, 240), kinect_size=(640, 480))

    np.testing.assert_array_equal(
        sampled, sample_prediction(coded_map(), PAD_640, image_size=(640, 480), kinect_size=(640, 480))
    )


def test_sample_outside_valid_is_zero():
    # A centred 480 x 480 crop: the left and right 80 Kinect columns fall outside the model image.
    crop = {"scale": 448 / 480, "tx": -80 * 448 / 480, "ty": 0.0, "valid": [0, 0, 448, 448]}

    sampled = sample_prediction(coded_map(), crop, image_size=(640, 480), kinect_size=(640, 480))

    assert np.all(sampled[:, :79] == 0) and np.all(sampled[:, 561:] == 0)
    assert sampled[240, 320] == 224 * 1000 + 224 + 1
    assert np.all(sampled[:, 81:559] > 0)


def write_ply(path, points):
    header = (
        "ply\nformat binary_little_endian 1.0\nelement vertex {n}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property float nx\nproperty float ny\nproperty float nz\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
    ).format(n=len(points))
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        for p in points:
            f.write(struct.pack("<ffffffBBB", *p, 0.0, 0.0, 1.0, 128, 128, 128))


def test_evaluate_end_to_end(tmp_path):
    """A 4 x 3 Kinect image at 2 m, one keyframe that read 2.2 m and was scaled by 1 / 1.1."""
    tum = tmp_path / "tum"
    (tum / "depth").mkdir(parents=True)
    Image.fromarray(np.full((3, 4), 10000, dtype=np.uint16)).save(tum / "depth" / "100.010000.png")
    (tum / "depth.txt").write_text("100.010000 depth/100.010000.png\n")
    (tum / "rgb.txt").write_text("100.000000 rgb/100.000000.png\n")
    (tum / "groundtruth.txt").write_text("100.0 0 0 0 0 0 0 1\n100.02 0 0 0 0 0 0 1\n")
    stream_json = tmp_path / "x.stream.json"
    stream_json.write_text(json.dumps({"t0": 99.0, "width": 4, "height": 3, "drift": None}))
    # The keyframe at t0 + 1.0 s; the depth image is 10 ms later.
    depth_dir = tmp_path / "room-depth"
    depth_dir.mkdir()
    np.full((448, 448), 2.2, dtype="<f4").tofile(depth_dir / "1000000.f32")
    framing = {"scale": 112, "tx": 0, "ty": 56, "valid": [0, 56, 448, 392]}  # org.json writes whole numbers as ints
    (depth_dir / "frames.json").write_text(json.dumps(
        [{"t_us": 1000000, "scale_applied": 1 / 1.1, "framing": framing, "fx": 1, "fy": 1, "cx": 1, "cy": 1}]
    ))
    sidecar = tmp_path / "room.json"
    sidecar.write_text(json.dumps({
        "keyframes": [
            {"t_us": 1000000, "scale_applied": 1, "per_keyframe_scale": None,
             "timings_ms": {"depth": 2000, "align": 10, "fuse": 5, "extract": 3}},
            {"t_us": 2000000, "scale_applied": 1.1, "per_keyframe_scale": 1.2,
             "timings_ms": {"depth": 2200, "align": 30, "fuse": 7, "extract": 5}},
        ],
        "skipped_candidates": 4,
        "points": 1,
    }))
    model = tmp_path / "room.ply"
    # With FR3's intrinsics the tiny image's pixels sit near (-1.19, -0.915, 2.0).
    write_ply(model, [(-1.19, -0.915, 2.0)])

    assert main(["--tum", str(tum), "--model", str(model), "--stream-json", str(stream_json),
                 "--sidecar", str(sidecar), "--depth-dir", str(depth_dir)]) == 0

    result = json.loads((tmp_path / "room.eval.json").read_text())
    assert result["accuracy"]["points_used"] == 1
    assert result["accuracy"]["median_m"] < 0.01
    assert result["keyframes"]["fused"] == 2
    assert result["keyframes"]["skipped"] == 4
    assert result["keyframes"]["mean_timings_ms"] == {"depth": 2100, "align": 20, "fuse": 6, "extract": 4}
    assert result["depth"]["frames"] == 1
    assert result["depth"]["raw"]["abs_rel"] == pytest.approx(0.1, abs=1e-6)
    assert result["depth"]["aligned"]["abs_rel"] == pytest.approx(0.0, abs=1e-6)
    assert result["depth"]["aligned"]["delta1"] == pytest.approx(1.0)
    assert result["depth"]["raw"]["n"] == 12
    assert result["depth"]["raw"]["pooled_median_ratio"] == pytest.approx(2.0 / 2.2, rel=1e-6)
    assert result["depth"]["aligned"]["pooled_median_ratio"] == pytest.approx(1.0, rel=1e-6)
