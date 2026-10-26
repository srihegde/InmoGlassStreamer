import struct

import numpy as np
import pytest
from PIL import Image
from scipy.spatial.transform import Rotation

from metrics import (
    accuracy_completeness,
    depth_errors,
    depth_ratios,
    load_ply,
    reference_cloud,
    voxel_downsample,
)
from streamwire import CameraIntrinsics
from tum import load_sequence

PLY_HEADER = """ply
format binary_little_endian 1.0
comment InmoGlassStreamer room model (metres, world frame of the input poses)
element vertex {n}
property float x
property float y
property float z
property float nx
property float ny
property float nz
property uchar red
property uchar green
property uchar blue
end_header
"""


def plane(size_m=1.0, step_m=0.01, z=0.0) -> np.ndarray:
    """A square grid of points in the plane at height [z]."""
    ticks = np.arange(0.0, size_m + step_m / 2, step_m)
    x, y = np.meshgrid(ticks, ticks)
    return np.column_stack([x.ravel(), y.ravel(), np.full(x.size, z)])


def write_depth_sequence(root, depth_value, groundtruth_lines, size=(4, 3)):
    """A one-image TUM sequence: depth/1.000000.png filled with [depth_value], at t = 1.0."""
    (root / "depth").mkdir(parents=True)
    Image.fromarray(np.full((size[1], size[0]), depth_value, dtype=np.uint16)).save(root / "depth" / "1.000000.png")
    (root / "depth.txt").write_text("# depth maps\n1.000000 depth/1.000000.png\n")
    (root / "rgb.txt").write_text("")
    (root / "groundtruth.txt").write_text("".join(line + "\n" for line in groundtruth_lines))
    return load_sequence(root)


# The principal point at the middle of the 4 x 3 image, with FR3's focal lengths.
CENTRED = CameraIntrinsics(535.4, 539.2, 1.5, 1.0)


def test_load_ply_reads_binary_vertices(tmp_path):
    path = tmp_path / "room.ply"
    vertices = [(1.5, -2.0, 3.0, 0.0, 0.0, -1.0, 10, 20, 30), (0.25, 0.5, -0.75, 1.0, 0.0, 0.0, 200, 100, 0)]
    with open(path, "wb") as f:
        f.write(PLY_HEADER.format(n=len(vertices)).encode("ascii"))
        for v in vertices:
            f.write(struct.pack("<ffffffBBB", *v))

    xyz, rgb = load_ply(path)

    assert xyz.dtype == np.float64 and rgb.dtype == np.uint8
    np.testing.assert_array_equal(xyz, [[1.5, -2.0, 3.0], [0.25, 0.5, -0.75]])
    np.testing.assert_array_equal(rgb, [[10, 20, 30], [200, 100, 0]])


def test_identical_clouds():
    ref = plane()

    result = accuracy_completeness(ref.copy(), ref)

    assert result["median_m"] == pytest.approx(0.0, abs=1e-12)
    assert result["p90_m"] == pytest.approx(0.0, abs=1e-12)
    assert result["completeness"] == pytest.approx(1.0)


def test_shift_3cm():
    ref = plane()

    result = accuracy_completeness(ref + [0.0, 0.0, 0.03], ref)

    assert result["median_m"] == pytest.approx(0.03, abs=0.002)
    assert result["completeness"] == pytest.approx(1.0)


def test_half_missing():
    # Two patches 1 m apart; ours has only the first, so no reference point near the cut is covered.
    first = plane(size_m=0.5)
    ref = np.vstack([first, first + [1.5, 0.0, 0.0]])

    result = accuracy_completeness(first.copy(), ref)

    assert result["completeness"] == pytest.approx(0.5, abs=0.02)
    assert result["median_m"] == pytest.approx(0.0, abs=1e-12)


def test_points_outside_reference_box_ignored():
    ref = plane()
    far = np.array([[5.0, 5.0, 5.0], [-3.0, 0.5, 0.0], [0.5, 0.5, 0.2]])  # all beyond the 10 cm margin

    result = accuracy_completeness(np.vstack([ref, far]), ref)

    assert result["median_m"] == pytest.approx(0.0, abs=1e-12)
    assert result["p90_m"] == pytest.approx(0.0, abs=1e-12)
    assert result["completeness"] == pytest.approx(1.0)
    assert result["points_used"] == len(ref)


def test_points_inside_margin_count():
    ref = plane()
    near = np.array([[0.5, 0.5, 0.08]] * 2000)  # 8 cm off the plane, inside the 10 cm margin

    result = accuracy_completeness(np.vstack([ref, near]), ref)

    assert result["points_used"] == len(ref) + 2000
    assert result["p90_m"] == pytest.approx(0.08)  # 2000 of 12201 points are 8 cm away


def test_depth_errors_ten_percent():
    gt = np.array([[0.5, 1.0, 2.0], [3.0, 3.9, 0.0]])
    pred = gt * 1.1

    result = depth_errors(pred, gt)

    assert result["abs_rel"] == pytest.approx(0.1)
    assert result["delta1"] == pytest.approx(1.0)
    assert result["n"] == 5  # the 0.0 Kinect pixel has no depth


def test_depth_errors_mask():
    gt = np.array([0.2, 1.0, 4.5, 2.0, 2.0])
    pred = np.array([1.0, 2.0, 1.0, 0.0, 2.0])  # only 1.0 m and the last 2.0 m count

    result = depth_errors(pred, gt)

    assert result["n"] == 2
    assert result["abs_rel"] == pytest.approx(0.5)  # (1.0 + 0.0) / 2
    assert result["delta1"] == pytest.approx(0.5)


def test_depth_ratios_use_the_same_pixels():
    gt = np.array([0.2, 1.0, 4.5, 2.0, 2.0])
    pred = np.array([1.0, 2.0, 1.0, 0.0, 2.0])

    np.testing.assert_allclose(depth_ratios(pred, gt), [0.5, 1.0])


def test_reference_cloud_backprojects(tmp_path):
    seq = write_depth_sequence(tmp_path, 10000, ["1.0 0 0 0 0 0 0 1"])

    cloud = reference_cloud(seq, voxel=1e-4, intrinsics=CENTRED)

    assert cloud.shape == (12, 3)
    np.testing.assert_allclose(cloud[:, 2], 2.0)
    # The pixel at (1, 1), half a pixel left of the principal point.
    distances = np.linalg.norm(cloud - [-0.5 * 2.0 / 535.4, 0.0, 2.0], axis=1)
    assert distances.min() < 1e-6


def test_reference_cloud_applies_interpolated_pose(tmp_path):
    # Halfway between two poses 20 ms apart: translation (1.1, 2, 3), turned 90 degrees about z.
    x, y, z, w = Rotation.from_euler("z", 90, degrees=True).as_quat()
    seq = write_depth_sequence(
        tmp_path, 10000, [f"0.99 1.0 2 3 {x} {y} {z} {w}", f"1.01 1.2 2 3 {x} {y} {z} {w}"]
    )

    cloud = reference_cloud(seq, voxel=1e-4, intrinsics=CENTRED)

    expected = np.array([1.1, 2.0, 3.0]) + Rotation.from_euler("z", 90, degrees=True).apply([-0.5 * 2.0 / 535.4, 0, 2])
    assert np.linalg.norm(cloud - expected, axis=1).min() < 1e-6


def test_reference_cloud_skips_depth_far_from_ground_truth(tmp_path):
    seq = write_depth_sequence(tmp_path, 10000, ["0.95 0 0 0 0 0 0 1", "1.05 0 0 0 0 0 0 1"])

    assert len(reference_cloud(seq, intrinsics=CENTRED)) == 0


def test_reference_cloud_depth_range(tmp_path):
    # 4.5 m is beyond the default 4.0 m and is dropped; with max_depth 5.0 it is kept.
    seq = write_depth_sequence(tmp_path, 22500, ["1.0 0 0 0 0 0 0 1"])

    assert len(reference_cloud(seq, intrinsics=CENTRED)) == 0
    assert len(reference_cloud(seq, max_depth=5.0, voxel=1e-4, intrinsics=CENTRED)) == 12


def test_voxel_downsample_merges_points_in_a_voxel():
    points = np.array([[0.001, 0.002, 0.003], [0.009, 0.008, 0.007], [0.015, 0.0, 0.0], [-0.001, 0.0, 0.0]])

    result = voxel_downsample(points, 0.01)

    expected = np.array([[0.005, 0.005, 0.005], [0.015, 0.0, 0.0], [-0.001, 0.0, 0.0]])
    assert len(result) == 3
    for e in expected:
        assert np.linalg.norm(result - e, axis=1).min() < 1e-12
