from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from streamwire import CameraIntrinsics
from tum import (
    estimate_up,
    load_sequence,
    scale_intrinsics,
    to_relative_us,
    tum_quaternion_to_wxyz,
)

FIXTURE = Path(__file__).parent / "fixtures" / "tum_mini"


def test_load_mini_sequence():
    seq = load_sequence(FIXTURE)

    assert seq.root == FIXTURE
    assert len(seq.rgb) == 3
    assert len(seq.depth) == 3
    assert len(seq.groundtruth) == 5
    assert seq.rgb[0] == (1000.0, FIXTURE / "rgb/1000.000000.png")
    assert seq.depth[2] == (1000.071, FIXTURE / "depth/1000.071000.png")
    t, position, quaternion = seq.groundtruth[2]
    assert t == pytest.approx(1000.033)
    np.testing.assert_allclose(position, [0.02, 0.01, 0.0])
    np.testing.assert_allclose(quaternion, [1.0, 0.0, 0.0, 0.0])


def test_quaternion_reorder():
    assert tum_quaternion_to_wxyz(1, 2, 3, 4) == (4, 1, 2, 3)


def test_load_converts_quaternion_to_wxyz(tmp_path):
    (tmp_path / "rgb.txt").write_text("")
    (tmp_path / "depth.txt").write_text("")
    (tmp_path / "groundtruth.txt").write_text("1.0 0 0 0 0.1 0.2 0.3 0.9\n")

    _, _, quaternion = load_sequence(tmp_path).groundtruth[0]

    np.testing.assert_allclose(quaternion, [0.9, 0.1, 0.2, 0.3])


def test_estimate_up():
    # A camera's y axis points down. Rolling about x by -90 degrees turns +y into -z, so that
    # camera's -y axis is world +z, while the identity camera's -y axis is world -y.
    up_cameras = [Rotation.from_euler("x", angle, degrees=True) for angle in (-90, -90)]
    quaternions = [(q[3], q[0], q[1], q[2]) for q in (r.as_quat() for r in up_cameras)]

    np.testing.assert_allclose(estimate_up(quaternions), [0, 0, 1], atol=1e-6)


def test_estimate_up_averages_and_normalises():
    identity = (1.0, 0.0, 0.0, 0.0)  # -y axis is (0, -1, 0)
    roll = Rotation.from_euler("x", -90, degrees=True).as_quat()  # -y axis is (0, 0, 1)
    up = estimate_up([identity, (roll[3], roll[0], roll[1], roll[2])])

    np.testing.assert_allclose(up, [0, -np.sqrt(0.5), np.sqrt(0.5)], atol=1e-6)
    assert np.linalg.norm(up) == pytest.approx(1.0)


def test_scale_intrinsics_halves():
    scaled = scale_intrinsics(CameraIntrinsics(535.4, 539.2, 320.1, 247.6), 0.5, 0.5)

    assert scaled.fx == pytest.approx(267.7)
    assert scaled.fy == pytest.approx(269.6)
    assert scaled.cx == pytest.approx(159.8)
    assert scaled.cy == pytest.approx(123.55)
    assert scaled.distortion is None


def test_to_relative_us():
    assert to_relative_us(1000.033, 1000.0) == 33000
    assert to_relative_us(999.95, 1000.0) == -50000
    assert isinstance(to_relative_us(1000.0, 1000.0), int)
