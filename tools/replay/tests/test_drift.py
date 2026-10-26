import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from drift import apply_drift, apply_dropouts
from streamwire import TRACKING_GOOD, TRACKING_LOST, CameraPose


def wxyz(rotation: Rotation) -> tuple[float, float, float, float]:
    x, y, z, w = rotation.as_quat()
    return (w, x, y, z)


def rotation_of(pose: CameraPose) -> Rotation:
    w, x, y, z = pose.quaternion_wxyz
    return Rotation.from_quat([x, y, z, w])


def straight_path(length_m: float, step_m: float = 0.1, direction=(1.0, 0.0, 0.0)) -> list[CameraPose]:
    """Poses every [step_m] along a straight line from (1, 2, 3), 0.1 s apart, all looking the same way."""
    d = np.asarray(direction) / np.linalg.norm(direction)
    q = wxyz(Rotation.from_euler("xyz", [10, 20, 30], degrees=True))
    count = round(length_m / step_m) + 1
    return [CameraPose(i * 100_000, tuple(np.array([1.0, 2.0, 3.0]) + i * step_m * d), q) for i in range(count)]


def test_zero_options_identity():
    rng = np.random.default_rng(1)
    poses = [
        CameraPose(i * 10_000, tuple(rng.normal(size=3)), wxyz(Rotation.random(random_state=i)))
        for i in range(20)
    ]

    drifted = apply_drift(poses, np.array([0.0, 0.0, 1.0]), 0.0, 0.0, seed=7)

    assert len(drifted) == len(poses)
    for before, after in zip(poses, drifted):
        assert after.t_us == before.t_us
        assert after.tracking == before.tracking
        np.testing.assert_allclose(after.position, before.position, atol=1e-12)
        # q and -q are the same rotation.
        assert abs(np.dot(after.quaternion_wxyz, before.quaternion_wxyz)) == pytest.approx(1.0)
    assert apply_dropouts(poses, 0.0, 0.0) == poses


def test_end_error_matches_percent():
    poses = straight_path(10.0)

    drifted = apply_drift(poses, np.array([0.0, 0.0, 1.0]), 1.0, 0.0, seed=7)

    np.testing.assert_allclose(drifted[0].position, poses[0].position, atol=1e-12)
    end_error = np.linalg.norm(np.subtract(drifted[-1].position, poses[-1].position))
    assert end_error == pytest.approx(0.10, abs=0.001)
    half_error = np.linalg.norm(np.subtract(drifted[50].position, poses[50].position))
    assert half_error == pytest.approx(0.05, abs=0.001)


def test_yaw_rotates_about_up():
    up = np.array([0.3, -0.9, 0.1]) / np.linalg.norm([0.3, -0.9, 0.1])
    poses = straight_path(2.0, direction=(1.0, 1.0, 0.0))
    p0 = np.array(poses[0].position)

    drifted = apply_drift(poses, up, 0.0, 10.0, seed=7)

    for i, (before, after) in enumerate(zip(poses, drifted)):
        s = i * 0.1
        offset_before = np.array(before.position) - p0
        offset_after = np.array(after.position) - p0
        # Turning about up keeps the height along up and the distance from the start.
        assert np.dot(offset_after, up) == pytest.approx(np.dot(offset_before, up), abs=1e-9)
        assert np.linalg.norm(offset_after) == pytest.approx(np.linalg.norm(offset_before), abs=1e-9)
        # The orientation turns by s x 10 degrees about up, on the world side.
        turn = rotation_of(after) * rotation_of(before).inv()
        np.testing.assert_allclose(turn.as_rotvec(), np.radians(10.0 * s) * up, atol=1e-9)
    # At the end (2 m) the offset has turned by 20 degrees.
    end_before = np.array(poses[-1].position) - p0
    end_after = np.array(drifted[-1].position) - p0
    np.testing.assert_allclose(end_after, Rotation.from_rotvec(np.radians(20.0) * up).apply(end_before), atol=1e-9)


def test_dropout_windows():
    times_s = [-0.05, 0.0, 9.5, 9.99, 10.0, 10.5, 10.99, 11.0, 29.9, 30.0, 30.5, 31.0, 50.5, 51.5]
    poses = [CameraPose(round(t * 1e6), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)) for t in times_s]

    result = apply_dropouts(poses, every_s=20.0, length_s=1.0)

    lost = {t for t, pose in zip(times_s, result) if pose.tracking == TRACKING_LOST}
    assert lost == {10.0, 10.5, 10.99, 30.0, 30.5, 50.5}
    assert all(pose.tracking == TRACKING_GOOD for t, pose in zip(times_s, result) if t not in lost)
    assert [(p.t_us, p.position, p.quaternion_wxyz) for p in result] == [
        (p.t_us, p.position, p.quaternion_wxyz) for p in poses
    ]
