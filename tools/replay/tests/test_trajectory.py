import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from trajectory import align_se3, associate, ate_rmse, load_euroc_groundtruth, load_tum, rpe, scale_factor


def random_path(n=200, seed=3) -> np.ndarray:
    """A wandering path of [n] positions, about a metre across."""
    steps = np.random.default_rng(seed).normal(scale=0.05, size=(n, 3))
    return np.cumsum(steps, axis=0)


def circle(radius_m: float, seconds: float, rate_hz: float, deg_per_s: float):
    """Times, positions and xyzw quaternions of a camera going round the world z axis at [radius_m],
    facing along its direction of travel."""
    t = np.arange(0.0, seconds, 1.0 / rate_hz)
    angle = np.radians(deg_per_s) * t
    p = np.column_stack([radius_m * np.cos(angle), radius_m * np.sin(angle), np.zeros_like(t)])
    q = Rotation.from_euler("z", (angle + np.pi / 2)[:, None]).as_quat()
    return t, p, q


def test_ate_zero_for_identical():
    p = random_path()

    assert ate_rmse(p, p) == pytest.approx(0.0, abs=1e-12)


def test_ate_after_rigid_transform_is_zero():
    p_gt = random_path()
    r = Rotation.from_euler("xyz", [20, -35, 110], degrees=True).as_matrix()
    t = np.array([1.5, -2.0, 0.3])
    # p_gt = r p_est + t, so the estimate is the ground truth seen from another frame.
    p_est = (p_gt - t) @ r

    r_found, t_found = align_se3(p_est, p_gt)

    np.testing.assert_allclose(r_found, r, atol=1e-9)
    np.testing.assert_allclose(t_found, t, atol=1e-9)
    assert ate_rmse(p_est, p_gt) == pytest.approx(0.0, abs=1e-9)


def test_scale_factor_detects_half_scale():
    p_gt = random_path()
    r = Rotation.from_euler("z", 75, degrees=True).as_matrix()
    p_est = 0.5 * p_gt @ r.T + np.array([3.0, 1.0, -1.0])

    assert scale_factor(p_est, p_gt) == pytest.approx(0.5, abs=1e-9)
    assert scale_factor(p_gt, p_gt) == pytest.approx(1.0, abs=1e-9)
    # A half-size estimate can't be aligned rigidly, so it has a large ATE.
    assert ate_rmse(p_est, p_gt) > 0.1


def test_rpe_translation_and_rotation():
    # The estimate goes round the same circle 2 degrees per second faster, so over every second it
    # turns 2 degrees too far and ends 2 r sin(1 degree) from where the ground truth's motion puts it.
    radius = 2.0
    t, p_gt, q_gt = circle(radius, seconds=30.0, rate_hz=10.0, deg_per_s=10.0)
    _, p_est, q_est = circle(radius, seconds=30.0, rate_hz=10.0, deg_per_s=12.0)

    errors = rpe(t, p_est, q_est, p_gt, q_gt, delta_s=1.0)

    assert errors["rot_rmse_deg"] == pytest.approx(2.0, abs=1e-6)
    assert errors["trans_rmse_m"] == pytest.approx(2 * radius * np.sin(np.radians(1.0)), abs=1e-6)
    assert errors["pairs"] == 290

    assert rpe(t, p_gt, q_gt, p_gt, q_gt)["trans_rmse_m"] == pytest.approx(0.0, abs=1e-9)


def test_associate_within_tolerance():
    t_est = np.array([0.0, 1.0, 2.0, 2.007, 4.0])
    t_gt = np.array([0.005, 1.03, 2.003, 2.03, 5.0])

    pairs = associate(t_est, t_gt, max_dt=0.02)

    # 1.0 and 4.0 have nothing within 20 ms. 2.0 and 2.007 both want 2.003: the nearer one gets it, and
    # 2.007 gets nothing because 2.03 is too far and no ground-truth sample is used twice.
    np.testing.assert_array_equal(pairs, [[0, 0], [2, 2]])
    assert associate(t_est, np.array([10.0]), max_dt=0.02).shape == (0, 2)


def test_load_tum_skips_comments(tmp_path):
    path = tmp_path / "est.txt"
    path.write_text("# t tx ty tz qx qy qz qw\n1.5 1 2 3 0 0 0 1\n\n2.5 4 5 6 0 0 1 0\n")

    t, p, q = load_tum(path)

    np.testing.assert_array_equal(t, [1.5, 2.5])
    np.testing.assert_array_equal(p, [[1, 2, 3], [4, 5, 6]])
    np.testing.assert_array_equal(q, [[0, 0, 0, 1], [0, 0, 1, 0]])


def test_load_euroc_groundtruth_converts_body_to_camera(tmp_path):
    # EuRoC's layout: mav0/state_groundtruth_estimate0/data.csv holds body poses (ns, xyz, quaternion
    # wxyz, then velocities and biases); mav0/cam0/sensor.yaml holds T_BS, cam0's pose in the body.
    mav0 = tmp_path / "mav0"
    (mav0 / "state_groundtruth_estimate0").mkdir(parents=True)
    (mav0 / "cam0").mkdir()
    body = Rotation.from_euler("z", 90, degrees=True)
    w, x, y, z = body.as_quat(scalar_first=True)
    (mav0 / "state_groundtruth_estimate0" / "data.csv").write_text(
        "#timestamp, p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z [], ...\n"
        f"1403715273262142976,1.0,2.0,3.0,{w},{x},{y},{z},0,0,0,0,0,0,0,0,0\n"
    )
    (mav0 / "cam0" / "sensor.yaml").write_text(
        "sensor_type: camera\n"
        "T_BS:\n  cols: 4\n  rows: 4\n"
        "  data: [0.0, -1.0, 0.0, 0.1,\n         1.0, 0.0, 0.0, 0.0,\n"
        "         0.0, 0.0, 1.0, 0.0,\n         0.0, 0.0, 0.0, 1.0]\n"
    )

    t, p, q = load_euroc_groundtruth(mav0 / "state_groundtruth_estimate0" / "data.csv")

    assert t[0] == pytest.approx(1403715273.262142976, abs=1e-6)
    # The camera sits 0.1 m along the body's x axis, which the body's 90-degree yaw turns onto world y.
    np.testing.assert_allclose(p[0], [1.0, 2.1, 3.0], atol=1e-12)
    camera = body * Rotation.from_euler("z", 90, degrees=True)
    assert abs(np.dot(q[0], camera.as_quat())) == pytest.approx(1.0)
