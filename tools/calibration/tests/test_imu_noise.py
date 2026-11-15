import numpy as np
import pytest

from calibration_json import IMU_KEYS, make_calibration
from calib_synth import ACCEL, GYRO, still_recording
from imu_noise import DEFAULT_IMU_NOISE, MIN_DURATION_S, allan, imu_noise

IDENTITY = np.eye(4).tolist()


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_gyro_noise_density_and_random_walk_are_recovered_within_30_percent(seed):
    times, samples = still_recording(**GYRO, seed=seed)

    result = allan(times, samples)

    assert result["noiseDensity"] == pytest.approx(GYRO["white_density"], rel=0.3)
    assert result["randomWalk"] == pytest.approx(GYRO["walk_density"], rel=0.3)


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_accelerometer_figures_are_recovered_through_gravity(seed):
    times, samples = still_recording(**ACCEL, offset=(0.3, -0.2, 9.81), seed=seed)

    result = allan(times, samples)

    assert result["noiseDensity"] == pytest.approx(ACCEL["white_density"], rel=0.3)
    assert result["randomWalk"] == pytest.approx(ACCEL["walk_density"], rel=0.3)


def test_the_rate_comes_from_the_timestamps():
    times, samples = still_recording(**GYRO, rate=200.0)

    result = allan(times, samples)

    assert result["rateHz"] == pytest.approx(200.0, rel=0.001)
    assert result["noiseDensity"] == pytest.approx(GYRO["white_density"], rel=0.3)


def test_timestamp_jitter_does_not_matter():
    times, samples = still_recording(**GYRO, jitter=0.0003)

    result = allan(times, samples)

    assert result["noiseDensity"] == pytest.approx(GYRO["white_density"], rel=0.3)
    assert result["randomWalk"] == pytest.approx(GYRO["walk_density"], rel=0.3)


def test_white_noise_alone_gives_its_density_and_a_small_but_nonzero_random_walk():
    times, samples = still_recording(white_density=1.7e-3, walk_density=0.0)

    result = allan(times, samples)

    assert result["noiseDensity"] == pytest.approx(1.7e-3, rel=0.1)
    # ORB-SLAM3 inverts a covariance made from the walk, so it is never reported as 0.
    assert 0 < result["randomWalk"] < 0.2 * result["noiseDensity"]


def test_a_recording_shorter_than_about_three_minutes_is_refused():
    times, samples = still_recording(**GYRO, duration=MIN_DURATION_S - 20.0)

    with pytest.raises(ValueError, match="3 minutes"):
        allan(times, samples)


def test_bad_input_is_refused():
    times, samples = still_recording(**GYRO, duration=1.0)

    with pytest.raises(ValueError):
        allan(times[:5], samples[:5])
    with pytest.raises(ValueError):
        allan(times, samples[:, :2])
    with pytest.raises(ValueError):
        allan(times[:-1], samples)


def test_imu_noise_is_the_schemas_imu_object_and_not_default():
    gyro = still_recording(**GYRO)
    accel = still_recording(**ACCEL, offset=(0.0, 0.0, 9.81), seed=1)

    imu = imu_noise(gyro, accel)

    assert tuple(imu) == IMU_KEYS
    assert imu["isDefault"] is False
    assert imu["rateHz"] == 400 and isinstance(imu["rateHz"], int)
    assert imu["gyroNoiseDensity"] == pytest.approx(GYRO["white_density"], rel=0.3)
    assert imu["gyroRandomWalk"] == pytest.approx(GYRO["walk_density"], rel=0.3)
    assert imu["accelNoiseDensity"] == pytest.approx(ACCEL["white_density"], rel=0.3)
    assert imu["accelRandomWalk"] == pytest.approx(ACCEL["walk_density"], rel=0.3)
    # A calibration takes it as it is.
    make_calibration(
        device_id="d", width=640, height=480, fx=450.0, fy=450.0, cx=320.0, cy=240.0,
        distortion={"model": "radtan", "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0},
        T_imu_cam=IDENTITY, time_offset_s=0.0, imu_noise=imu, source="test",
    )  # fmt: skip


def test_the_defaults_are_the_conservative_consumer_imu_values_marked_as_defaults():
    assert DEFAULT_IMU_NOISE == {
        "rateHz": 400,
        "gyroNoiseDensity": 1.7e-3,
        "gyroRandomWalk": 2e-5,
        "accelNoiseDensity": 2e-2,
        "accelRandomWalk": 3e-3,
        "isDefault": True,
    }
    assert tuple(DEFAULT_IMU_NOISE) == IMU_KEYS
