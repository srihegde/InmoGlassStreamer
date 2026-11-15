import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import imu_align

from calib_synth import Motion, make_imu_camera_data
from imu_align import align, estimate_rotation_and_offset, estimate_translation

# A camera-to-IMU rotation of 10 degrees about a skew axis, so it is not symmetric: R is not R transposed.
AXIS = np.array([0.3, -0.8, 0.5]) / np.linalg.norm([0.3, -0.8, 0.5])
R_IC = Rotation.from_rotvec(np.deg2rad(10.0) * AXIS)
LEVER_ARM = np.array([0.03, -0.02, 0.01])  # the camera's origin in the IMU frame, metres


def angle_between_deg(a, b) -> float:
    return float(np.rad2deg(Rotation.from_matrix(a @ b.T).magnitude()))


def rotation_and_offset(data):
    return estimate_rotation_and_offset(data["cam_times"], data["cam_rotations"], data["gyro_times"], data["gyro"])


@pytest.fixture(scope="module")
def motion():
    return Motion(seed=3)


@pytest.fixture(scope="module")
def data(motion):
    return make_imu_camera_data(motion, R_IC, offset=0.012)


def test_recovers_a_12_ms_offset_and_a_10_degree_rotation(data):
    rotation, offset = rotation_and_offset(data)

    assert offset == pytest.approx(0.012, abs=0.001)
    assert angle_between_deg(rotation, R_IC.as_matrix()) < 0.5


def test_the_offset_is_what_to_add_to_camera_time_to_get_imu_time(motion):
    # The gyro stamps are 12 ms later than the camera stamps of the same instants.
    later = make_imu_camera_data(motion, R_IC, offset=0.012)
    earlier = make_imu_camera_data(motion, R_IC, offset=-0.030)

    assert rotation_and_offset(later)[1] == pytest.approx(0.012, abs=0.001)
    assert rotation_and_offset(earlier)[1] == pytest.approx(-0.030, abs=0.001)


def test_the_rotation_takes_camera_rates_to_imu_rates_not_the_other_way(data):
    rotation, _ = rotation_and_offset(data)

    # omega_imu = R omega_cam: R is the camera-to-IMU rotation, and R transposed is 20 degrees away.
    assert angle_between_deg(rotation, R_IC.as_matrix()) < 0.5
    assert angle_between_deg(rotation, R_IC.as_matrix().T) > 15.0
    assert np.linalg.det(rotation) == pytest.approx(1.0)
    assert np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-9)


@pytest.mark.parametrize("offset", [0.0, 0.0123, -0.0987, 0.0987])
def test_offsets_across_the_search_window(motion, offset):
    result = rotation_and_offset(make_imu_camera_data(motion, R_IC, offset=offset))

    assert result[1] == pytest.approx(offset, abs=0.001)


def test_a_handful_of_wrong_board_poses_do_not_spoil_the_result(motion):
    data = make_imu_camera_data(motion, R_IC, offset=0.012, seed=7)
    rng = np.random.default_rng(11)
    rotations = Rotation.from_matrix(data["cam_rotations"])
    bad = rng.choice(len(rotations), size=60, replace=False)  # about 3% of the frames
    rotvecs = rng.normal(size=(60, 3))
    rotvecs *= np.deg2rad(rng.uniform(5, 40, 60))[:, None] / np.linalg.norm(rotvecs, axis=1)[:, None]
    data["cam_rotations"] = data["cam_rotations"].copy()
    data["cam_rotations"][bad] = (rotations[bad] * Rotation.from_rotvec(rotvecs)).as_matrix()

    rotation, offset = rotation_and_offset(data)

    assert offset == pytest.approx(0.012, abs=0.001)
    assert angle_between_deg(rotation, R_IC.as_matrix()) < 0.5


# What a real board capture is like: the pose of a board seen by a 640x480 camera at 30 fps jitters from
# frame to frame by about half a degree (and some millimetres), while a hand turns the glasses at 10 to
# 40 degrees per second. Over one frame (1/30 s) the jitter then looks like a rotation of 10 to 20 degrees
# per second, as large as the motion, so a rate has to be taken over a longer stretch of frames. (The
# lively motion of the tests above, about 50 degrees per second at the median, hides the problem.)
JITTER_DEG = 0.5
JITTER_M = 0.002


def jittery_data(seed, angle=0.25, rate_range=(0.15, 0.5), offset=0.012, **motion_args):
    """A board capture of a hand turning the glasses at about 36 degrees per second (median), whose poses
    jitter by half a degree per axis and 2 mm per frame."""
    motion = Motion(seed=seed, angle=angle, rate_range=rate_range, **motion_args)
    return make_imu_camera_data(
        motion, R_IC, LEVER_ARM, offset=offset, cam_angle_noise=np.deg2rad(JITTER_DEG), cam_position_noise=JITTER_M,
        seed=seed + 10,
    )  # fmt: skip


@pytest.mark.parametrize("seed", [3, 4, 5])
def test_half_a_degree_of_board_pose_jitter_per_frame_does_not_hide_the_motion(seed):
    data = jittery_data(seed)

    rotation, offset = rotation_and_offset(data)

    assert offset == pytest.approx(0.012, abs=0.001)
    assert angle_between_deg(rotation, R_IC.as_matrix()) < 0.5


def test_align_reports_a_good_match_despite_pose_jitter():
    result = align_data(jittery_data(3))

    assert result["correlation"] > 0.9
    assert result["timeOffsetS"] == pytest.approx(0.012, abs=0.001)
    assert result["gyroResidualRadPerS"] < 0.2


@pytest.mark.parametrize("seed", [3, 4])
def test_a_slow_capture_with_pose_jitter_is_still_matched_with_the_offset_good_to_a_few_ms(seed):
    # About 16 degrees per second at the median, like the slowest captures that work. The rotation is
    # still found; the offset is only as sharp as the motion and the jitter allow.
    data = jittery_data(seed, angle=0.15, rate_range=(0.1, 0.4))

    result = align_data(data)

    assert result["correlation"] > 0.7
    assert result["timeOffsetS"] == pytest.approx(0.012, abs=0.005)
    assert angle_between_deg(np.array(result["T_imu_cam"])[:3, :3], R_IC.as_matrix()) < 0.5


def test_the_offsets_uncertainty_is_reported_and_covers_the_error():
    for seed in (3, 4, 5, 6):
        result = align_data(jittery_data(seed, angle=0.15, rate_range=(0.1, 0.4)))  # slow: offset good to a few ms

        std = result["timeOffsetStdS"]
        assert 0.001 < std < 0.010
        assert abs(result["timeOffsetS"] - 0.012) < 3 * std


def test_the_offsets_uncertainty_is_small_when_the_data_is_good(data):
    result = align_data(data)

    assert 0 < result["timeOffsetStdS"] < 0.0005


def test_the_refinement_reaches_an_offset_25_ms_from_the_first_estimate(monkeypatch):
    # The refinement looks within +-30 ms of the speed search's estimate.
    data = jittery_data(3)
    starts, ends, rates, overlap = imu_align._camera_rates(data["cam_times"], data["cam_rotations"])
    integral = imu_align._GyroIntegral(data["gyro_times"], data["gyro"])
    middle = (starts > 1.0) & (ends < 59.0)
    args = (starts[middle], ends[middle], rates[middle], integral, np.ones(int(middle.sum()), dtype=bool))

    below, std_below, note_below = imu_align._refine_offset(*args, 0.012 - 0.025, overlap)
    above, std_above, note_above = imu_align._refine_offset(*args, 0.012 + 0.025, overlap)

    assert note_below is None and note_above is None
    assert below == pytest.approx(0.012, abs=0.002) and above == pytest.approx(0.012, abs=0.002)
    assert std_below > 0 and std_above > 0


def test_the_offset_window_never_reaches_beyond_the_gyros_samples(monkeypatch):
    # The offset is 90 ms, so the refinement (+-30 ms around the speed search's estimate) goes out to 120 ms.
    # The gyro stops 105 ms after the last frame and starts 105 ms before the first, and must not be read past.
    data = jittery_data(3, offset=0.09)
    keep = (data["gyro_times"] >= data["cam_times"][0] - 0.105) & (
        data["gyro_times"] <= data["cam_times"][-1] + 0.105
    )
    seen = []
    real_mean = imu_align._GyroIntegral.mean

    def spy(self, starts, ends):
        seen.append((float(np.min(starts)), float(np.max(ends))))
        return real_mean(self, starts, ends)

    monkeypatch.setattr(imu_align._GyroIntegral, "mean", spy)
    first, last = data["gyro_times"][keep][[0, -1]]

    rotation, offset = estimate_rotation_and_offset(
        data["cam_times"], data["cam_rotations"], data["gyro_times"][keep], data["gyro"][keep]
    )

    assert min(low for low, _ in seen) >= first and max(high for _, high in seen) <= last
    assert offset == pytest.approx(0.09, abs=0.001)


def test_an_offset_that_cannot_be_refined_says_so_and_keeps_the_first_estimate(monkeypatch):
    # A window of +-1 ms around a first estimate that is a few ms out: the cost is lowest at its edge.
    monkeypatch.setattr(imu_align, "REFINE_S", 0.001)
    result = align_data(jittery_data(5, angle=0.15, rate_range=(0.1, 0.4)))

    assert result["timeOffsetStdS"] is None
    assert "edge of the window" in result["timeOffsetNote"] and "not refined" in result["timeOffsetNote"]
    assert abs(result["timeOffsetS"] - 0.012) < 0.010  # still the speed search's estimate, a few ms out


def test_a_refined_offset_has_no_note(data):
    result = align_data(data)

    assert result["timeOffsetNote"] is None and result["timeOffsetStdS"] > 0


def test_the_translation_fit_with_pose_jitter_is_accurate_or_declines():
    # Lively motion: the lever arm shows through the jitter.
    lively = jittery_data(3, angle=1.0, rate_range=(0.4, 1.0), shake=0.05)
    found = align_data(lively)
    assert found["translationEstimated"] is True and found["translationFailure"] is None
    assert np.linalg.norm(np.array(found["T_imu_cam"])[:3, 3] - LEVER_ARM) < 0.003
    assert max(found["translationStdM"]) < 0.005

    # Moderate motion: the jitter hides it, and the fit says so rather than guess.
    moderate = jittery_data(3, angle=0.5, rate_range=(0.2, 0.6), shake=0.03)
    declined = align_data(moderate)
    assert declined["translationEstimated"] is False and declined["translationFailure"] is None
    assert np.array(declined["T_imu_cam"])[:3, 3].tolist() == [0.0, 0.0, 0.0]


def test_a_gap_where_the_board_was_lost_is_skipped(data):
    keep = (data["cam_times"] < 20.0) | (data["cam_times"] > 26.0)
    gapped = {**data, "cam_times": data["cam_times"][keep], "cam_rotations": data["cam_rotations"][keep]}

    rotation, offset = rotation_and_offset(gapped)

    assert offset == pytest.approx(0.012, abs=0.001)
    assert angle_between_deg(rotation, R_IC.as_matrix()) < 0.5


def test_a_camera_that_hardly_moves_is_refused(motion):
    data = make_imu_camera_data(Motion(seed=3, angle=0.001), R_IC, offset=0.012)

    with pytest.raises(ValueError, match="rotate"):
        rotation_and_offset(data)


def test_a_gyro_that_does_not_match_the_camera_is_refused(data):
    rng = np.random.default_rng(1)
    unrelated = {**data, "gyro": rng.normal(0, 0.6, data["gyro"].shape)}

    with pytest.raises(ValueError, match="do not match"):
        rotation_and_offset(unrelated)


def test_an_offset_beyond_the_search_window_is_refused(motion):
    far = make_imu_camera_data(motion, R_IC, offset=0.15)

    with pytest.raises(ValueError, match="edge"):
        rotation_and_offset(far)


def test_too_little_data_is_refused(data):
    short = {**data, "cam_times": data["cam_times"][:20], "cam_rotations": data["cam_rotations"][:20]}

    with pytest.raises(ValueError, match="intervals"):
        rotation_and_offset(short)


def test_align_reports_the_rotation_offset_and_fit(data):
    result = align_data(data)

    assert result["timeOffsetS"] == pytest.approx(0.012, abs=0.001)
    assert angle_between_deg(np.array(result["T_imu_cam"])[:3, :3], R_IC.as_matrix()) < 0.5
    assert result["gyroResidualRadPerS"] < 0.15
    assert result["correlation"] > 0.9
    assert isinstance(result["translationEstimated"], bool)


def align_data(data):
    return align(
        data["cam_times"], data["cam_rotations"], data["cam_positions"], data["gyro_times"], data["gyro"],
        data["accel_times"], data["accel"],
    )  # fmt: skip


def translation_fit(data, rotation=R_IC.as_matrix(), offset=0.012, **kwargs):
    return estimate_translation(
        data["cam_times"], data["cam_rotations"], data["cam_positions"], data["gyro_times"], data["gyro"],
        data["accel_times"], data["accel"], rotation, offset, **kwargs,
    )  # fmt: skip


def test_translation_is_found_when_the_motion_excites_it(motion):
    # Big turns and quick ones: the lever arm shows in the accelerometer.
    lively = Motion(seed=5, angle=1.0, rate_range=(0.4, 1.0), shake=0.05)
    data = make_imu_camera_data(lively, R_IC, LEVER_ARM, offset=0.012)

    fit = translation_fit(data)

    assert fit.estimated
    # Within 1 mm: the lever arm as a camera origin in the IMU frame, not its rotated twin (R^T t is
    # 3.8 mm away from t with this 10 degree R, so a mix-up would show).
    assert np.linalg.norm(R_IC.as_matrix().T @ LEVER_ARM - LEVER_ARM) > 0.003
    assert np.linalg.norm(fit.translation - LEVER_ARM) < 0.001
    assert fit.std.max() < 0.005


def test_translation_is_not_claimed_when_the_motion_is_too_gentle():
    gentle = Motion(seed=5, angle=0.05, rate_range=(0.1, 0.2), shake=0.01)
    data = make_imu_camera_data(gentle, R_IC, LEVER_ARM, offset=0.012)

    fit = translation_fit(data)

    assert not fit.estimated
    assert fit.translation.tolist() == [0.0, 0.0, 0.0]


def test_translation_is_not_claimed_when_the_accelerometer_is_too_noisy():
    lively = Motion(seed=5, angle=1.0, rate_range=(0.4, 1.0), shake=0.05)
    data = make_imu_camera_data(lively, R_IC, LEVER_ARM, offset=0.012, accel_noise=50.0)

    assert not translation_fit(data).estimated


def test_align_puts_the_translation_in_the_transform_when_it_is_estimated():
    lively = Motion(seed=5, angle=1.0, rate_range=(0.4, 1.0), shake=0.05)
    data = make_imu_camera_data(lively, R_IC, LEVER_ARM, offset=0.012)

    result = align_data(data)

    assert result["translationEstimated"] is True
    assert result["translationFailure"] is None
    assert np.linalg.norm(np.array(result["T_imu_cam"])[:3, 3] - LEVER_ARM) < 0.001


def test_align_leaves_the_translation_zero_when_it_is_not_estimated():
    lively = Motion(seed=5, angle=1.0, rate_range=(0.4, 1.0), shake=0.05)
    data = make_imu_camera_data(lively, R_IC, LEVER_ARM, offset=0.012, accel_noise=50.0)

    result = align_data(data)

    assert result["translationEstimated"] is False
    assert result["translationFailure"] is None  # it ran; it was just not believed
    assert np.array(result["T_imu_cam"])[:3, 3].tolist() == [0.0, 0.0, 0.0]


def test_the_reported_uncertainty_is_the_fits_sigma_times_three():
    lively = Motion(seed=5, angle=1.0, rate_range=(0.4, 1.0), shake=0.05)
    data = make_imu_camera_data(lively, R_IC, LEVER_ARM, offset=0.012)

    fit = translation_fit(data)

    assert imu_align.STD_INFLATION == 3.0
    # About 0.07 mm from this fit's own sigma (0.2 mm reported is 3 x that), far below the 5 mm limit.
    assert 0.0001 < fit.std.max() < 0.0005


def test_a_large_gyro_bias_is_taken_off_before_the_translation_fit():
    moderate = Motion(seed=5, angle=0.5, rate_range=(0.2, 0.6), shake=0.03)
    bias = (0.3, -0.4, 0.25)  # rad/s: far more than a real gyro's, so the effect shows
    data = make_imu_camera_data(moderate, R_IC, LEVER_ARM, offset=0.012, gyro_bias=bias)

    result = align_data(data)
    fitted = np.array(result["T_imu_cam"])

    assert result["timeOffsetS"] == pytest.approx(0.012, abs=0.001)  # the bias does not bend the offset either
    assert result["translationEstimated"] is True
    assert np.linalg.norm(fitted[:3, 3] - LEVER_ARM) < 0.001
    # The same fit without the bias taken off is almost 4 mm out.
    raw = translation_fit(data, rotation=fitted[:3, :3], offset=result["timeOffsetS"])
    assert np.linalg.norm(raw.translation - LEVER_ARM) > 0.003
    corrected = translation_fit(data, rotation=fitted[:3, :3], offset=result["timeOffsetS"], gyro_bias=bias)
    assert np.linalg.norm(corrected.translation - LEVER_ARM) < 0.001


def test_a_repeated_time_stamp_costs_the_translation_but_not_the_rest():
    lively = Motion(seed=5, angle=1.0, rate_range=(0.4, 1.0), shake=0.05)
    data = make_imu_camera_data(lively, R_IC, LEVER_ARM, offset=0.012)
    stamps = data["gyro_times"].copy()
    stamps[100] = stamps[99]  # a sensor stamp that did not move on
    data = {**data, "gyro_times": stamps, "accel_times": stamps}

    result = align_data(data)

    assert result["timeOffsetS"] == pytest.approx(0.012, abs=0.001)
    assert angle_between_deg(np.array(result["T_imu_cam"])[:3, :3], R_IC.as_matrix()) < 0.5
    assert result["translationEstimated"] is False
    assert np.array(result["T_imu_cam"])[:3, 3].tolist() == [0.0, 0.0, 0.0]
    assert result["translationStdM"] is None
    assert "ValueError" in result["translationFailure"]


def test_a_translation_fit_that_raises_falls_back_to_zero_with_the_reason(data, monkeypatch):
    def broken(*args, **kwargs):
        raise RuntimeError("the fit blew up")

    monkeypatch.setattr(imu_align, "estimate_translation", broken)

    result = align_data(data)

    assert result["translationEstimated"] is False
    assert result["translationFailure"] == "RuntimeError: the fit blew up"
    assert np.array(result["T_imu_cam"])[:3, 3].tolist() == [0.0, 0.0, 0.0]
    assert result["timeOffsetS"] == pytest.approx(0.012, abs=0.001)
    assert angle_between_deg(np.array(result["T_imu_cam"])[:3, :3], R_IC.as_matrix()) < 0.5
