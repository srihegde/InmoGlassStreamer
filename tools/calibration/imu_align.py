"""Where the IMU sits relative to the camera, and how far apart their clocks are, from one capture of the
ChArUco board: the camera's pose per frame (from charuco.py) against the IMU's gyro and accelerometer.

Conventions, the same as calibration_json.py's:
  - Times are seconds. IMU time = camera time + offset: a camera frame stamped t was seen by the IMU's
    clock at t + offset.
  - [rotation] is the rotation part of T_imu_cam, camera to IMU: omega_imu = rotation @ omega_cam.
  - The camera's orientation per frame is camera-to-board: its columns are the camera's axes in board
    coordinates (R_bc, the transpose of what solvePnP returns). The board stands still and is the world.
"""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import make_smoothing_spline
from scipy.spatial.transform import Rotation, Slerp

SEARCH_S = 0.100  # the time offset is looked for within +-100 ms
STEP_S = 0.0005
# The camera's rate is taken between frames this far apart (about 5 frames at 30 fps), not between
# neighbours: a board pose jitters by about half a degree from frame to frame, which over one frame period
# looks like 10 to 20 degrees per second, as much as a hand turning the glasses.
BASELINE_S = 0.15
REFINE_S = 0.030  # the offset is then refined by the rotation fit's own mismatch, within this of the first
REFINE_STEP_S = 0.0005
GAP_FACTOR = 2.5  # a span of frames that is this many frame periods longer than it should be is not used
MIN_INTERVALS = 50
MIN_CAMERA_RATE = 0.15  # rad/s, RMS (9 deg/s): below this the camera hardly rotates beyond its pose noise
MIN_CORRELATION = 0.5
MIN_AXIS_RATIO = 0.02  # the second singular value of the rate cross-covariance over the first
TRIM_FACTOR = 3.0  # a rate whose gyro mismatch is this many times the median is left out of the rotation fit
SPEED_LIMIT_FACTOR = 1.5  # a camera speed above this times the gyro's top speed is a bad pose
MIN_SPEED_GAP = 0.05  # rad/s: speeds this close are never taken as at odds

# The translation fit: smoothing cutoffs for the derivatives it needs, and when to believe it.
POSITION_CUTOFF_HZ = 8.0
GYRO_CUTOFF_HZ = 8.0
MAX_ACCEL_SAMPLES = 20_000
MIN_ACCEL_SAMPLES = 2_000
MAX_TRANSLATION_STD_M = 0.005
# The std from the fit assumes white residuals, but the board poses' errors are correlated with the motion:
# on rendered captures the lever arm's error was up to 3 times that std. The reported std (and the 5 mm
# limit it is held to) is scaled by this to match.
STD_INFLATION = 3.0
MIN_REGRESSOR_SNR = 5.0  # the lever arm's signal in the accelerometer against the noise in the gyro's derivative
MAX_LEVER_ARM_M = 0.15


@dataclass(frozen=True)
class _Alignment:
    rotation: np.ndarray
    offset: float
    correlation: float  # of the angular speeds, at the best offset
    residual: float  # RMS of what the rotation leaves of camera rate against gyro rate, rad/s
    gyro_bias: np.ndarray
    offset_std: float | None  # 1-sigma of the offset, s, from how sharply the fit depends on it; None if flat
    offset_note: str | None  # why the offset could not be refined (then offset_std is None), else None


@dataclass(frozen=True)
class TranslationFit:
    """[translation] is the camera's origin in the IMU frame, in metres: zeros unless [estimated].
    [std] is the uncertainty of each component, the fit's 1-sigma times STD_INFLATION (3), infinite if
    it had no data."""

    translation: np.ndarray
    estimated: bool
    std: np.ndarray


def estimate_rotation_and_offset(cam_times, cam_rotations, gyro_times, gyro) -> tuple[np.ndarray, float]:
    """The camera-to-IMU rotation and the time offset between the camera and the IMU clocks.

    [cam_times] (n,) are the frames' times in seconds and [cam_rotations] (n, 3, 3) the camera's
    orientation in each, camera-to-board. [gyro_times] (m,) and [gyro] (m, 3) are the gyro's samples, in
    rad/s, in the IMU frame.

    Returns (rotation, offset). offset is exactly the calibration's timeOffsetS: IMU time = camera time +
    offset, so a positive offset means the gyro's stamps run ahead of the camera's. rotation is R with
    omega_imu = R @ omega_cam, the rotation part of T_imu_cam (camera to IMU).

    The offset is where the camera's angular speed best matches the gyro's, over +-100 ms in 0.5 ms
    steps (then refined between steps). The rotation is a least-squares fit (Kabsch) of the camera's
    angular velocities, over the frames' intervals, to the gyro's over the same intervals shifted by that
    offset, with a constant gyro bias allowed. Rotation is only found if the camera turned about at
    least two axes. Raises ValueError if there is too little data or rotation, if the two rates do not
    match, or if the best offset is at the edge of the window.
    """
    fit = _align(cam_times, cam_rotations, gyro_times, gyro)
    return fit.rotation, fit.offset


def estimate_translation(
    cam_times, cam_rotations, cam_positions, gyro_times, gyro, accel_times, accel, rotation, offset,
    gyro_bias=(0.0, 0.0, 0.0),
) -> TranslationFit:  # fmt: skip
    """The camera's origin in the IMU frame, from the accelerometer, if the capture pins it down.

    The IMU's position is the camera's minus a lever arm turning with the IMU, so its acceleration is
    the camera's plus centripetal and angular-acceleration terms that are linear in the lever arm. With
    the camera's acceleration (from the board poses), orientation and the gyro's rate and its
    derivative, the accelerometer reading is linear in the lever arm, the gravity direction in the board
    frame and the accelerometer bias; this solves those nine numbers by least squares.

    [cam_positions] (n, 3) is the camera's origin in the board frame, in metres (so the board's real
    size matters); the rest is as in estimate_rotation_and_offset, with [accel_times] (k,) and [accel]
    (k, 3) in m/s^2, and [rotation] and [offset] the result of estimate_rotation_and_offset. [gyro_bias]
    (3,) is the gyro's bias, rad/s, taken off the gyro before it is used (`align` passes the one the
    rotation fit found; a bias would otherwise bend the centripetal terms). All the times must be strictly
    increasing; ValueError or similar is raised if they are not.

    The fit is believed only if every component's uncertainty (1-sigma times STD_INFLATION) is within 5 mm,
    the lever arm is under 15 cm, and the angular acceleration it rests on stands well above the noise of the gyro's
    derivative (noise in that regressor would pull the lever arm towards zero while the uncertainty
    stayed small). Otherwise (the motion had too little angular acceleration, the accelerometer is too
    noisy, too few samples) [translation] is zeros and [estimated] False.
    """
    unknown = TranslationFit(np.zeros(3), False, np.full(3, np.inf))
    cam_times = np.asarray(cam_times, dtype=float)
    positions = np.asarray(cam_positions, dtype=float)
    gyro_times = np.asarray(gyro_times, dtype=float)
    gyro = np.asarray(gyro, dtype=float) - np.asarray(gyro_bias, dtype=float)
    accel_times = np.asarray(accel_times, dtype=float)
    accel = np.asarray(accel, dtype=float)
    if len(cam_times) < 10 or len(gyro_times) < 10 or len(accel_times) < MIN_ACCEL_SAMPLES:
        return unknown

    camera_time = accel_times - offset  # the camera's clock at each accelerometer sample
    usable = _covered(camera_time, cam_times) & (accel_times >= gyro_times[0]) & (accel_times <= gyro_times[-1])
    chosen = np.flatnonzero(usable)
    if len(chosen) < MIN_ACCEL_SAMPLES:
        return unknown
    chosen = chosen[np.linspace(0, len(chosen) - 1, min(len(chosen), MAX_ACCEL_SAMPLES)).astype(int)]
    t_imu, t_cam, f = accel_times[chosen], camera_time[chosen], accel[chosen]

    camera_period = float(np.median(np.diff(cam_times)))
    camera_lambda = _smoothing_lambda(1.0 / camera_period, POSITION_CUTOFF_HZ)
    camera_accel = np.stack(
        [
            make_smoothing_spline(cam_times, positions[:, k], lam=camera_lambda).derivative(2)(t_cam)
            for k in range(3)
        ],
        axis=1,
    )
    gyro_lambda = _smoothing_lambda(1.0 / float(np.median(np.diff(gyro_times))), GYRO_CUTOFF_HZ)
    splines = [make_smoothing_spline(gyro_times, gyro[:, k], lam=gyro_lambda) for k in range(3)]
    omega = np.stack([s(t_imu) for s in splines], axis=1)
    alpha = np.stack([s.derivative(1)(t_imu) for s in splines], axis=1)
    # What the gyro's noise leaves in alpha: white noise of the gyro's own level through the same spline.
    gyro_noise = float(np.std(gyro[:, 0] - splines[0](gyro_times)))
    noise = np.random.default_rng(0).normal(0.0, gyro_noise, len(gyro_times))
    alpha_noise = float(np.std(make_smoothing_spline(gyro_times, noise, lam=gyro_lambda).derivative(1)(t_imu)))

    camera_orientation = Slerp(cam_times, Rotation.from_matrix(cam_rotations))(t_cam)
    r_bi = (camera_orientation * Rotation.from_matrix(rotation).inv()).as_matrix()  # IMU-to-board
    r_ib = np.swapaxes(r_bi, 1, 2)
    n = len(chosen)
    w, a = _skew(omega), _skew(alpha)
    design = np.concatenate([-(w @ w + a), -r_ib, np.broadcast_to(np.eye(3), (n, 3, 3))], axis=2).reshape(3 * n, 9)
    target = (f - np.einsum("nij,nj->ni", r_ib, camera_accel)).reshape(3 * n)

    solution, *_ = np.linalg.lstsq(design, target, rcond=None)
    residual = target - design @ solution
    variance = float(residual @ residual) / (3 * n - 9)
    try:
        covariance = variance * np.linalg.inv(design.T @ design)
    except np.linalg.LinAlgError:
        return unknown
    std = STD_INFLATION * np.sqrt(np.maximum(np.diag(covariance)[:3], 0.0))
    lever_arm = solution[:3]
    # The size of the lever arm's regressor (angular acceleration and centripetal terms, per metre of lever
    # arm) against the noise in it: [alpha]x applied to a unit vector has 2 sigma^2 of noise power.
    regressor = float(np.sqrt(np.mean(np.linalg.norm(design[:, :3], axis=1) ** 2) / 3.0))
    excited = regressor >= MIN_REGRESSOR_SNR * alpha_noise * np.sqrt(2.0)
    believed = bool(
        excited and np.all(std <= MAX_TRANSLATION_STD_M) and np.linalg.norm(lever_arm) <= MAX_LEVER_ARM_M
    )
    return TranslationFit(lever_arm if believed else np.zeros(3), believed, std)


def align(cam_times, cam_rotations, cam_positions, gyro_times, gyro, accel_times, accel) -> dict:
    """Everything one board capture says about the IMU: a dict with

        T_imu_cam (4x4 nested lists), timeOffsetS, timeOffsetStdS (its uncertainty, 1-sigma, or null if the
        capture did not pin it down: the offset is then the unrefined first estimate), timeOffsetNote (null,
        or why the offset could not be refined), translationEstimated, translationStdM (3 numbers, or
        null if the fit had no data), translationFailure (null, or why the fit could not run),
        gyroResidualRadPerS and correlation (how well the camera's and the gyro's angular speeds agree, 1
        is perfect).

    Raises ValueError as estimate_rotation_and_offset does. The translation is [0, 0, 0] with
    translationEstimated false unless estimate_translation believes its fit; if that fit raises (say, on
    time stamps that do not increase) the rotation and offset still stand and the reason is reported.
    """
    fit = _align(cam_times, cam_rotations, gyro_times, gyro)
    failure = None
    try:
        translation = estimate_translation(
            cam_times, cam_rotations, cam_positions, gyro_times, gyro, accel_times, accel, fit.rotation, fit.offset,
            gyro_bias=fit.gyro_bias,
        )  # fmt: skip
    except Exception as e:  # noqa: BLE001 - the translation is optional: it must not lose the rest
        translation = TranslationFit(np.zeros(3), False, np.full(3, np.inf))
        failure = f"{type(e).__name__}: {e}"
    transform = np.eye(4)
    transform[:3, :3] = fit.rotation
    transform[:3, 3] = translation.translation
    return {
        "T_imu_cam": transform.tolist(),
        "timeOffsetS": float(fit.offset),
        "timeOffsetStdS": None if fit.offset_std is None else float(fit.offset_std),
        "timeOffsetNote": fit.offset_note,
        "translationEstimated": translation.estimated,
        "translationStdM": [float(v) for v in translation.std] if np.all(np.isfinite(translation.std)) else None,
        "translationFailure": failure,
        "gyroResidualRadPerS": float(fit.residual),
        "correlation": float(fit.correlation),
    }


def _align(cam_times, cam_rotations, gyro_times, gyro) -> _Alignment:
    gyro_times = np.asarray(gyro_times, dtype=float)
    gyro = np.asarray(gyro, dtype=float)
    starts, ends, camera_rates, overlap = _camera_rates(
        np.asarray(cam_times, dtype=float), np.asarray(cam_rotations, dtype=float)
    )
    if len(gyro_times) < 2:
        raise ValueError("The gyro has fewer than two samples")
    # A camera speed no gyro reading comes near is a wrong board pose.
    speed_limit = SPEED_LIMIT_FACTOR * float(np.percentile(np.linalg.norm(gyro, axis=1), 99.9))
    # Every interval, shifted by any offset in the search window and then by the refinement, must lie within the
    # gyro's samples.
    margin = SEARCH_S + REFINE_S
    covered = (starts - margin >= gyro_times[0]) & (ends + margin <= gyro_times[-1])
    keep = covered & (np.linalg.norm(camera_rates, axis=1) <= speed_limit)
    starts, ends, camera_rates = starts[keep], ends[keep], camera_rates[keep]
    if len(starts) < MIN_INTERVALS:
        raise ValueError(
            f"Only {len(starts)} camera intervals fall within the gyro's samples, at least {MIN_INTERVALS} are needed"
        )
    camera_speed = np.linalg.norm(camera_rates, axis=1)
    if np.sqrt(np.mean(camera_speed**2)) < MIN_CAMERA_RATE:
        raise ValueError(
            f"The camera hardly rotates (RMS {np.rad2deg(np.sqrt(np.mean(camera_speed**2))):.1f} deg/s): "
            "rotate the glasses slowly about all three axes while the board is in view"
        )

    integral = _GyroIntegral(gyro_times, gyro)
    bias = np.zeros(3)
    for _ in range(2):  # the bias the rotation fit finds sharpens the next offset search
        offset, correlation = _search_offset(starts, ends, camera_speed, integral, bias)
        rotation, bias, axis_ratio, residual, inliers = _fit_rotation_trimmed(
            camera_rates, integral.mean(starts + offset, ends + offset)
        )
    # Speeds only fix the offset to a few ms when the motion is slow and the poses jitter. The mismatch of
    # the rate vectors, with the rotation fitted afresh at each offset, uses their directions too.
    offset, offset_std, offset_note = _refine_offset(
        starts, ends, camera_rates, integral, inliers, offset, overlap
    )
    rotation, bias, axis_ratio, residual, inliers = _fit_rotation_trimmed(
        camera_rates, integral.mean(starts + offset, ends + offset)
    )
    if axis_ratio < MIN_AXIS_RATIO:
        raise ValueError(
            "The camera turned about one axis only, which does not fix the rotation: "
            "rotate the glasses about all three axes"
        )
    return _Alignment(rotation, float(offset), float(correlation), residual, bias, offset_std, offset_note)


def _refine_offset(
    starts, ends, camera_rates, integral, inliers, offset, overlap
) -> tuple[float, float | None, str | None]:
    """The offset within REFINE_S of [offset] at which the rotation fit leaves the least mismatch between
    the camera's angular velocities and the gyro's, over the [inliers]. Sub-step by a parabola through the
    three lowest costs. Returns (offset, its 1-sigma in seconds, None), or if the cost is lowest at an end of
    the window or has no minimum there (the motion does not pin the offset down), ([offset] unchanged,
    None, why).

    The sigma is from the cost's curvature and the mismatch left at the minimum (3 values per rate, errors
    taken as independent between rates), with the variance made [overlap] times larger as if neighbouring
    rates shared their errors. Pose errors of a real board are not white, so this is a hedge: for white pose
    jitter it is about twice the true scatter."""
    window = f"+-{REFINE_S * 1000:.0f} ms of the first estimate ({offset * 1000:.1f} ms)"
    shifts = offset + np.arange(-REFINE_S, REFINE_S + REFINE_STEP_S / 2, REFINE_STEP_S)
    cost = np.empty(len(shifts))
    for i, shift in enumerate(shifts):
        gyro_rates = integral.mean(starts[inliers] + shift, ends[inliers] + shift)
        rotation, bias, _ = _fit_rotation(camera_rates[inliers], gyro_rates)
        cost[i] = np.sum((camera_rates[inliers] @ rotation.T + bias - gyro_rates) ** 2)
    best = int(np.argmin(cost))
    if best in (0, len(shifts) - 1):
        return (
            float(offset),
            None,
            f"the mismatch is lowest at the edge of the window, {window}, so the offset was not refined",
        )
    left, centre, right = cost[best - 1], cost[best], cost[best + 1]
    curvature = (left - 2 * centre + right) / REFINE_STEP_S**2  # d2 cost / d shift2
    if curvature <= 0:
        return (
            float(offset),
            None,
            f"the mismatch has no clear minimum within {window}, so the offset was not refined",
        )
    shift = 0.5 * (left - right) / (left - 2 * centre + right)
    refined = float(shifts[best] + np.clip(shift, -1.0, 1.0) * REFINE_STEP_S)
    variance_per_value = centre / max(3 * int(inliers.sum()) - 7, 1)  # rotation, bias and offset are fitted
    std = float(np.sqrt(2.0 * overlap * variance_per_value / curvature))
    return refined, std, None


def _search_offset(starts, ends, camera_speed, integral, bias) -> tuple[float, float]:
    """The offset (seconds) where the camera's angular speed best matches the gyro's, with [bias] taken off
    the gyro, and the correlation there. Raises ValueError if the best is at the window's edge or poor."""
    offsets = np.arange(-SEARCH_S, SEARCH_S + STEP_S / 2, STEP_S)

    def gyro_speed(selected, shifts) -> np.ndarray:
        """The gyro's speed over the selected intervals shifted by each of [shifts]: (intervals, shifts)."""
        shifted_starts = starts[selected][:, None] + shifts[None, :]
        shifted_ends = ends[selected][:, None] + shifts[None, :]
        return np.linalg.norm(integral.mean(shifted_starts, shifted_ends) - bias, axis=-1)

    use = np.ones(len(starts), dtype=bool)
    for _ in range(2):  # the second pass leaves out the intervals the first one found at odds with the gyro
        correlation = _correlations(camera_speed[use], gyro_speed(use, offsets))
        best = int(np.argmax(correlation))
        if best in (0, len(offsets) - 1):
            raise ValueError(
                f"The best time offset is {offsets[best] * 1000:.0f} ms, the edge of the +-{SEARCH_S * 1000:.0f} ms "
                "window: the camera and gyro clocks may differ by more, or the motion is too repetitive"
            )
        if correlation[best] < MIN_CORRELATION:
            raise ValueError(
                f"The camera's and the gyro's angular speeds do not match (best correlation {correlation[best]:.2f}): "
                "check that the board stayed in view and that the capture holds this camera's own gyro"
            )
        offset = _refine_peak(offsets, correlation, best)
        speed_gap = np.abs(camera_speed - gyro_speed(np.ones(len(starts), dtype=bool), np.array([offset]))[:, 0])
        use = speed_gap <= max(TRIM_FACTOR * float(np.median(speed_gap)), MIN_SPEED_GAP)
    return float(offset), float(correlation[best])


def _fit_rotation_trimmed(camera_rates: np.ndarray, gyro_rates: np.ndarray):
    """_fit_rotation, repeated without the rates that mismatch by more than TRIM_FACTOR times the median.
    Returns (R, bias, axis ratio, RMS mismatch of the rates kept, which rates were kept)."""
    inliers = np.ones(len(camera_rates), dtype=bool)
    for _ in range(3):
        rotation, bias, axis_ratio = _fit_rotation(camera_rates[inliers], gyro_rates[inliers])
        mismatch = np.linalg.norm(camera_rates @ rotation.T + bias - gyro_rates, axis=1)
        trimmed = mismatch <= TRIM_FACTOR * float(np.median(mismatch[inliers]))
        if np.array_equal(trimmed, inliers) or trimmed.sum() < MIN_INTERVALS:
            break
        inliers = trimmed
    return rotation, bias, axis_ratio, float(np.sqrt(np.mean(mismatch[inliers] ** 2))), inliers


def _camera_rates(times: np.ndarray, rotations: np.ndarray):
    """The camera's mean angular velocity, in the camera frame, over a sliding stretch of about BASELINE_S:
    between each frame and the one k frames later, k = BASELINE_S over the frame period, rounded.

    Returns (start times, end times, rates (n, 3), k). The stretches overlap (one per frame), so about k of
    them share their errors. A stretch that is more than GAP_FACTOR frame periods longer than k periods
    (frames in between have no pose) is left out."""
    if len(times) < 2 or len(rotations) != len(times):
        raise ValueError("Need at least two frames with a rotation each")
    order = np.argsort(times, kind="stable")
    times, rotations = times[order], rotations[order]
    period = float(np.median(np.diff(times)))
    k = max(1, int(np.floor(BASELINE_S / period + 0.5))) if period > 0 else 1
    if len(times) <= k:
        raise ValueError(f"Need more than {k} frames with a board pose")
    span = times[k:] - times[:-k]
    valid = (span > 0) & (span <= (k - 1 + GAP_FACTOR) * period)
    r = Rotation.from_matrix(rotations)
    rates = (r[:-k].inv() * r[k:]).as_rotvec()[valid] / span[valid, None]
    return times[:-k][valid], times[k:][valid], rates, k


class _GyroIntegral:
    """The gyro's rate integrated over time, to average it over any interval."""

    def __init__(self, times: np.ndarray, rates: np.ndarray):
        self._times = times
        steps = 0.5 * (rates[1:] + rates[:-1]) * np.diff(times)[:, None]
        self._integral = np.vstack([np.zeros(3), np.cumsum(steps, axis=0)])

    def mean(self, starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
        """The mean rate over each interval (any shape of start and end times, rates on a last axis of 3)."""

        def at(t):
            return np.stack([np.interp(t, self._times, self._integral[:, k]) for k in range(3)], axis=-1)

        return (at(ends) - at(starts)) / (ends - starts)[..., None]


def _correlations(a: np.ndarray, columns: np.ndarray) -> np.ndarray:
    """The correlation of [a] (n,) with each column of [columns] (n, m); 0 for a column that is constant."""
    a = a - a.mean()
    columns = columns - columns.mean(axis=0)
    denominator = np.sqrt(float(a @ a) * np.sum(columns**2, axis=0))
    return np.divide(a @ columns, denominator, out=np.zeros(columns.shape[1]), where=denominator > 0)


def _refine_peak(offsets: np.ndarray, correlation: np.ndarray, best: int) -> float:
    """The top of the parabola through the best correlation and its two neighbours."""
    left, centre, right = correlation[best - 1], correlation[best], correlation[best + 1]
    curvature = left - 2 * centre + right
    if curvature >= 0:
        return float(offsets[best])
    shift = 0.5 * (left - right) / curvature
    return float(offsets[best] + np.clip(shift, -1.0, 1.0) * STEP_S)


def _fit_rotation(camera: np.ndarray, gyro: np.ndarray):
    """(R, bias, axis ratio) with R @ camera + bias ~ gyro in the least-squares sense (Kabsch). The axis
    ratio is the second singular value of the cross-covariance over the first: near 0 for one axis."""
    camera_mean, gyro_mean = camera.mean(axis=0), gyro.mean(axis=0)
    u, s, vt = np.linalg.svd((camera - camera_mean).T @ (gyro - gyro_mean))
    sign = np.sign(np.linalg.det(vt.T @ u.T))
    rotation = vt.T @ np.diag([1.0, 1.0, sign if sign != 0 else 1.0]) @ u.T
    return rotation, gyro_mean - rotation @ camera_mean, float(s[1] / s[0])


def _covered(query: np.ndarray, times: np.ndarray) -> np.ndarray:
    """Which [query] times lie inside [times] in a stretch with no gap longer than GAP_FACTOR periods."""
    inside = (query >= times[0]) & (query <= times[-1])
    right = np.clip(np.searchsorted(times, query), 1, len(times) - 1)
    span = times[right] - times[right - 1]
    return inside & (span <= GAP_FACTOR * float(np.median(np.diff(times))))


def _smoothing_lambda(rate_hz: float, cutoff_hz: float) -> float:
    """The smoothing spline penalty that passes about the frequencies below [cutoff_hz] of data sampled
    at [rate_hz]: the spline's response is 1 / (1 + lambda * (2 pi f)^4 / rate)."""
    return rate_hz / (2 * np.pi * cutoff_hz) ** 4


def _skew(v: np.ndarray) -> np.ndarray:
    """The cross-product matrices of the rows of [v] (n, 3): _skew(v)[i] @ x == cross(v[i], x)."""
    zero = np.zeros(len(v))
    return np.stack(
        [
            np.stack([zero, -v[:, 2], v[:, 1]], axis=1),
            np.stack([v[:, 2], zero, -v[:, 0]], axis=1),
            np.stack([-v[:, 1], v[:, 0], zero], axis=1),
        ],
        axis=1,
    )
