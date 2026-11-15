"""The IMU's noise figures from a still recording (an Allan-variance estimate), and the defaults used
until one has been made.

A sensor lying still reads a constant plus white noise plus a slowly wandering bias. The Allan
deviation of such a reading, as a function of the averaging time tau, follows

    sigma(tau)^2 = N^2 / tau + K^2 * tau / 3

where N is the noise density (units/sqrt(Hz): the line of slope -1/2 at tau = 1 s) and K the bias's
random-walk density (units/s/sqrt(Hz): the line of slope +1/2 at tau = 3 s). These are the continuous-time
figures ORB-SLAM3 and Kalibr use: rad/s/sqrt(Hz) and rad/s^2/sqrt(Hz) for the gyro, m/s^2/sqrt(Hz) and
m/s^3/sqrt(Hz) for the accelerometer.
"""

import numpy as np
from scipy.optimize import nnls

# What the phone's calibration holds until a still recording replaces it: conservative consumer-IMU values.
DEFAULT_IMU_NOISE = {
    "rateHz": 400,
    "gyroNoiseDensity": 1.7e-3,
    "gyroRandomWalk": 2e-5,
    "accelNoiseDensity": 2e-2,
    "accelRandomWalk": 3e-3,
    "isDefault": True,
}

# The README asks for three minutes; a recording stopped by hand is never exactly that long.
MIN_DURATION_S = 170.0
MIN_TAU_S = 0.1  # below this a real sensor's own filtering bends the curve away from -1/2
MIN_CLUSTERS = 9  # the longest averaging time leaves at least this many clusters
MIN_WALK_FRACTION = 1e-3  # of the noise density: the walk is never reported as 0


def allan(times, samples) -> dict:
    """The noise density and bias random walk of one sensor lying still.

    [times] (n,) are the samples' times in seconds and [samples] (n, 3) the readings of the three axes;
    the sample rate is taken from the times. At least MIN_DURATION_S of recording (3 minutes asked of the
    user) is needed. Returns noiseDensity, randomWalk (as defined in this module's docstring) and rateHz.

    The two figures are a non-negative least-squares fit of the model above to the axes' mean Allan
    variance for tau from 0.1 s up to a ninth of the recording, weighted by the estimates' reliability.
    A recording this short may show no random walk at all; the walk is then reported as a thousandth of
    the noise density, because ORB-SLAM3 cannot use a walk of exactly 0.
    """
    times = np.asarray(times, dtype=np.float64)
    samples = np.asarray(samples, dtype=np.float64)
    if samples.ndim != 2 or samples.shape[1] != 3 or len(times) != len(samples):
        raise ValueError("Need one time per sample and three axes: times (n,), samples (n, 3)")
    if len(times) < 100:
        raise ValueError(f"Only {len(times)} samples")
    order = np.argsort(times, kind="stable")
    times, samples = times[order], samples[order]
    duration = float(times[-1] - times[0])
    if duration < MIN_DURATION_S:
        raise ValueError(
            f"The recording is {duration:.0f} s long; at least 3 minutes ({MIN_DURATION_S:.0f} s here) "
            "of the glasses lying still are needed"
        )
    rate = (len(times) - 1) / duration
    taus, variance, clusters = _allan_variance(samples, rate)
    noise, walk = _fit(taus, variance, clusters)
    return {"noiseDensity": noise, "randomWalk": max(walk, MIN_WALK_FRACTION * noise), "rateHz": rate}


def imu_noise(gyro, accel) -> dict:
    """The calibration's "imu" object (calibration_json.IMU_KEYS) from a still recording, isDefault false.

    [gyro] and [accel] are each (times, samples) as allan takes them. rateHz is the gyro's rate, rounded.
    """
    g = allan(*gyro)
    a = allan(*accel)
    return {
        "rateHz": int(round(g["rateHz"])),
        "gyroNoiseDensity": g["noiseDensity"],
        "gyroRandomWalk": g["randomWalk"],
        "accelNoiseDensity": a["noiseDensity"],
        "accelRandomWalk": a["randomWalk"],
        "isDefault": False,
    }


def _allan_variance(samples: np.ndarray, rate: float):
    """The overlapping Allan variance, averaged over the axes, at about 40 log-spaced averaging times.

    Returns (taus, variances, independent cluster counts)."""
    n = len(samples)
    cumulative = np.vstack([np.zeros(3), np.cumsum(samples - samples.mean(axis=0), axis=0)])
    first = max(int(np.ceil(MIN_TAU_S * rate)), 1)
    last = n // MIN_CLUSTERS
    sizes = np.unique(np.round(np.geomspace(first, last, 40)).astype(int))
    taus, variances, clusters = [], [], []
    for m in sizes:
        # Cluster means are (c[i+m] - c[i]) / m; the variance is half the mean square of their differences.
        second_difference = cumulative[2 * m :] - 2 * cumulative[m:-m] + cumulative[: -2 * m]
        variances.append(float(np.mean(second_difference**2) / (2.0 * m * m)))
        taus.append(m / rate)
        clusters.append(n / m)
    return np.array(taus), np.array(variances), np.array(clusters)


def _fit(taus: np.ndarray, variance: np.ndarray, clusters: np.ndarray) -> tuple[float, float]:
    """N and K of sigma^2 = N^2/tau + K^2 tau/3, by non-negative least squares on the variance with each
    point weighted by its relative accuracy (about the square root of its cluster count)."""
    weight = np.sqrt(clusters) / variance
    design = np.stack([1.0 / taus, taus / 3.0], axis=1) * weight[:, None]
    (white, walk), _ = nnls(design, variance * weight)
    return float(np.sqrt(white)), float(np.sqrt(walk))
