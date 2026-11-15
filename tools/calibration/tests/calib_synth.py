"""Synthetic captures for the calibration tests: images of the board seen through a known camera, and
camera-IMU data from a known motion."""

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from charuco import make_board

SIZE = (640, 480)
CAMERA = {"fx": 460.0, "fy": 458.0, "cx": 322.0, "cy": 238.0}
DISTORTION = {"k1": -0.28, "k2": 0.07, "p1": 0.0002, "p2": 0.00002, "k3": 0.0}

_TEXTURE_PX_PER_M = 4000.0  # 0.25 mm per texture pixel
_MARGIN_M = 0.03  # white paper around the board
_SUPERSAMPLE = 2


def camera_matrix(camera=CAMERA) -> np.ndarray:
    return np.array([[camera["fx"], 0, camera["cx"]], [0, camera["fy"], camera["cy"]], [0, 0, 1.0]])


def distortion_vector(distortion=DISTORTION) -> np.ndarray:
    return np.array([distortion[k] for k in ("k1", "k2", "p1", "p2", "k3")], dtype=np.float64)


class BoardRenderer:
    """Draws the board as a camera with the given intrinsics and distortion sees it."""

    def __init__(self, camera=CAMERA, distortion=DISTORTION, size=SIZE, square_mm=30.0):
        self.size = size
        board = make_board(square_mm)
        squares = board.getChessboardSize()
        board_m = (squares[0] * square_mm / 1000.0, squares[1] * square_mm / 1000.0)
        margin_px = int(_MARGIN_M * _TEXTURE_PX_PER_M)
        board_px = (round(board_m[0] * _TEXTURE_PX_PER_M), round(board_m[1] * _TEXTURE_PX_PER_M))
        image = board.generateImage(board_px, marginSize=0, borderBits=1)
        self._texture = cv2.copyMakeBorder(
            image, margin_px, margin_px, margin_px, margin_px, cv2.BORDER_CONSTANT, value=255
        )
        self._origin_px = margin_px  # where the board's corner (0, 0) is in the texture
        self._px_per_m = board_px[0] / board_m[0]
        # The ray through each pixel of the supersampled image, as normalised camera coordinates.
        ss = _SUPERSAMPLE
        xs = (np.arange(size[0] * ss) + 0.5) / ss - 0.5
        ys = (np.arange(size[1] * ss) + 0.5) / ss - 0.5
        grid = np.stack(np.meshgrid(xs, ys), axis=-1).reshape(-1, 1, 2).astype(np.float64)
        rays = cv2.undistortPoints(grid, camera_matrix(camera), distortion_vector(distortion)).reshape(-1, 2)
        self._rays = np.concatenate([rays, np.ones((len(rays), 1))], axis=1)

    def render(
        self, rotation_cb: np.ndarray, translation_cb: np.ndarray, noise=1.5, blur=0.7, rng=None
    ) -> np.ndarray:
        """A grayscale image of the board at the pose that maps board points to the camera (R x + t)."""
        normal = rotation_cb[:, 2]
        denominator = self._rays @ normal
        with np.errstate(divide="ignore", invalid="ignore"):
            scale = (normal @ translation_cb) / denominator
        points = (self._rays * scale[:, None] - translation_cb) @ rotation_cb  # R^T (p - t), row-wise
        map_x = (points[:, 0] * self._px_per_m + self._origin_px).astype(np.float32)
        map_y = (points[:, 1] * self._px_per_m + self._origin_px).astype(np.float32)
        behind = scale <= 0
        map_x[behind] = -1e4
        map_y[behind] = -1e4
        shape = (self.size[1] * _SUPERSAMPLE, self.size[0] * _SUPERSAMPLE)
        big = cv2.remap(
            self._texture, map_x.reshape(shape), map_y.reshape(shape), cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT, borderValue=255,
        )  # fmt: skip
        image = cv2.resize(big, self.size, interpolation=cv2.INTER_AREA)
        if blur:
            image = cv2.GaussianBlur(image, (0, 0), blur)
        if noise:
            rng = rng or np.random.default_rng(0)
            image = np.clip(image + rng.normal(0, noise, image.shape), 0, 255).astype(np.uint8)
        return image


def look_at_board_pose(rng, distance=(0.25, 0.45), tilt_deg=35.0):
    """A random board-to-camera pose with the board in view: (R, t)."""
    tilt = np.deg2rad(rng.uniform(-tilt_deg, tilt_deg, 2))
    spin = rng.uniform(-np.pi, np.pi)
    rotation = Rotation.from_euler("zyx", [spin, tilt[0], tilt[1]]).as_matrix()
    z = rng.uniform(*distance)
    # Put the board's centre at a random spot in the central part of the view.
    centre = np.array([0.105, 0.075, 0.0])
    target = np.array([rng.uniform(-0.35, 0.35) * z, rng.uniform(-0.25, 0.25) * z, z])
    translation = target - rotation @ centre
    return rotation, translation


GRAVITY_BOARD = np.array([0.0, 0.0, -9.81])  # in the board frame, which is the world here


class Motion:
    """A smooth, repeatable hand motion of the IMU in the board frame.

    Orientation is the rotation vector of a sum of slow sinusoids on each axis, and position is a sum of
    sinusoids too, so the angular velocity and the acceleration are known exactly.
    """

    def __init__(
        self, seed=0, angle=0.6, rate_range=(0.15, 0.6), shake=0.05, base_rotation=None, base_position=(0, 0, 0)
    ):
        self._base_rotation = base_rotation or Rotation.identity()
        self._base_position = np.asarray(base_position, dtype=float)
        rng = np.random.default_rng(seed)
        self._rot_freq = rng.uniform(*rate_range, (3, 2))
        self._rot_phase = rng.uniform(0, 2 * np.pi, (3, 2))
        self._rot_amp = angle * rng.uniform(0.5, 1.0, (3, 2))
        self._pos_freq = rng.uniform(0.3, 0.9, (3, 2))
        self._pos_phase = rng.uniform(0, 2 * np.pi, (3, 2))
        self._pos_amp = shake * rng.uniform(0.5, 1.0, (3, 2))

    def orientation(self, t) -> Rotation:
        """IMU-to-world."""
        t = np.atleast_1d(t)[:, None, None]
        rotvec = (self._rot_amp * np.sin(2 * np.pi * self._rot_freq * t + self._rot_phase)).sum(axis=2)
        return self._base_rotation * Rotation.from_rotvec(rotvec)

    def angular_velocity(self, t, h=1e-4) -> np.ndarray:
        """In the IMU frame."""
        t = np.atleast_1d(t)
        return (self.orientation(t - h).inv() * self.orientation(t + h)).as_rotvec() / (2 * h)

    def position(self, t) -> np.ndarray:
        t = np.atleast_1d(t)[:, None, None]
        return self._base_position + (
            self._pos_amp * np.sin(2 * np.pi * self._pos_freq * t + self._pos_phase)
        ).sum(axis=2)

    def acceleration(self, t) -> np.ndarray:
        t = np.atleast_1d(t)[:, None, None]
        w = 2 * np.pi * self._pos_freq
        return (-self._pos_amp * w**2 * np.sin(w * t + self._pos_phase)).sum(axis=2)


def make_imu_camera_data(
    motion, rotation_ic, translation_ic=(0.0, 0.0, 0.0), offset=0.0, duration=60.0, cam_rate=30.0,
    imu_rate=400.0, cam_angle_noise=0.0017, cam_position_noise=0.0003, gyro_noise=0.03,
    gyro_bias=(0.004, -0.006, 0.003),
    accel_noise=0.05, accel_bias=(0.05, -0.03, 0.08), seed=1,
) -> dict:  # fmt: skip
    """What a board capture holds, from [motion]: camera orientation (to the board) and position per
    frame, and gyro and accelerometer samples. IMU time is camera time plus [offset].

    [rotation_ic] and [translation_ic] are the camera-to-IMU rotation and the camera's origin in the
    IMU frame, which the calibration must find.
    """
    rng = np.random.default_rng(seed)
    rotation_ic = Rotation.from_matrix(rotation_ic) if not isinstance(rotation_ic, Rotation) else rotation_ic
    translation_ic = np.asarray(translation_ic, dtype=float)

    cam_true = np.arange(0.0, duration, 1.0 / cam_rate)
    r_wi = motion.orientation(cam_true)
    r_wc = r_wi * rotation_ic
    noisy = r_wc * Rotation.from_rotvec(rng.normal(0, cam_angle_noise, (len(cam_true), 3)))
    p_wc = motion.position(cam_true) + r_wi.apply(translation_ic)
    p_wc = p_wc + rng.normal(0, cam_position_noise, p_wc.shape)

    imu_true = np.arange(0.0, duration + 1.0, 1.0 / imu_rate)
    gyro = (
        motion.angular_velocity(imu_true) + np.asarray(gyro_bias) + rng.normal(0, gyro_noise, (len(imu_true), 3))
    )
    r_iw = motion.orientation(imu_true).inv()
    accel = r_iw.apply(motion.acceleration(imu_true) - GRAVITY_BOARD) + np.asarray(accel_bias)
    accel = accel + rng.normal(0, accel_noise, accel.shape)
    return {
        "cam_times": cam_true,
        "cam_rotations": noisy.as_matrix(),
        "cam_positions": p_wc,
        "gyro_times": imu_true + offset,
        "gyro": gyro,
        "accel_times": imu_true + offset,
        "accel": accel,
    }


def write_stream_file(
    path, workdir, frames, frame_times, imu_times, gyro, accel, device_id="synth-glasses", size=SIZE, fps=30.0,
    bitrate=6_000_000, origin_ns=5_000_000_000_000,
) -> None:  # fmt: skip
    """A Record-only capture's stream.bin: DeviceInfo, Config, the codec config, the [frames] (grayscale
    images) at [frame_times] seconds, and gyro and accelerometer samples at [imu_times] seconds, all on a
    clock that starts at [origin_ns]."""
    import json
    from pathlib import Path

    from convert_common import write_stream
    from streamwire import IMU_ACCEL, IMU_GYRO, Config, DeviceInfo, ImuSample

    workdir = Path(workdir)
    workdir.mkdir(parents=True, exist_ok=True)
    pngs = []
    for i, (frame, t) in enumerate(zip(frames, frame_times)):
        png = workdir / f"{i:05d}.png"
        cv2.imwrite(str(png), frame)
        pngs.append((origin_ns + round(t * 1e9), png))
    samples = []
    for t, g, a in zip(imu_times, gyro, accel):
        ns = origin_ns + round(t * 1e9)
        samples.append(ImuSample(IMU_GYRO, ns, *map(float, g)))
        samples.append(ImuSample(IMU_ACCEL, ns, *map(float, a)))
    head = [DeviceInfo(json.dumps({"model": "synthetic", "deviceId": device_id})), Config(size[0], size[1])]
    write_stream(
        Path(path), head=head, frames=pngs, width=size[0], height=size[1], fps=fps, bitrate=bitrate, imu=samples
    )


def board_capture(
    motion, rotation_ic, translation_ic=(0.0, 0.0, 0.0), offset=0.012, duration=12.0, fps=30.0, seed=1
):
    """Frames of the board seen by the camera that [motion] carries, with the matching IMU data:
    (frames, make_imu_camera_data's dict of true-motion data without noise on the camera side).

    Frame k is stamped k / fps and the IMU's stamps run [offset] ahead of the camera's, as the calibration says.
    """
    rotation_ic = rotation_ic if isinstance(rotation_ic, Rotation) else Rotation.from_matrix(rotation_ic)
    translation_ic = np.asarray(translation_ic, dtype=float)
    rng = np.random.default_rng(seed)
    renderer = BoardRenderer()
    times = np.arange(0.0, duration, 1.0 / fps)
    r_wi = motion.orientation(times)
    r_wc = (r_wi * rotation_ic).as_matrix()
    p_wc = motion.position(times) + r_wi.apply(translation_ic)
    frames = []
    for r, p in zip(r_wc, p_wc):
        rotation_cb = r.T
        frames.append(renderer.render(rotation_cb, -rotation_cb @ p, rng=rng))
    data = make_imu_camera_data(
        motion, rotation_ic, translation_ic, offset=offset, duration=duration, seed=seed,
        gyro_noise=0.03, accel_noise=0.05,
    )  # fmt: skip
    return frames, times, data


RATE = 400.0


def still_recording(
    white_density, walk_density, duration=200.0, rate=RATE, offset=(0.0, 0.0, 0.0), jitter=0.0, seed=0
):
    """Samples of a sensor lying still: a constant, a bias that random-walks with continuous-time density
    [walk_density] (units/s/sqrt(Hz)), and white noise of density [white_density] (units/sqrt(Hz)).

    Returns (times in seconds, samples (n, 3))."""
    rng = np.random.default_rng(seed)
    n = int(duration * rate)
    dt = 1.0 / rate
    white = rng.normal(0.0, white_density * np.sqrt(rate), (n, 3))
    walk = np.cumsum(rng.normal(0.0, walk_density * np.sqrt(dt), (n, 3)), axis=0)
    times = np.arange(n) * dt + 1234.5 + rng.normal(0.0, jitter, n)
    return np.sort(times), np.asarray(offset) + walk + white


# A random walk this strong overtakes the white noise at about 3.5 s, so 200 s hold enough independent
# averages of it to fit (over 12 seeds the walk comes out within -18% to +21%). The conservative defaults'
# walks (2e-5, 3e-3) would not show in three minutes: the white noise covers them up to tau of minutes.
GYRO = dict(white_density=2.0e-3, walk_density=1.0e-3)
ACCEL = dict(white_density=2.0e-2, walk_density=1.0e-2)
