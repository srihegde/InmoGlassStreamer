"""Converts an OpenLORIS-Scene sequence into a .stream file with video and IMU, as the glasses will send it.

    python convert_openloris.py <seq_dir> <out.stream> [--seconds N] [--bitrate 2000000] [--gt-poses]

<seq_dir> is one unpacked sequence, for example ~/datasets/openloris/office1-1, with color/ and color.txt,
d400_gyroscope.txt, d400_accelerometer.txt, sensors.yaml, trans_matrix.yaml and groundtruth.txt. It uses
the D435i colour camera (848x480, H.264) and the D435i's IMU only. The file holds DeviceInfo, Config,
CameraIntrinsics, CalibrationInfo and CodecConfig, then the frames and the IMU in batches of 10 ms, merged
in time order. Gyroscope (400 Hz) and accelerometer (250 Hz) readings are separate samples, each at its own
time. --seconds keeps the first N seconds of frames (with the IMU around them).

--gt-poses also puts the ground truth in the stream as CameraPose messages and adds a SessionInfo with the
up direction, the way convert_tum.py does for project 1. The IMU and calibration stay in.

Run this on a sequence you downloaded yourself, and write the stream under recordings/. The data is
CC BY-ND 4.0: the converted stream is a derivative, so it must not be shared or committed. This only reads
the sequence's text files and images, never runs anything from it. Next to the output it writes
<out.stream>.json (how it was made, and the ground truth) and <out.stream>.gt.txt (the ground truth, as camera poses).

Clock: the stream uses the dataset's own clock (see convert_common.py), so a pose at a frame's pts is at
that time in the ground truth.

What the dataset's files say, and how they are read:
- sensors.yaml lists a camera's intrinsics as fx, cx, fy, cy (not fx, fy, cx, cy). The D435i colour
  values, 611.45, 433.20, 611.49, 249.47 at 848x480, only make sense in that order, and this refuses
  numbers whose principal point is far from the image centre. The distortion coefficients are zero.
- trans_matrix.yaml gives, for a parent_frame and a child_frame, the matrix that maps points of the child
  into the parent. The evidence is base_link -> d400_color_optical_frame, whose translation (0.226, -0.051,
  0.916) is where the camera is above the robot's base. So the colour -> d400_gyroscope matrix is the
  gyroscope's pose in the camera frame and T_imu_cam, which maps camera points into the IMU frame, is its
  inverse. The accelerometer has the same matrix, which is required: ORB-SLAM3 takes one IMU frame.
- The IMU text files are used as they are. They are already corrected with the intrinsics in
  sensors.yaml (the gyroscope's readings are whole raw steps offset by exactly that file's bias).
- sensors.yaml's IMU noise_variances are all zero, so there is no noise to use. The calibration has
  these defaults for a D435i (isDefault is true): noise densities from the BMI055 datasheet (gyroscope
  0.014 deg/s/sqrt(Hz), accelerometer 150 ug/sqrt(Hz)), and random walks of the size usual for such
  chips, which the datasheet does not give. The rate is the gyroscope's, 400 Hz.
- groundtruth.txt is the pose of base_link in the OptiTrack world (TUM format: t px py pz qx qy qz qw).
  The dataset doesn't say which frame it is; this is inferred from the data. Two checks on it agree: the robot moves along that frame's x axis (it drives forward along base_link's
  x), and the accelerometer's gravity direction, carried through the dataset's base_link -> camera matrix and
  these poses, is the world's z axis. This frame is then moved to the colour camera with the dataset's
  base_link -> d400_color_optical_frame matrix: T_world_cam = T_world_base * T_base_cam. The camera poses
  are camera-to-world with OpenCV axes, the convention of the rest of this repo, and go to <out.stream>.gt.txt.
"""

import json
import re
from datetime import datetime
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from calibration_json import intrinsics_message, make_calibration
from convert_common import (
    check_image_size,
    converter_main,
    imu_in_span,
    parse_time_ns,
    read_numbers,
    read_scalar,
    read_word,
    resolve_inside,
    trim_frames,
    without_comments,
    write_sidecar,
    write_stream,
    yaml_block,
)
from streamwire import (
    IMU_ACCEL,
    IMU_GYRO,
    CalibrationInfo,
    CameraPose,
    Config,
    DeviceInfo,
    ImuSample,
    SessionInfo,
)
from tum import estimate_up

DEVICE_ID = "openloris-d435i"
DEFAULT_BITRATE = 2_000_000
# Ground-truth poses this far outside the video's time span are left out.
POSE_MARGIN_S = 0.1

COLOR, GYRO, ACCEL, BASE = "d400_color_optical_frame", "d400_gyroscope", "d400_accelerometer", "base_link"

# The IMU noise a D435i (Bosch BMI055) is given when the dataset has none; see the module docstring.
# 0.014 deg/s/sqrt(Hz) = 2.44e-4 rad/s/sqrt(Hz); 150 ug/sqrt(Hz) = 1.47e-3 m/s^2/sqrt(Hz).
IMU_NOISE_DEFAULTS = {
    "gyroNoiseDensity": 2.4e-4,
    "gyroRandomWalk": 2.2e-5,
    "accelNoiseDensity": 1.5e-3,
    "accelRandomWalk": 8.6e-4,
    "isDefault": True,
}
GROUNDTRUTH_SOURCE_FRAME = "base_link (the robot's base; inferred from the data) in the OptiTrack world"
GROUNDTRUTH_FRAME = (
    "d400_color_optical_frame (the D435i colour camera, OpenCV axes), camera-to-world, in the OptiTrack world"
)


def convert(seq_dir, out_path, seconds=None, bitrate=DEFAULT_BITRATE, gt_poses=False) -> tuple[int, int]:
    """Writes the .stream file, its .json sidecar and, if the sequence has ground truth, <out>.gt.txt.

    Returns (frame count, IMU sample count).
    """
    root = Path(seq_dir).resolve()
    out_path = Path(out_path)
    frames = trim_frames(_read_frames(root), seconds)
    sensors = (root / "sensors.yaml").read_text(encoding="utf-8")
    transforms = _read_transforms((root / "trans_matrix.yaml").read_text(encoding="utf-8"))
    calibration = _calibration(sensors, transforms)

    t0_ns, last_ns = frames[0][0], frames[-1][0]
    width, height = calibration["width"], calibration["height"]
    check_image_size(frames[0][1], width, height, "sensors.yaml")
    imu = _read_imu(root / "d400_gyroscope.txt", IMU_GYRO) + _read_imu(root / "d400_accelerometer.txt", IMU_ACCEL)
    imu = imu_in_span(sorted(imu, key=lambda s: s.timestamp_ns), t0_ns, last_ns)  # stable: gyroscope first at a tie

    groundtruth = _groundtruth(root, transforms, t0_ns, last_ns, out_path)
    if gt_poses and groundtruth is None:
        raise ValueError(f"--gt-poses needs {root / 'groundtruth.txt'}")
    poses = groundtruth["poses"] if gt_poses else []

    head = [
        DeviceInfo(json.dumps({"model": "OpenLORIS-D435i", "deviceId": DEVICE_ID}, separators=(",", ":"))),
        Config(width, height, 0),
        intrinsics_message(calibration),
        CalibrationInfo(json.dumps(calibration, separators=(",", ":"))),
    ]
    if gt_poses:
        up = estimate_up([p.quaternion_wxyz for p in poses])
        head.append(SessionInfo(tuple(map(float, up)), f"OpenLORIS {root.name}"))
    fps = read_scalar(yaml_block(sensors, COLOR), "fps")
    write_stream(
        out_path, head=head, frames=frames, width=width, height=height, fps=fps, bitrate=bitrate, imu=imu, poses=poses
    )

    write_sidecar(out_path, {
        "dataset": "openloris",
        "sequence": str(root),
        "t0": t0_ns / 1e9,
        "t0_ns": t0_ns,
        "width": width,
        "height": height,
        "fps": fps,
        "bitrate": bitrate,
        "seconds": seconds,
        "frames": len(frames),
        "imuSamples": len(imu),
        "gtPoses": gt_poses,
        "groundtruth": None if groundtruth is None else groundtruth["sidecar"],
    })  # fmt: skip
    return len(frames), len(imu)


def _read_transforms(text: str) -> dict[tuple[str, str], np.ndarray]:
    """trans_matrix.yaml's {(parent_frame, child_frame): 4x4 matrix mapping child points into the parent}."""
    items = re.findall(
        r"parent_frame:\s*(\S+)\s+child_frame:\s*(\S+)\s+matrix:[^\[]*\[([^\]]*)\]", without_comments(text)
    )
    transforms = {}
    for parent, child, data in items:
        numbers = [float(v) for v in data.split(",") if v.strip()]
        if len(numbers) != 16:
            raise ValueError(f"The matrix from {child} to {parent} has {len(numbers)} numbers, expected 16")
        transforms[(parent, child)] = np.array(numbers).reshape(4, 4)
    return transforms


def _inverse(t: np.ndarray) -> np.ndarray:
    """The inverse of a rigid transform."""
    inverse = np.eye(4)
    inverse[:3, :3] = t[:3, :3].T
    inverse[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return inverse


def _calibration(sensors: str, transforms: dict) -> dict:
    camera = yaml_block(sensors, COLOR)
    if read_word(camera, "model") != "pinhole" or read_word(camera, "distortion_model") != "radial-tangential":
        raise ValueError("Only a pinhole camera with radial-tangential distortion is supported")
    width, height = round(read_scalar(camera, "width")), round(read_scalar(camera, "height"))
    fx, cx, fy, cy = read_numbers(camera, "intrinsics")  # in this order, unlike EuRoC's
    if not (0.3 < cx / width < 0.7 and 0.3 < cy / height < 0.7):
        raise ValueError(
            f"The principal point ({cx}, {cy}) is far from the centre of the {width}x{height} image: "
            "the intrinsics are expected as fx, cx, fy, cy"
        )
    k1, k2, p1, p2, k3 = read_numbers(camera, "distortion_coefficients")

    try:
        t_color_gyro, t_color_accel = transforms[(COLOR, GYRO)], transforms[(COLOR, ACCEL)]
    except KeyError as e:
        raise ValueError(f"trans_matrix.yaml has no {COLOR} -> {e.args[0][1]} matrix") from None
    if not np.allclose(t_color_gyro, t_color_accel, atol=1e-9):
        raise ValueError("The accelerometer is not where the gyroscope is: one IMU frame is needed")

    return make_calibration(
        device_id=DEVICE_ID, width=width, height=height, fx=fx, fy=fy, cx=cx, cy=cy,
        distortion={"model": "radtan", "k1": k1, "k2": k2, "p1": p1, "p2": p2, "k3": k3},
        T_imu_cam=_inverse(t_color_gyro),
        time_offset_s=0.0,
        imu_noise={"rateHz": round(read_scalar(yaml_block(sensors, GYRO), "fps")), **IMU_NOISE_DEFAULTS},
        source=(
            "OpenLORIS-Scene sensors.yaml and trans_matrix.yaml (D435i colour camera and IMU); "
            f"IMU noise is a BMI055 default; converted {datetime.now().date()}"
        ),
    )  # fmt: skip


def _read_frames(root: Path) -> list[tuple[int, Path]]:
    """color.txt's (time in ns, image path), in the file's order."""
    color_txt = root / "color.txt"
    if not color_txt.is_file():
        raise ValueError(f"{root} has no color.txt: not an OpenLORIS-Scene sequence folder")
    frames = []
    for line in color_txt.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            t, name, *_ = line.split()
            frames.append((parse_time_ns(t), resolve_inside(root, name)))
    return frames


def _read_imu(path: Path, kind: int) -> list[ImuSample]:
    samples = []
    for line in path.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            t, x, y, z, *_ = line.split()
            samples.append(ImuSample(kind, parse_time_ns(t), float(x), float(y), float(z)))
    return samples


def _groundtruth(root: Path, transforms: dict, t0_ns: int, last_ns: int, out_path: Path) -> dict | None:
    """The ground truth as camera poses, written to <out>.gt.txt, with what goes in the sidecar.

    Returns None if the sequence has no groundtruth.txt. Only poses within POSE_MARGIN_S of the frames are used.
    """
    path = root / "groundtruth.txt"
    if not path.is_file():
        return None
    if (BASE, COLOR) not in transforms:
        raise ValueError(f"trans_matrix.yaml has no {BASE} -> {COLOR} matrix to move the ground truth to the camera")
    t_base_cam = transforms[(BASE, COLOR)]

    margin_ns = round(POSE_MARGIN_S * 1e9)
    times, rows = [], []
    for line in path.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            t, *values = line.split()
            t_ns = parse_time_ns(t)
            if t0_ns - margin_ns <= t_ns <= last_ns + margin_ns:
                times.append(t_ns)
                rows.append([float(v) for v in values[:7]])
    if not rows:
        raise ValueError(f"{path} has no poses within {POSE_MARGIN_S} s of the frames")
    data = np.array(rows)
    base_rotation = Rotation.from_quat(data[:, 3:7])  # xyzw
    camera_rotation = Rotation.from_matrix(base_rotation.as_matrix() @ t_base_cam[:3, :3])
    camera_position = data[:, :3] + base_rotation.apply(t_base_cam[:3, 3])
    quaternions = camera_rotation.as_quat()  # xyzw

    gt_path = Path(f"{out_path}.gt.txt")
    with open(gt_path, "w") as f:
        f.write("# t px py pz qx qy qz qw: camera-to-world poses of the D435i colour camera (from groundtruth.txt)\n")
        for t_ns, p, q in zip(times, camera_position, quaternions):
            f.write(f"{t_ns // 10**9}.{t_ns % 10**9:09d} " + " ".join(f"{v:.9f}" for v in (*p, *q)) + "\n")

    poses = [
        CameraPose(t_ns // 1000, tuple(map(float, p)), (float(q[3]), float(q[0]), float(q[1]), float(q[2])))
        for t_ns, p, q in zip(times, camera_position, quaternions)
    ]
    return {
        "poses": poses,
        "sidecar": {
            "path": str(gt_path.resolve()),
            "format": "tum",
            "frame": GROUNDTRUTH_FRAME,
            "source": str(path.resolve()),
            "sourceFrame": GROUNDTRUTH_SOURCE_FRAME,
            "T_base_cam": t_base_cam.tolist(),
        },
    }


def main(argv=None):
    return converter_main(
        argv, __doc__.splitlines()[0], "one unpacked sequence, for example office1-1", convert, DEFAULT_BITRATE,
        flags=[("--gt-poses", "also send the ground truth as CameraPose messages")],
    )  # fmt: skip


if __name__ == "__main__":
    raise SystemExit(main())
