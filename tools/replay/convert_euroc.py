"""Converts a EuRoC MAV sequence into a .stream file with video and IMU, as the glasses will send it.

    python convert_euroc.py <seq_dir> <out.stream> [--seconds N] [--bitrate 2000000]

<seq_dir> is the sequence folder that holds mav0/ (or mav0 itself), for example
~/datasets/euroc/V1_01_easy (tools/datasets/fetch_euroc.sh). The file holds DeviceInfo, Config,
CameraIntrinsics, CalibrationInfo and CodecConfig, then cam0's frames (H.264, grayscale with neutral
chroma) and the IMU in batches of 10 ms, merged in time order. Each IMU row becomes two samples at
the row's time, a gyroscope one and an accelerometer one. --seconds keeps the first N seconds of frames
(with the IMU around them). Next to the output it writes <out.stream>.json: how it was made, and
the ground truth to score the phone's trajectory against with trajectory.py.

Clock: the stream uses EuRoC's own clock (see convert_common.py), so a pose at a frame's pts is at
that time in the ground truth.

Calibration. T_imu_cam maps points in cam0's frame to the IMU's frame. EuRoC's T_BS in a sensor.yaml is
the pose of that sensor in the body frame: it maps points in the sensor's frame to the body frame. The
body frame is not the IMU's by definition, so the map from camera to IMU goes camera -> body -> IMU:

    T_imu_cam = inv(T_BS of imu0) * T_BS of cam0

imu0's T_BS is the identity (the body frame is the IMU's), so for EuRoC this is cam0's T_BS exactly as
the file has it. ORB-SLAM3's EuRoC.yaml gives the same matrix as IMU.T_b_c1. Distortion is
radial-tangential (k1, k2, p1, p2) with k3 = 0. The IMU noise values are imu0's own, so isDefault is
false. The time offset is 0.
"""

import json
from datetime import datetime
from pathlib import Path

import numpy as np

from calibration_json import intrinsics_message, make_calibration
from convert_common import (
    check_image_size,
    converter_main,
    imu_in_span,
    read_numbers,
    read_scalar,
    read_word,
    resolve_inside,
    trim_frames,
    write_sidecar,
    write_stream,
)
from streamwire import IMU_ACCEL, IMU_GYRO, CalibrationInfo, Config, DeviceInfo, ImuSample

DEVICE_ID = "euroc-cam0"
DEFAULT_BITRATE = 2_000_000
GROUNDTRUTH_FRAME = (
    "body (the IMU), in the Vicon room's world frame; trajectory.py --gt-format euroc turns it into "
    "cam0 poses with T_BS from mav0/cam0/sensor.yaml"
)


def convert(seq_dir, out_path, seconds=None, bitrate=DEFAULT_BITRATE) -> tuple[int, int]:
    """Writes the .stream file and its .json sidecar. Returns (frame count, IMU sample count)."""
    mav0 = _find_mav0(Path(seq_dir))
    out_path = Path(out_path)
    cam_yaml = (mav0 / "cam0" / "sensor.yaml").read_text()
    imu_yaml = (mav0 / "imu0" / "sensor.yaml").read_text()
    calibration = _calibration(cam_yaml, imu_yaml)

    frames = trim_frames(_read_frames(mav0), seconds)
    t0_ns, last_ns = frames[0][0], frames[-1][0]
    width, height = calibration["width"], calibration["height"]
    check_image_size(frames[0][1], width, height, "cam0/sensor.yaml")
    imu = imu_in_span(_read_imu(mav0 / "imu0" / "data.csv"), t0_ns, last_ns)

    head = [
        DeviceInfo(json.dumps({"model": "EuRoC", "deviceId": DEVICE_ID}, separators=(",", ":"))),
        Config(width, height, 0),
        intrinsics_message(calibration),
        CalibrationInfo(json.dumps(calibration, separators=(",", ":"))),
    ]
    fps = read_scalar(cam_yaml, "rate_hz")
    write_stream(out_path, head=head, frames=frames, width=width, height=height, fps=fps, bitrate=bitrate, imu=imu)

    groundtruth = mav0 / "state_groundtruth_estimate0" / "data.csv"
    write_sidecar(out_path, {
        "dataset": "euroc",
        "sequence": str(Path(seq_dir).resolve()),
        "t0": t0_ns / 1e9,
        "t0_ns": t0_ns,
        "width": width,
        "height": height,
        "fps": fps,
        "bitrate": bitrate,
        "seconds": seconds,
        "frames": len(frames),
        "imuSamples": len(imu),
        "groundtruth": {"path": str(groundtruth.resolve()), "format": "euroc", "frame": GROUNDTRUTH_FRAME}
        if groundtruth.is_file()
        else None,
    })  # fmt: skip
    return len(frames), len(imu)


def _find_mav0(seq_dir: Path) -> Path:
    for candidate in (seq_dir / "mav0", seq_dir):
        if (candidate / "cam0" / "data.csv").is_file():
            return candidate
    raise ValueError(f"{seq_dir} has no mav0/cam0/data.csv: not an EuRoC sequence folder")


def _calibration(cam_yaml: str, imu_yaml: str) -> dict:
    if read_word(cam_yaml, "camera_model") != "pinhole":
        raise ValueError("Only pinhole cameras are supported")
    if read_word(cam_yaml, "distortion_model") != "radial-tangential":
        raise ValueError("Only the radial-tangential distortion model is supported")
    width, height = (round(v) for v in read_numbers(cam_yaml, "resolution"))
    fx, fy, cx, cy = read_numbers(cam_yaml, "intrinsics")
    k1, k2, p1, p2 = read_numbers(cam_yaml, "distortion_coefficients")
    t_bs_cam = np.array(read_numbers(cam_yaml, "T_BS")).reshape(4, 4)
    t_bs_imu = np.array(read_numbers(imu_yaml, "T_BS")).reshape(4, 4)
    return make_calibration(
        device_id=DEVICE_ID, width=width, height=height, fx=fx, fy=fy, cx=cx, cy=cy,
        distortion={"model": "radtan", "k1": k1, "k2": k2, "p1": p1, "p2": p2, "k3": 0.0},
        T_imu_cam=np.linalg.inv(t_bs_imu) @ t_bs_cam,
        time_offset_s=0.0,
        imu_noise={
            "rateHz": round(read_scalar(imu_yaml, "rate_hz")),
            "gyroNoiseDensity": read_scalar(imu_yaml, "gyroscope_noise_density"),
            "gyroRandomWalk": read_scalar(imu_yaml, "gyroscope_random_walk"),
            "accelNoiseDensity": read_scalar(imu_yaml, "accelerometer_noise_density"),
            "accelRandomWalk": read_scalar(imu_yaml, "accelerometer_random_walk"),
            "isDefault": False,
        },
        source=f"EuRoC MAV sensor.yaml files (cam0, imu0), converted {datetime.now().date()}",
    )  # fmt: skip


def _csv_rows(path: Path):
    for line in path.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            yield [field.strip() for field in line.split(",")]


def _read_frames(mav0: Path) -> list[tuple[int, Path]]:
    """cam0's (time in ns, image path), in the file's order."""
    images = mav0 / "cam0" / "data"
    return [(int(t), resolve_inside(images, name)) for t, name, *_ in _csv_rows(mav0 / "cam0" / "data.csv")]


def _read_imu(path: Path) -> list[ImuSample]:
    """Each row as a gyroscope sample and an accelerometer sample at the row's time."""
    samples = []
    for t, wx, wy, wz, ax, ay, az, *_ in _csv_rows(path):
        samples.append(ImuSample(IMU_GYRO, int(t), float(wx), float(wy), float(wz)))
        samples.append(ImuSample(IMU_ACCEL, int(t), float(ax), float(ay), float(az)))
    return samples


def main(argv=None):
    return converter_main(argv, __doc__.splitlines()[0], "the sequence folder that holds mav0/", convert, DEFAULT_BITRATE)


if __name__ == "__main__":
    raise SystemExit(main())
