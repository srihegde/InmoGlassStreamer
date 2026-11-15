"""Reads a Record-only capture's stream.bin: which glasses it is, the camera frames and the IMU.

stream.bin is the glasses' uplink byte stream in the wire format of streamwire.py. Times are seconds on the
glasses' clock, counted from the capture's first timestamp (a frame's pts is the camera's sensor time in
microseconds and an IMU sample's time is in nanoseconds, both on the same clock), so a frame time and an
IMU time are comparable.
"""

import json
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator

import numpy as np

from streamwire import IMU_ACCEL, IMU_GYRO, CodecConfig, Config, DeviceInfo, Frame, ImuBatch, read_messages


@dataclass
class Capture:
    """What a capture holds. IMU arrays are (n, 3) with their (n,) times, strictly increasing: samples with a
    repeated time stamp are dropped (the glasses pass SensorEvent.timestamp through as it comes) and
    counted in [dropped_gyro] and [dropped_accel]."""

    device_id: str
    width: int
    height: int
    codec_config: bytes
    frame_times: np.ndarray
    frame_data: list[bytes]
    gyro_times: np.ndarray
    gyro: np.ndarray
    accel_times: np.ndarray
    accel: np.ndarray
    device_info: dict = field(default_factory=dict)
    dropped_gyro: int = 0
    dropped_accel: int = 0


def read_capture(path) -> Capture:
    """Reads a capture file. Raises ValueError if it has no DeviceInfo with a deviceId, or no Config."""
    device_info, config, codec_config = None, None, b""
    pts, frames = [], []
    imu = {IMU_GYRO: ([], []), IMU_ACCEL: ([], [])}
    with open(path, "rb") as f:
        for message in read_messages(f):
            if isinstance(message, DeviceInfo):
                info = _parse_device_info(message.json)
                if device_info is not None and info["deviceId"] != device_info["deviceId"]:
                    raise ValueError(
                        f"{path} holds more than one pair of glasses: {device_info['deviceId']}, {info['deviceId']}"
                    )
                device_info = device_info or info
            elif isinstance(message, Config):
                if config is not None and (message.width, message.height) != (config.width, config.height):
                    raise ValueError(f"The video size changes within {path}: calibrate one resolution at a time")
                config = config or message
            elif isinstance(message, CodecConfig):
                codec_config = message.data
            elif isinstance(message, Frame):
                pts.append(message.pts_us)
                frames.append(message.data)
            elif isinstance(message, ImuBatch):
                for sample in message.samples:
                    if sample.kind in imu:
                        imu[sample.kind][0].append(sample.timestamp_ns)
                        imu[sample.kind][1].append((sample.x, sample.y, sample.z))
    if device_info is None:
        raise ValueError(
            f"{path} has no DeviceInfo with a deviceId: was it recorded with the current glasses app?"
        )
    if config is None:
        raise ValueError(f"{path} has no Config message: not a capture, or cut short")

    frame_ns = np.array(pts, dtype=np.int64) * 1000
    gyro_ns, gyro, dropped_gyro = _increasing(
        np.array(imu[IMU_GYRO][0], dtype=np.int64), np.array(imu[IMU_GYRO][1], dtype=np.float64).reshape(-1, 3)
    )
    accel_ns, accel, dropped_accel = _increasing(
        np.array(imu[IMU_ACCEL][0], dtype=np.int64), np.array(imu[IMU_ACCEL][1], dtype=np.float64).reshape(-1, 3)
    )
    stamps_ns = [frame_ns, gyro_ns, accel_ns]
    origin_ns = min((int(s.min()) for s in stamps_ns if len(s)), default=0)
    frame_times, gyro_times, accel_times = ((s - origin_ns) * 1e-9 for s in stamps_ns)
    return Capture(
        device_info["deviceId"], config.width, config.height, codec_config, frame_times, frames,
        gyro_times, gyro, accel_times, accel, device_info, dropped_gyro, dropped_accel,
    )  # fmt: skip


def decode_frames(capture: Capture) -> Iterator[np.ndarray]:
    """The capture's video as grayscale images (height, width) uint8, one per Frame, in order.

    Decodes with ffmpeg (Annex B in, raw gray out). Raises ValueError if there is no video, no codec
    config, or ffmpeg does not produce one image per frame.
    """
    if not capture.frame_data:
        raise ValueError("The capture has no video frames")
    if not capture.codec_config:
        raise ValueError("The capture has no codec config, so its video cannot be decoded")
    size = capture.width * capture.height
    with tempfile.TemporaryDirectory(prefix="calibrate_") as workdir:
        video = Path(workdir) / "video.h264"
        video.write_bytes(capture.codec_config + b"".join(capture.frame_data))
        command = [
            "ffmpeg", "-loglevel", "error", "-f", "h264", "-i", str(video),
            "-f", "rawvideo", "-pix_fmt", "gray", "-fps_mode", "passthrough", "pipe:1",
        ]  # fmt: skip
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        count = 0
        try:
            while len(raw := process.stdout.read(size)) == size:
                count += 1
                yield np.frombuffer(raw, dtype=np.uint8).reshape(capture.height, capture.width).copy()
            error = process.stderr.read().decode(errors="replace").strip()
        finally:
            process.kill()
            process.wait()
            process.stdout.close()
            process.stderr.close()
    if count != len(capture.frame_data):
        raise ValueError(
            f"ffmpeg decoded {count} images from {len(capture.frame_data)} frames of "
            f"{capture.width}x{capture.height}" + (f": {error}" if error else "")
        )


def _parse_device_info(text: str) -> dict:
    try:
        info = json.loads(text)
    except json.JSONDecodeError as e:
        raise ValueError(f"DeviceInfo is not JSON: {e}") from None
    if not isinstance(info, dict) or not isinstance(info.get("deviceId"), str) or not info["deviceId"]:
        raise ValueError("DeviceInfo has no deviceId")
    return info


def _increasing(times_ns: np.ndarray, samples: np.ndarray) -> tuple[np.ndarray, np.ndarray, int]:
    """The samples in time order with each time stamp once (the first of a repeat is kept), and how many
    were dropped. The spline and interpolation steps downstream need strictly increasing times."""
    order = np.argsort(times_ns, kind="stable")
    times_ns, samples = times_ns[order], samples[order]
    keep = np.ones(len(times_ns), dtype=bool)
    keep[1:] = np.diff(times_ns) > 0
    return times_ns[keep], samples[keep], int(len(keep) - keep.sum())
