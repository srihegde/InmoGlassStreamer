"""Reads a TUM RGB-D sequence (https://cvg.cit.tum.de/data/datasets/rgbd-dataset, CC BY 4.0)."""

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np
from scipy.spatial.transform import Rotation

from streamwire import CameraIntrinsics

# The Freiburg 3 colour camera at 640x480. The fr3 images are already undistorted.
FR3_INTRINSICS = CameraIntrinsics(535.4, 539.2, 320.1, 247.6)


@dataclass
class TumSequence:
    root: Path
    rgb: list[tuple[float, Path]]
    depth: list[tuple[float, Path]]
    # (t, position[3], quaternion_wxyz[4]): the camera-to-world pose, in metres.
    groundtruth: list[tuple[float, np.ndarray, np.ndarray]]


def load_sequence(root: Path) -> TumSequence:
    """Reads rgb.txt, depth.txt and groundtruth.txt from [root]. Lines starting with # are skipped."""
    root = Path(root)
    return TumSequence(
        root=root,
        rgb=[(float(row[0]), root / row[1]) for row in _rows(root / "rgb.txt")],
        depth=[(float(row[0]), root / row[1]) for row in _rows(root / "depth.txt")],
        groundtruth=[_groundtruth_entry(row) for row in _rows(root / "groundtruth.txt")],
    )


def tum_quaternion_to_wxyz(qx, qy, qz, qw) -> tuple[float, float, float, float]:
    """TUM writes quaternions as (qx, qy, qz, qw); the wire format wants (qw, qx, qy, qz)."""
    return (qw, qx, qy, qz)


def estimate_up(quaternions_wxyz: Sequence) -> np.ndarray:
    """The world's up direction: the normalised mean of each camera's -y axis in world.

    A camera's y axis points down, so -y is up for a camera held upright.
    """
    q = np.asarray(quaternions_wxyz, dtype=np.float64).reshape(-1, 4)
    camera_up = Rotation.from_quat(q[:, [1, 2, 3, 0]]).apply([0.0, -1.0, 0.0])
    mean = camera_up.mean(axis=0)
    norm = np.linalg.norm(mean)
    if norm < 1e-9:
        raise ValueError("The cameras' up directions cancel out, so there is no common up")
    return mean / norm


def scale_intrinsics(k: CameraIntrinsics, sx: float, sy: float) -> CameraIntrinsics:
    """Intrinsics for the image resized by [sx], [sy]. Pixel centres are at +0.5, hence the offset."""
    return CameraIntrinsics(
        fx=k.fx * sx,
        fy=k.fy * sy,
        cx=(k.cx + 0.5) * sx - 0.5,
        cy=(k.cy + 0.5) * sy - 0.5,
        distortion=k.distortion,
    )


def to_relative_us(t: float, t0: float) -> int:
    """Microseconds from [t0] to [t], rounded."""
    return round((t - t0) * 1e6)


def _rows(path: Path):
    for line in path.read_text().splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            yield line.split()


def _groundtruth_entry(row):
    t, tx, ty, tz, qx, qy, qz, qw = map(float, row[:8])
    return (t, np.array([tx, ty, tz]), np.array(tum_quaternion_to_wxyz(qx, qy, qz, qw)))
