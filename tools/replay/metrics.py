"""Measures a saved room model against TUM's reference geometry, independently of the app's code.

The reference is the Kinect depth back-projected with the ground-truth poses. Accuracy is how far
our points are from it; completeness is how much of it our points cover.
"""

from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

from streamwire import CameraIntrinsics
from tum import FR3_INTRINSICS, TumSequence

# TUM depth PNGs hold depth x 5000 as 16-bit integers; 0 means no reading.
TUM_DEPTH_FACTOR = 5000.0
# The Kinect's near limit, and the depth range used for every comparison.
MIN_DEPTH_M = 0.3
MAX_DEPTH_M = 4.0
# A Kinect depth image is matched to a ground-truth pose or a keyframe only this close in time.
MAX_TIME_GAP_S = 0.02

_PLY_VERTEX = np.dtype(
    [("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("nx", "<f4"), ("ny", "<f4"), ("nz", "<f4"),
     ("red", "u1"), ("green", "u1"), ("blue", "u1")]
)
# Voxel keys are packed into one int64, 21 bits per axis.
_KEY_BITS = 21
_KEY_BIAS = 1 << (_KEY_BITS - 1)


def load_ply(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Reads the app's binary PLY: xyz (N, 3) float64 and rgb (N, 3) uint8."""
    data = Path(path).read_bytes()
    end = data.find(b"end_header\n")
    if not data.startswith(b"ply\n") or end < 0:
        raise ValueError(f"{path} is not a PLY file")
    header = data[:end].decode("ascii").splitlines()
    if "format binary_little_endian 1.0" not in header:
        raise ValueError(f"{path} is not binary little-endian")
    count = next(int(line.split()[2]) for line in header if line.startswith("element vertex "))
    vertices = np.frombuffer(data, dtype=_PLY_VERTEX, count=count, offset=end + len(b"end_header\n"))
    xyz = np.column_stack([vertices["x"], vertices["y"], vertices["z"]]).astype(np.float64)
    rgb = np.column_stack([vertices["red"], vertices["green"], vertices["blue"]])
    return xyz, rgb


def read_tum_depth(path: Path) -> np.ndarray:
    """A TUM depth PNG in metres (0 where the Kinect had no reading)."""
    return np.asarray(Image.open(path), dtype=np.float64) / TUM_DEPTH_FACTOR


def reference_cloud(
    seq: TumSequence,
    every_n: int = 10,
    voxel: float = 0.01,
    max_depth: float = MAX_DEPTH_M,
    intrinsics: CameraIntrinsics = FR3_INTRINSICS,
) -> np.ndarray:
    """Back-projects every [every_n]th Kinect depth image (kept within 0.3 m to [max_depth]) with the
    ground-truth pose interpolated at its time, then keeps one point per [voxel], the mean of its points.

    Depth images more than 20 ms from any ground-truth pose are skipped. The fr3 depth images are
    registered to the colour camera, hence its [intrinsics].
    """
    gt_times = np.array([t for t, _, _ in seq.groundtruth])
    gt_positions = np.array([p for _, p, _ in seq.groundtruth]).reshape(-1, 3)
    gt_quaternions = np.array([q for _, _, q in seq.groundtruth]).reshape(-1, 4)
    keys, sums, counts = _empty_voxels()
    pending = []
    for t, path in seq.depth[::every_n]:
        pose = _pose_at(gt_times, gt_positions, gt_quaternions, t)
        if pose is None:
            continue
        rotation, position = pose
        camera_points = _backproject(read_tum_depth(path), intrinsics, max_depth)
        pending.append(_voxel_sums(rotation.apply(camera_points) + position, voxel))
        if len(pending) == 16:
            keys, sums, counts = _merge_voxels([(keys, sums, counts), *pending])
            pending = []
    keys, sums, counts = _merge_voxels([(keys, sums, counts), *pending])
    return sums / counts[:, None]


def voxel_downsample(points: np.ndarray, voxel: float) -> np.ndarray:
    """One point per occupied voxel of side [voxel] (np.unique on floor(p / voxel)): the mean of its points."""
    _, sums, counts = _voxel_sums(np.asarray(points, dtype=np.float64), voxel)
    return sums / counts[:, None]


def accuracy_completeness(ours: np.ndarray, ref: np.ndarray, threshold: float = 0.05, crop_margin: float = 0.10) -> dict:
    """Accuracy: the median and 90th percentile of the distance from each of our points to the nearest
    reference point. Completeness: the share of reference points within [threshold] of one of ours.

    Only our points inside the reference's bounding box, grown by [crop_margin] metres on every side,
    count; parts of the room the Kinect never measured would otherwise count as errors.
    """
    ours = np.asarray(ours, dtype=np.float64).reshape(-1, 3)
    ref = np.asarray(ref, dtype=np.float64).reshape(-1, 3)
    used = crop_to_reference(ours, ref, crop_margin)
    result = {
        "median_m": float("nan"),
        "p90_m": float("nan"),
        "completeness": 0.0,
        "points_used": int(len(used)),
        "threshold_m": threshold,
        "crop_margin_m": crop_margin,
    }
    if len(used) == 0:
        return result
    to_ref, _ = cKDTree(ref).query(used, workers=-1)
    to_ours, _ = cKDTree(used).query(ref, distance_upper_bound=threshold, workers=-1)
    result["median_m"] = float(np.median(to_ref))
    result["p90_m"] = float(np.percentile(to_ref, 90))
    result["completeness"] = float(np.mean(to_ours <= threshold))
    return result


def crop_to_reference(ours: np.ndarray, ref: np.ndarray, margin: float) -> np.ndarray:
    """Our points inside the reference's bounding box, grown by [margin] metres on every side."""
    ours = np.asarray(ours, dtype=np.float64).reshape(-1, 3)
    low, high = ref.min(axis=0) - margin, ref.max(axis=0) + margin
    return ours[np.all((ours >= low) & (ours <= high), axis=1)]


def depth_errors(pred: np.ndarray, gt: np.ndarray) -> dict:
    """AbsRel and the share within 1.25x (delta1) over pixels with gt in [0.3, 4.0] m and pred > 0.

    median_ratio is the median of gt / pred: above 1 means our depth reads too close.
    """
    p, g = _valid_depth_pairs(pred, gt)
    n = len(p)
    if n == 0:
        return {"abs_rel": float("nan"), "delta1": float("nan"), "median_ratio": float("nan"), "n": 0}
    return {
        "abs_rel": float(np.mean(np.abs(p - g) / g)),
        "delta1": float(np.mean(np.maximum(p / g, g / p) < 1.25)),
        "median_ratio": float(np.median(g / p)),
        "n": n,
    }


def depth_ratios(pred: np.ndarray, gt: np.ndarray) -> np.ndarray:
    """gt / pred at the pixels [depth_errors] uses, for pooling over several images."""
    p, g = _valid_depth_pairs(pred, gt)
    return g / p


def _valid_depth_pairs(pred, gt) -> tuple[np.ndarray, np.ndarray]:
    pred = np.asarray(pred, dtype=np.float64)
    gt = np.asarray(gt, dtype=np.float64)
    mask = (gt >= MIN_DEPTH_M) & (gt <= MAX_DEPTH_M) & (pred > 0) & np.isfinite(pred)
    return pred[mask], gt[mask]


def _pose_at(times, positions, quaternions_wxyz, t):
    """The ground-truth (Rotation, position) at [t], interpolated; None if no pose is within 20 ms."""
    if len(times) == 0:
        return None
    i = int(np.searchsorted(times, t))
    neighbours = [j for j in (i - 1, i) if 0 <= j < len(times)]
    if min(abs(times[j] - t) for j in neighbours) > MAX_TIME_GAP_S:
        return None
    if len(neighbours) == 1 or times[i] == times[i - 1]:
        j = min(neighbours, key=lambda j: abs(times[j] - t))
        return _rotation(quaternions_wxyz[j : j + 1])[0], positions[j]
    a, b = i - 1, i
    alpha = (t - times[a]) / (times[b] - times[a])
    rotation = Slerp([0.0, 1.0], _rotation(quaternions_wxyz[[a, b]]))([alpha])[0]
    return rotation, (1 - alpha) * positions[a] + alpha * positions[b]


def _rotation(quaternions_wxyz) -> Rotation:
    q = np.asarray(quaternions_wxyz, dtype=np.float64).reshape(-1, 4)
    return Rotation.from_quat(q[:, [1, 2, 3, 0]])


def _backproject(depth: np.ndarray, k: CameraIntrinsics, max_depth: float) -> np.ndarray:
    """Camera-frame points (OpenCV axes) for the pixels with depth in [0.3, max_depth]."""
    v, u = np.nonzero((depth >= MIN_DEPTH_M) & (depth <= max_depth))
    z = depth[v, u]
    return np.column_stack([(u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z])


def _empty_voxels():
    return np.empty(0, dtype=np.int64), np.empty((0, 3)), np.empty(0)


def _voxel_sums(points: np.ndarray, voxel: float):
    """Per occupied voxel: its packed key, the sum of its points and how many there are."""
    cells = np.floor(points / voxel).astype(np.int64) + _KEY_BIAS
    if len(cells) and (cells.min() < 0 or cells.max() >= 1 << _KEY_BITS):
        raise ValueError(f"Points span more than {(1 << _KEY_BITS) * voxel:.0f} m; use a larger voxel")
    packed = (cells[:, 0] << (2 * _KEY_BITS)) | (cells[:, 1] << _KEY_BITS) | cells[:, 2]
    return _sum_by_key(packed, points, np.ones(len(points)))


def _merge_voxels(parts):
    return _sum_by_key(
        np.concatenate([k for k, _, _ in parts]),
        np.concatenate([s for _, s, _ in parts]),
        np.concatenate([c for _, _, c in parts]),
    )


def _sum_by_key(keys, sums, counts):
    unique, inverse = np.unique(keys, return_inverse=True)
    summed = np.column_stack([np.bincount(inverse, weights=sums[:, axis], minlength=len(unique)) for axis in range(3)])
    return unique, summed.reshape(-1, 3), np.bincount(inverse, weights=counts, minlength=len(unique))
