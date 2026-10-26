"""Makes ground-truth poses look like a tracker's: drift that grows with distance, and dropouts.

The drift model: with s(t) the path length travelled up to pose t and p0 the first position,
    position' = p0 + R_yaw(t) (p - p0) + s(t) x drift_percent / 100 x u
    rotation' = R_yaw(t) q
where R_yaw(t) turns by s(t) x yaw_deg_per_m degrees about the up direction, and u is one random
unit vector for the whole run.
"""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from streamwire import TRACKING_LOST, CameraPose


def apply_drift(
    poses: list[CameraPose], up: np.ndarray, drift_percent: float, yaw_deg_per_m: float, seed: int
) -> list[CameraPose]:
    """Returns [poses] (in time order) with the drift above; timestamps and tracking are kept."""
    if not poses:
        return []
    positions = np.array([p.position for p in poses], dtype=np.float64)
    steps = np.linalg.norm(np.diff(positions, axis=0), axis=1)
    travelled = np.concatenate([[0.0], np.cumsum(steps)])
    up = np.asarray(up, dtype=np.float64) / np.linalg.norm(up)
    u = np.random.default_rng(seed).normal(size=3)
    u /= np.linalg.norm(u)

    yaw = Rotation.from_rotvec(np.outer(np.radians(travelled * yaw_deg_per_m), up))
    p0 = positions[0]
    moved = p0 + yaw.apply(positions - p0) + np.outer(travelled * drift_percent / 100.0, u)
    q = np.array([p.quaternion_wxyz for p in poses], dtype=np.float64)
    turned = (yaw * Rotation.from_quat(q[:, [1, 2, 3, 0]])).as_quat()

    return [
        replace(pose, position=tuple(map(float, p)), quaternion_wxyz=(float(r[3]), float(r[0]), float(r[1]), float(r[2])))
        for pose, p, r in zip(poses, moved, turned)
    ]


def apply_dropouts(poses: list[CameraPose], every_s: float, length_s: float) -> list[CameraPose]:
    """Marks tracking lost for poses in [k x every + every / 2, + length), k = 0, 1, …

    Times are the poses' own, in seconds from the stream's zero. No dropouts if either value is 0.
    """
    if every_s <= 0 or length_s <= 0:
        return list(poses)

    def lost(t_us: int) -> bool:
        since = t_us / 1e6 - every_s / 2
        return since >= 0 and since % every_s < length_s

    return [replace(p, tracking=TRACKING_LOST) if lost(p.t_us) else p for p in poses]
