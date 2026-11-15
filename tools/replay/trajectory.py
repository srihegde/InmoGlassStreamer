"""Scores an estimated camera trajectory against ground truth: ATE, RPE and scale.

    python trajectory.py --est est.txt --gt gt.txt [--gt-format euroc|tum] [--max-dt 0.02] [--delta 1.0]

Both are camera-to-world poses. The estimate is a TUM file (t tx ty tz qx qy qz qw; seconds, metres).
The ground truth is a TUM file, or with --gt-format euroc a EuRoC state_groundtruth_estimate0/data.csv.
EuRoC's ground truth is the pose of the body (the IMU), so it is turned into cam0's pose with T_BS from
mav0/cam0/sensor.yaml next to it; without that, cam0's 7 cm lever arm would count as tracking error.

Poses are paired by nearest timestamp (within --max-dt seconds, each ground-truth pose used once). Then:
- ATE: the RMSE of the positions after the best rigid alignment (Umeyama without scale);
- scale: the estimate's size relative to the ground truth (Umeyama sim(3)); reported, not applied;
- RPE: the RMSE of the error in relative motion over --delta seconds, translation and rotation.
"""

import argparse
import re
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def load_tum(path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Times (s), positions (N, 3) and xyzw quaternions (N, 4) from a TUM file; # lines are skipped."""
    rows = [line.split() for line in Path(path).read_text().splitlines() if line.strip() and not line.startswith("#")]
    data = np.array(rows, dtype=np.float64).reshape(-1, 8)
    return data[:, 0], data[:, 1:4], data[:, 4:8]


def load_euroc_groundtruth(path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Like load_tum, for EuRoC's ground-truth CSV, as cam0 poses: T_world_cam0 = T_world_body · T_BS."""
    path = Path(path)
    data = np.loadtxt(path, delimiter=",", comments="#", ndmin=2)
    t = data[:, 0] * 1e-9
    body = Rotation.from_quat(data[:, 4:8], scalar_first=True)
    t_bs = _read_t_bs(path.parent.parent / "cam0" / "sensor.yaml")
    p = data[:, 1:4] + body.apply(t_bs[:3, 3])
    q = (body * Rotation.from_matrix(t_bs[:3, :3])).as_quat()
    return t, p, q


def _read_t_bs(sensor_yaml: Path) -> np.ndarray:
    """The 4x4 T_BS matrix from a EuRoC sensor.yaml (the sensor's pose in the body frame)."""
    if not sensor_yaml.is_file():
        raise FileNotFoundError(f"{sensor_yaml} is needed to turn EuRoC's body poses into camera poses")
    match = re.search(r"T_BS:.*?data:\s*\[([^\]]*)\]", sensor_yaml.read_text(), re.DOTALL)
    if not match:
        raise ValueError(f"No T_BS matrix in {sensor_yaml}")
    return np.array([float(v) for v in match.group(1).split(",")]).reshape(4, 4)


def associate(t_a, t_b, max_dt=0.02) -> np.ndarray:
    """(K, 2) index pairs (i into [t_a], j into [t_b]) with |t_a[i] - t_b[j]| <= [max_dt], sorted by i.

    Like TUM's associate.py: the closest candidate pairs are taken first, and each index is used once.
    [t_b] must be sorted.
    """
    t_a, t_b = np.asarray(t_a, dtype=np.float64), np.asarray(t_b, dtype=np.float64)
    lo = np.searchsorted(t_b, t_a - max_dt, side="left")
    hi = np.searchsorted(t_b, t_a + max_dt, side="right")
    candidates = [(abs(t_a[i] - t_b[j]), i, j) for i in range(len(t_a)) for j in range(lo[i], hi[i])]
    used_a, used_b, pairs = set(), set(), []
    for _, i, j in sorted(candidates):
        if i not in used_a and j not in used_b:
            used_a.add(i)
            used_b.add(j)
            pairs.append((i, j))
    return np.array(sorted(pairs), dtype=np.int64).reshape(-1, 2)


def align_se3(p_est, p_gt) -> tuple[np.ndarray, np.ndarray]:
    """R, t minimising sum |R p_est + t - p_gt|^2 (Umeyama 1991, without scale)."""
    r, t, _ = _umeyama(np.asarray(p_est, dtype=np.float64), np.asarray(p_gt, dtype=np.float64), with_scale=False)
    return r, t


def ate_rmse(p_est, p_gt) -> float:
    """The RMSE of the position error (metres) after align_se3."""
    p_est, p_gt = np.asarray(p_est, dtype=np.float64), np.asarray(p_gt, dtype=np.float64)
    r, t = align_se3(p_est, p_gt)
    residual = p_est @ r.T + t - p_gt
    return float(np.sqrt(np.mean(np.sum(residual**2, axis=1))))


def scale_factor(p_est, p_gt) -> float:
    """The estimate's size relative to the ground truth: the scale s minimising
    sum |s R p_gt + t - p_est|^2. 1.05 means the estimate is 5% too big."""
    _, _, s = _umeyama(np.asarray(p_gt, dtype=np.float64), np.asarray(p_est, dtype=np.float64), with_scale=True)
    return s


def rpe(t, p_est, q_est, p_gt, q_gt, delta_s=1.0) -> dict:
    """Relative pose error over [delta_s] seconds for poses already paired (one time [t] for both).

    For each pose i, j is the pose closest to t_i + delta_s (skipped if more than 5% of delta_s away,
    e.g. across a tracking gap). The error is E = (G_i^-1 G_j)^-1 (P_i^-1 P_j), with G the ground truth
    and P the estimate; it needs no alignment. Returns the RMSE of |translation(E)| (metres) and of
    angle(E) (degrees), and the number of pairs used.
    """
    t = np.asarray(t, dtype=np.float64)
    est = _poses(p_est, q_est)
    gt = _poses(p_gt, q_gt)
    trans, rot = [], []
    for i in range(len(t)):
        target = t[i] + delta_s
        j = int(np.searchsorted(t, target))
        j = min((k for k in (j - 1, j) if i < k < len(t)), key=lambda k: abs(t[k] - target), default=None)
        if j is None or abs(t[j] - target) > 0.05 * delta_s:
            continue
        error = np.linalg.inv(np.linalg.inv(gt[i]) @ gt[j]) @ (np.linalg.inv(est[i]) @ est[j])
        trans.append(np.linalg.norm(error[:3, 3]))
        rot.append(np.degrees(Rotation.from_matrix(error[:3, :3]).magnitude()))
    if not trans:
        return {"trans_rmse_m": float("nan"), "rot_rmse_deg": float("nan"), "pairs": 0}
    return {
        "trans_rmse_m": float(np.sqrt(np.mean(np.square(trans)))),
        "rot_rmse_deg": float(np.sqrt(np.mean(np.square(rot)))),
        "pairs": len(trans),
    }


def _poses(p, q) -> np.ndarray:
    """(N, 4, 4) homogeneous matrices from positions and xyzw quaternions."""
    poses = np.tile(np.eye(4), (len(p), 1, 1))
    poses[:, :3, :3] = Rotation.from_quat(np.asarray(q, dtype=np.float64)).as_matrix()
    poses[:, :3, 3] = p
    return poses


def _umeyama(x: np.ndarray, y: np.ndarray, with_scale: bool) -> tuple[np.ndarray, np.ndarray, float]:
    """R, t, s minimising sum |s R x + t - y|^2 over corresponding rows of [x] and [y]."""
    if len(x) < 3:
        raise ValueError("Alignment needs at least 3 paired positions")
    mx, my = x.mean(axis=0), y.mean(axis=0)
    xc, yc = x - mx, y - my
    u, d, vt = np.linalg.svd(yc.T @ xc / len(x))
    sign = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        sign[2, 2] = -1.0
    r = u @ sign @ vt
    s = float(np.trace(np.diag(d) @ sign) / np.mean(np.sum(xc**2, axis=1))) if with_scale else 1.0
    return r, my - s * r @ mx, s


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--est", required=True, type=Path, help="estimated trajectory, TUM format")
    parser.add_argument("--gt", required=True, type=Path, help="ground truth")
    parser.add_argument("--gt-format", choices=("euroc", "tum"), default="tum")
    parser.add_argument("--max-dt", type=float, default=0.02, help="pairing tolerance, seconds")
    parser.add_argument("--delta", type=float, default=1.0, help="RPE interval, seconds")
    args = parser.parse_args()

    t_est, p_est, q_est = load_tum(args.est)
    t_gt, p_gt, q_gt = load_euroc_groundtruth(args.gt) if args.gt_format == "euroc" else load_tum(args.gt)
    pairs = associate(t_est, t_gt, args.max_dt)
    if len(pairs) < 3:
        raise SystemExit(f"Only {len(pairs)} poses pair up within {args.max_dt} s; are the clocks the same?")
    i, j = pairs[:, 0], pairs[:, 1]
    errors = rpe(t_est[i], p_est[i], q_est[i], p_gt[j], q_gt[j], args.delta)

    print(f"Paired poses        {len(pairs)} of {len(t_est)} estimated "
          f"({t_est[i[-1]] - t_est[i[0]]:.1f} s of the ground truth's {t_gt[-1] - t_gt[0]:.1f} s)")
    print(f"ATE RMSE            {ate_rmse(p_est[i], p_gt[j]):.4f} m")
    print(f"Scale factor        {scale_factor(p_est[i], p_gt[j]):.4f}")
    print(f"{f'RPE over {args.delta:g} s':20}{errors['trans_rmse_m']:.4f} m, {errors['rot_rmse_deg']:.3f} deg "
          f"({errors['pairs']} pairs)")


if __name__ == "__main__":
    main()
