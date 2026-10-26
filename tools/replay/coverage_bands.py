"""Shows where a room model misses TUM's reference, to explain its completeness.

    python coverage_bands.py --tum <dir> --model <room.ply> [--map <out.png>]

Each reference point (see metrics.reference_cloud) is put in a class by the distance to our nearest
point: covered (within 5 cm, what completeness counts), near miss (a model point 5-15 cm away) or
absent (nothing within 15 cm). The distance alone can't tell a surface we put in the wrong place
from the edge of a gap, so each near miss is split by the direction to that model point:
- along normal: within about 37 degrees of the local reference normal (|cos| > 0.8), so likely a
  displaced surface;
- gap edge: mostly sideways (|cos| < 0.5) and within 10 cm of an absent point, so likely the fringe
  of a region we don't have;
- unclear: the rest, including points whose neighbourhood isn't planar enough to have a normal.
The normal and the planarity come from the 80 nearest points of the reference thinned to 5 cm voxels,
a patch about 15 cm in radius. The reference is a shell a few centimetres thick (Kinect noise and
small pose errors over 250 views), so at the 1 cm scale a patch is a blob with no clear normal. The
tables give the classes for the whole reference and for bands of distance from the ground-truth
camera path. --map draws the classes seen from above.
"""

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree

from metrics import crop_to_reference, load_ply, reference_cloud, voxel_downsample
from tum import estimate_up, load_sequence

BANDS_M = ((0.0, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, math.inf))
COVERED_M = 0.05
NEAR_MISS_M = 0.15
# The crop accuracy_completeness uses, so "covered" here is exactly its completeness.
CROP_MARGIN_M = 0.10
# Splitting near misses: the normal of the reference around a point, at a scale well above the
# reference's thickness.
NORMAL_VOXEL_M = 0.05
NORMAL_NEIGHBOURS = 80
PLANARITY_MIN = 0.5  # (l2 - l3) / l1 of the neighbourhood's covariance eigenvalues l1 >= l2 >= l3
ALONG_NORMAL_COS = 0.8
SIDEWAYS_COS = 0.5
GAP_EDGE_M = 0.10
_CHUNK = 50_000

COVERED, ALONG_NORMAL, GAP_EDGE, UNCLEAR, ABSENT = range(5)
_NAMES = ("covered", "along_normal", "gap_edge", "unclear", "absent")
# Map colours.
_COLOURS = ((130, 130, 130), (40, 110, 220), (235, 150, 30), (240, 215, 120), (215, 60, 45))
_MAP_RESOLUTION_M = 0.01


@dataclass
class Classes:
    """Per reference point: the distance to our nearest point (inf beyond 15 cm), the class, the
    planarity of the neighbourhood for near misses (nan for the others), and whether a near miss is
    within 10 cm of an absent point, whatever the direction (False for the others)."""

    to_ours: np.ndarray
    labels: np.ndarray
    planarity: np.ndarray
    near_absent: np.ndarray


def classify(ours: np.ndarray, ref: np.ndarray) -> Classes:
    """Classes every reference point against our points (cropped as for completeness)."""
    used = crop_to_reference(ours, ref, CROP_MARGIN_M)
    to_ours = np.full(len(ref), np.inf)
    nearest = np.full((len(ref), 3), np.nan)
    if len(used):
        to_ours, index = cKDTree(used).query(ref, distance_upper_bound=NEAR_MISS_M, workers=-1)
        found = np.isfinite(to_ours)
        nearest[found] = used[index[found]]
    # Near misses start as UNCLEAR; the ones with a clear direction are relabelled below.
    labels = np.where(to_ours <= COVERED_M, COVERED, np.where(to_ours <= NEAR_MISS_M, UNCLEAR, ABSENT))
    planarity = np.full(len(ref), np.nan)
    near_absent = np.zeros(len(ref), dtype=bool)
    near = np.flatnonzero(labels == UNCLEAR)
    absent = ref[labels == ABSENT]
    by_gap = np.zeros(len(near), dtype=bool)
    if len(near) and len(absent):
        gap_distance, _ = cKDTree(absent).query(ref[near], distance_upper_bound=GAP_EDGE_M, workers=-1)
        by_gap = gap_distance <= GAP_EDGE_M
        near_absent[near] = by_gap
    thin = voxel_downsample(ref, NORMAL_VOXEL_M)
    if len(near) == 0 or len(thin) < 3:
        return Classes(to_ours, labels, planarity, near_absent)

    tree = cKDTree(thin)
    k = min(NORMAL_NEIGHBOURS, len(thin))
    for chunk in np.array_split(np.arange(len(near)), math.ceil(len(near) / _CHUNK)):
        points = near[chunk]
        normal, flatness = _local_planes(thin, tree, ref[points], k)
        offset = nearest[points] - ref[points]
        cos = np.abs(np.einsum("ij,ij->i", offset, normal)) / np.linalg.norm(offset, axis=1)
        planar = flatness >= PLANARITY_MIN
        label = np.full(len(points), UNCLEAR)
        label[planar & (cos < SIDEWAYS_COS) & by_gap[chunk]] = GAP_EDGE
        label[planar & (cos > ALONG_NORMAL_COS)] = ALONG_NORMAL
        labels[points] = label
        planarity[points] = flatness
    return Classes(to_ours, labels, planarity, near_absent)


def coverage_by_band(classes: Classes, ref: np.ndarray, path: np.ndarray, bands=BANDS_M) -> list[dict]:
    """One row for the whole reference, then one per band of distance from [path] (camera positions).

    Each row has the band's share of the reference; the shares of its points covered, near missed and
    absent; the band's share of all missed points; and the split of its near misses (along normal, gap
    edge, unclear), with the shares of them in a planar neighbourhood and within 10 cm of an absent
    point. Shares of an empty set are nan.
    """
    from_path, _ = cKDTree(path).query(ref, workers=-1)
    labels = classes.labels
    missed = labels != COVERED
    total_missed = int(missed.sum())
    masks = [("all", np.ones(len(ref), dtype=bool))]
    masks += [(_band_name(lo, hi), (from_path >= lo) & (from_path < hi)) for lo, hi in bands]
    rows = []
    for name, mask in masks:
        band = labels[mask]
        is_near = mask & (labels != COVERED) & (labels != ABSENT)
        near = labels[is_near]
        rows.append({
            "band": name,
            "share_of_reference": len(band) / len(ref),
            "covered": _share(band == COVERED),
            "near_miss": _share(len(near), len(band)),
            "absent": _share(band == ABSENT),
            "share_of_miss": int(missed[mask].sum()) / total_missed if total_missed else 0.0,
            "along_normal": _share(near == ALONG_NORMAL),
            "gap_edge": _share(near == GAP_EDGE),
            "unclear": _share(near == UNCLEAR),
            "planar": _share(classes.planarity[is_near] >= PLANARITY_MIN),
            "near_absent": _share(classes.near_absent[is_near]),
        })
    return rows


def format_rows(rows: list[dict]) -> str:
    def table(columns):
        lines = [f"{'Distance from path':<20}" + "".join(f"{title:>{width}}" for title, _, width in columns)]
        for r in rows:
            lines.append(f"{r['band']:<20}" + "".join(f"{_pct(r[key]):>{width}}" for _, key, width in columns))
        return lines

    classes = table([("Share of ref", "share_of_reference", 14), ("< 5 cm", "covered", 10),
                     ("5-15 cm", "near_miss", 10), ("> 15 cm", "absent", 10), ("Share of miss", "share_of_miss", 15)])
    split = table([("Near misses", "near_miss", 13), ("Along normal", "along_normal", 14),
                   ("Gap edge", "gap_edge", 10), ("Unclear", "unclear", 10), ("Planar", "planar", 10),
                   ("By absent", "near_absent", 11)])
    return "\n".join(
        classes
        + ["", "Near misses (a model point 5-15 cm away), split by the direction to that point (shares of near misses):"]
        + split
        + [f"Along normal: |cos| > {ALONG_NORMAL_COS} to the local reference normal. Gap edge: |cos| < {SIDEWAYS_COS} "
           f"and within {GAP_EDGE_M * 100:g} cm of an absent point. Planar: neighbourhood planarity >= {PLANARITY_MIN}. "
           f"By absent: within {GAP_EDGE_M * 100:g} cm of an absent point, whatever the direction."]
    )


def draw_map(ref: np.ndarray, labels: np.ndarray, up: np.ndarray, out: Path) -> None:
    """The reference seen from above (along -[up]) at 1 cm per pixel, each pixel coloured by the class
    most of the reference points in its column have: grey covered, blue along normal, orange gap
    edge, pale yellow unclear, red absent."""
    up = up / np.linalg.norm(up)
    across = np.cross(up, [1.0, 0.0, 0.0])
    across /= np.linalg.norm(across)
    along = np.cross(up, across)
    flat = np.column_stack([ref @ across, ref @ along])
    cells = ((flat - flat.min(axis=0)) / _MAP_RESOLUTION_M).astype(int)
    width, height = cells.max(axis=0) + 1
    pixel = (height - 1 - cells[:, 1]) * width + cells[:, 0]
    counts = np.stack([np.bincount(pixel[labels == k], minlength=width * height) for k in range(len(_NAMES))])
    palette = np.array([(255, 255, 255), *_COLOURS], dtype=np.uint8)
    image = palette[np.where(counts.sum(axis=0) > 0, counts.argmax(axis=0) + 1, 0)]
    Image.fromarray(image.reshape(height, width, 3)).save(out)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--tum", type=Path, required=True, help="the TUM sequence folder")
    parser.add_argument("--model", type=Path, required=True, help="the room-*.ply saved by the app")
    parser.add_argument("--map", type=Path, help="also save a top-down map of the classes as this PNG")
    args = parser.parse_args(argv)

    seq = load_sequence(args.tum)
    ref = reference_cloud(seq)
    ours, _ = load_ply(args.model)
    path = np.array([p for _, p, _ in seq.groundtruth])
    classes = classify(ours, ref)
    print(f"{args.model.name} against {len(ref):,} reference points")
    print(format_rows(coverage_by_band(classes, ref, path)))
    near = ~np.isnan(classes.planarity)
    if near.any():
        print(f"Median planarity of the near misses' neighbourhoods: {np.median(classes.planarity[near]):.2f}")
    if args.map is not None:
        draw_map(ref, classes.labels, estimate_up([q for _, _, q in seq.groundtruth]), args.map)
        print(f"Wrote {args.map}")
    return 0


def _local_planes(cloud: np.ndarray, tree: cKDTree, points: np.ndarray, k: int) -> tuple[np.ndarray, np.ndarray]:
    """For each of [points], the normal of its k nearest points in [cloud] (the covariance's smallest
    eigenvector) and their planarity (l2 - l3) / l1."""
    _, neighbours = tree.query(points, k=k, workers=-1)
    patch = cloud[neighbours.reshape(len(points), k)]
    centred = patch - patch.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(np.einsum("nki,nkj->nij", centred, centred) / k)  # ascending
    planarity = (values[:, 1] - values[:, 0]) / np.maximum(values[:, 2], 1e-18)
    return vectors[:, :, 0], planarity


def _share(selected, total=None) -> float:
    """The share of True in a boolean array, or [selected] out of [total]; nan for an empty set."""
    if total is None:
        total, selected = len(selected), int(np.sum(selected))
    return selected / total if total else float("nan")


def _band_name(lo: float, hi: float) -> str:
    return f"{lo:g}+ m" if math.isinf(hi) else f"{lo:g}-{hi:g} m"


def _pct(x: float) -> str:
    return "-" if math.isnan(x) else f"{x * 100:.1f}%"


if __name__ == "__main__":
    raise SystemExit(main())
