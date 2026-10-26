"""Measures a room model saved by the app against TUM's ground truth.

    python evaluate.py --tum <dir> --model <room.ply> --stream-json <x.stream.json>
                       [--sidecar <room.json>] [--depth-dir <room-depth>]

Prints a table and writes <room>.eval.json next to the model:
- accuracy (median and 90th percentile, metres) and completeness at 5 cm against a reference cloud
  fused from every 10th Kinect depth image with the ground-truth poses;
- with --sidecar: keyframes fused and skipped, the mean stage timings and the scales applied;
- with --depth-dir (the app's save_depth dump): each keyframe's depth against the Kinect image
  nearest in time, as dumped ("raw") and times the scale the app applied ("aligned").
"""

import argparse
import json
import statistics
from pathlib import Path

import numpy as np

from metrics import (
    MAX_DEPTH_M,
    MAX_TIME_GAP_S,
    MIN_DEPTH_M,
    accuracy_completeness,
    depth_errors,
    depth_ratios,
    load_ply,
    read_tum_depth,
    reference_cloud,
)
from tum import load_sequence

MODEL_SIZE = 448
# The reference cloud: every 10th Kinect image, one point per 1 cm voxel.
REFERENCE_EVERY_N = 10
REFERENCE_VOXEL_M = 0.01
STAGES = ("depth", "align", "fuse", "extract")


def sample_prediction(depth: np.ndarray, framing: dict, image_size: tuple[int, int], kinect_size: tuple[int, int]) -> np.ndarray:
    """The model's [depth] (448 x 448) at each Kinect pixel, as a (height, width) array; 0 where the
    pixel falls outside the framing's valid rectangle.

    A Kinect pixel maps to the streamed image (of [image_size], a resized copy of the colour image the
    Kinect depth is registered to), then through the framing (model = (image + 0.5) x scale + t - 0.5),
    and takes the nearest model pixel.
    """
    kinect_w, kinect_h = kinect_size
    image_w, image_h = image_size
    scale = float(framing["scale"])
    left, top, right, bottom = (int(v) for v in framing["valid"])
    u = np.arange(kinect_w, dtype=np.float64)
    v = np.arange(kinect_h, dtype=np.float64)
    image_u = (u + 0.5) * image_w / kinect_w - 0.5
    image_v = (v + 0.5) * image_h / kinect_h - 0.5
    cols = np.floor((image_u + 0.5) * scale + float(framing["tx"])).astype(int)  # floor(model + 0.5)
    rows = np.floor((image_v + 0.5) * scale + float(framing["ty"])).astype(int)
    col_ok = (cols >= max(left, 0)) & (cols < min(right, MODEL_SIZE))
    row_ok = (rows >= max(top, 0)) & (rows < min(bottom, MODEL_SIZE))
    sampled = np.zeros((kinect_h, kinect_w), dtype=np.float64)
    inside = np.outer(row_ok, col_ok)
    sampled[inside] = depth[np.ix_(rows[row_ok], cols[col_ok])].ravel()
    return sampled


def keyframe_summary(sidecar: dict) -> dict:
    """Counts, mean stage timings and scales from the app's room JSON."""
    keyframes = sidecar["keyframes"]
    scales = [float(k["scale_applied"]) for k in keyframes]
    measured = [float(k["per_keyframe_scale"]) for k in keyframes if k["per_keyframe_scale"] is not None]
    summary = {
        "fused": len(keyframes),
        "skipped": int(sidecar["skipped_candidates"]),
        "points": int(sidecar["points"]),
        "mean_timings_ms": {
            stage: statistics.fmean(float(k["timings_ms"][stage]) for k in keyframes) if keyframes else None
            for stage in STAGES
        },
        "scale_applied": _spread(scales),
        "per_keyframe_scale": {**_spread(measured), "count": len(measured)},
    }
    for key in ("settings", "processor", "framing", "duration_s"):
        if key in sidecar:
            summary[key] = sidecar[key]
    return summary


def depth_summary(seq, stream: dict, depth_dir: Path) -> dict:
    """Each dumped keyframe's depth against the nearest Kinect image within 20 ms, raw and aligned."""
    frames = json.loads((depth_dir / "frames.json").read_text())
    t0 = float(stream["t0"])
    image_size = (int(stream["width"]), int(stream["height"]))
    depth_times = np.array([t for t, _ in seq.depth])
    per_frame, unmatched = [], 0
    raw_ratios, aligned_ratios = [], []  # every compared pixel's Kinect / ours, for pooled medians
    for frame in frames:
        t_us = int(frame["t_us"])
        t = t0 + t_us / 1e6
        i = int(np.argmin(np.abs(depth_times - t)))
        if abs(depth_times[i] - t) > MAX_TIME_GAP_S:
            unmatched += 1
            continue
        gt = read_tum_depth(seq.depth[i][1])
        pred = np.fromfile(depth_dir / f"{t_us}.f32", dtype="<f4").reshape(MODEL_SIZE, MODEL_SIZE)
        sampled = sample_prediction(pred, frame["framing"], image_size, (gt.shape[1], gt.shape[0]))
        scale = float(frame["scale_applied"])
        raw, aligned = depth_errors(sampled, gt), depth_errors(sampled * scale, gt)
        ratios = depth_ratios(sampled, gt).astype(np.float32)
        raw_ratios.append(ratios)
        aligned_ratios.append(ratios / np.float32(scale))
        per_frame.append({"t_us": t_us, "kinect_dt_s": float(depth_times[i] - t), "scale_applied": scale,
                          "raw": raw, "aligned": aligned})
    used = [f for f in per_frame if f["raw"]["n"] > 0]
    return {
        "frames": len(used),
        "unmatched": unmatched,
        "raw": _over_keyframes([f["raw"] for f in used], raw_ratios),
        "aligned": _over_keyframes([f["aligned"] for f in used], aligned_ratios),
        "per_frame": per_frame,
    }


def evaluate(tum: Path, model: Path, stream_json: Path, sidecar: Path | None = None, depth_dir: Path | None = None) -> dict:
    seq = load_sequence(tum)
    stream = json.loads(Path(stream_json).read_text())
    ours, _ = load_ply(model)
    ref = reference_cloud(seq, every_n=REFERENCE_EVERY_N, voxel=REFERENCE_VOXEL_M, max_depth=MAX_DEPTH_M)
    result = {
        "model": str(model),
        "model_points": int(len(ours)),
        "stream": stream,
        "reference": {"points": int(len(ref)), "every_n": REFERENCE_EVERY_N, "voxel_m": REFERENCE_VOXEL_M,
                      "depth_range_m": [MIN_DEPTH_M, MAX_DEPTH_M]},
        "accuracy": accuracy_completeness(ours, ref),
    }
    if sidecar is not None:
        result["keyframes"] = keyframe_summary(json.loads(Path(sidecar).read_text()))
    if depth_dir is not None:
        result["depth"] = depth_summary(seq, stream, Path(depth_dir))
    return result


def format_table(result: dict) -> str:
    acc, ref = result["accuracy"], result["reference"]
    near, far = ref["depth_range_m"]
    rows = [
        ("Model", f"{Path(result['model']).name}: {result['model_points']:,} points, {acc['points_used']:,} inside the reference box"),
        ("Reference", f"{ref['points']:,} points (every {ref['every_n']}th Kinect image, "
                      f"{ref['voxel_m'] * 100:g} cm voxels, {near:g}-{far:g} m)"),
        ("Accuracy", f"median {acc['median_m'] * 100:.1f} cm, 90th percentile {acc['p90_m'] * 100:.1f} cm"),
        ("Completeness", f"{acc['completeness'] * 100:.1f}% of the reference within {acc['threshold_m'] * 100:.0f} cm"),
    ]
    if "keyframes" in result:
        k = result["keyframes"]
        t = k["mean_timings_ms"]
        rows += [
            ("Keyframes", f"{k['fused']} fused, {k['skipped']} skipped"),
            ("Stage means", ", ".join(f"{s} {t[s]:.0f} ms" for s in STAGES) if k["fused"] else "-"),
            ("Scale applied", _format_spread(k["scale_applied"])),
            ("Per-keyframe scale", f"{_format_spread(k['per_keyframe_scale'])}, {k['per_keyframe_scale']['count']} measured"),
        ]
    if "depth" in result:
        d = result["depth"]
        for which in ("raw", "aligned"):
            e = d[which]
            rows.append((f"Depth ({which})", f"AbsRel {e['abs_rel']:.3f}, delta1 {e['delta1']:.3f}, Kinect/ours "
                                              f"median {e['median_ratio']:.3f} (pooled {e['pooled_median_ratio']:.3f})"))
        rows.append(("Depth frames", f"{d['frames']} keyframes compared, {d['unmatched']} with no Kinect image within 20 ms"))
    width = max(len(name) for name, _ in rows)
    return "\n".join(f"{name:<{width}}  {value}" for name, value in rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--tum", type=Path, required=True, help="the TUM sequence folder")
    parser.add_argument("--model", type=Path, required=True, help="the room-*.ply saved by the app")
    parser.add_argument("--stream-json", type=Path, required=True, help="the .stream.json made with the recording")
    parser.add_argument("--sidecar", type=Path, help="the room-*.json saved with the model")
    parser.add_argument("--depth-dir", type=Path, help="the room-*-depth folder saved with save_depth")
    args = parser.parse_args(argv)

    result = evaluate(args.tum, args.model, args.stream_json, args.sidecar, args.depth_dir)
    out = args.model.with_suffix(".eval.json")
    out.write_text(json.dumps(result, indent=2) + "\n")
    print(format_table(result))
    print(f"Wrote {out}")
    return 0


def _over_keyframes(errors: list[dict], ratios: list[np.ndarray]) -> dict:
    """AbsRel and delta1 averaged over keyframes, the median of their Kinect/ours medians, the median
    Kinect/ours over all their pixels pooled (as the depth spike reported it), and the pixel count."""
    if not errors:
        nan = float("nan")
        return {"abs_rel": nan, "delta1": nan, "median_ratio": nan, "pooled_median_ratio": nan, "n": 0}
    return {
        "abs_rel": statistics.fmean(e["abs_rel"] for e in errors),
        "delta1": statistics.fmean(e["delta1"] for e in errors),
        "median_ratio": float(np.median([e["median_ratio"] for e in errors])),
        "pooled_median_ratio": float(np.median(np.concatenate(ratios))),
        "n": sum(e["n"] for e in errors),
    }


def _spread(values: list[float]) -> dict:
    if not values:
        return {"median": None, "min": None, "max": None}
    return {"median": float(np.median(values)), "min": min(values), "max": max(values)}


def _format_spread(s: dict) -> str:
    if s["median"] is None:
        return "-"
    return f"median {s['median']:.3f} ({s['min']:.3f}-{s['max']:.3f})"


if __name__ == "__main__":
    raise SystemExit(main())
