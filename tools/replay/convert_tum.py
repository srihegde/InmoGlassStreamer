"""Converts a TUM RGB-D sequence into a .stream file in the glasses' wire format.

    python convert_tum.py <tum_dir> <out.stream> [--width 640] [--height 480] [--fps 30]
                          [--bitrate 2000000] [--no-poses]
                          [--drift-percent 0] [--yaw-drift-deg-per-m 0]
                          [--dropout-every-s 0] [--dropout-length-s 0] [--seed 7]

The file holds Config, CameraIntrinsics, SessionInfo and CodecConfig, then every frame and every
ground-truth pose merged in time order. --no-poses leaves out the intrinsics and all poses, as the
glasses do today. The drift and dropout options make the poses look like a tracker's (see drift.py).
Next to the output it writes <out.stream>.json describing how it was made.
"""

import argparse
import json
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path

from drift import apply_drift, apply_dropouts
from h264 import encode_pngs
from streamwire import CameraPose, CodecConfig, Config, Frame, SessionInfo, encode
from tum import (
    FR3_INTRINSICS,
    estimate_up,
    load_sequence,
    scale_intrinsics,
    to_relative_us,
)

SOURCE_WIDTH, SOURCE_HEIGHT = 640, 480
# Ground-truth poses this far outside the video's time span are left out.
POSE_MARGIN_S = 0.1


@dataclass(frozen=True)
class Drift:
    """How far the poses stray from the ground truth; the defaults leave them alone."""

    drift_percent: float = 0.0
    yaw_drift_deg_per_m: float = 0.0
    dropout_every_s: float = 0.0
    dropout_length_s: float = 0.0
    seed: int = 7

    def is_none(self) -> bool:
        return self.drift_percent == 0 and self.yaw_drift_deg_per_m == 0 and (
            self.dropout_every_s == 0 or self.dropout_length_s == 0
        )


def convert(tum_dir, out_path, width=640, height=480, fps=30, bitrate=2_000_000, include_poses=True, drift=Drift()):
    """Writes the .stream file and its .json sidecar. Returns (frame count, pose count)."""
    root = Path(tum_dir).resolve()
    out_path = Path(out_path)
    seq = load_sequence(root)
    if not seq.rgb:
        raise ValueError(f"{root} has no RGB images listed in rgb.txt")
    t0 = seq.rgb[0][0]
    t_last = seq.rgb[-1][0]

    with tempfile.TemporaryDirectory(prefix="convert_tum_") as workdir:
        codec_config, units = encode_pngs([path for _, path in seq.rgb], width, height, fps, bitrate, Path(workdir))

    # (t_us, message) pairs, so frames and poses can be merged by time.
    frames = []
    for (t, _), (is_keyframe, data) in zip(seq.rgb, units):
        t_us = to_relative_us(t, t0)
        frames.append((t_us, Frame(is_keyframe, t_us, data)))
    up = estimate_up([q for _, _, q in seq.groundtruth])
    poses = []
    if include_poses:
        for t, position, quaternion in seq.groundtruth:
            if t0 - POSE_MARGIN_S <= t <= t_last + POSE_MARGIN_S:
                t_us = to_relative_us(t, t0)
                poses.append(CameraPose(t_us, tuple(map(float, position)), tuple(map(float, quaternion))))
        poses = apply_drift(poses, up, drift.drift_percent, drift.yaw_drift_deg_per_m, drift.seed)
        poses = apply_dropouts(poses, drift.dropout_every_s, drift.dropout_length_s)

    head = [Config(width, height, 0)]
    if include_poses:
        head.append(scale_intrinsics(FR3_INTRINSICS, width / SOURCE_WIDTH, height / SOURCE_HEIGHT))
    name = root.name.removeprefix("rgbd_dataset_")
    head += [SessionInfo(tuple(map(float, up)), f"TUM {name}"), CodecConfig(codec_config)]

    # A pose goes before the frame with the same time. sort is stable, so each list keeps its order.
    timeline = sorted([(p.t_us, 0, p) for p in poses] + [(t, 1, m) for t, m in frames], key=lambda e: e[:2])

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "wb") as f:
        for msg in head:
            f.write(encode(msg))
        for _, _, msg in timeline:
            f.write(encode(msg))
    sidecar = {
        "t0": t0,
        "sequence": str(root),
        "width": width,
        "height": height,
        "fps": fps,
        "bitrate": bitrate,
        "drift": None if drift.is_none() else asdict(drift),
    }
    Path(f"{out_path}.json").write_text(json.dumps(sidecar, indent=2) + "\n")
    return len(frames), len(poses)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("tum_dir", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--bitrate", type=int, default=2_000_000)
    parser.add_argument("--no-poses", action="store_true", help="leave out the intrinsics and every pose")
    parser.add_argument("--drift-percent", type=float, default=0.0, help="position drift, %% of the path travelled")
    parser.add_argument("--yaw-drift-deg-per-m", type=float, default=0.0, help="heading drift about up, degrees per metre")
    parser.add_argument("--dropout-every-s", type=float, default=0.0, help="a tracking dropout every this many seconds")
    parser.add_argument("--dropout-length-s", type=float, default=0.0, help="how long each dropout lasts")
    parser.add_argument("--seed", type=int, default=7, help="picks the drift direction")
    args = parser.parse_args(argv)

    drift = Drift(args.drift_percent, args.yaw_drift_deg_per_m, args.dropout_every_s, args.dropout_length_s, args.seed)
    frames, poses = convert(
        args.tum_dir, args.out, args.width, args.height, args.fps, args.bitrate, include_poses=not args.no_poses,
        drift=drift,
    )
    print(f"Wrote {args.out}: {frames} frames, {poses} poses, {args.out.stat().st_size / 1e6:.1f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
