"""Extracts a few TUM RGB-D frames, with their Kinect depth, for the on-phone depth spike.

    python spike_assets.py <tum_dir> <out_dir> --count 5

Picks --count RGB frames evenly spaced through rgb.txt (the centre of each of --count equal
segments) and pairs each with the depth frame nearest in time, which must be within 20 ms. Writes
rgb_<i>.png, a copy of the RGB image, and depth_<i>.f32, the depth as 640x480 little-endian float32
metres (PNG value / 5000), where 0 means no reading.
"""

import argparse
import shutil
import sys
from pathlib import Path

import numpy as np
from PIL import Image

MAX_GAP_S = 0.020
DEPTH_SCALE = 5000.0
WIDTH, HEIGHT = 640, 480


def read_index(path):
    """Returns (timestamp, relative file) pairs from a TUM rgb.txt or depth.txt."""
    entries = []
    for line in path.read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        stamp, name = line.split()[:2]
        entries.append((float(stamp), name))
    return entries


def pick_evenly(entries, count):
    """Returns [count] entries, one from the centre of each of [count] equal segments."""
    if count < 1 or count > len(entries):
        raise ValueError(f"Can't pick {count} frames from {len(entries)}")
    return [entries[int((i + 0.5) * len(entries) / count)] for i in range(count)]


def nearest(entries, stamp):
    """Returns the entry whose timestamp is closest to [stamp], or None if it is over 20 ms away."""
    best = min(entries, key=lambda entry: abs(entry[0] - stamp))
    return best if abs(best[0] - stamp) <= MAX_GAP_S else None


def depth_metres(path):
    """Reads a TUM 16-bit depth PNG as float32 metres, keeping 0 as 'no reading'."""
    raw = np.asarray(Image.open(path), dtype=np.float32)
    if raw.shape != (HEIGHT, WIDTH):
        raise ValueError(f"{path}: expected {WIDTH}x{HEIGHT} depth, got {raw.shape[1]}x{raw.shape[0]}")
    return raw / DEPTH_SCALE


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("tum_dir", type=Path)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--count", type=int, default=5)
    args = parser.parse_args(argv)

    rgb = read_index(args.tum_dir / "rgb.txt")
    depth = read_index(args.tum_dir / "depth.txt")
    args.out_dir.mkdir(parents=True, exist_ok=True)
    for i, (stamp, rgb_name) in enumerate(pick_evenly(rgb, args.count)):
        match = nearest(depth, stamp)
        if match is None:
            sys.exit(f"No depth frame within {MAX_GAP_S * 1000:.0f} ms of RGB frame {rgb_name}")
        shutil.copyfile(args.tum_dir / rgb_name, args.out_dir / f"rgb_{i}.png")
        depth_metres(args.tum_dir / match[1]).astype("<f4").tofile(args.out_dir / f"depth_{i}.f32")
        print(f"{i}: {rgb_name} + {match[1]} ({abs(match[0] - stamp) * 1000:.1f} ms apart)")


if __name__ == "__main__":
    main()
