"""Writes a EuRoC segment for NativeSlamTest: cam0's frames as PNG, the IMU, and ORB-SLAM3's settings.

    python make_slam_test_assets.py [<seq_dir>] [--start S] [--seconds N] [--out DIR]

<seq_dir> is the sequence folder that holds mav0/, by default ~/datasets/euroc/V1_01_easy
(tools/datasets/fetch_euroc.sh). The segment is cam0's frames from --start seconds after the sequence's
first frame, for --seconds. The defaults, 40 s from 4 s in, give ORB-SLAM3 time to finish its IMU
initialisation (VIBA 2 ends about 26 s into this segment on the Mac) and leave 14 s tracked after it.
The output folder (by default phone-reconstruction/src/androidTest/assets/euroc, which git ignores) is
emptied first, then gets the files below. A folder that already holds something other than an earlier
segment (no frames/ in it) is refused rather than emptied, so a mistyped --out can't wipe a folder.

- frames/<t_ns>.png: each frame (752x480, 8-bit grayscale), named by its time. EuRoC stores its PNGs
  uncompressed; they are re-encoded losslessly with compression, which makes them about a third smaller;
- imu.csv: imu0's rows from 0.1 s before the first frame to the last frame, in EuRoC's columns:
  t (ns), gyro x y z (rad/s), accel x y z (m/s^2);
- settings.yaml: ORB-SLAM3's Examples/Monocular-Inertial/EuRoC.yaml from the fetched sources
  (tools/third_party/fetch_orbslam3.sh) without Camera.newWidth and Camera.newHeight, so ORB-SLAM3
  tracks the full 752x480 frames rather than shrinking them to 600x350. SlamSettingsWriter doesn't
  shrink the glasses' frames either.
"""

import argparse
import re
import shutil
import sys
from pathlib import Path

from PIL import Image

REPO = Path(__file__).resolve().parents[2]
DEFAULT_SEQUENCE = Path.home() / "datasets" / "euroc" / "V1_01_easy"
DEFAULT_OUT = REPO / "phone-reconstruction" / "src" / "androidTest" / "assets" / "euroc"
DEFAULT_SETTINGS = (
    REPO / "phone-reconstruction" / "src" / "main" / "cpp" / "slam" / "third_party" / "ORB_SLAM3"
    / "Examples" / "Monocular-Inertial" / "EuRoC.yaml"
)
IMU_LEAD_NS = 100_000_000
RESIZE_KEYS = ("Camera.newWidth", "Camera.newHeight")


def read_rows(path: Path) -> list[list[str]]:
    """The rows of a EuRoC data.csv, split at commas, without its # header."""
    rows = []
    for line in path.read_text().splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            rows.append([field.strip() for field in line.split(",")])
    return rows


def select_frames(rows: list[list[str]], start_s: float, seconds: float) -> list[tuple[int, str]]:
    """(t_ns, file) of the frames from start_s after the first frame, for seconds (end exclusive)."""
    frames = [(int(row[0]), row[1]) for row in rows]
    if not frames:
        raise ValueError("No frames in cam0/data.csv")
    first = frames[0][0] + round(start_s * 1e9)
    end = first + round(seconds * 1e9)
    chosen = [frame for frame in frames if first <= frame[0] < end]
    if not chosen:
        raise ValueError(f"No frames between {start_s} s and {start_s + seconds} s")
    return chosen


def select_imu(rows: list[list[str]], first_ns: int, last_ns: int) -> list[list[str]]:
    """The IMU rows from 0.1 s before first_ns to last_ns, both ends included."""
    return [row for row in rows if first_ns - IMU_LEAD_NS <= int(row[0]) <= last_ns]


def full_size_settings(text: str) -> str:
    """EuRoC.yaml without the keys that make ORB-SLAM3 resize each frame."""
    pattern = r"^(%s)\s*:.*\n" % "|".join(re.escape(key) for key in RESIZE_KEYS)
    out, removed = re.subn(pattern, "", text, flags=re.MULTILINE)
    if removed != len(RESIZE_KEYS):
        raise ValueError(f"Expected {', '.join(RESIZE_KEYS)} in the settings, found {removed} of them")
    return out


def write_assets(sequence: Path, out: Path, start_s: float, seconds: float, settings: Path) -> tuple[int, int]:
    """Writes the segment to out; returns (frames, IMU rows)."""
    mav0 = sequence / "mav0"
    frames = select_frames(read_rows(mav0 / "cam0" / "data.csv"), start_s, seconds)
    imu = select_imu(read_rows(mav0 / "imu0" / "data.csv"), frames[0][0], frames[-1][0])
    settings_text = full_size_settings(settings.read_text())

    if out.exists():
        if any(out.iterdir()) and not (out / "frames").is_dir():
            raise ValueError(f"{out} isn't empty and holds no frames/ of an earlier segment; not emptying it")
        shutil.rmtree(out)
    (out / "frames").mkdir(parents=True)
    for t_ns, name in frames:
        with Image.open(mav0 / "cam0" / "data" / name) as image:
            if image.mode != "L":
                raise ValueError(f"{name}: expected 8-bit grayscale, got {image.mode}")
            image.save(out / "frames" / f"{t_ns}.png", optimize=True)
    lines = ["# t (ns), gyro x y z (rad/s), accel x y z (m/s^2)"] + [",".join(row[:7]) for row in imu]
    (out / "imu.csv").write_text("\n".join(lines) + "\n")
    (out / "settings.yaml").write_text(settings_text)
    return len(frames), len(imu)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("sequence", type=Path, nargs="?", default=DEFAULT_SEQUENCE)
    parser.add_argument("--start", type=float, default=4.0, help="seconds after the first frame")
    parser.add_argument("--seconds", type=float, default=40.0)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--settings", type=Path, default=DEFAULT_SETTINGS, help="ORB-SLAM3's EuRoC.yaml")
    args = parser.parse_args(argv)
    try:
        frames, imu = write_assets(args.sequence, args.out, args.start, args.seconds, args.settings)
    except (OSError, ValueError) as e:
        print(e, file=sys.stderr)
        return 1
    print(f"Wrote {frames} frames and {imu} IMU rows to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
