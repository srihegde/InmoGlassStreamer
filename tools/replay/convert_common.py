"""What convert_euroc.py and convert_openloris.py share: reading the datasets' YAML and CSV-like
files, checking the images' size, cutting the IMU into batches, writing the .stream and its sidecar, and
the command line.

Both converters keep the dataset's own clock: a frame's pts_us is its camera timestamp in microseconds
and an IMU sample's timestamp_ns is its time in nanoseconds, both as the dataset states them (the
glasses do the same with their elapsedRealtime clock). So a pose the phone reports at a frame's pts is
at that time in the dataset's ground truth, with no offset to apply.
"""

import argparse
import json
import re
import tempfile
from pathlib import Path
from typing import Callable, Sequence

from PIL import Image

from h264 import encode_pngs
from streamwire import CameraPose, CodecConfig, Frame, ImuBatch, ImuSample, encode

IMU_BATCH_NS = 10_000_000
MAX_BATCH_SAMPLES = 512
# IMU readings this far outside the first and last frame's time are left out.
IMU_MARGIN_S = 0.2


def parse_time_ns(text: str) -> int:
    """Nanoseconds in a decimal seconds string such as "1560000110.92063832", exactly.

    A float can't do this: at 1.56e9 s it holds about 240 ns. Digits below a nanosecond are dropped.
    """
    match = re.fullmatch(r"(\d+)(?:\.(\d*))?", text.strip())
    if not match:
        raise ValueError(f"Not a time in seconds: {text!r}")
    seconds, fraction = match.group(1), (match.group(2) or "")
    return int(seconds) * 1_000_000_000 + int((fraction + "000000000")[:9])


def read_numbers(text: str, key: str) -> list[float]:
    """The numbers of the list under [key]: `key: [1, 2]`, or the `data: [...]` of a matrix under it.

    Comments are ignored, and the list may run over several lines. Raises ValueError if there is none.
    """
    text = without_comments(text)
    inline = re.search(rf"^[ \t]*{re.escape(key)}:[ \t]*\[([^\]]*)\]", text, re.MULTILINE)
    if inline is None:
        data = re.search(r"^[ \t]*data:[ \t]*\[([^\]]*)\]", yaml_block(text, key), re.MULTILINE)
        if data is None:
            raise ValueError(f"No list of numbers under {key}")
        inline = data
    try:
        return [float(v) for v in inline.group(1).split(",") if v.strip()]
    except ValueError:
        raise ValueError(f"The list under {key} has something that is not a number") from None


def read_scalar(text: str, key: str) -> float:
    """The number after `key:`. Raises ValueError if the key is missing or isn't followed by a number."""
    match = re.search(rf"^[ \t]*{re.escape(key)}:[ \t]*(\S+)", without_comments(text), re.MULTILINE)
    if match is None:
        raise ValueError(f"{key} is missing")
    try:
        return float(match.group(1))
    except ValueError:
        raise ValueError(f"{key} is {match.group(1)!r}, not a number") from None


def read_word(text: str, key: str) -> str:
    """The word after `key:`. Raises ValueError if the key is missing."""
    match = re.search(rf"^[ \t]*{re.escape(key)}:[ \t]*(\S+)", without_comments(text), re.MULTILINE)
    if match is None:
        raise ValueError(f"{key} is missing")
    return match.group(1)


def yaml_block(text: str, name: str) -> str:
    """The lines under `name:`, those indented deeper than it, up to the next line that isn't."""
    lines = without_comments(text).splitlines()
    for i, line in enumerate(lines):
        if re.fullmatch(rf"[ \t]*{re.escape(name)}:[ \t]*(![^\s]*)?", line):
            indent = len(line) - len(line.lstrip())
            block = []
            for follower in lines[i + 1 :]:
                if follower.strip() and len(follower) - len(follower.lstrip()) <= indent:
                    break
                block.append(follower)
            return "\n".join(block)
    raise ValueError(f"{name} is missing")


def resolve_inside(root: Path, relative: str) -> Path:
    """[relative] under [root], or ValueError if it leads out of [root]. File lists in a downloaded
    dataset are data, not to be trusted with paths."""
    root = Path(root).resolve()
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError(f"{relative!r} is outside {root}")
    return path


def trim_frames(frames: Sequence[tuple[int, object]], seconds: float | None) -> list[tuple[int, object]]:
    """The (time in ns, item) frames in the first [seconds] from the first one; all of them if None."""
    if not frames:
        raise ValueError("The sequence has no frames")
    if seconds is None:
        return list(frames)
    limit = frames[0][0] + round(seconds * 1e9)
    return [f for f in frames if f[0] <= limit]


def imu_in_span(
    samples: Sequence[ImuSample], first_ns: int, last_ns: int, margin_s: float = IMU_MARGIN_S
) -> list[ImuSample]:
    """The samples from [margin_s] before [first_ns] to [margin_s] after [last_ns]."""
    margin_ns = round(margin_s * 1e9)
    return [s for s in samples if first_ns - margin_ns <= s.timestamp_ns <= last_ns + margin_ns]


def batch_imu(samples: Sequence[ImuSample], window_ns: int = IMU_BATCH_NS) -> list[ImuBatch]:
    """Cuts time-ordered samples into batches of [window_ns] of data each: a batch starts at the
    first sample at least [window_ns] after the previous batch's first. A batch never exceeds the
    wire's 512 samples. Raises ValueError if the samples are not in time order."""
    batches: list[list[ImuSample]] = []
    previous_ns = None
    for s in samples:
        if previous_ns is not None and s.timestamp_ns < previous_ns:
            raise ValueError("IMU samples are not in time order")
        previous_ns = s.timestamp_ns
        if (
            not batches
            or s.timestamp_ns - batches[-1][0].timestamp_ns >= window_ns
            or len(batches[-1]) >= MAX_BATCH_SAMPLES
        ):
            batches.append([])
        batches[-1].append(s)
    return [ImuBatch(b) for b in batches]


def interleave_timeline(frames: Sequence[Frame], imu: Sequence[ImuBatch], poses: Sequence[CameraPose]) -> list:
    """The messages in time order. At the same microsecond a pose goes first, then IMU, then the frame,
    so what a frame needs has arrived before it does."""
    timed = (
        [(p.t_us, 0, p) for p in poses]
        + [(b.samples[0].timestamp_ns // 1000, 1, b) for b in imu]
        + [(f.pts_us, 2, f) for f in frames]
    )
    return [m for _, _, m in sorted(timed, key=lambda e: e[:2])]  # stable: each list keeps its order


def write_stream(
    out_path: Path, *, head: Sequence, frames: Sequence[tuple[int, Path]], width: int, height: int,
    fps: float, bitrate: int, imu: Sequence[ImuSample], poses: Sequence[CameraPose] = (),
) -> None:  # fmt: skip
    """Encodes the images and writes [head], the codec config, then frames, IMU batches and poses in time order.

    [head] is the messages before the codec config. [frames] are (time in ns, image path). Frame pts is
    the time in microseconds, truncated as the glasses' SENSOR_TIMESTAMP / 1000 is.
    """
    with tempfile.TemporaryDirectory(prefix="convert_") as workdir:
        codec_config, units = encode_pngs([png for _, png in frames], width, height, fps, bitrate, Path(workdir))
    messages = [Frame(is_key, t // 1000, data) for (t, _), (is_key, data) in zip(frames, units)]
    timeline = interleave_timeline(messages, batch_imu(imu), poses)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "wb") as f:
        for msg in [*head, CodecConfig(codec_config), *timeline]:
            f.write(encode(msg))


def write_sidecar(out_path: Path, sidecar: dict) -> None:
    Path(f"{out_path}.json").write_text(json.dumps(sidecar, indent=2) + "\n")


def without_comments(text: str) -> str:
    """[text] without its # comments (to the end of each line)."""
    return re.sub(r"#.*", "", text)


def check_image_size(png: Path, width: int, height: int, source: str) -> None:
    """Raises ValueError unless the image [png] is width x height, as [source] (a calibration file) says."""
    with Image.open(png) as image:
        if image.size != (width, height):
            raise ValueError(f"{png.name} is {image.size[0]}x{image.size[1]}, but {source} says {width}x{height}")


def converter_main(
    argv, description: str, seq_help: str, convert: Callable, default_bitrate: int, flags: Sequence[tuple[str, str]] = ()
) -> int:  # fmt: skip
    """A converter's command line: <seq_dir> <out> [--seconds N] [--bitrate B], plus [flags] (name and help of
    on/off options, given to [convert] as keyword arguments named after them). Returns the exit status."""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("seq_dir", type=Path, help=seq_help)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seconds", type=float, default=None, help="keep only the first N seconds of frames")
    parser.add_argument("--bitrate", type=int, default=default_bitrate)
    for flag, help_text in flags:
        parser.add_argument(flag, action="store_true", help=help_text)
    args = parser.parse_args(argv)
    if args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds must be above 0")
    options = {name: getattr(args, name) for name in (flag.lstrip("-").replace("-", "_") for flag, _ in flags)}

    try:
        frames, imu_samples = convert(args.seq_dir, args.out, args.seconds, args.bitrate, **options)
    except (OSError, ValueError, RuntimeError) as e:
        print(f"Can't convert {args.seq_dir}: {e}")
        return 1
    print(f"Wrote {args.out}: {frames} frames, {imu_samples} IMU samples, {args.out.stat().st_size / 1e6:.1f} MB")
    return 0
