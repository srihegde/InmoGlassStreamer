"""Encodes images to H.264 with ffmpeg and cuts the Annex B output into the units the stream carries."""

import re
import subprocess
from pathlib import Path

_START_CODE = re.compile(b"\x00\x00\x01")
_START_CODE_4 = b"\x00\x00\x00\x01"

_NAL_IDR, _NAL_SEI, _NAL_SPS, _NAL_PPS, _NAL_AUD = 5, 6, 7, 8, 9


def split_nal_units(annexb: bytes) -> list[bytes]:
    """Cuts an Annex B byte stream into NAL units, each keeping its 3- or 4-byte start code."""
    starts = []
    for match in _START_CODE.finditer(annexb):
        p = match.start()
        # A zero just before 00 00 01 makes it a 4-byte start code.
        starts.append(p - 1 if p > 0 and annexb[p - 1] == 0 else p)
    ends = starts[1:] + [len(annexb)]
    return [annexb[s:e] for s, e in zip(starts, ends)]


def group_access_units(nals: list[bytes]) -> tuple[bytes, list[tuple[bool, bytes]]]:
    """Groups NAL units into frames, each starting at an access unit delimiter.

    Returns the codec config (the first SPS and PPS, each with a 4-byte start code) and one
    (is_keyframe, data) per frame. A frame's data is its units without the delimiter, parameter
    sets and SEI. Raises ValueError if there is no SPS or PPS, or a picture before the first delimiter.
    """
    sps = pps = None
    units: list[list[bytes]] = []
    for nal in nals:
        nal_type = _nal_type(nal)
        if nal_type == _NAL_AUD:
            units.append([])
        elif nal_type == _NAL_SPS:
            sps = sps or nal
        elif nal_type == _NAL_PPS:
            pps = pps or nal
        elif nal_type != _NAL_SEI:
            if not units:
                raise ValueError("The stream has a picture before its first access unit delimiter")
            units[-1].append(nal)
    if sps is None or pps is None:
        raise ValueError("The stream has no SPS and PPS")
    codec_config = _START_CODE_4 + _payload(sps) + _START_CODE_4 + _payload(pps)
    frames = [(any(_nal_type(n) == _NAL_IDR for n in unit), b"".join(unit)) for unit in units]
    return codec_config, frames


def encode_pngs(
    pngs: list[Path], width: int, height: int, fps: float, bitrate: int, workdir: Path
) -> tuple[bytes, list[tuple[bool, bytes]]]:
    """Encodes the images, in order, as constant-rate baseline H.264 with a keyframe every second.

    Returns what group_access_units does. Uses [workdir] for symlinks and ffmpeg's output. Raises
    RuntimeError if ffmpeg fails or doesn't produce one frame per image.
    """
    workdir = Path(workdir)
    workdir.mkdir(parents=True, exist_ok=True)
    for stale in workdir.glob("f_*.png"):
        stale.unlink()
    for i, png in enumerate(pngs):
        (workdir / f"f_{i:06d}.png").symlink_to(Path(png).resolve())

    output = workdir / "out.h264"
    gop = round(fps)
    command = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-framerate", str(fps), "-i", str(workdir / "f_%06d.png"),
        "-vf", f"scale={width}:{height}", "-pix_fmt", "yuv420p",
        "-c:v", "libx264", "-profile:v", "baseline", "-bf", "0",
        "-g", str(gop), "-keyint_min", str(gop), "-sc_threshold", "0",
        "-b:v", str(bitrate), "-maxrate", str(bitrate), "-bufsize", str(bitrate),
        "-x264-params", "aud=1",
        "-f", "h264", str(output),
    ]  # fmt: skip
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f"ffmpeg failed with exit code {result.returncode}: {result.stderr.strip()}")

    codec_config, frames = group_access_units(split_nal_units(output.read_bytes()))
    if len(frames) != len(pngs):
        raise RuntimeError(f"ffmpeg produced {len(frames)} frames from {len(pngs)} images")
    return codec_config, frames


def _start_code_length(nal: bytes) -> int:
    return 4 if nal[2] == 0 else 3


def _nal_type(nal: bytes) -> int:
    return nal[_start_code_length(nal)] & 0x1F


def _payload(nal: bytes) -> bytes:
    return nal[_start_code_length(nal) :]
