"""The glasses' wire format in Python: a port of stream-core's StreamWriter and StreamReader.

Each message is a type byte, a 4-byte payload length, then the payload; everything is big-endian.
Keep this file byte-for-byte compatible with stream-core's Kotlin code, which wire-golden.bin pins.
"""

import math
import struct
from dataclasses import dataclass
from typing import BinaryIO, Iterator

VERSION = 1

TRACKING_LOST, TRACKING_LIMITED, TRACKING_GOOD = 0, 1, 2

_TYPE_CONFIG = 1
_TYPE_CODEC_CONFIG = 2
_TYPE_FRAME = 3
_TYPE_CAMERA_INTRINSICS = 4
_TYPE_CAMERA_POSE = 5
_TYPE_SESSION_INFO = 6

_MAX_PAYLOAD_BYTES = 1 << 20
_MAX_DESCRIPTION_BYTES = 256
_NORM_TOLERANCE = 0.01
_VALID_ROTATIONS = (0, 90, 180, 270)
_FLAG_KEYFRAME = 1
_DISTORTION_NONE = 0
_DISTORTION_BROWN_CONRADY = 1

_HEADER = struct.Struct(">BI")
_CONFIG = struct.Struct(">Biii")
_FRAME_HEADER = struct.Struct(">Bq")
_INTRINSICS = struct.Struct(">ffffBfffff")
_POSE = struct.Struct(">qfffffffB")
_UP = struct.Struct(">fff")


@dataclass(frozen=True)
class Config:
    width: int
    height: int
    rotation: int = 0


@dataclass(frozen=True)
class CodecConfig:
    data: bytes


@dataclass(frozen=True)
class Frame:
    is_keyframe: bool
    pts_us: int
    data: bytes


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole model in pixels. distortion is (k1, k2, p1, p2, k3), or None for an undistorted image."""

    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, float, float, float, float] | None = None


@dataclass(frozen=True)
class CameraPose:
    """Camera-to-world, in metres, with OpenCV camera axes."""

    t_us: int
    position: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float]
    tracking: int = TRACKING_GOOD


@dataclass(frozen=True)
class SessionInfo:
    up: tuple[float, float, float]
    description: str


def encode(msg) -> bytes:
    """Returns the message in the wire format. Raises ValueError for what the reader would refuse."""
    if isinstance(msg, Config):
        type_, payload = _TYPE_CONFIG, _CONFIG.pack(VERSION, msg.width, msg.height, msg.rotation)
    elif isinstance(msg, CodecConfig):
        type_, payload = _TYPE_CODEC_CONFIG, msg.data
    elif isinstance(msg, Frame):
        flags = _FLAG_KEYFRAME if msg.is_keyframe else 0
        type_, payload = _TYPE_FRAME, _FRAME_HEADER.pack(flags, msg.pts_us) + msg.data
    elif isinstance(msg, CameraIntrinsics):
        model = _DISTORTION_NONE if msg.distortion is None else _DISTORTION_BROWN_CONRADY
        k1, k2, p1, p2, k3 = msg.distortion or (0.0, 0.0, 0.0, 0.0, 0.0)
        type_ = _TYPE_CAMERA_INTRINSICS
        payload = _INTRINSICS.pack(msg.fx, msg.fy, msg.cx, msg.cy, model, k1, k2, p1, p2, k3)
    elif isinstance(msg, CameraPose):
        if msg.tracking not in (TRACKING_LOST, TRACKING_LIMITED, TRACKING_GOOD):
            raise ValueError(f"Unknown tracking state {msg.tracking}")
        type_ = _TYPE_CAMERA_POSE
        payload = _POSE.pack(msg.t_us, *msg.position, *msg.quaternion_wxyz, msg.tracking)
    elif isinstance(msg, SessionInfo):
        description = msg.description.encode("utf-8")
        if len(description) > _MAX_DESCRIPTION_BYTES:
            raise ValueError(
                f"Description of {len(description)} bytes exceeds the {_MAX_DESCRIPTION_BYTES}-byte limit"
            )
        type_, payload = _TYPE_SESSION_INFO, _UP.pack(*msg.up) + description
    else:
        raise TypeError(f"Not a stream message: {msg!r}")
    if len(payload) > _MAX_PAYLOAD_BYTES:
        raise ValueError(f"Payload of {len(payload)} bytes exceeds the {_MAX_PAYLOAD_BYTES}-byte limit")
    return _HEADER.pack(type_, len(payload)) + payload


def read_messages(stream: BinaryIO) -> Iterator[object]:
    """Yields the messages in the stream until it ends cleanly between messages.

    Skips messages of an unknown type. Raises ValueError for malformed input, including a stream
    that ends partway through a message and a Config from a different protocol version.
    """
    while True:
        first = stream.read(1)
        if not first:
            return
        rest = _read_exactly(stream, _HEADER.size - 1, "Stream ended inside a message header")
        type_, length = _HEADER.unpack(first + rest)
        if length > _MAX_PAYLOAD_BYTES:
            raise ValueError(f"Payload length {length} is outside 0..{_MAX_PAYLOAD_BYTES}")
        payload = _read_exactly(stream, length, f"Stream ended inside a {length}-byte payload")

        if type_ == _TYPE_CONFIG:
            yield _parse_config(payload)
        elif type_ == _TYPE_CODEC_CONFIG:
            yield CodecConfig(payload)
        elif type_ == _TYPE_FRAME:
            yield _parse_frame(payload)
        elif type_ == _TYPE_CAMERA_INTRINSICS:
            yield _parse_intrinsics(payload)
        elif type_ == _TYPE_CAMERA_POSE:
            yield _parse_pose(payload)
        elif type_ == _TYPE_SESSION_INFO:
            yield _parse_session_info(payload)
        # Unknown type: its payload is already read and dropped, so go on to the next message.


def _read_exactly(stream: BinaryIO, count: int, error: str) -> bytes:
    chunks = []
    remaining = count
    while remaining:
        chunk = stream.read(remaining)
        if not chunk:
            raise ValueError(error)
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _parse_config(payload: bytes) -> Config:
    _require_size("Config", payload, _CONFIG.size)
    version, width, height, rotation = _CONFIG.unpack(payload)
    if version != VERSION:
        raise ValueError(f"Sender uses protocol version {version} but this tool uses version {VERSION}")
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid video size {width}x{height}")
    if rotation not in _VALID_ROTATIONS:
        raise ValueError(f"Invalid rotation {rotation}")
    return Config(width, height, rotation)


def _parse_frame(payload: bytes) -> Frame:
    if len(payload) < _FRAME_HEADER.size:
        raise ValueError(f"Frame payload is {len(payload)} bytes, shorter than its header")
    flags, pts_us = _FRAME_HEADER.unpack_from(payload)
    return Frame(bool(flags & _FLAG_KEYFRAME), pts_us, payload[_FRAME_HEADER.size :])


def _parse_intrinsics(payload: bytes) -> CameraIntrinsics:
    _require_size("CameraIntrinsics", payload, _INTRINSICS.size)
    fx, fy, cx, cy, model, k1, k2, p1, p2, k3 = _INTRINSICS.unpack(payload)
    # All nine floats must be finite, the distortion ones even when the model says there is none.
    _require_finite(fx, fy, cx, cy, k1, k2, p1, p2, k3)
    if fx <= 0 or fy <= 0:
        raise ValueError(f"Invalid focal length fx={fx}, fy={fy}")
    if model == _DISTORTION_NONE:
        return CameraIntrinsics(fx, fy, cx, cy, None)
    if model == _DISTORTION_BROWN_CONRADY:
        return CameraIntrinsics(fx, fy, cx, cy, (k1, k2, p1, p2, k3))
    raise ValueError(f"Unknown distortion model {model}")


def _parse_pose(payload: bytes) -> CameraPose:
    _require_size("CameraPose", payload, _POSE.size)
    t_us, px, py, pz, qw, qx, qy, qz, tracking = _POSE.unpack(payload)
    _require_finite(px, py, pz, qw, qx, qy, qz)
    _require_unit_length("Quaternion", qw, qx, qy, qz)
    if tracking not in (TRACKING_LOST, TRACKING_LIMITED, TRACKING_GOOD):
        raise ValueError(f"Unknown tracking state {tracking}")
    return CameraPose(t_us, (px, py, pz), (qw, qx, qy, qz), tracking)


def _parse_session_info(payload: bytes) -> SessionInfo:
    description_bytes = len(payload) - _UP.size
    if description_bytes < 0 or description_bytes > _MAX_DESCRIPTION_BYTES:
        raise ValueError(
            f"SessionInfo payload is {len(payload)} bytes, expected "
            f"{_UP.size}..{_UP.size + _MAX_DESCRIPTION_BYTES}"
        )
    up = _UP.unpack_from(payload)
    _require_finite(*up)
    _require_unit_length("Up vector", *up)
    try:
        description = payload[_UP.size :].decode("utf-8")
    except UnicodeDecodeError:
        raise ValueError("SessionInfo description is not valid UTF-8") from None
    return SessionInfo(up, description)


def _require_size(name: str, payload: bytes, expected: int) -> None:
    if len(payload) != expected:
        raise ValueError(f"{name} payload is {len(payload)} bytes, expected {expected}")


def _require_finite(*values: float) -> None:
    if not all(math.isfinite(v) for v in values):
        raise ValueError("Message contains a value that is not a finite number")


def _require_unit_length(what: str, *components: float) -> None:
    # Summed left to right in double, as the Kotlin reader does (sum() would be compensated).
    total = 0.0
    for c in components:
        total += c * c
    norm = math.sqrt(total)
    if norm < 1 - _NORM_TOLERANCE or norm > 1 + _NORM_TOLERANCE:
        raise ValueError(f"{what} has length {norm}, expected 1 within {_NORM_TOLERANCE}")
