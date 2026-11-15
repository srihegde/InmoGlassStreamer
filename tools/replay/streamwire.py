"""The glasses' wire format in Python: a port of stream-core's StreamWriter and StreamReader.

Each message is a type byte, a 4-byte payload length, then the payload; everything is big-endian.
Keep this file byte-for-byte compatible with stream-core's Kotlin code, which wire-golden.bin and
wire-golden-p2.bin pin.
"""

import math
import struct
from dataclasses import dataclass
from typing import BinaryIO, Iterator

VERSION = 1

TRACKING_LOST, TRACKING_LIMITED, TRACKING_GOOD = 0, 1, 2

IMU_ACCEL, IMU_GYRO = 1, 2

CAPTURE_IDLE, CAPTURE_STARTING, CAPTURE_CAPTURING, CAPTURE_PAUSED, CAPTURE_ERROR = 0, 1, 2, 3, 4

_TYPE_CONFIG = 1
_TYPE_CODEC_CONFIG = 2
_TYPE_FRAME = 3
_TYPE_CAMERA_INTRINSICS = 4
_TYPE_CAMERA_POSE = 5
_TYPE_SESSION_INFO = 6
_TYPE_DEVICE_INFO = 7
_TYPE_IMU_BATCH = 8
_TYPE_FRAME_TIMING = 9
_TYPE_GLASSES_STATS = 10
_TYPE_CLOCK_PONG = 11
_TYPE_CAPTURE_STATUS = 12
_TYPE_CALIBRATION_INFO = 13
_TYPE_START_CAPTURE = 20
_TYPE_PAUSE_CAPTURE = 21
_TYPE_RESUME_CAPTURE = 22
_TYPE_STOP_CAPTURE = 23
_TYPE_CLOCK_PING = 24

_MAX_PAYLOAD_BYTES = 1 << 20
_MAX_DESCRIPTION_BYTES = 256
_MAX_JSON_BYTES = 4096
_MAX_CALIBRATION_JSON_BYTES = 16384
_MAX_IMU_SAMPLES = 512
_MAX_RUN_ID_BYTES = 64
_MAX_STATUS_MESSAGE_BYTES = 256
_MAX_I32 = (1 << 31) - 1
_NORM_TOLERANCE = 0.01
_VALID_ROTATIONS = (0, 90, 180, 270)
_FLAG_KEYFRAME = 1
_DISTORTION_NONE = 0
_DISTORTION_BROWN_CONRADY = 1

_CAPTURE_STATES = (CAPTURE_IDLE, CAPTURE_STARTING, CAPTURE_CAPTURING, CAPTURE_PAUSED, CAPTURE_ERROR)

_HEADER = struct.Struct(">BI")
_CONFIG = struct.Struct(">Biii")
_FRAME_HEADER = struct.Struct(">Bq")
_INTRINSICS = struct.Struct(">ffffBfffff")
_POSE = struct.Struct(">qfffffffB")
_UP = struct.Struct(">fff")
_U16 = struct.Struct(">H")
_IMU_COUNT = _U16
_IMU_SAMPLE = struct.Struct(">Bqfff")
_FRAME_TIMING = struct.Struct(">8qIB")
_CLOCK_PONG = struct.Struct(">Iqqq")
_CLOCK_PING = struct.Struct(">Iq")
_START_SETTINGS = struct.Struct(">HHBIIH")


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


@dataclass(frozen=True)
class DeviceInfo:
    """What the glasses are, as JSON text (at most 4096 bytes of UTF-8). Not parsed here."""

    json: str


@dataclass(frozen=True)
class ImuSample:
    """One motion-sensor reading: kind is IMU_ACCEL or IMU_GYRO, timestamp_ns is on the glasses' clock."""

    kind: int
    timestamp_ns: int
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class ImuBatch:
    """Between 1 and 512 readings, oldest first. A list given as samples is kept as a tuple."""

    samples: tuple[ImuSample, ...]

    def __post_init__(self):
        object.__setattr__(self, "samples", tuple(self.samples))


@dataclass(frozen=True)
class FrameTiming:
    """When a frame passed each stage on the glasses (ns, glasses' clock; pts_us is the frame's pts)."""

    pts_us: int
    sensor_ns: int
    arrival_ns: int
    encode_in_ns: int
    encode_out_ns: int
    enqueue_ns: int
    write_start_ns: int
    write_end_ns: int
    size_bytes: int
    keyframe: bool


@dataclass(frozen=True)
class GlassesStats:
    """The glasses' load figures, as JSON text (at most 4096 bytes of UTF-8). Not parsed here."""

    json: str


@dataclass(frozen=True)
class ClockPong:
    """ping_id is the u32 on the wire; Kotlin holds the same 32 bits as a signed Int."""

    ping_id: int
    phone_send_ns: int
    glasses_recv_ns: int
    glasses_send_ns: int


@dataclass(frozen=True)
class CaptureStatus:
    """state is one of the CAPTURE_* values."""

    state: int
    run_id: str
    message: str


@dataclass(frozen=True)
class CalibrationInfo:
    """The glasses' camera calibration, as JSON text (at most 16384 bytes of UTF-8). Not parsed here."""

    json: str


@dataclass(frozen=True)
class StreamSettings:
    width: int = 640
    height: int = 480
    fps: int = 30
    bitrate_bps: int = 1_000_000
    keyframe_interval_ms: int = 1000
    imu_rate_hz: int = 400


@dataclass(frozen=True)
class StartCapture:
    run_id: str
    settings: StreamSettings


@dataclass(frozen=True)
class PauseCapture:
    run_id: str


@dataclass(frozen=True)
class ResumeCapture:
    run_id: str


@dataclass(frozen=True)
class StopCapture:
    run_id: str


@dataclass(frozen=True)
class ClockPing:
    """ping_id is the u32 on the wire; Kotlin holds the same 32 bits as a signed Int."""

    ping_id: int
    phone_send_ns: int


_RUN_ID_COMMAND_TYPES = {
    PauseCapture: _TYPE_PAUSE_CAPTURE,
    ResumeCapture: _TYPE_RESUME_CAPTURE,
    StopCapture: _TYPE_STOP_CAPTURE,
}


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
    elif isinstance(msg, DeviceInfo):
        type_, payload = _TYPE_DEVICE_INFO, _encode_json("DeviceInfo", msg.json, _MAX_JSON_BYTES)
    elif isinstance(msg, ImuBatch):
        if not 1 <= len(msg.samples) <= _MAX_IMU_SAMPLES:
            raise ValueError(f"ImuBatch of {len(msg.samples)} samples is outside 1..{_MAX_IMU_SAMPLES}")
        if any(sample.kind not in (IMU_ACCEL, IMU_GYRO) for sample in msg.samples):
            raise ValueError("ImuBatch has a sample of unknown kind")
        type_ = _TYPE_IMU_BATCH
        payload = _IMU_COUNT.pack(len(msg.samples)) + b"".join(
            _pack(_IMU_SAMPLE, s.kind, s.timestamp_ns, s.x, s.y, s.z) for s in msg.samples
        )
    elif isinstance(msg, FrameTiming):
        if not 0 <= msg.size_bytes <= _MAX_I32:
            raise ValueError(f"Frame size {msg.size_bytes} is outside 0..{_MAX_I32}")
        flags = _FLAG_KEYFRAME if msg.keyframe else 0
        type_ = _TYPE_FRAME_TIMING
        payload = _pack(
            _FRAME_TIMING, msg.pts_us, msg.sensor_ns, msg.arrival_ns, msg.encode_in_ns, msg.encode_out_ns,
            msg.enqueue_ns, msg.write_start_ns, msg.write_end_ns, msg.size_bytes, flags,
        )
    elif isinstance(msg, GlassesStats):
        type_, payload = _TYPE_GLASSES_STATS, _encode_json("GlassesStats", msg.json, _MAX_JSON_BYTES)
    elif isinstance(msg, ClockPong):
        type_ = _TYPE_CLOCK_PONG
        payload = _pack(_CLOCK_PONG, msg.ping_id, msg.phone_send_ns, msg.glasses_recv_ns, msg.glasses_send_ns)
    elif isinstance(msg, CaptureStatus):
        if msg.state not in _CAPTURE_STATES:
            raise ValueError(f"Unknown capture state {msg.state}")
        type_ = _TYPE_CAPTURE_STATUS
        payload = (
            bytes([msg.state])
            + _encode_string("Run id", msg.run_id, _MAX_RUN_ID_BYTES)
            + _encode_string("Status message", msg.message, _MAX_STATUS_MESSAGE_BYTES)
        )
    elif isinstance(msg, CalibrationInfo):
        type_ = _TYPE_CALIBRATION_INFO
        payload = _encode_json("CalibrationInfo", msg.json, _MAX_CALIBRATION_JSON_BYTES)
    elif isinstance(msg, StartCapture):
        settings = msg.settings
        for name, value, high in (
            ("width", settings.width, 0xFFFF),
            ("height", settings.height, 0xFFFF),
            ("fps", settings.fps, 0xFF),
            ("bitrate", settings.bitrate_bps, _MAX_I32),
            ("keyframe interval", settings.keyframe_interval_ms, _MAX_I32),
            ("IMU rate", settings.imu_rate_hz, 0xFFFF),
        ):
            if not 1 <= value <= high:
                raise ValueError(f"Capture {name} {value} is outside 1..{high}")
        type_ = _TYPE_START_CAPTURE
        payload = _encode_string("Run id", msg.run_id, _MAX_RUN_ID_BYTES) + _START_SETTINGS.pack(
            settings.width, settings.height, settings.fps, settings.bitrate_bps,
            settings.keyframe_interval_ms, settings.imu_rate_hz,
        )
    elif isinstance(msg, (PauseCapture, ResumeCapture, StopCapture)):
        type_ = _RUN_ID_COMMAND_TYPES[type(msg)]
        payload = _encode_string("Run id", msg.run_id, _MAX_RUN_ID_BYTES)
    elif isinstance(msg, ClockPing):
        type_, payload = _TYPE_CLOCK_PING, _pack(_CLOCK_PING, msg.ping_id, msg.phone_send_ns)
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
        elif type_ == _TYPE_DEVICE_INFO:
            yield DeviceInfo(_parse_json("DeviceInfo", payload, _MAX_JSON_BYTES))
        elif type_ == _TYPE_IMU_BATCH:
            yield _parse_imu_batch(payload)
        elif type_ == _TYPE_FRAME_TIMING:
            yield _parse_frame_timing(payload)
        elif type_ == _TYPE_GLASSES_STATS:
            yield GlassesStats(_parse_json("GlassesStats", payload, _MAX_JSON_BYTES))
        elif type_ == _TYPE_CLOCK_PONG:
            yield _parse_clock_pong(payload)
        elif type_ == _TYPE_CAPTURE_STATUS:
            yield _parse_capture_status(payload)
        elif type_ == _TYPE_CALIBRATION_INFO:
            yield CalibrationInfo(_parse_json("CalibrationInfo", payload, _MAX_CALIBRATION_JSON_BYTES))
        elif type_ == _TYPE_START_CAPTURE:
            yield _parse_start_capture(payload)
        elif type_ == _TYPE_PAUSE_CAPTURE:
            yield PauseCapture(_parse_run_id("PauseCapture", payload))
        elif type_ == _TYPE_RESUME_CAPTURE:
            yield ResumeCapture(_parse_run_id("ResumeCapture", payload))
        elif type_ == _TYPE_STOP_CAPTURE:
            yield StopCapture(_parse_run_id("StopCapture", payload))
        elif type_ == _TYPE_CLOCK_PING:
            yield _parse_clock_ping(payload)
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


def _parse_json(name: str, payload: bytes, max_bytes: int) -> str:
    """The JSON text of a payload that is nothing else. It is checked as UTF-8 but not parsed."""
    if len(payload) > max_bytes:
        raise ValueError(f"{name} payload is {len(payload)} bytes, over the {max_bytes}-byte limit")
    return _decode_utf8(f"{name} JSON", payload)


def _parse_imu_batch(payload: bytes) -> ImuBatch:
    if len(payload) < _IMU_COUNT.size:
        raise ValueError(f"ImuBatch payload is {len(payload)} bytes, shorter than its header")
    (count,) = _IMU_COUNT.unpack_from(payload)
    if not 1 <= count <= _MAX_IMU_SAMPLES:
        raise ValueError(f"ImuBatch has {count} samples, expected 1..{_MAX_IMU_SAMPLES}")
    expected = _IMU_COUNT.size + count * _IMU_SAMPLE.size
    if len(payload) != expected:
        raise ValueError(f"ImuBatch payload is {len(payload)} bytes, expected {expected} for {count} samples")
    samples = []
    for kind, timestamp_ns, x, y, z in _IMU_SAMPLE.iter_unpack(payload[_IMU_COUNT.size :]):
        if kind not in (IMU_ACCEL, IMU_GYRO):
            raise ValueError(f"Unknown IMU kind {kind}")
        _require_finite(x, y, z)
        samples.append(ImuSample(kind, timestamp_ns, x, y, z))
    return ImuBatch(tuple(samples))


def _parse_frame_timing(payload: bytes) -> FrameTiming:
    _require_size("FrameTiming", payload, _FRAME_TIMING.size)
    *times, size_bytes, flags = _FRAME_TIMING.unpack(payload)
    # The size is a u32, but the Kotlin reader holds it in an Int.
    if size_bytes > _MAX_I32:
        raise ValueError(f"FrameTiming size is over {_MAX_I32} bytes")
    return FrameTiming(*times, size_bytes, bool(flags & _FLAG_KEYFRAME))


def _parse_clock_pong(payload: bytes) -> ClockPong:
    _require_size("ClockPong", payload, _CLOCK_PONG.size)
    return ClockPong(*_CLOCK_PONG.unpack(payload))


def _parse_clock_ping(payload: bytes) -> ClockPing:
    _require_size("ClockPing", payload, _CLOCK_PING.size)
    return ClockPing(*_CLOCK_PING.unpack(payload))


def _parse_capture_status(payload: bytes) -> CaptureStatus:
    if not payload:
        raise ValueError("CaptureStatus payload is empty")
    state = payload[0]
    if state not in _CAPTURE_STATES:
        raise ValueError(f"Unknown capture state {state}")
    run_id, offset = _read_string("CaptureStatus run id", payload, 1, _MAX_RUN_ID_BYTES)
    message, offset = _read_string("CaptureStatus message", payload, offset, _MAX_STATUS_MESSAGE_BYTES)
    _require_consumed("CaptureStatus", payload, offset)
    return CaptureStatus(state, run_id, message)


def _parse_start_capture(payload: bytes) -> StartCapture:
    run_id, offset = _read_string("StartCapture run id", payload, 0, _MAX_RUN_ID_BYTES)
    if len(payload) - offset != _START_SETTINGS.size:
        raise ValueError(
            f"StartCapture has {len(payload) - offset} bytes of settings, expected {_START_SETTINGS.size}"
        )
    width, height, fps, bitrate_bps, keyframe_interval_ms, imu_rate_hz = _START_SETTINGS.unpack_from(payload, offset)
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid capture size {width}x{height}")
    if fps <= 0:
        raise ValueError(f"Invalid frame rate {fps}")
    # The two u32 values are held in an Int by the Kotlin reader, which refuses 2^31 and more.
    if not 0 < bitrate_bps <= _MAX_I32:
        raise ValueError(f"Invalid bitrate {bitrate_bps}")
    if not 0 < keyframe_interval_ms <= _MAX_I32:
        raise ValueError(f"Invalid keyframe interval {keyframe_interval_ms}")
    if imu_rate_hz <= 0:
        raise ValueError(f"Invalid IMU rate {imu_rate_hz}")
    return StartCapture(
        run_id, StreamSettings(width, height, fps, bitrate_bps, keyframe_interval_ms, imu_rate_hz)
    )


def _parse_run_id(name: str, payload: bytes) -> str:
    """The run id a pause, resume or stop names: the whole payload is the one string."""
    run_id, offset = _read_string(f"{name} run id", payload, 0, _MAX_RUN_ID_BYTES)
    _require_consumed(name, payload, offset)
    return run_id


def _read_string(what: str, payload: bytes, offset: int, max_bytes: int) -> tuple[str, int]:
    """A string of up to max_bytes UTF-8 bytes behind a 2-byte length. Returns it and the next offset."""
    if len(payload) - offset < _U16.size:
        raise ValueError(f"{what} is missing its length")
    (length,) = _U16.unpack_from(payload, offset)
    offset += _U16.size
    if length > max_bytes:
        raise ValueError(f"{what} is {length} bytes, over the {max_bytes}-byte limit")
    if len(payload) - offset < length:
        raise ValueError(f"{what} is cut short: {length} bytes expected")
    return _decode_utf8(what, payload[offset : offset + length]), offset + length


def _require_consumed(name: str, payload: bytes, offset: int) -> None:
    if offset != len(payload):
        raise ValueError(f"{name} payload has {len(payload) - offset} bytes after its last field")


def _decode_utf8(what: str, data: bytes) -> str:
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        raise ValueError(f"{what} is not valid UTF-8") from None


def _encode_json(name: str, text: str, max_bytes: int) -> bytes:
    data = text.encode("utf-8")
    if len(data) > max_bytes:
        raise ValueError(f"{name} JSON of {len(data)} bytes exceeds the {max_bytes}-byte limit")
    return data


def _encode_string(what: str, text: str, max_bytes: int) -> bytes:
    data = text.encode("utf-8")
    if len(data) > max_bytes:
        raise ValueError(f"{what} of {len(data)} bytes exceeds the {max_bytes}-byte limit")
    return _U16.pack(len(data)) + data


def _pack(fmt: struct.Struct, *values) -> bytes:
    """fmt.pack, but a value that doesn't fit its field is a ValueError like the other refusals."""
    try:
        return fmt.pack(*values)
    except struct.error as e:
        raise ValueError(f"Value does not fit its field: {e}") from None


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
