import io
import struct
from pathlib import Path

import pytest

from streamwire import (
    CameraIntrinsics,
    CameraPose,
    CodecConfig,
    Config,
    Frame,
    SessionInfo,
    TRACKING_GOOD,
    TRACKING_LIMITED,
    TRACKING_LOST,
    encode,
    read_messages,
)

GOLDEN = Path(__file__).resolve().parents[3] / "stream-core/src/test/resources/wire-golden.bin"

# The same ten messages as StreamWireFormatTest.matchesGoldenBytes in stream-core.
GOLDEN_MESSAGES = [
    Config(640, 480, 0),
    CameraIntrinsics(535.4, 539.2, 320.1, 247.6),
    CameraIntrinsics(500.0, 500.0, 320.0, 240.0, (0.1, -0.05, 0.001, -0.002, 0.01)),
    SessionInfo((0.0, 0.0, 1.0), "TUM fr3/long_office_household"),
    CodecConfig(bytes.fromhex("000000016742001e0000000168ce3c80")),
    CameraPose(0, (1.5, -0.25, 2.0), (1.0, 0.0, 0.0, 0.0), TRACKING_GOOD),
    Frame(True, 0, bytes.fromhex("0000000165888400")),
    CameraPose(33_333, (1.51, -0.25, 2.0), (0.9998477, 0.0, 0.0174524, 0.0), TRACKING_LIMITED),
    Frame(False, 33_333, bytes.fromhex("00000001419a0200")),
    CameraPose(66_666, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), TRACKING_LOST),
]


def f32(x):
    return struct.unpack(">f", struct.pack(">f", x))[0]


def f32s(values):
    return tuple(f32(v) for v in values)


def as_f32(msg):
    """The message with its floats rounded to f32, which is what a read returns."""
    if isinstance(msg, CameraIntrinsics):
        distortion = None if msg.distortion is None else f32s(msg.distortion)
        return CameraIntrinsics(f32(msg.fx), f32(msg.fy), f32(msg.cx), f32(msg.cy), distortion)
    if isinstance(msg, CameraPose):
        return CameraPose(msg.t_us, f32s(msg.position), f32s(msg.quaternion_wxyz), msg.tracking)
    if isinstance(msg, SessionInfo):
        return SessionInfo(f32s(msg.up), msg.description)
    return msg


def read_all(data):
    return list(read_messages(io.BytesIO(data)))


def raw(type_, payload):
    return struct.pack(">BI", type_, len(payload)) + payload


def intrinsics_payload(fx=500.0, fy=500.0, cx=320.0, cy=240.0, model=0, k1=0.0, k2=0.0, p1=0.0, p2=0.0, k3=0.0):
    return struct.pack(">ffffBfffff", fx, fy, cx, cy, model, k1, k2, p1, p2, k3)


def pose_payload(px=0.0, py=0.0, pz=0.0, qw=1.0, qx=0.0, qy=0.0, qz=0.0, tracking=2):
    return struct.pack(">qfffffffB", 0, px, py, pz, qw, qx, qy, qz, tracking)


def session_payload(up_x=0.0, up_y=0.0, up_z=1.0, description=b""):
    return struct.pack(">fff", up_x, up_y, up_z) + description


def assert_rejected(data):
    with pytest.raises(ValueError):
        read_all(data)


def test_encodes_golden_messages():
    assert b"".join(map(encode, GOLDEN_MESSAGES)) == GOLDEN.read_bytes()


def test_reads_golden_messages():
    assert read_all(GOLDEN.read_bytes()) == [as_f32(m) for m in GOLDEN_MESSAGES]


def test_round_trips_description_of_maximum_length():
    sent = SessionInfo((0.0, 0.0, 1.0), "é" * 128)  # exactly 256 bytes of UTF-8

    assert read_all(encode(sent)) == [sent]


def test_skips_unknown_type():
    config = Config(640, 480, 0)

    assert read_all(raw(99, b"\x01\x02\x03") + encode(config)) == [config]


def test_skips_consecutive_unknown_types():
    config = Config(640, 480, 0)

    assert read_all(raw(99, b"\x01") + raw(100, b"") + encode(config)) == [config]


def test_hand_built_payloads_are_valid():
    # Guards the rejection tests below: each changes one field of a payload that is otherwise valid.
    data = (
        raw(4, intrinsics_payload())
        + raw(4, intrinsics_payload(model=1))
        + raw(5, pose_payload())
        + raw(6, session_payload())
    )

    assert len(read_all(data)) == 4


def test_rejects_unnormalised_quaternion():
    assert_rejected(raw(5, pose_payload(qw=1.1)))
    assert_rejected(raw(5, pose_payload(qw=0.0)))


def test_accepts_quaternion_norm_within_tolerance():
    assert len(read_all(raw(5, pose_payload(qw=1.005)))) == 1
    assert_rejected(raw(5, pose_payload(qw=0.98)))


def test_rejects_nan_distortion_even_for_model_0():
    assert_rejected(raw(4, intrinsics_payload(model=0, k1=float("nan"))))


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_rejects_non_finite_floats(bad):
    assert_rejected(raw(4, intrinsics_payload(fx=bad)))
    assert_rejected(raw(4, intrinsics_payload(cy=bad)))
    assert_rejected(raw(4, intrinsics_payload(model=1, k3=bad)))
    assert_rejected(raw(5, pose_payload(px=bad)))
    assert_rejected(raw(5, pose_payload(qx=bad)))
    assert_rejected(raw(6, session_payload(up_x=bad)))


def test_rejects_wrong_payload_sizes():
    assert_rejected(raw(4, bytes(36)))
    assert_rejected(raw(4, bytes(38)))
    assert_rejected(raw(5, bytes(36)))
    assert_rejected(raw(5, bytes(38)))
    assert_rejected(raw(6, bytes(11)))
    assert_rejected(raw(6, session_payload(description=bytes(257))))
    assert_rejected(raw(1, bytes(12)))
    assert_rejected(raw(3, bytes(8)))


def test_rejects_non_positive_focal_length():
    for kwargs in ({"fx": 0.0}, {"fy": 0.0}, {"fx": -500.0}, {"fy": -500.0}):
        assert_rejected(raw(4, intrinsics_payload(**kwargs)))


def test_rejects_unknown_distortion_model():
    assert_rejected(raw(4, intrinsics_payload(model=2)))
    assert_rejected(raw(4, intrinsics_payload(model=255)))


def test_rejects_unknown_tracking():
    assert_rejected(raw(5, pose_payload(tracking=3)))
    assert_rejected(raw(5, pose_payload(tracking=255)))


def test_rejects_unnormalised_up_vector():
    assert_rejected(raw(6, session_payload(up_z=1.1)))
    assert_rejected(raw(6, session_payload(up_z=0.0)))


def test_rejects_invalid_utf8_description():
    assert_rejected(raw(6, session_payload(description=b"\x61\xc3\x28")))


def test_rejects_config_from_different_protocol_version():
    payload = struct.pack(">Biii", 2, 320, 240, 0)

    with pytest.raises(ValueError, match="version"):
        read_all(raw(1, payload))


@pytest.mark.parametrize("width,height,rotation", [(0, 240, 0), (320, -1, 0), (320, 240, 45)])
def test_rejects_invalid_config(width, height, rotation):
    assert_rejected(raw(1, struct.pack(">Biii", 1, width, height, rotation)))


def test_rejects_truncated_streams():
    whole = encode(Frame(False, 1, bytes(10)))

    assert_rejected(whole[:3])  # inside the header
    assert_rejected(whole[:-4])  # inside the payload
    assert_rejected(struct.pack(">BI", 3, (1 << 20) + 1))  # payload over the limit


def test_returns_nothing_for_empty_stream():
    assert read_all(b"") == []


def test_encoder_refuses_what_the_reader_would_reject():
    with pytest.raises(ValueError):
        encode(SessionInfo((0.0, 0.0, 1.0), "a" * 257))
    with pytest.raises(ValueError):
        encode(CodecConfig(bytes((1 << 20) + 1)))
