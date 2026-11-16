import io
import struct
from pathlib import Path

import pytest

from streamwire import (
    CAPTURE_CAPTURING,
    CAPTURE_ERROR,
    CAPTURE_IDLE,
    CAPTURE_PAUSED,
    CAPTURE_STARTING,
    IMU_ACCEL,
    IMU_GYRO,
    MAX_MODEL_POINTS,
    MODEL_CHUNK_BYTES,
    MODEL_CLOSED,
    MODEL_FAILED,
    MODEL_PLACED,
    MODEL_PLACING,
    MODEL_RECEIVED,
    MODEL_RECEIVING,
    MODEL_TRACKING_LOST,
    TRACKING_GOOD,
    TRACKING_LIMITED,
    TRACKING_LOST,
    CalibrationInfo,
    CameraIntrinsics,
    CameraPose,
    CaptureStatus,
    CloseViewer,
    ClockPing,
    ClockPong,
    CodecConfig,
    Config,
    DeviceInfo,
    Frame,
    FrameTiming,
    GlassesStats,
    ImuBatch,
    ImuSample,
    ModelChunk,
    ModelEnd,
    ModelHeader,
    ModelStatus,
    PauseCapture,
    ResumeCapture,
    SessionInfo,
    StartCapture,
    StopCapture,
    StreamSettings,
    ViewerStats,
    encode,
    read_messages,
)

GOLDEN = Path(__file__).resolve().parents[3] / "stream-core/src/test/resources/wire-golden.bin"
GOLDEN_P2 = Path(__file__).resolve().parents[3] / "stream-core/src/test/resources/wire-golden-p2.bin"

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

# The same twelve messages as StreamWireFormatTest.matchesGoldenBytesP2 in stream-core.
GOLDEN_P2_MESSAGES = [
    DeviceInfo('{"model":"Air2","deviceId":"test-device","appVersion":"2.0"}'),
    ImuBatch([ImuSample(IMU_GYRO, 1_000_000, 0.1, -0.2, 0.3), ImuSample(IMU_ACCEL, 1_002_500, 0.0, 9.81, 0.0)]),
    FrameTiming(33_333, 33_333_000, 58_000_000, 59_000_000, 71_000_000, 72_000_000, 73_000_000, 80_000_000, 12_345, True),
    GlassesStats('{"cpuApp":0.42,"battery":87}'),
    ClockPong(7, 1_000, 2_000, 2_500),
    CaptureStatus(CAPTURE_ERROR, "run-1", "camera busy"),
    CalibrationInfo('{"fx":500.0}'),
    # Pinned to 1.5 Mbps: the golden bytes were made before the default moved to 1 Mbps.
    StartCapture("run-1", StreamSettings(bitrate_bps=1_500_000)),
    PauseCapture("run-1"),
    ResumeCapture("run-1"),
    StopCapture("run-1"),
    ClockPing(7, 1_000),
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
    if isinstance(msg, ImuBatch):
        return ImuBatch([ImuSample(m.kind, m.timestamp_ns, *f32s((m.x, m.y, m.z))) for m in msg.samples])
    if isinstance(msg, ModelHeader):
        return ModelHeader(
            msg.transfer_id, msg.point_count, msg.payload_bytes, f32s(msg.box_min), f32s(msg.box_max),
            f32s(msg.up), f32s(msg.front), msg.encoding, msg.source_name,
        )
    if isinstance(msg, ViewerStats):
        return ViewerStats(msg.transfer_id, msg.glasses_ns, f32(msg.render_fps), msg.points_drawn)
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


def imu_payload(count, samples=None, kind=1, x=0.0, y=9.81, z=0.0):
    """count is what the header claims; samples is how many follow (default: count)."""
    samples = count if samples is None else samples
    return struct.pack(">H", count) + struct.pack(">Bqfff", kind, 1_000, x, y, z) * samples


def timing_payload(size_bytes=100, flags=1):
    return struct.pack(">8qIB", *range(8), size_bytes, flags)


def pong_payload():
    return struct.pack(">Iqqq", 7, 1, 2, 3)


def ping_payload():
    return struct.pack(">Iq", 7, 1)


def string_payload(data):
    data = data.encode() if isinstance(data, str) else data
    return struct.pack(">H", len(data)) + data


def status_payload(state=2, run_id=b"run-1", message=b"ok"):
    return bytes([state]) + string_payload(run_id) + string_payload(message)


def start_payload(run_id=b"run-1", width=640, height=480, fps=30, bitrate=1_500_000, keyframe_ms=1000, imu_hz=400):
    return string_payload(run_id) + struct.pack(">HHBIIH", width, height, fps, bitrate, keyframe_ms, imu_hz)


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


def test_encodes_golden_p2_messages():
    assert b"".join(map(encode, GOLDEN_P2_MESSAGES)) == GOLDEN_P2.read_bytes()


def test_reads_golden_p2_messages():
    assert read_all(GOLDEN_P2.read_bytes()) == [as_f32(m) for m in GOLDEN_P2_MESSAGES]


def test_round_trips_every_new_message_type():
    sent = [
        DeviceInfo(""),
        ImuBatch([ImuSample(IMU_ACCEL, 2**63 - 1, 0.0, 9.5, -0.0)]),
        FrameTiming(-1, -(2**63), 2**63 - 1, 4, 5, 6, 7, 8, 2**31 - 1, False),
        ClockPong(2**32 - 1, 1, 2, 3),
        StartCapture("", StreamSettings(65_535, 65_535, 255, 2**31 - 1, 2**31 - 1, 65_535)),
        ResumeCapture(""),
        StopCapture("é"),
        ClockPing(0, -5),
    ] + [
        CaptureStatus(state, "run-1", "ok")
        for state in (CAPTURE_IDLE, CAPTURE_STARTING, CAPTURE_CAPTURING, CAPTURE_PAUSED, CAPTURE_ERROR)
    ]

    assert read_all(b"".join(map(encode, sent))) == sent


def test_round_trips_new_messages_at_their_limits():
    sent = [
        ImuBatch([ImuSample(IMU_ACCEL, i, 1.0, 2.0, 3.0) for i in range(512)]),
        DeviceInfo("a" * 4096),
        GlassesStats("é" * 2048),
        CalibrationInfo("a" * 16384),
        CaptureStatus(CAPTURE_ERROR, "é" * 32, "é" * 128),
        StartCapture("é" * 32, StreamSettings()),
    ]

    assert read_all(b"".join(map(encode, sent))) == sent


def test_imu_batch_keeps_a_list_of_samples_as_a_tuple():
    sample = ImuSample(IMU_ACCEL, 1, 0.0, 0.0, 0.0)

    assert ImuBatch([sample]) == ImuBatch((sample,))
    assert isinstance(ImuBatch([sample]).samples, tuple)


def test_hand_built_new_payloads_are_valid():
    # Guards the rejection tests below: each changes one field of a payload that is otherwise valid.
    data = (
        raw(7, b"{}")
        + raw(8, imu_payload(1))
        + raw(9, timing_payload())
        + raw(10, b"{}")
        + raw(11, pong_payload())
        + raw(12, status_payload())
        + raw(13, b"{}")
        + raw(20, start_payload())
        + raw(21, string_payload("run-1"))
        + raw(22, string_payload("run-1"))
        + raw(23, string_payload("run-1"))
        + raw(24, ping_payload())
    )

    assert len(read_all(data)) == 12


def test_rejects_new_messages_with_wrong_fixed_size():
    for type_, size in ((9, 69), (11, 28), (24, 12)):
        assert_rejected(raw(type_, bytes(size - 1)))
        assert_rejected(raw(type_, bytes(size + 1)))


def test_rejects_imu_batch_with_bad_count():
    assert_rejected(raw(8, imu_payload(0)))
    assert_rejected(raw(8, imu_payload(513)))
    assert_rejected(raw(8, imu_payload(65_535, samples=1)))
    assert_rejected(raw(8, b""))
    assert_rejected(raw(8, b"\x00"))


def test_rejects_imu_batch_whose_size_disagrees_with_its_count():
    assert_rejected(raw(8, imu_payload(2, samples=1)))
    assert_rejected(raw(8, imu_payload(1, samples=2)))
    assert_rejected(raw(8, imu_payload(1) + b"\x00"))
    assert_rejected(raw(8, imu_payload(1)[:-1]))


@pytest.mark.parametrize("kind", [0, 3, 255])
def test_rejects_unknown_imu_kind(kind):
    assert_rejected(raw(8, imu_payload(1, kind=kind)))


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_rejects_non_finite_imu_values(bad):
    assert_rejected(raw(8, imu_payload(1, x=bad)))
    assert_rejected(raw(8, imu_payload(1, y=bad)))
    assert_rejected(raw(8, imu_payload(1, z=bad)))


def test_rejects_frame_timing_size_over_a_signed_int():
    assert_rejected(raw(9, timing_payload(size_bytes=2**31)))
    assert_rejected(raw(9, timing_payload(size_bytes=2**32 - 1)))


def test_rejects_json_over_its_limit():
    assert_rejected(raw(7, b"a" * 4097))
    assert_rejected(raw(10, b"a" * 4097))
    assert_rejected(raw(13, b"a" * 16385))


def test_rejects_invalid_utf8_json():
    for type_ in (7, 10, 13):
        assert_rejected(raw(type_, b"\x61\xc3\x28"))


@pytest.mark.parametrize("state", [5, 255])
def test_rejects_unknown_capture_state(state):
    assert_rejected(raw(12, status_payload(state=state)))


def test_rejects_capture_status_strings_over_their_limits():
    assert_rejected(raw(12, status_payload(run_id=b"a" * 65)))
    assert_rejected(raw(12, status_payload(message=b"a" * 257)))


def test_rejects_malformed_string_fields():
    not_utf8 = b"\x61\xc3\x28"
    # A length that reaches past the end of the payload.
    assert_rejected(raw(21, struct.pack(">H", 5) + b"abc"))
    # A missing length, a half length, and bytes left over after the string.
    assert_rejected(raw(21, b""))
    assert_rejected(raw(21, b"\x00"))
    assert_rejected(raw(21, string_payload("run-1") + b"\x00"))
    assert_rejected(raw(12, status_payload() + b"\x00"))
    assert_rejected(raw(12, status_payload()[:4]))
    assert_rejected(raw(12, b"\x02"))
    assert_rejected(raw(12, b""))
    assert_rejected(raw(20, start_payload() + b"\x00"))
    assert_rejected(raw(20, start_payload()[:-1]))
    # Invalid UTF-8.
    assert_rejected(raw(12, status_payload(run_id=not_utf8)))
    assert_rejected(raw(12, status_payload(message=not_utf8)))
    assert_rejected(raw(20, start_payload(run_id=not_utf8)))
    for type_ in (21, 22, 23):
        assert_rejected(raw(type_, string_payload(not_utf8)))


def test_rejects_run_id_over_its_limit_in_commands():
    for type_ in (21, 22, 23):
        assert_rejected(raw(type_, string_payload(b"a" * 65)))
    assert_rejected(raw(20, start_payload(run_id=b"a" * 65)))


@pytest.mark.parametrize(
    "field",
    ["width", "height", "fps", "bitrate", "keyframe_ms", "imu_hz"],
)
def test_rejects_non_positive_start_capture_settings(field):
    assert_rejected(raw(20, start_payload(**{field: 0})))


@pytest.mark.parametrize("field", ["bitrate", "keyframe_ms"])
def test_rejects_start_capture_u32_values_a_kotlin_int_cannot_hold(field):
    assert_rejected(raw(20, start_payload(**{field: 2**31})))
    assert_rejected(raw(20, start_payload(**{field: 2**32 - 1})))


def test_encoder_refuses_new_messages_that_do_not_fit_their_fields():
    refused = [
        StartCapture("run-1", StreamSettings(fps=256)),
        StartCapture("run-1", StreamSettings(fps=0)),
        StartCapture("run-1", StreamSettings(width=65_536)),
        StartCapture("run-1", StreamSettings(height=65_536)),
        StartCapture("run-1", StreamSettings(imu_rate_hz=65_536)),
        StartCapture("run-1", StreamSettings(bitrate_bps=0)),
        StartCapture("run-1", StreamSettings(keyframe_interval_ms=-1)),
        StartCapture("a" * 65, StreamSettings()),
        PauseCapture("a" * 65),
        ResumeCapture("a" * 65),
        StopCapture("a" * 65),
        CaptureStatus(CAPTURE_IDLE, "a" * 65, ""),
        CaptureStatus(CAPTURE_IDLE, "", "a" * 257),
        CaptureStatus(5, "", ""),
        DeviceInfo("a" * 4097),
        GlassesStats("a" * 4097),
        CalibrationInfo("a" * 16385),
        ImuBatch([]),
        ImuBatch([ImuSample(IMU_ACCEL, 0, 0.0, 0.0, 0.0)] * 513),
        ImuBatch([ImuSample(3, 0, 0.0, 0.0, 0.0)]),
        FrameTiming(0, 0, 0, 0, 0, 0, 0, 0, -1, False),
        ClockPong(-1, 0, 0, 0),
        ClockPing(2**32, 0),
    ]

    for msg in refused:
        with pytest.raises(ValueError):
            encode(msg)


# ---- Model transfer and viewer status (types 25-28 downlink, 14-15 uplink) ----


def model_header(**overrides):
    fields = dict(
        transfer_id="20261115-101500-ab12", point_count=100_000, payload_bytes=900_000,
        box_min=(-1.5, 0.0, -2.0), box_max=(1.5, 2.5, 2.0), up=(0.0, 1.0, 0.0), front=(0.0, 0.0, 1.0),
        encoding=1, source_name="office.ply",
    )
    fields.update(overrides)
    return ModelHeader(**fields)


def header_payload(
    transfer_id=b"xfer-1", point_count=10, payload_bytes=90,
    box=(-1.0, -1.0, -1.0, 1.0, 1.0, 1.0), up=(0.0, 1.0, 0.0), front=(0.0, 0.0, 1.0),
    encoding=1, source_name=b"m.ply",
):
    return (
        string_payload(transfer_id)
        + struct.pack(">ii12fB", point_count, payload_bytes, *box, *up, *front, encoding)
        + string_payload(source_name)
    )


def chunk_payload(transfer_id=b"xfer-1", offset=0, data=b"\x01\x02\x03"):
    return string_payload(transfer_id) + struct.pack(">i", offset) + data


def end_payload(transfer_id=b"xfer-1", crc=0x12345678):
    return string_payload(transfer_id) + struct.pack(">I", crc)


def model_status_payload(state=1, transfer_id=b"xfer-1", byte_count=16384, glasses_ns=5, reason=b""):
    return bytes([state]) + string_payload(transfer_id) + struct.pack(">iq", byte_count, glasses_ns) + string_payload(reason)


def stats_payload(transfer_id=b"xfer-1", glasses_ns=5, fps=30.0, drawn=100_000):
    return string_payload(transfer_id) + struct.pack(">qfi", glasses_ns, fps, drawn)


MODEL_STATES = [
    MODEL_RECEIVING, MODEL_RECEIVED, MODEL_PLACING, MODEL_PLACED, MODEL_TRACKING_LOST, MODEL_FAILED, MODEL_CLOSED,
]


def test_round_trip_model_header():
    sent = [
        model_header(),
        model_header(
            transfer_id="", point_count=1, payload_bytes=9, source_name="",
            box_min=(0.0, 0.0, 0.0), box_max=(0.0, 0.0, 0.0), up=(0.0, 0.0, -1.0), front=(1.0, 0.0, 0.0),
        ),
        model_header(transfer_id="a" * 64, point_count=MAX_MODEL_POINTS, source_name="é" * 128),
    ]

    assert read_all(b"".join(map(encode, sent))) == [as_f32(m) for m in sent]


def test_round_trip_model_chunk():
    sent = [
        ModelChunk("xfer-1", 0, b""),
        ModelChunk("xfer-1", 16384, bytes(i % 256 for i in range(MODEL_CHUNK_BYTES))),
        ModelChunk("é", 2**31 - 1, b"\xff\x00\x07"),
    ]

    assert read_all(b"".join(map(encode, sent))) == sent


def test_round_trip_model_end_keeps_the_crc_unsigned():
    sent = [ModelEnd("xfer-1", 0), ModelEnd("xfer-1", 0x80000000), ModelEnd("xfer-1", 0xFFFFFFFF)]

    assert read_all(b"".join(map(encode, sent))) == sent
    assert encode(ModelEnd("x", 0xFFFFFFFF)) == raw(27, end_payload(b"x", 0xFFFFFFFF))


def test_round_trip_close_viewer():
    sent = [CloseViewer("xfer-1"), CloseViewer("")]

    assert read_all(b"".join(map(encode, sent))) == sent


def test_round_trip_model_status_for_every_state():
    sent = [ModelStatus("xfer-1", state, 32_768, 2**63 - 1, f"state is {state}") for state in MODEL_STATES] + [
        ModelStatus("", MODEL_FAILED, 0, -1, ""),
        ModelStatus("a" * 64, MODEL_FAILED, 2**31 - 1, 0, "é" * 128),
    ]

    assert read_all(b"".join(map(encode, sent))) == sent


def test_round_trip_viewer_stats():
    sent = [ViewerStats("xfer-1", 123_456_789, 29.5, 100_000), ViewerStats("", 0, 0.0, 0)]

    assert read_all(b"".join(map(encode, sent))) == sent


def test_hand_built_model_payloads_are_valid():
    data = (
        raw(25, header_payload()) + raw(26, chunk_payload()) + raw(27, end_payload())
        + raw(28, string_payload(b"xfer-1")) + raw(14, model_status_payload()) + raw(15, stats_payload())
    )

    read = read_all(data)

    assert read[1:] == [
        ModelChunk("xfer-1", 0, b"\x01\x02\x03"),
        ModelEnd("xfer-1", 0x12345678),
        CloseViewer("xfer-1"),
        ModelStatus("xfer-1", MODEL_RECEIVING, 16384, 5, ""),
        ViewerStats("xfer-1", 5, 30.0, 100_000),
    ]
    assert isinstance(read[0], ModelHeader)


def test_model_chunk_over_max_is_rejected():
    data = bytes(MODEL_CHUNK_BYTES + 1)

    with pytest.raises(ValueError):
        encode(ModelChunk("xfer-1", 0, data))
    assert_rejected(raw(26, chunk_payload(data=data)))


def test_model_header_non_unit_up_is_rejected():
    with pytest.raises(ValueError):
        encode(model_header(up=(0.0, 2.0, 0.0)))
    assert_rejected(raw(25, header_payload(up=(0.0, 2.0, 0.0))))
    assert_rejected(raw(25, header_payload(front=(0.0, 0.0, 0.0))))


@pytest.mark.parametrize("state", [0, 8])
def test_model_status_unknown_state_is_rejected(state):
    assert_rejected(raw(14, model_status_payload(state=state)))


def test_point_count_over_max_is_rejected():
    over = MAX_MODEL_POINTS + 1

    with pytest.raises(ValueError):
        encode(model_header(point_count=over, payload_bytes=over * 9))
    assert_rejected(raw(25, header_payload(point_count=over, payload_bytes=over * 9)))


def test_old_reader_skips_new_types():
    # Type 99 stands in for a type a reader doesn't know, laid out as a ModelChunk.
    chunk = bytearray(encode(ModelChunk("xfer-1", 0, bytes(1000))))
    assert chunk[0] == 26
    chunk[0] = 99

    assert read_all(bytes(chunk) + encode(Config(640, 480, 0))) == [Config(640, 480, 0)]


def test_rejects_malformed_model_messages():
    nan = float("nan")
    malformed = [
        raw(25, header_payload(encoding=2)),
        raw(25, header_payload(point_count=0, payload_bytes=0)),
        raw(25, header_payload(point_count=-1)),
        raw(25, header_payload(payload_bytes=0)),
        raw(25, header_payload(box=(nan, 0.0, 0.0, 1.0, 1.0, 1.0))),
        raw(25, header_payload(box=(2.0, 0.0, 0.0, 1.0, 1.0, 1.0))),
        raw(25, header_payload(up=(nan, 1.0, 0.0))),
        raw(25, header_payload(transfer_id=b"a" * 65)),
        raw(25, header_payload(source_name=bytes(257))),
        raw(25, header_payload() + b"\x00"),
        raw(25, header_payload()[:20]),
        raw(26, chunk_payload(offset=-1)),
        raw(26, string_payload(b"xfer-1")),
        raw(27, end_payload() + b"\x00"),
        raw(27, string_payload(b"xfer-1")),
        raw(28, string_payload(b"x") + b"\x00"),
        raw(28, string_payload(b"a" * 65)),
        raw(14, model_status_payload(byte_count=-1)),
        raw(14, model_status_payload(reason=bytes(257))),
        raw(14, model_status_payload() + b"\x00"),
        raw(15, stats_payload(fps=nan)),
        raw(15, stats_payload(fps=-1.0)),
        raw(15, stats_payload(drawn=-1)),
        raw(15, stats_payload() + b"\x00"),
    ]

    for data in malformed:
        assert_rejected(data)


def test_encoder_refuses_model_messages_the_reader_would_reject():
    refused = [
        model_header(encoding=2),
        model_header(point_count=0, payload_bytes=0),
        model_header(payload_bytes=0),
        model_header(transfer_id="a" * 65),
        model_header(source_name="a" * 257),
        model_header(box_min=(float("nan"), 0.0, 0.0)),
        model_header(box_min=(2.0, 0.0, 0.0), box_max=(1.0, 1.0, 1.0)),
        model_header(front=(0.0, 0.0, 0.5)),
        ModelChunk("a" * 65, 0, b"x"),
        ModelChunk("xfer-1", -1, b"x"),
        ModelEnd("a" * 65, 0),
        ModelEnd("xfer-1", -1),
        ModelEnd("xfer-1", 2**32),
        CloseViewer("a" * 65),
        ModelStatus("a" * 65, MODEL_RECEIVING, 0, 0, ""),
        ModelStatus("xfer-1", 0, 0, 0, ""),
        ModelStatus("xfer-1", MODEL_RECEIVING, -1, 0, ""),
        ModelStatus("xfer-1", MODEL_FAILED, 0, 0, "a" * 257),
        ViewerStats("a" * 65, 0, 30.0, 0),
        ViewerStats("xfer-1", 0, float("nan"), 0),
        ViewerStats("xfer-1", 0, -1.0, 0),
        ViewerStats("xfer-1", 0, 30.0, -1),
    ]

    for msg in refused:
        with pytest.raises(ValueError):
            encode(msg)
