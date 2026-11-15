import pytest

from convert_common import (
    batch_imu,
    imu_in_span,
    interleave_timeline,
    parse_time_ns,
    read_numbers,
    read_scalar,
    resolve_inside,
    yaml_block,
    trim_frames,
)
from streamwire import IMU_ACCEL, IMU_GYRO, CameraPose, Frame, ImuBatch, ImuSample


def sample(t_ms, kind=IMU_GYRO):
    return ImuSample(kind, round(t_ms * 1e6), 0.0, 0.0, 0.0)


def test_parse_time_ns_is_exact():
    assert parse_time_ns("1560000110.937641") == 1_560_000_110_937_641_000
    assert parse_time_ns("1560000110.92063832") == 1_560_000_110_920_638_320
    assert parse_time_ns("1560000110") == 1_560_000_110_000_000_000
    # A float can't hold this many digits: 1560000110.92063832 * 1e9 is off by tens of nanoseconds.
    assert parse_time_ns("1560000110.920638321") == 1_560_000_110_920_638_321


def test_parse_time_ns_drops_digits_below_a_nanosecond():
    assert parse_time_ns("1.0000000019") == 1_000_000_001


def test_parse_time_ns_rejects_garbage():
    with pytest.raises(ValueError):
        parse_time_ns("12:00")


def test_batch_imu_cuts_a_batch_every_ten_milliseconds_of_data():
    samples = [sample(t) for t in (0, 2.5, 5, 7.5, 10, 12.5, 25)]

    batches = batch_imu(samples)

    assert [[s.timestamp_ns for s in b.samples] for b in batches] == [
        [0, 2_500_000, 5_000_000, 7_500_000],
        [10_000_000, 12_500_000],
        [25_000_000],
    ]


def test_batch_imu_keeps_simultaneous_samples_together_and_in_order():
    samples = [sample(0, IMU_GYRO), sample(0, IMU_ACCEL), sample(5, IMU_GYRO), sample(5, IMU_ACCEL)]

    (batch,) = batch_imu(samples)

    assert list(batch.samples) == samples


def test_batch_imu_never_exceeds_the_wire_limit():
    samples = [ImuSample(IMU_GYRO, 1000 + k, 0.0, 0.0, 0.0) for k in range(1300)]  # all within 10 ms

    batches = batch_imu(samples)

    assert [len(b.samples) for b in batches] == [512, 512, 276]


def test_batch_imu_of_nothing_is_nothing():
    assert batch_imu([]) == []


def test_batch_imu_refuses_samples_out_of_order():
    with pytest.raises(ValueError, match="order"):
        batch_imu([sample(5), sample(0)])


def test_imu_in_span_keeps_a_margin_either_side():
    samples = [sample(t) for t in (-300, -150, 0, 1000, 1150, 1300)]

    kept = imu_in_span(samples, first_ns=0, last_ns=1_000_000_000, margin_s=0.2)

    assert [s.timestamp_ns for s in kept] == [-150_000_000, 0, 1_000_000_000, 1_150_000_000]


def test_trim_frames_keeps_the_first_n_seconds():
    frames = [(k * 50_000_000 + 7, f"f{k}") for k in range(10)]

    assert trim_frames(frames, None) == frames
    assert [name for _, name in trim_frames(frames, 0.2)] == ["f0", "f1", "f2", "f3", "f4"]
    assert [name for _, name in trim_frames(frames, 0.19)] == ["f0", "f1", "f2", "f3"]


def test_trim_frames_refuses_a_span_with_no_frames():
    with pytest.raises(ValueError):
        trim_frames([], None)


def test_interleave_orders_pose_then_imu_then_frame_at_the_same_time():
    frame = Frame(True, 1_000, b"x")
    imu = ImuBatch([ImuSample(IMU_GYRO, 1_000_000, 0.0, 0.0, 0.0)])
    pose = CameraPose(1_000, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    early_imu = ImuBatch([ImuSample(IMU_GYRO, 500_000, 0.0, 0.0, 0.0)])
    late_frame = Frame(False, 2_000, b"y")

    merged = interleave_timeline([frame, late_frame], [imu, early_imu], [pose])

    assert merged == [early_imu, pose, imu, frame, late_frame]


def test_read_numbers_reads_an_inline_list_or_a_matrix_under_its_key():
    text = """
    T_BS:
      cols: 4
      data: [1.0, 2.0,   # a comment
             3.0e-1, -4]
    resolution: [752, 480]
    """
    opencv = """
    sensor:
       intrinsics: !!opencv-matrix
          rows: 1
          data: [ 1., 2.,
              3. ]
       distortion: !!opencv-matrix
          data: [ 9. ]
    """

    assert read_numbers(text, "T_BS") == [1.0, 2.0, 0.3, -4.0]
    assert read_numbers(text, "resolution") == [752.0, 480.0]
    assert read_numbers(opencv, "intrinsics") == [1.0, 2.0, 3.0]
    assert read_numbers(opencv, "distortion") == [9.0]
    with pytest.raises(ValueError, match="nope"):
        read_numbers(text, "nope")


def test_read_scalar_drops_trailing_comments():
    text = "rate_hz: 200   # Hz\nname: cam0\n"

    assert read_scalar(text, "rate_hz") == 200.0
    assert read_scalar("gain: 2.0e-3  # x", "gain") == 0.002
    with pytest.raises(ValueError, match="missing"):
        read_scalar(text, "missing")


def test_yaml_block_returns_the_lines_indented_under_a_key():
    text = "%YAML:1.0\na:\n   x: 1\n   inner:\n      x: 5\n   y: 2\nb:\n   x: 3\n"

    assert read_scalar(yaml_block(text, "a"), "y") == 2.0
    assert read_scalar(yaml_block(text, "b"), "x") == 3.0
    assert read_scalar(yaml_block(yaml_block(text, "a"), "inner"), "x") == 5.0
    with pytest.raises(ValueError, match="c"):
        yaml_block(text, "c")


def test_resolve_inside_refuses_paths_that_escape(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "a" / "x.png").write_bytes(b"")

    assert resolve_inside(tmp_path, "a/x.png") == (tmp_path / "a" / "x.png").resolve()
    with pytest.raises(ValueError, match="outside"):
        resolve_inside(tmp_path, "../x.png")
    with pytest.raises(ValueError, match="outside"):
        resolve_inside(tmp_path, "/etc/passwd")
