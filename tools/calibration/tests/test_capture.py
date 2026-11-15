import json

import numpy as np
import pytest

from calib_synth import write_stream_file
from capture import decode_frames, read_capture
from streamwire import IMU_ACCEL, IMU_GYRO, CodecConfig, Config, DeviceInfo, Frame, ImuBatch, ImuSample, encode

SIZE = (160, 120)
DEVICE_INFO = DeviceInfo(json.dumps({"model": "m", "deviceId": "glasses-9"}))


def stream_bytes(*messages) -> bytes:
    return b"".join(encode(m) for m in messages)


def write(tmp_path, *messages):
    path = tmp_path / "stream.bin"
    path.write_bytes(stream_bytes(*messages))
    return path


def gradient(shift):
    x = np.tile(np.linspace(0, 200, SIZE[0]), (SIZE[1], 1))
    return np.clip(x + shift * 10, 0, 255).astype(np.uint8)


@pytest.fixture(scope="module")
def stream(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("capture")
    frames = [gradient(i) for i in range(6)]
    frame_times = [i / 30.0 for i in range(6)]
    imu_times = np.arange(0.0, 0.3, 0.0025) + 0.012
    gyro = np.column_stack([imu_times, 2 * imu_times, 3 * imu_times])
    accel = np.column_stack([np.zeros_like(imu_times), np.zeros_like(imu_times), np.full_like(imu_times, 9.81)])
    path = tmp / "stream.bin"
    write_stream_file(
        path, tmp / "work", frames, frame_times, imu_times, gyro, accel, device_id="glasses-9", size=SIZE
    )
    return path, frames, imu_times, gyro


def test_reads_the_device_size_frames_and_imu(stream):
    path, frames, imu_times, gyro = stream

    capture = read_capture(path)

    assert capture.device_id == "glasses-9"
    assert (capture.width, capture.height) == SIZE
    assert capture.device_info["model"] == "synthetic"
    assert len(capture.frame_data) == 6 and capture.codec_config.startswith(b"\x00\x00\x00\x01")
    assert len(capture.gyro) == len(capture.accel) == len(imu_times)
    assert capture.gyro.shape == (len(imu_times), 3)
    assert np.allclose(capture.accel[:, 2], 9.81, atol=1e-5)


def test_times_are_seconds_on_one_clock_counted_from_the_first_stamp(stream):
    path, _, imu_times, gyro = stream

    capture = read_capture(path)

    assert capture.frame_times[0] == 0.0  # the first frame is the first stamp in the capture
    assert capture.frame_times == pytest.approx(np.arange(6) / 30.0, abs=1e-6)  # pts are microseconds
    assert capture.gyro_times == pytest.approx(imu_times, abs=1e-8)  # nanoseconds, on the frames' clock
    assert capture.gyro[40] == pytest.approx(gyro[40], abs=1e-4)


def test_imu_samples_are_sorted_by_time_per_sensor(tmp_path):
    batch = ImuBatch(
        [
            ImuSample(IMU_GYRO, 3_000_000, 3, 0, 0),
            ImuSample(IMU_GYRO, 1_000_000, 1, 0, 0),
            ImuSample(IMU_ACCEL, 2_000_000, 0, 0, 9),
        ]
    )

    capture = read_capture(write(tmp_path, DEVICE_INFO, Config(*SIZE), batch))

    assert capture.gyro[:, 0].tolist() == [1.0, 3.0]
    assert capture.gyro_times.tolist() == [0.0, 0.002]
    assert capture.accel_times.tolist() == [0.001]


def test_samples_with_a_repeated_time_stamp_are_dropped_and_counted(tmp_path):
    gyro = [(1_000_000, 1.0), (2_000_000, 2.0), (3_000_000, 99.0), (3_000_000, 3.0), (2_000_000, 98.0)]
    batch = ImuBatch(
        [ImuSample(IMU_GYRO, t, x, 0, 0) for t, x in gyro]
        + [ImuSample(IMU_ACCEL, 1_000_000, 0, 0, 9), ImuSample(IMU_ACCEL, 1_000_000, 0, 0, 8)]
    )

    capture = read_capture(write(tmp_path, DEVICE_INFO, Config(*SIZE), batch))

    # Sorted, each stamp once, the first sample that came with a stamp kept.
    assert capture.gyro_times.tolist() == [0.0, 0.001, 0.002]
    assert capture.gyro[:, 0].tolist() == [1.0, 2.0, 99.0]
    assert capture.dropped_gyro == 2
    assert capture.accel_times.tolist() == [0.0] and capture.accel[0, 2] == 9.0
    assert capture.dropped_accel == 1
    assert np.all(np.diff(capture.gyro_times) > 0)


def test_a_clean_capture_drops_nothing(stream):
    capture = read_capture(stream[0])

    assert (capture.dropped_gyro, capture.dropped_accel) == (0, 0)


def test_a_capture_without_video_still_reads(tmp_path):
    batch = ImuBatch([ImuSample(IMU_GYRO, 5, 0.0, 0.0, 0.0)])

    capture = read_capture(write(tmp_path, DEVICE_INFO, Config(*SIZE), batch))

    assert len(capture.frame_times) == 0 and len(capture.gyro) == 1 and len(capture.accel) == 0


def test_the_decoded_frames_are_the_gray_images_that_were_encoded(stream):
    path, frames, _, _ = stream

    decoded = list(decode_frames(read_capture(path)))

    assert len(decoded) == 6
    for original, image in zip(frames, decoded):
        assert image.shape == (SIZE[1], SIZE[0]) and image.dtype == np.uint8
        # H.264 and the limited-range conversion change the values a little, not the picture.
        assert np.corrcoef(original.ravel(), image.ravel())[0, 1] > 0.99


def test_a_capture_without_a_device_id_is_refused(tmp_path):
    with pytest.raises(ValueError, match="deviceId"):
        read_capture(write(tmp_path, Config(*SIZE)))
    with pytest.raises(ValueError, match="deviceId"):
        read_capture(write(tmp_path, DeviceInfo(json.dumps({"model": "m"})), Config(*SIZE)))
    with pytest.raises(ValueError, match="DeviceInfo"):
        read_capture(write(tmp_path, DeviceInfo("not json"), Config(*SIZE)))


def test_a_capture_without_a_config_is_refused(tmp_path):
    with pytest.raises(ValueError, match="Config"):
        read_capture(write(tmp_path, DEVICE_INFO))


def test_two_pairs_of_glasses_or_two_sizes_in_one_capture_are_refused(tmp_path):
    other = DeviceInfo(json.dumps({"deviceId": "glasses-10"}))
    with pytest.raises(ValueError, match="more than one pair"):
        read_capture(write(tmp_path, DEVICE_INFO, Config(*SIZE), other))
    with pytest.raises(ValueError, match="size changes"):
        read_capture(write(tmp_path, DEVICE_INFO, Config(*SIZE), Config(320, 240)))


def test_repeated_identical_device_info_and_config_are_fine(tmp_path):
    capture = read_capture(write(tmp_path, DEVICE_INFO, Config(*SIZE), DEVICE_INFO, Config(*SIZE)))

    assert capture.device_id == "glasses-9"


def test_decoding_needs_video_and_a_codec_config(tmp_path, stream):
    no_video = read_capture(write(tmp_path, DEVICE_INFO, Config(*SIZE)))
    with pytest.raises(ValueError, match="no video"):
        list(decode_frames(no_video))

    no_codec = read_capture(
        write(tmp_path, DEVICE_INFO, Config(*SIZE), Frame(True, 0, b"\x00\x00\x00\x01\x65\x88"))
    )
    with pytest.raises(ValueError, match="codec config"):
        list(decode_frames(no_codec))


def test_a_stream_that_does_not_decode_to_one_image_per_frame_is_refused(stream):
    capture = read_capture(stream[0])
    capture.width, capture.height = 128, 96  # the Config disagrees with the video

    with pytest.raises(ValueError, match="decoded"):
        list(decode_frames(capture))


def test_garbage_video_is_refused(tmp_path):
    messages = [DEVICE_INFO, Config(*SIZE), CodecConfig(b"\x00\x00\x00\x01\x67\x00"), Frame(True, 0, b"junk")]

    with pytest.raises(ValueError, match="decoded 0 images"):
        list(decode_frames(read_capture(write(tmp_path, *messages))))
