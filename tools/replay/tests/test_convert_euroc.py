import json
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from calibration_json import validate
from convert_euroc import convert, main
from streamwire import (
    IMU_ACCEL,
    IMU_GYRO,
    CalibrationInfo,
    CameraIntrinsics,
    CodecConfig,
    Config,
    DeviceInfo,
    Frame,
    ImuBatch,
    read_messages,
)

FIXTURE = Path(__file__).parent / "fixtures" / "euroc_mini"
FRAME_NS = [1403715273262142976, 1403715273312143104, 1403715273362142976]
IMU_ROWS = 25

# cam0's T_BS in the fixture: a turn of 90 degrees about z, then a shift of (0.1, 0.02, -0.03) m.
T_BS_CAM0 = [[0.0, -1.0, 0.0, 0.1], [1.0, 0.0, 0.0, 0.02], [0.0, 0.0, 1.0, -0.03], [0.0, 0.0, 0.0, 1.0]]


def make_sequence(tmp_path):
    """A copy of the fixture with real 64x48 grayscale images for its three cam0 entries."""
    root = tmp_path / "V1_mini"
    shutil.copytree(FIXTURE, root)
    (root / "mav0" / "cam0" / "data").mkdir()
    for i, t in enumerate(FRAME_NS):
        pixels = np.tile(np.arange(64, dtype=np.uint8) * 3 + 20 * i, (48, 1))
        Image.fromarray(pixels, mode="L").save(root / "mav0" / "cam0" / "data" / f"{t}.png")
    return root


def read_all(path):
    with open(path, "rb") as f:
        return list(read_messages(f))


def time_us(msg):
    return msg.pts_us if isinstance(msg, Frame) else msg.samples[0].timestamp_ns // 1000


def calibration_of(msgs):
    (info,) = [m for m in msgs if isinstance(m, CalibrationInfo)]
    d = json.loads(info.json)
    validate(d)
    return d


def test_message_order_and_merge(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"

    assert main([str(root), str(out), "--bitrate", "200000"]) == 0

    msgs = read_all(out)
    device, config, intrinsics, calibration, codec = msgs[:5]
    assert isinstance(device, DeviceInfo)
    assert json.loads(device.json) == {"model": "EuRoC", "deviceId": "euroc-cam0"}
    assert config == Config(64, 48, 0)
    assert isinstance(intrinsics, CameraIntrinsics)
    assert isinstance(calibration, CalibrationInfo)
    assert isinstance(codec, CodecConfig)

    timeline = msgs[5:]
    assert {type(m) for m in timeline} == {Frame, ImuBatch}
    stamps = [time_us(m) for m in timeline]
    assert stamps == sorted(stamps)
    frames = [m for m in timeline if isinstance(m, Frame)]
    # The stream's clock is the dataset's: pts is the camera timestamp in microseconds.
    assert [f.pts_us for f in frames] == [1403715273262142, 1403715273312143, 1403715273362142]
    assert frames[0].is_keyframe
    # An IMU batch that starts at a frame's time goes before that frame.
    assert [type(m) for m in timeline[:3]] == [ImuBatch, Frame, ImuBatch]
    assert time_us(timeline[0]) == frames[0].pts_us


def test_gyro_and_accel_are_separate_samples_at_the_same_times(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"
    main([str(root), str(out), "--bitrate", "200000"])

    batches = [m for m in read_all(out) if isinstance(m, ImuBatch)]
    samples = [s for b in batches for s in b.samples]

    assert len(samples) == 2 * IMU_ROWS
    assert sum(s.kind == IMU_GYRO for s in samples) == IMU_ROWS
    assert sum(s.kind == IMU_ACCEL for s in samples) == IMU_ROWS
    # Rows are 5 ms apart, so each 10 ms batch holds two rows: four samples.
    assert [len(b.samples) for b in batches] == [4] * 12 + [2]
    gyro, accel = samples[0], samples[1]
    assert (gyro.kind, accel.kind) == (IMU_GYRO, IMU_ACCEL)
    assert gyro.timestamp_ns == accel.timestamp_ns == FRAME_NS[0]
    assert (gyro.x, gyro.y, gyro.z) == pytest.approx((0.0, 0.0, 0.5))
    assert (accel.x, accel.y, accel.z) == pytest.approx((9.0, 0.1, -3.5))
    # Row 7 (index 6) is the third row of the fourth batch.
    row7_gyro = samples[12]
    assert row7_gyro.timestamp_ns == FRAME_NS[0] + 6 * 5_000_000
    assert (row7_gyro.x, row7_gyro.y, row7_gyro.z) == pytest.approx((0.06, -0.12, 0.506))


def test_calibration_from_the_sensor_files(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"
    main([str(root), str(out), "--bitrate", "200000"])
    msgs = read_all(out)

    cal = calibration_of(msgs)

    assert cal["deviceId"] == "euroc-cam0"
    assert (cal["width"], cal["height"]) == (64, 48)
    assert (cal["fx"], cal["fy"], cal["cx"], cal["cy"]) == (60.0, 61.0, 32.5, 24.25)
    assert cal["distortion"] == {
        "model": "radtan", "k1": -0.25, "k2": 0.0625, "p1": 0.0009765625, "p2": -0.001953125, "k3": 0.0,
    }  # fmt: skip
    assert cal["timeOffsetS"] == 0.0
    assert cal["imu"] == {
        "rateHz": 200, "gyroNoiseDensity": 1.5e-4, "gyroRandomWalk": 2.5e-5,
        "accelNoiseDensity": 2.5e-3, "accelRandomWalk": 3.5e-3, "isDefault": False,
    }  # fmt: skip
    assert cal["reprojectionErrorPx"] is None
    # The intrinsics message repeats the calibration's pinhole values and radtan coefficients.
    intrinsics = next(m for m in msgs if isinstance(m, CameraIntrinsics))
    assert (intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy) == (60.0, 61.0, 32.5, 24.25)
    assert intrinsics.distortion == pytest.approx((-0.25, 0.0625, 0.0009765625, -0.001953125, 0.0))


def test_t_imu_cam_maps_camera_points_into_the_imu_frame(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"
    main([str(root), str(out), "--bitrate", "200000"])

    t_imu_cam = np.array(calibration_of(read_all(out))["T_imu_cam"])

    # EuRoC's T_BS of cam0 maps sensor-frame points into the body frame, and the body frame is the IMU's
    # (imu0's T_BS is the identity), so T_imu_cam is cam0's T_BS as written in the file.
    assert t_imu_cam.tolist() == T_BS_CAM0
    # A point 1 m ahead on the camera's x axis lands at R * (1, 0, 0) + t = (0, 1, 0) + (0.1, 0.02, -0.03).
    assert t_imu_cam @ [1.0, 0.0, 0.0, 1.0] == pytest.approx([0.1, 1.02, -0.03, 1.0])
    # The camera's own origin sits at the translation, expressed in the IMU frame.
    assert (t_imu_cam @ [0.0, 0.0, 0.0, 1.0])[:3] == pytest.approx([0.1, 0.02, -0.03])


def test_t_imu_cam_allows_an_imu_that_is_not_the_body_frame(tmp_path):
    root = make_sequence(tmp_path)
    imu_yaml = root / "mav0" / "imu0" / "sensor.yaml"
    imu_yaml.write_text(imu_yaml.read_text().replace("data: [1.0, 0.0, 0.0, 0.0,", "data: [1.0, 0.0, 0.0, 0.5,"))
    out = tmp_path / "mini.stream"
    main([str(root), str(out), "--bitrate", "200000"])

    t_imu_cam = np.array(calibration_of(read_all(out))["T_imu_cam"])

    # The IMU sits 0.5 m along the body's x axis, so a body point is 0.5 m closer in the IMU frame.
    assert (t_imu_cam @ [0.0, 0.0, 0.0, 1.0])[:3] == pytest.approx([0.1 - 0.5, 0.02, -0.03])


def test_sidecar_points_at_the_ground_truth(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"
    main([str(root), str(out), "--bitrate", "200000"])

    sidecar = json.loads(Path(f"{out}.json").read_text())

    assert sidecar["dataset"] == "euroc"
    assert sidecar["sequence"] == str(root.resolve())
    assert sidecar["t0_ns"] == FRAME_NS[0]
    assert sidecar["t0"] == pytest.approx(1403715273.262143)
    assert (sidecar["width"], sidecar["height"], sidecar["fps"], sidecar["bitrate"]) == (64, 48, 20.0, 200000)
    assert (sidecar["frames"], sidecar["imuSamples"], sidecar["seconds"]) == (3, 2 * IMU_ROWS, None)
    assert sidecar["groundtruth"]["path"] == str((root / "mav0" / "state_groundtruth_estimate0" / "data.csv").resolve())
    assert sidecar["groundtruth"]["format"] == "euroc"
    assert "body" in sidecar["groundtruth"]["frame"]


def test_sidecar_has_no_ground_truth_when_the_sequence_has_none(tmp_path):
    root = make_sequence(tmp_path)
    shutil.rmtree(root / "mav0" / "state_groundtruth_estimate0")
    out = tmp_path / "mini.stream"

    main([str(root), str(out), "--bitrate", "200000"])

    assert json.loads(Path(f"{out}.json").read_text())["groundtruth"] is None


def test_seconds_trims_frames_and_imu(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"

    assert main([str(root), str(out), "--bitrate", "200000", "--seconds", "0.06"]) == 0

    msgs = read_all(out)
    assert [m.pts_us for m in msgs if isinstance(m, Frame)] == [1403715273262142, 1403715273312143]
    samples = [s for m in msgs if isinstance(m, ImuBatch) for s in m.samples]
    # The IMU is kept up to 0.2 s past the last frame, which here is all of it.
    assert len(samples) == 2 * IMU_ROWS
    assert json.loads(Path(f"{out}.json").read_text())["seconds"] == 0.06


def test_imu_far_outside_the_frames_is_left_out(tmp_path):
    root = make_sequence(tmp_path)
    imu_csv = root / "mav0" / "imu0" / "data.csv"
    lines = imu_csv.read_text().splitlines()
    late = FRAME_NS[-1] + 300_000_000
    imu_csv.write_text("\n".join(lines + [f"{late},0,0,0,9,0,0"]) + "\n")
    out = tmp_path / "mini.stream"

    _, imu_samples = convert(root, out, bitrate=200_000)

    assert imu_samples == 2 * IMU_ROWS


def test_convert_returns_counts(tmp_path):
    root = make_sequence(tmp_path)

    assert convert(root, tmp_path / "mini.stream", bitrate=200_000) == (3, 2 * IMU_ROWS)


def test_accepts_the_mav0_folder_itself(tmp_path):
    root = make_sequence(tmp_path)

    frames, _ = convert(root / "mav0", tmp_path / "mini.stream", bitrate=200_000)

    assert frames == 3


def test_a_grayscale_frame_decodes_with_neutral_chroma(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"
    main([str(root), str(out), "--bitrate", "400000"])
    msgs = read_all(out)
    codec = next(m for m in msgs if isinstance(m, CodecConfig))
    keyframe = next(m for m in msgs if isinstance(m, Frame) and m.is_keyframe)

    decoded = subprocess.run(
        ["ffmpeg", "-loglevel", "error", "-f", "h264", "-i", "-", "-frames:v", "1",
         "-f", "rawvideo", "-pix_fmt", "yuv420p", "-"],
        input=codec.data + keyframe.data, capture_output=True, check=True,
    ).stdout  # fmt: skip

    planes = np.frombuffer(decoded, dtype=np.uint8)
    luma = 64 * 48
    y, u, v = planes[:luma], planes[luma : luma + luma // 4], planes[luma + luma // 4 :]
    assert len(u) == len(v) == luma // 4
    assert np.abs(u.astype(int) - 128).max() <= 1
    assert np.abs(v.astype(int) - 128).max() <= 1
    assert y.astype(int).std() > 20  # the luma carries the picture


def test_refuses_images_that_do_not_match_the_sensor_resolution(tmp_path):
    root = make_sequence(tmp_path)
    cam_yaml = root / "mav0" / "cam0" / "sensor.yaml"
    cam_yaml.write_text(cam_yaml.read_text().replace("resolution: [64, 48]", "resolution: [752, 480]"))

    with pytest.raises(ValueError, match="752x480"):
        convert(root, tmp_path / "mini.stream", bitrate=200_000)


def test_refuses_an_unknown_distortion_model(tmp_path):
    root = make_sequence(tmp_path)
    cam_yaml = root / "mav0" / "cam0" / "sensor.yaml"
    cam_yaml.write_text(cam_yaml.read_text().replace("radial-tangential", "equidistant"))

    with pytest.raises(ValueError, match="radial-tangential"):
        convert(root, tmp_path / "mini.stream", bitrate=200_000)


def test_refuses_a_frame_listed_outside_the_sequence(tmp_path):
    root = make_sequence(tmp_path)
    csv = root / "mav0" / "cam0" / "data.csv"
    csv.write_text(csv.read_text().replace(f"{FRAME_NS[1]}.png", "../../../outside.png"))

    with pytest.raises(ValueError, match="outside"):
        convert(root, tmp_path / "mini.stream", bitrate=200_000)


def test_reports_a_folder_that_is_not_euroc(tmp_path, capsys):
    assert main([str(tmp_path), str(tmp_path / "x.stream")]) == 1
    assert "mav0" in capsys.readouterr().out
