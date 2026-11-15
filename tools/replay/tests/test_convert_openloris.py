import json
import shutil
from pathlib import Path

import numpy as np
import pytest
from PIL import Image
from scipy.spatial.transform import Rotation

from calibration_json import validate
from convert_openloris import convert, main
from streamwire import (
    IMU_ACCEL,
    IMU_GYRO,
    CalibrationInfo,
    CameraIntrinsics,
    CameraPose,
    CodecConfig,
    Config,
    DeviceInfo,
    Frame,
    ImuBatch,
    SessionInfo,
    read_messages,
)
from trajectory import load_tum

FIXTURE = Path(__file__).parent / "fixtures" / "openloris_mini"
FRAME_NAMES = ["1560000110.937641", "1560000110.971004", "1560000111.004368"]
GYRO_ROWS, ACCEL_ROWS, GT_ROWS = 40, 25, 12

# In the fixture's trans_matrix.yaml (each maps child-frame points into the parent frame):
# the colour camera in base_link, and the gyroscope in the colour camera's frame.
T_BASE_COLOR = np.array([[0.0, 0.0, 1.0, 0.25], [-1.0, 0.0, 0.0, -0.05], [0.0, -1.0, 0.0, 0.9], [0.0, 0.0, 0.0, 1.0]])
T_COLOR_GYRO = np.array([[0.0, -1.0, 0.0, 0.02], [1.0, 0.0, 0.0, 0.005], [0.0, 0.0, 1.0, 0.0125], [0.0, 0.0, 0.0, 1.0]])


def make_sequence(tmp_path):
    """A copy of the fixture with real 64x48 colour images for its three color.txt entries."""
    root = tmp_path / "office1-mini"
    shutil.copytree(FIXTURE, root)
    (root / "color").mkdir()
    for i, name in enumerate(FRAME_NAMES):
        Image.new("RGB", (64, 48), (40 * i, 90, 200)).save(root / "color" / f"{name}.png")
    return root


def read_all(path):
    with open(path, "rb") as f:
        return list(read_messages(f))


def time_us(msg):
    if isinstance(msg, Frame):
        return msg.pts_us
    if isinstance(msg, CameraPose):
        return msg.t_us
    return msg.samples[0].timestamp_ns // 1000


def calibration_of(msgs):
    (info,) = [m for m in msgs if isinstance(m, CalibrationInfo)]
    d = json.loads(info.json)
    validate(d)
    return d


def run(root, out, *extra):
    assert main([str(root), str(out), "--bitrate", "200000", *extra]) == 0
    return read_all(out)


def test_message_order_and_merge(tmp_path):
    root = make_sequence(tmp_path)

    msgs = run(root, tmp_path / "mini.stream")

    device, config, intrinsics, calibration, codec = msgs[:5]
    assert isinstance(device, DeviceInfo)
    assert json.loads(device.json) == {"model": "OpenLORIS-D435i", "deviceId": "openloris-d435i"}
    assert config == Config(64, 48, 0)
    assert isinstance(intrinsics, CameraIntrinsics)
    assert isinstance(calibration, CalibrationInfo)
    assert isinstance(codec, CodecConfig)
    timeline = msgs[5:]
    assert {type(m) for m in timeline} == {Frame, ImuBatch}
    stamps = [time_us(m) for m in timeline]
    assert stamps == sorted(stamps)
    frames = [m for m in timeline if isinstance(m, Frame)]
    # The stream's clock is the dataset's, kept exactly: color.txt's seconds as microseconds.
    assert [f.pts_us for f in frames] == [1560000110937641, 1560000110971004, 1560000111004368]
    assert frames[0].is_keyframe


def test_gyro_and_accel_are_separate_samples_merged_by_time(tmp_path):
    root = make_sequence(tmp_path)

    msgs = run(root, tmp_path / "mini.stream")

    batches = [m for m in msgs if isinstance(m, ImuBatch)]
    samples = [s for b in batches for s in b.samples]
    assert len(samples) == GYRO_ROWS + ACCEL_ROWS
    assert sum(s.kind == IMU_GYRO for s in samples) == GYRO_ROWS
    assert sum(s.kind == IMU_ACCEL for s in samples) == ACCEL_ROWS
    times = [s.timestamp_ns for s in samples]
    assert times == sorted(times)
    assert all(b.samples[-1].timestamp_ns - b.samples[0].timestamp_ns < 10_000_000 for b in batches)
    # The first sample is the first gyro row, with its timestamp kept to the nanosecond.
    assert samples[0].kind == IMU_GYRO
    assert samples[0].timestamp_ns == 1560000110919000150
    assert (samples[0].x, samples[0].y, samples[0].z) == pytest.approx((0.0, 0.0, 0.01))
    first_accel = next(s for s in samples if s.kind == IMU_ACCEL)
    assert first_accel.timestamp_ns == 1560000110920638320
    assert (first_accel.x, first_accel.y, first_accel.z) == pytest.approx((0.2, -9.7, 0.4))


def test_calibration_uses_the_colour_camera_and_the_documented_intrinsics_order(tmp_path):
    root = make_sequence(tmp_path)

    msgs = run(root, tmp_path / "mini.stream")

    cal = calibration_of(msgs)
    assert cal["deviceId"] == "openloris-d435i"
    assert (cal["width"], cal["height"]) == (64, 48)
    # sensors.yaml lists fx, cx, fy, cy (the depth camera's block, which comes next, must not be used).
    assert (cal["fx"], cal["cx"], cal["fy"], cal["cy"]) == (60.25, 32.375, 60.5, 24.125)
    assert cal["distortion"] == {"model": "radtan", "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0}
    assert cal["timeOffsetS"] == 0.0
    intrinsics = next(m for m in msgs if isinstance(m, CameraIntrinsics))
    assert (intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy) == (60.25, 60.5, 32.375, 24.125)


def test_imu_noise_is_the_documented_default_because_the_dataset_has_none(tmp_path):
    root = make_sequence(tmp_path)

    imu = calibration_of(run(root, tmp_path / "mini.stream"))["imu"]

    assert imu["isDefault"] is True
    assert imu["rateHz"] == 400
    assert all(imu[k] > 0 for k in ("gyroNoiseDensity", "gyroRandomWalk", "accelNoiseDensity", "accelRandomWalk"))


def test_t_imu_cam_is_the_inverse_of_the_gyroscope_pose_in_the_camera_frame(tmp_path):
    root = make_sequence(tmp_path)

    t_imu_cam = np.array(calibration_of(run(root, tmp_path / "mini.stream"))["T_imu_cam"])

    # trans_matrix.yaml's colour -> gyroscope matrix is the gyroscope's pose in the colour frame
    # (it maps gyroscope points into the colour frame), so T_imu_cam, which maps the other way, is its inverse.
    assert t_imu_cam @ T_COLOR_GYRO == pytest.approx(np.eye(4), abs=1e-12)
    # The gyroscope's origin, written in the camera frame, is the matrix's translation; it must map to (0, 0, 0).
    assert t_imu_cam @ np.append(T_COLOR_GYRO[:3, 3], 1.0) == pytest.approx([0.0, 0.0, 0.0, 1.0], abs=1e-12)
    assert t_imu_cam[:3, 3] == pytest.approx([-0.005, 0.02, -0.0125])


def test_refuses_an_accelerometer_that_is_not_where_the_gyroscope_is(tmp_path):
    root = make_sequence(tmp_path)
    yaml = root / "trans_matrix.yaml"
    text = yaml.read_text()
    # Move the accelerometer's x offset (the first 0.02 in the file, which is the accelerometer's).
    yaml.write_text(text.replace("0.02,", "0.03,", 1))

    with pytest.raises(ValueError, match="accelerometer"):
        convert(root, tmp_path / "mini.stream", bitrate=200_000)


def test_sidecar_holds_the_ground_truth_in_the_camera_frame(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"
    run(root, out)

    sidecar = json.loads(Path(f"{out}.json").read_text())

    assert sidecar["dataset"] == "openloris"
    assert sidecar["sequence"] == str(root.resolve())
    assert sidecar["t0_ns"] == 1560000110937641000
    assert (sidecar["width"], sidecar["height"], sidecar["fps"], sidecar["bitrate"]) == (64, 48, 30.0, 200000)
    assert (sidecar["frames"], sidecar["imuSamples"], sidecar["seconds"]) == (3, GYRO_ROWS + ACCEL_ROWS, None)
    gt = sidecar["groundtruth"]
    assert gt["path"] == str(out) + ".gt.txt"
    assert gt["format"] == "tum"
    assert "d400_color_optical_frame" in gt["frame"] and "camera-to-world" in gt["frame"]
    assert gt["source"] == str((root / "groundtruth.txt").resolve())
    assert "base_link" in gt["sourceFrame"]
    assert np.array(gt["T_base_cam"]) == pytest.approx(T_BASE_COLOR)

    # Each ground-truth pose of base_link, moved by the base_link -> colour extrinsic, is a camera pose.
    t, p, q = load_tum(gt["path"])
    assert len(t) == GT_ROWS
    assert t[0] == pytest.approx(1560000110.92077136, abs=1e-7)
    expected = np.array([1.0, 0.5, -1.0]) + T_BASE_COLOR[:3, 3]  # base_link is at (1, 0.5, -1), unrotated
    assert p[0] == pytest.approx(expected)
    assert Rotation.from_quat(q[0]).as_matrix() == pytest.approx(T_BASE_COLOR[:3, :3], abs=1e-9)


def test_gt_poses_adds_camera_poses_and_a_session_up_direction(tmp_path):
    root = make_sequence(tmp_path)

    msgs = run(root, tmp_path / "mini.stream", "--gt-poses")

    poses = [m for m in msgs if isinstance(m, CameraPose)]
    assert len(poses) == GT_ROWS
    assert poses[0].t_us == 1560000110920771  # 1560000110.92077136 s, microseconds
    assert poses[0].position == pytest.approx((1.25, 0.45, -0.1), abs=1e-4)
    expected_q = Rotation.from_matrix(T_BASE_COLOR[:3, :3]).as_quat(scalar_first=True)
    assert abs(np.dot(poses[0].quaternion_wxyz, expected_q)) == pytest.approx(1.0, abs=1e-6)
    # The rest of the IMU stream is still there, and the session description comes before the codec config.
    head = [DeviceInfo, Config, CameraIntrinsics, CalibrationInfo, SessionInfo, CodecConfig]
    assert [type(m) for m in msgs[:6]] == head
    session = msgs[4]
    assert session.up == pytest.approx((0.0, 0.0, 1.0), abs=1e-6)
    assert "office1-mini" in session.description
    assert any(isinstance(m, ImuBatch) for m in msgs)
    stamps = [time_us(m) for m in msgs[6:]]
    assert stamps == sorted(stamps)


def test_without_gt_poses_there_are_no_camera_poses(tmp_path):
    root = make_sequence(tmp_path)

    msgs = run(root, tmp_path / "mini.stream")

    assert not any(isinstance(m, (CameraPose, SessionInfo)) for m in msgs)


def test_gt_poses_needs_ground_truth(tmp_path):
    root = make_sequence(tmp_path)
    (root / "groundtruth.txt").unlink()

    with pytest.raises(ValueError, match="groundtruth"):
        convert(root, tmp_path / "mini.stream", bitrate=200_000, gt_poses=True)


def test_sidecar_has_no_ground_truth_when_the_sequence_has_none(tmp_path):
    root = make_sequence(tmp_path)
    (root / "groundtruth.txt").unlink()
    out = tmp_path / "mini.stream"

    run(root, out)

    assert json.loads(Path(f"{out}.json").read_text())["groundtruth"] is None
    assert not Path(f"{out}.gt.txt").exists()


def test_seconds_trims_frames_imu_and_ground_truth(tmp_path):
    root = make_sequence(tmp_path)
    out = tmp_path / "mini.stream"
    # Two more poses, 0.1 s and more outside the kept frames (110.937641 to 110.971004): they are left out.
    with open(root / "groundtruth.txt", "a") as f:
        f.write("1560000110.80000000 0.9 0.5 -1.0 0.0 0.0 0.0 1.0\n")
        f.write("1560000111.15000000 1.2 0.5 -1.0 0.0 0.0 0.0 1.0\n")

    msgs = run(root, out, "--seconds", "0.05")

    assert [m.pts_us for m in msgs if isinstance(m, Frame)] == [1560000110937641, 1560000110971004]
    # The IMU is kept up to 0.2 s past the last frame, which here is all of it.
    assert sum(len(m.samples) for m in msgs if isinstance(m, ImuBatch)) == GYRO_ROWS + ACCEL_ROWS
    assert json.loads(Path(f"{out}.json").read_text())["seconds"] == 0.05
    # The ground truth within 0.1 s of the kept frames: the fixture's own poses, not the two added.
    times, _, _ = load_tum(f"{out}.gt.txt")
    assert len(times) == GT_ROWS
    assert min(times) >= 1560000110.937641 - 0.1 and max(times) <= 1560000110.971004 + 0.1


def test_convert_returns_counts(tmp_path):
    root = make_sequence(tmp_path)

    assert convert(root, tmp_path / "mini.stream", bitrate=200_000) == (3, GYRO_ROWS + ACCEL_ROWS)


def test_refuses_images_that_do_not_match_the_sensor_size(tmp_path):
    root = make_sequence(tmp_path)
    Image.new("RGB", (80, 48)).save(root / "color" / f"{FRAME_NAMES[0]}.png")

    with pytest.raises(ValueError, match="64x48"):
        convert(root, tmp_path / "mini.stream", bitrate=200_000)


def test_refuses_intrinsics_in_the_wrong_order(tmp_path):
    root = make_sequence(tmp_path)
    sensors = root / "sensors.yaml"
    # fx, fy, cx, cy instead of fx, cx, fy, cy: the principal point would be far from the image centre.
    sensors.write_text(sensors.read_text().replace(
        "[ 6.0250000000000000e+01, 3.2375000000000000e+01,\n          6.0500000000000000e+01, 2.4125000000000000e+01 ]",
        "[ 6.0250000000000000e+01, 6.0500000000000000e+01,\n          3.2375000000000000e+01, 2.4125000000000000e+01 ]",
    ))  # fmt: skip

    with pytest.raises(ValueError, match="principal point"):
        convert(root, tmp_path / "mini.stream", bitrate=200_000)


def test_refuses_a_frame_listed_outside_the_sequence(tmp_path):
    root = make_sequence(tmp_path)
    color_txt = root / "color.txt"
    color_txt.write_text(color_txt.read_text().replace(f"color/{FRAME_NAMES[1]}.png", "../outside.png"))

    with pytest.raises(ValueError, match="outside"):
        convert(root, tmp_path / "mini.stream", bitrate=200_000)


def test_reports_a_folder_that_is_not_openloris(tmp_path, capsys):
    assert main([str(tmp_path), str(tmp_path / "x.stream")]) == 1
    assert "color.txt" in capsys.readouterr().out
