import csv
import json

import cv2
import numpy as np
import pytest

import stream_to_euroc as s2e
from h264 import encode_pngs
from streamwire import IMU_ACCEL, IMU_GYRO, CodecConfig, Config, DeviceInfo, Frame, ImuBatch, ImuSample, encode

SIZE = (160, 120)
ORIGIN_NS = 7_000_000_000_000
FRAME_PERIOD_NS = 33_333_000
GYRO_PERIOD_NS = 2_000_000
OFFSET_S = 0.0112470366  # rounds to 11_247_037 ns


def gradient(shift):
    x = np.tile(np.linspace(0, 200, SIZE[0]), (SIZE[1], 1))
    return np.clip(x + shift * 8, 0, 255).astype(np.uint8)


def calibration(**overrides):
    c = {
        "width": SIZE[0], "height": SIZE[1], "fx": 447.11908349665475, "fy": 451.0410178865326,
        "cx": 310.2348390602997, "cy": 212.37363412462693,
        "distortion": {"model": "radtan", "k1": -0.007411502622863617, "k2": -0.07108728244595688,
                       "p1": -0.007093853693796508, "p2": -0.006533700956101369, "k3": 0.0},
        "T_imu_cam": [[0.9919645708391844, -0.007195546538754828, -0.12631118046254386, 0.0],
                      [0.12575863623874392, -0.05299657219779615, 0.990644299810308, 0.0],
                      [-0.013822286757409569, -0.9985687695122919, -0.05166581987642889, 0.0],
                      [0.0, 0.0, 0.0, 1.0]],
        "timeOffsetS": OFFSET_S,
        "imu": {"rateHz": 468, "gyroNoiseDensity": 4.21097486970609e-4, "gyroRandomWalk": 4.2109748697060904e-7,
                "accelNoiseDensity": 4.2421231890939497e-4, "accelRandomWalk": 8.134342426241109e-5,
                "isDefault": False},
    }  # fmt: skip
    c.update(overrides)
    return c


def write_stream(path, workdir, gyro, accel, frames=6):
    """A stream.bin with [frames] frames every 33.333 ms from ORIGIN_NS and the given IMU samples
    ((ns, x, y, z) lists, sent in the order given, in batches of 8)."""
    workdir.mkdir(parents=True, exist_ok=True)
    pngs = []
    for i in range(frames):
        png = workdir / f"{i:03d}.png"
        cv2.imwrite(str(png), gradient(i))
        pngs.append(png)
    codec_config, units = encode_pngs(pngs, SIZE[0], SIZE[1], 30.0, 2_000_000, workdir / "enc")
    pts = [(ORIGIN_NS + i * FRAME_PERIOD_NS) // 1000 for i in range(frames)]
    samples = [ImuSample(IMU_GYRO, int(t), x, y, z) for t, x, y, z in gyro]
    samples += [ImuSample(IMU_ACCEL, int(t), x, y, z) for t, x, y, z in accel]
    messages = [DeviceInfo(json.dumps({"deviceId": "glasses-7"})), Config(*SIZE), CodecConfig(codec_config)]
    messages += [Frame(k, p, d) for p, (k, d) in zip(pts, units)]
    messages += [ImuBatch(samples[i : i + 8]) for i in range(0, len(samples), 8)]
    path.write_bytes(b"".join(encode(m) for m in messages))
    return pts


def regular_imu(start_ns=ORIGIN_NS - 300_000_000, end_ns=ORIGIN_NS + 400_000_000):
    """Gyro every 2 ms; accel every 2 ms but 0.5 ms later; both linear in time so interpolation is exact."""
    gyro = [(t, 0.001 * (t - ORIGIN_NS) / 1e6, 1.0, -1.0) for t in range(start_ns, end_ns, GYRO_PERIOD_NS)]
    accel = [(t + 500_000, 0.01 * (t + 500_000 - ORIGIN_NS) / 1e6, 0.0, 9.81) for t, *_ in gyro]
    return gyro, accel


def read_rows(path):
    with open(path) as f:
        return [row for row in csv.reader(f) if row and not row[0].startswith("#")]


@pytest.fixture(scope="module")
def converted(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2e")
    gyro, accel = regular_imu()
    # A repeated gyro stamp (second copy must be ignored) and an accel sample sent out of order.
    gyro.insert(200, (gyro[199][0], 99.0, 99.0, 99.0))
    accel[100], accel[101] = accel[101], accel[100]
    pts = write_stream(tmp / "stream.bin", tmp / "work", gyro, accel)
    # Every frame, to check what each one gets; the phone's every-other-frame schedule has its own test.
    summary = s2e.convert(tmp / "stream.bin", tmp / "out", calibration(), frame_step=1)
    return tmp, pts, summary


def test_frame_times_are_pts_on_the_imu_clock_and_every_frame_is_decoded(converted):
    tmp, pts, summary = converted
    rows = read_rows(tmp / "out" / "mav0" / "cam0" / "data.csv")

    assert [int(r[0]) for r in rows] == [p * 1000 + 11_247_037 for p in pts]  # pts us -> ns, + rounded offset
    assert [r[1] for r in rows] == [f"{p * 1000}.png" for p in pts]  # named by camera-clock pts
    image = cv2.imread(str(tmp / "out" / "mav0" / "cam0" / "data" / rows[2][1]), cv2.IMREAD_UNCHANGED)
    assert image.shape == (SIZE[1], SIZE[0]) and image.dtype == np.uint8
    assert np.abs(image.astype(int) - gradient(2)).mean() < 3
    assert summary["framesWritten"] == 6 and summary["timeOffsetNs"] == 11_247_037


def test_accel_is_interpolated_at_gyro_times_and_stamps_strictly_increase(converted):
    tmp, _, summary = converted
    rows = np.array(read_rows(tmp / "out" / "mav0" / "imu0" / "data.csv"), dtype=np.float64)
    t = rows[:, 0].astype(np.int64)

    assert np.all(np.diff(t) > 0)
    assert np.all(t % GYRO_PERIOD_NS == 0)  # one row per gyro sample, at the gyro's time
    assert not np.any(rows[:, 1] == 99.0)  # the repeated stamp kept its first sample
    # accel x = 0.01 * ms since ORIGIN: interpolated at the gyro time (0.5 ms before the accel samples).
    np.testing.assert_allclose(rows[:, 4], 0.01 * (t - ORIGIN_NS) / 1e6, atol=1e-5)
    np.testing.assert_allclose(rows[:, 1], 0.001 * (t - ORIGIN_NS) / 1e6, atol=1e-6)  # gyro as sent
    assert summary["repeatedOrOutOfOrderStamps"] == {"gyro": 1, "accel": 0}


def test_imu_starts_100_ms_before_the_first_frame(converted):
    tmp, pts, _ = converted
    t = np.array([int(r[0]) for r in read_rows(tmp / "out" / "mav0" / "imu0" / "data.csv")])
    first_frame_ns = pts[0] * 1000 + 11_247_037

    assert t[0] > first_frame_ns - 100_000_000
    assert t[0] - (first_frame_ns - 100_000_000) <= GYRO_PERIOD_NS


def test_settings_are_slam_settings_writer_s_yaml(converted):
    tmp, _, _ = converted
    text = (tmp / "out" / "orbslam3.yaml").read_text()

    # What SlamSettingsWriter.yaml wrote on the phone for this calibration (the run's cache file), but 160x120.
    assert text.startswith('%YAML:1.0\n\nFile.version: "1.0"\n\nCamera.type: "PinHole"\nCamera1.fx: 447.11908349665475\n')
    assert "Camera1.k3: 0.0\nCamera.width: 160\nCamera.height: 120\nCamera.fps: 30\nCamera.RGB: 1\n" in text
    assert (
        "   data: [0.9919645708391844, -0.007195546538754828, -0.12631118046254386, 0.0,\n"
        "          0.12575863623874392, -0.05299657219779615, 0.990644299810308, 0.0,\n"
    ) in text
    assert (
        "IMU.NoiseGyro: 4.21097486970609e-4\nIMU.NoiseAcc: 4.2421231890939497e-4\n"
        "IMU.GyroWalk: 4.2109748697060904e-7\nIMU.AccWalk: 8.134342426241109e-5\nIMU.Frequency: 468.0\n"
    ) in text
    # The phone's extractor since 2026-11-02 (SlamSettingsWriter): more features, lower FAST thresholds.
    assert (
        "ORBextractor.nFeatures: 2000\nORBextractor.scaleFactor: 1.2\nORBextractor.nLevels: 8\n"
        "ORBextractor.iniThFAST: 10\nORBextractor.minThFAST: 5\n"
    ) in text
    assert text.endswith("Viewer.ViewpointF: 500.0\n")


@pytest.mark.parametrize(
    "x, text",
    [(458.654, "458.654"), (500.0, "500.0"), (0.0, "0.0"), (1.0e-6, "1.0e-6"), (-2.5e-5, "-2.5e-5"),
     (0.001, "0.001"), (9.99e-4, "9.99e-4"), (1.0e7, "1.0e7"), (-0.007411502622863617, "-0.007411502622863617")],
)  # fmt: skip
def test_numbers_are_written_like_kotlin_doubles(x, text):
    assert s2e.java_double(x) == text


def test_overrides_change_only_their_lines():
    base = s2e.settings_yaml(calibration(), 30).splitlines()
    scaled = s2e.settings_yaml(calibration(), 30, noise_scale=10.0, orb={"nFeatures": 1000, "iniThFAST": 12}).splitlines()

    changed = {a.split(":")[0]: (a, b) for a, b in zip(base, scaled) if a != b}
    assert set(changed) == {"IMU.NoiseGyro", "IMU.NoiseAcc", "IMU.GyroWalk", "IMU.AccWalk",
                            "ORBextractor.nFeatures", "ORBextractor.iniThFAST"}  # fmt: skip
    assert changed["IMU.NoiseGyro"][1] == "IMU.NoiseGyro: 0.00421097486970609"
    assert changed["ORBextractor.nFeatures"][1] == "ORBextractor.nFeatures: 1000"
    walk_only = s2e.settings_yaml(calibration(), 30, noise_scale=1.0, walk_scale=100.0)
    assert "IMU.NoiseGyro: 4.21097486970609e-4\n" in walk_only and "IMU.GyroWalk: 4.2109748697060904e-5\n" in walk_only


def test_a_gyro_sample_in_an_accel_hole_is_skipped_and_its_frame_dropped():
    gyro_ns = np.arange(0, 200_000_000, GYRO_PERIOD_NS, dtype=np.int64)
    accel_ns = np.concatenate([np.arange(0, 60_000_000, 2_000_000), np.arange(85_000_000, 200_000_000, 2_000_000)])
    accel = np.zeros((len(accel_ns), 3), dtype=np.float32)
    readings = s2e.combine_imu(gyro_ns, np.zeros((len(gyro_ns), 3), np.float32), accel_ns, accel)

    # Gyro samples strictly between 58 ms and 85 ms have accel samples 27 ms apart around them: a hole.
    holes = gyro_ns[readings.unusable]
    assert holes.min() == 60_000_000 and holes.max() == 84_000_000
    assert not np.isin(holes, readings.t_ns).any()

    frames = np.array([110_000_000, 143_000_000, 176_000_000, 197_000_000, 250_000_000], dtype=np.int64)
    keep, reasons = s2e.select_frames(frames, readings)
    # The first frame's range is the 100 ms before it (10..110 ms): it holds the hole.
    assert keep.tolist() == [False, True, True, True, False]
    assert reasons == {"noNewGyro": 0, "accelHole": 1, "noGyroAfter": 1}


def test_accel_outside_its_range_is_used_only_within_10_ms():
    gyro_ns = np.array([0, 5_000_000, 20_000_000, 30_000_000, 45_000_000], dtype=np.int64)
    accel_ns = np.array([12_000_000, 30_000_000], dtype=np.int64)
    accel = np.array([[1, 0, 0], [3, 0, 0]], dtype=np.float32)
    r = s2e.combine_imu(gyro_ns, np.zeros((5, 3), np.float32), accel_ns, accel)

    assert r.t_ns.tolist() == [5_000_000, 20_000_000, 30_000_000]  # 0 is 12 ms early, 45 ms 15 ms late
    np.testing.assert_allclose(r.accel[:, 0], [1.0, 1.0 + 2.0 * 8 / 18, 3.0], rtol=1e-6)


def test_tracked_frames_keeps_only_the_frames_the_phone_tracked(converted, tmp_path):
    tmp, pts, _ = converted
    timing = tmp_path / "phone-timing.csv"
    timing.write_text(
        "ptsUs,stage,phoneNs\n"
        + "".join(f"{p},received,1\n" for p in pts)
        + f"{pts[1]},tracker_in,2\n{pts[4]},tracker_in,3\n{pts[4]},pose_out,4\n"
    )
    summary = s2e.convert(
        tmp / "stream.bin", tmp_path / "out", calibration(), tracked=s2e.tracked_pts(timing),
        images_from=tmp / "out", time_offset_s=-0.005,
    )  # fmt: skip

    rows = read_rows(tmp_path / "out" / "mav0" / "cam0" / "data.csv")
    assert [int(r[0]) for r in rows] == [pts[1] * 1000 - 5_000_000, pts[4] * 1000 - 5_000_000]
    assert (tmp_path / "out" / "mav0" / "cam0" / "data").is_symlink()
    assert (tmp_path / "out" / "mav0" / "cam0" / "data" / rows[0][1]).is_file()
    assert summary["framesDropped"]["notTrackedOnPhone"] == 4


def test_main_reads_a_run_folder(converted, tmp_path, capsys):
    tmp, _, _ = converted
    (tmp_path / "cal.json").write_text(json.dumps(calibration()))
    assert s2e.main([str(tmp), str(tmp_path / "out"), "--calibration", str(tmp_path / "cal.json"),
                     "--images-from", str(tmp / "out"), "--imu-noise-scale", "10", "--n-features", "1800"]) == 0  # fmt: skip
    # A 30 fps stream: every other frame, as the phone tracks it.
    assert "Wrote 3 of 6 frames" in capsys.readouterr().out
    text = (tmp_path / "out" / "orbslam3.yaml").read_text()
    assert "ORBextractor.nFeatures: 1800\n" in text and "IMU.NoiseAcc: 0.004242123189093949\n" in text


def test_frame_step_and_imu_overrides(converted, tmp_path):
    tmp, pts, _ = converted
    (tmp_path / "cal.json").write_text(json.dumps(calibration()))
    assert s2e.main([str(tmp / "stream.bin"), str(tmp_path / "out"), "--calibration", str(tmp_path / "cal.json"),
                     "--images-from", str(tmp / "out"), "--frame-step", "2",
                     "--imu", "gyroRandomWalk=2e-5", "--imu", "accelRandomWalk=0.003"]) == 0  # fmt: skip

    rows = read_rows(tmp_path / "out" / "mav0" / "cam0" / "data.csv")
    assert [r[1] for r in rows] == [f"{p * 1000}.png" for p in pts[::2]]
    imu_rows = read_rows(tmp_path / "out" / "mav0" / "imu0" / "data.csv")
    assert len(imu_rows) == len(read_rows(tmp / "out" / "mav0" / "imu0" / "data.csv"))  # the IMU stays complete
    text = (tmp_path / "out" / "orbslam3.yaml").read_text()
    assert "IMU.NoiseGyro: 4.21097486970609e-4\nIMU.NoiseAcc: 4.2421231890939497e-4\n" in text
    assert "IMU.GyroWalk: 2.0e-5\nIMU.AccWalk: 0.003\n" in text


def test_bias_subtraction(converted, tmp_path):
    tmp, _, _ = converted
    (tmp_path / "cal.json").write_text(json.dumps(calibration()))
    assert s2e.main([str(tmp / "stream.bin"), str(tmp_path / "out"), "--calibration", str(tmp_path / "cal.json"),
                     "--images-from", str(tmp / "out"), "--gyro-bias", "0,1,0", "--accel-bias", "0,0,0.81"]) == 0  # fmt: skip

    base = np.array(read_rows(tmp / "out" / "mav0" / "imu0" / "data.csv"), dtype=np.float64)
    rows = np.array(read_rows(tmp_path / "out" / "mav0" / "imu0" / "data.csv"), dtype=np.float64)
    np.testing.assert_allclose(rows[:, 2], base[:, 2] - 1.0, atol=1e-6)
    np.testing.assert_allclose(rows[:, 6], 9.0, atol=1e-5)


def test_a_stream_faster_than_20_fps_keeps_every_other_frame_as_the_phone_does(converted, tmp_path):
    tmp, pts, _ = converted
    summary = s2e.convert(tmp / "stream.bin", tmp_path / "out", calibration(), images_from=tmp / "out")

    rows = read_rows(tmp_path / "out" / "mav0" / "cam0" / "data.csv")
    assert [r[1] for r in rows] == [f"{p * 1000}.png" for p in pts[::2]]
    assert summary["frameStep"] == 2 and summary["framesDropped"]["frameStep"] == 3
    # Camera.fps stays the stream's rate: the tested set-up tracks every other frame of a 30 fps stream.
    assert "Camera.fps: 30\n" in (tmp_path / "out" / "orbslam3.yaml").read_text()
    imu_rows = read_rows(tmp_path / "out" / "mav0" / "imu0" / "data.csv")
    assert len(imu_rows) == len(read_rows(tmp / "out" / "mav0" / "imu0" / "data.csv"))  # the IMU stays complete


def test_the_frame_rate_and_schedule_follow_the_phone():
    period = lambda us, n=8: np.arange(n) * us  # noqa: E731
    assert s2e.stream_fps(period(33_333)) == 30
    assert s2e.stream_fps(period(50_000)) == 20
    assert s2e.stream_fps(period(41_667)) == 24
    assert s2e.stream_fps(period(33_333, n=5)) is None  # four intervals aren't enough
    assert s2e.stream_fps(np.array([0, 2_000_000, 4_000_000, 6_000_000, 8_000_000, 10_000_000])) is None
    assert [s2e.phone_frame_step(f) for f in (None, 15, 20, 24, 30)] == [1, 1, 1, 2, 2]
    # Kotlin's roundToLong rounds halves up; Python's round() would give 2 and -2.
    assert (s2e.round_half_up(2.5), s2e.round_half_up(-2.5)) == (3, -2)


def test_tracked_frames_are_not_thinned_again(converted, tmp_path):
    tmp, pts, _ = converted
    timing = tmp_path / "phone-timing.csv"
    timing.write_text("ptsUs,stage,phoneNs\n" + "".join(f"{p},tracker_in,1\n" for p in pts[:4]))
    summary = s2e.convert(tmp / "stream.bin", tmp_path / "out", calibration(), tracked=s2e.tracked_pts(timing),
                          images_from=tmp / "out")  # fmt: skip

    assert summary["frameStep"] == 1 and summary["framesWritten"] == 4
