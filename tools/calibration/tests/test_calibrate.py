import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from calib_synth import (
    ACCEL,
    CAMERA,
    DISTORTION,
    GYRO,
    BoardRenderer,
    Motion,
    board_capture,
    look_at_board_pose,
    still_recording,
    write_stream_file,
)
import imu_align
from calibrate import calibration_file_name, main
from calibration_json import validate
from charuco import BoardDetector, make_board
from imu_noise import DEFAULT_IMU_NOISE
from streamwire import IMU_ACCEL, IMU_GYRO, Config, DeviceInfo, ImuBatch, ImuSample, encode, read_messages

AXIS = np.array([0.3, -0.8, 0.5]) / np.linalg.norm([0.3, -0.8, 0.5])
R_IC = Rotation.from_rotvec(np.deg2rad(10.0) * AXIS)
LEVER_ARM = [0.03, -0.02, 0.01]
OFFSET = 0.012


def intrinsics_json(**overrides):
    """What `calibrate.py intrinsics` writes, for combine to read."""
    d = {
        "kind": "calibrate-intrinsics", "deviceId": "glasses-1", "width": 640, "height": 480,
        "fx": 458.65, "fy": 457.3, "cx": 320.5, "cy": 240.25,
        "distortion": {"model": "radtan", "k1": -0.28, "k2": 0.07, "p1": 0.0002, "p2": 0.00002, "k3": 0.0},
        "reprojectionErrorPx": 0.21, "framesUsed": 48, "squareMm": 30.0,
        "T_imu_cam": [[0.0, -1.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        "timeOffsetS": 0.0123, "translationEstimated": False, "translationStdM": None,
        "gyroResidualRadPerS": 0.08, "correlation": 0.99, "imuRateHz": 398,
        "input": "run-1/stream.bin", "createdAt": "2026-10-30T12:00:00+00:00",
    }  # fmt: skip
    d.update(overrides)
    return d


def noise_json(**overrides):
    d = {
        "kind": "calibrate-imu-noise", "deviceId": "glasses-1", "rateHz": 399, "gyroNoiseDensity": 1.2e-3, "gyroRandomWalk": 1.1e-5,
        "accelNoiseDensity": 1.9e-2, "accelRandomWalk": 2.2e-3, "isDefault": False, "durationS": 185.0,
        "input": "run-2/stream.bin", "createdAt": "2026-10-30T12:10:00+00:00",
    }  # fmt: skip
    d.update(overrides)
    return d


def write_json(path, d):
    path.write_text(json.dumps(d))
    return path


def run_main(*args, capsys):
    code = main([str(a) for a in args])
    captured = capsys.readouterr()
    return code, captured.out, captured.err


# combine


def test_combine_without_noise_uses_the_default_figures_marked_as_defaults(tmp_path, capsys):
    intrinsics = write_json(tmp_path / "intrinsics.json", intrinsics_json())
    out = tmp_path / "glasses-1_640x480.json"

    code, _, _ = run_main("combine", "--intrinsics", intrinsics, "--out", out, capsys=capsys)

    d = json.loads(out.read_text())
    validate(d)
    assert code == 0
    assert d["imu"] == {**DEFAULT_IMU_NOISE, "rateHz": 398}  # the rate seen in the board capture
    assert d["imu"]["isDefault"] is True
    assert (d["imu"]["gyroNoiseDensity"], d["imu"]["gyroRandomWalk"]) == (1.7e-3, 2e-5)
    assert (d["imu"]["accelNoiseDensity"], d["imu"]["accelRandomWalk"]) == (2e-2, 3e-3)


def test_combine_carries_the_intrinsics_and_the_alignment_over(tmp_path, capsys):
    intrinsics = write_json(tmp_path / "intrinsics.json", intrinsics_json())
    out = tmp_path / "out.json"

    run_main("combine", "--intrinsics", intrinsics, "--out", out, capsys=capsys)

    d = json.loads(out.read_text())
    assert (d["deviceId"], d["width"], d["height"]) == ("glasses-1", 640, 480)
    assert (d["fx"], d["fy"], d["cx"], d["cy"]) == (458.65, 457.3, 320.5, 240.25)
    assert d["distortion"] == intrinsics_json()["distortion"]
    assert d["T_imu_cam"] == intrinsics_json()["T_imu_cam"]
    assert d["timeOffsetS"] == 0.0123
    assert d["reprojectionErrorPx"] == 0.21
    assert d["schema"] == 1


def test_combine_with_noise_uses_the_measured_figures(tmp_path, capsys):
    intrinsics = write_json(tmp_path / "intrinsics.json", intrinsics_json())
    noise = write_json(tmp_path / "noise.json", noise_json())
    out = tmp_path / "out.json"

    code, _, _ = run_main("combine", "--intrinsics", intrinsics, "--noise", noise, "--out", out, capsys=capsys)

    d = json.loads(out.read_text())
    validate(d)
    assert code == 0
    assert d["imu"] == {
        "rateHz": 399, "gyroNoiseDensity": 1.2e-3, "gyroRandomWalk": 1.1e-5, "accelNoiseDensity": 1.9e-2,
        "accelRandomWalk": 2.2e-3, "isDefault": False,
    }  # fmt: skip


def test_the_source_names_the_inputs_and_says_whether_translation_was_estimated(tmp_path, capsys):
    intrinsics = write_json(tmp_path / "i.json", intrinsics_json(input="run-1/stream.bin"))
    noise = write_json(tmp_path / "n.json", noise_json(input="run-2/stream.bin"))
    plain, measured = tmp_path / "plain.json", tmp_path / "measured.json"

    run_main("combine", "--intrinsics", intrinsics, "--out", plain, capsys=capsys)
    run_main("combine", "--intrinsics", intrinsics, "--noise", noise, "--out", measured, capsys=capsys)

    source = json.loads(plain.read_text())["source"]
    assert "run-1/stream.bin" in source and "defaults" in source and "translationEstimated: false" in source
    source = json.loads(measured.read_text())["source"]
    assert "run-1/stream.bin" in source and "run-2/stream.bin" in source and "measured" in source


def test_the_source_says_when_translation_was_estimated(tmp_path, capsys):
    T = intrinsics_json()["T_imu_cam"]
    T[0][3] = 0.03
    intrinsics = write_json(tmp_path / "i.json", intrinsics_json(translationEstimated=True, T_imu_cam=T))
    out = tmp_path / "out.json"

    run_main("combine", "--intrinsics", intrinsics, "--out", out, capsys=capsys)

    d = json.loads(out.read_text())
    assert "translationEstimated: true" in d["source"]
    assert d["T_imu_cam"][0][3] == 0.03


def test_combine_writes_the_phones_file_name_into_a_folder_or_by_default(tmp_path, capsys, monkeypatch):
    intrinsics = write_json(
        tmp_path / "intrinsics.json", intrinsics_json(deviceId="abc123", width=1280, height=720)
    )

    (tmp_path / "folder").mkdir()
    run_main("combine", "--intrinsics", intrinsics, "--out", tmp_path / "folder", capsys=capsys)
    monkeypatch.chdir(tmp_path)
    run_main("combine", "--intrinsics", intrinsics, capsys=capsys)

    assert (tmp_path / "folder" / "abc123_1280x720.json").is_file()
    assert (tmp_path / "abc123_1280x720.json").is_file()
    validate(json.loads((tmp_path / "abc123_1280x720.json").read_text()))


def test_combine_refuses_the_wrong_kind_of_file(tmp_path, capsys):
    intrinsics = write_json(tmp_path / "i.json", intrinsics_json())
    noise = write_json(tmp_path / "n.json", noise_json())

    code, _, err = run_main("combine", "--intrinsics", noise, "--out", tmp_path / "o.json", capsys=capsys)
    assert code == 1 and "intrinsics" in err
    code, _, err = run_main(
        "combine", "--intrinsics", intrinsics, "--noise", intrinsics, "--out", tmp_path / "o.json", capsys=capsys
    )
    assert code == 1 and "imu-noise" in err
    assert not (tmp_path / "o.json").exists()


def test_combine_says_nothing_of_quality_for_a_clean_intrinsics_file(tmp_path, capsys):
    clean = intrinsics_json(
        coverageWarnings=[], intrinsicsStd={"fx": 1.0, "fy": 1.0}, k3Fixed=False, k3Reason=None,
        timeOffsetStdS=0.0012, timeOffsetNote=None,
    )  # fmt: skip
    intrinsics = write_json(tmp_path / "i.json", clean)

    code, _, err = run_main("combine", "--intrinsics", intrinsics, "--out", tmp_path / "o.json", capsys=capsys)

    assert code == 0 and "warning" not in err
    assert "warnings:" not in json.loads((tmp_path / "o.json").read_text())["source"]


def test_combine_brings_the_intrinsics_warnings_up_and_still_writes_the_file(tmp_path, capsys):
    gaps = (
        "Few corners (under 2%) in the image corners top-left (0.1%): capture the board in every part of the frame"
    )
    flagged = intrinsics_json(
        fx=400.0, fy=408.0, coverageWarnings=[gaps], intrinsicsStd={"fx": 6.4, "fy": 6.6, "cx": 1.3, "cy": 2.6},
        k3Fixed=True, k3Reason="the coverage has gaps: top-left (0.1%)",
        timeOffsetStdS=None, timeOffsetNote="the mismatch is lowest at the edge of the window",
    )  # fmt: skip
    intrinsics = write_json(tmp_path / "i.json", flagged)
    out = tmp_path / "o.json"

    code, _, err = run_main("combine", "--intrinsics", intrinsics, "--out", out, capsys=capsys)

    assert code == 0
    d = json.loads(out.read_text())
    validate(d)
    assert f"warning: {gaps}" in err
    assert "warning: fx is uncertain by 1.6% (+-6.4 px), over 1%" in err
    assert "warning: fy is uncertain by 1.6% (+-6.6 px), over 1%" in err
    assert "warning: k3 was held at 0, not fitted: the coverage has gaps: top-left (0.1%)" in err
    assert (
        "warning: the time offset was not refined, so it has no uncertainty: the mismatch is lowest at the edge"
        in err
    )
    assert "warnings: coverage gaps, focal length uncertain, k3 fixed at 0, time offset not refined" in d["source"]


def test_combine_refuses_a_noise_file_of_other_glasses(tmp_path, capsys):
    intrinsics = write_json(tmp_path / "i.json", intrinsics_json(deviceId="glasses-1"))
    other = write_json(tmp_path / "n.json", noise_json(deviceId="glasses-2"))
    out = tmp_path / "o.json"

    code, _, err = run_main("combine", "--intrinsics", intrinsics, "--noise", other, "--out", out, capsys=capsys)

    assert code == 1 and "glasses-1" in err and "glasses-2" in err
    assert not out.exists()


def test_combine_refuses_a_noise_file_without_a_device_id(tmp_path, capsys):
    intrinsics = write_json(tmp_path / "i.json", intrinsics_json())
    old = noise_json()
    del old["deviceId"]
    noise = write_json(tmp_path / "n.json", old)

    code, _, err = run_main(
        "combine", "--intrinsics", intrinsics, "--noise", noise, "--out", tmp_path / "o.json", capsys=capsys
    )

    # An older imu-noise file: the same still capture gives one with the deviceId, no new capture needed.
    assert code == 1 and "re-run imu-noise on the same still capture" in err
    assert not (tmp_path / "o.json").exists()


def test_combine_warns_when_a_focal_lengths_uncertainty_could_not_be_computed(tmp_path, capsys):
    unknown = intrinsics_json(
        coverageWarnings=[], intrinsicsStd={"fx": None, "fy": 1.0}, k3Fixed=False, k3Reason=None,
        timeOffsetStdS=0.0012, timeOffsetNote=None,
    )  # fmt: skip
    intrinsics = write_json(tmp_path / "i.json", unknown)

    code, _, err = run_main("combine", "--intrinsics", intrinsics, "--out", tmp_path / "o.json", capsys=capsys)

    assert code == 0
    assert "warning: the uncertainty of fx could not be computed, so it cannot be trusted" in err
    assert "fy" not in err
    assert "focal length uncertain" in json.loads((tmp_path / "o.json").read_text())["source"]


def test_combine_does_not_warn_of_a_k3_held_at_zero_on_request(tmp_path, capsys):
    asked = intrinsics_json(
        coverageWarnings=[], intrinsicsStd={"fx": 1.0, "fy": 1.0}, k3Fixed=True, k3Reason="asked for",
        timeOffsetStdS=0.0012, timeOffsetNote=None,
    )  # fmt: skip
    intrinsics = write_json(tmp_path / "i.json", asked)

    code, _, err = run_main("combine", "--intrinsics", intrinsics, "--out", tmp_path / "o.json", capsys=capsys)

    assert code == 0 and "k3" not in err
    assert "warnings:" not in json.loads((tmp_path / "o.json").read_text())["source"]


def test_combine_and_charuco_share_the_focal_length_limit():
    import calibrate
    import charuco
    import quality

    assert charuco.MAX_FOCAL_STD_SHARE is quality.MAX_FOCAL_STD_SHARE
    assert calibrate.MAX_FOCAL_STD_SHARE is quality.MAX_FOCAL_STD_SHARE


def test_combine_refuses_a_device_id_that_is_not_a_file_name(tmp_path, capsys):
    intrinsics = write_json(tmp_path / "i.json", intrinsics_json(deviceId="a/b"))

    code, _, err = run_main("combine", "--intrinsics", intrinsics, "--out", tmp_path / "o.json", capsys=capsys)

    assert code == 1 and "deviceId" in err


def test_name_prints_the_file_name_the_phone_looks_for(tmp_path, capsys):
    calibration = tmp_path / "anything.json"
    run_main(
        "combine",
        "--intrinsics",
        write_json(tmp_path / "i.json", intrinsics_json()),
        "--out",
        calibration,
        capsys=capsys,
    )

    code, out, _ = run_main("name", calibration, capsys=capsys)

    assert code == 0 and out.strip() == "glasses-1_640x480.json"


def test_name_refuses_what_is_not_a_calibration(tmp_path, capsys):
    bad = write_json(tmp_path / "bad.json", {"schema": 1})

    code, out, err = run_main("name", bad, capsys=capsys)

    assert code == 1 and out == "" and "error" in err


@pytest.mark.parametrize("device_id", ["", "a/b", "a\\b", ".hidden", "a\0b"])
def test_calibration_file_name_refuses_unsafe_device_ids(device_id):
    d = json.loads(
        json.dumps(
            {
                **intrinsics_json(),
                "schema": 1,
                "source": "s",
                "imu": {**DEFAULT_IMU_NOISE},
                "createdAt": "2026-10-30T12:00:00+00:00",
                "reprojectionErrorPx": 0.2,
            }
        )
    )
    d["deviceId"] = device_id

    with pytest.raises(ValueError):
        calibration_file_name(d)


def test_the_fixture_the_phone_tests_read_has_the_name_the_phone_expects():
    fixture = (
        Path(__file__).resolve().parents[3]
        / "phone-reconstruction/src/test/resources/calibration/glasses-1_640x480.json"
    )

    assert calibration_file_name(json.loads(fixture.read_text())) == fixture.name


# board


def test_the_board_command_writes_a_png_that_the_detector_reads(tmp_path, capsys):
    out = tmp_path / "board.png"

    code, _, _ = run_main("board", "--out", out, capsys=capsys)

    import cv2

    detection = BoardDetector(make_board()).detect(cv2.imread(str(out), cv2.IMREAD_GRAYSCALE))
    assert code == 0 and detection is not None and len(detection.ids) == 24


# end to end on synthetic captures


def with_repeated_imu_stamps(source, destination) -> int:
    """Copies a stream, giving the third and fourth sample of each IMU batch (a gyro and an accelerometer
    one) the stamps of the first and second: a sensor whose stamp did not move on. Returns the batch count."""
    with open(source, "rb") as f:
        messages = list(read_messages(f))
    count = 0
    with open(destination, "wb") as f:
        for message in messages:
            if isinstance(message, ImuBatch) and len(message.samples) >= 4:
                s = list(message.samples)
                assert (s[0].kind, s[1].kind, s[2].kind, s[3].kind) == (IMU_GYRO, IMU_ACCEL, IMU_GYRO, IMU_ACCEL)
                s[2] = ImuSample(s[2].kind, s[0].timestamp_ns, s[2].x, s[2].y, s[2].z)
                s[3] = ImuSample(s[3].kind, s[1].timestamp_ns, s[3].x, s[3].y, s[3].z)
                message = ImuBatch(s)
                count += 1
            f.write(encode(message))
    return count


@pytest.fixture(scope="module")
def board_stream(tmp_path_factory):
    """12 s of the board seen by a camera that is shaken about (a turn of 20 degrees about once a second:
    angular acceleration for the translation fit), with the IMU data of the same motion."""
    tmp = tmp_path_factory.mktemp("board_capture")
    motion = Motion(
        seed=3,
        angle=0.35,
        rate_range=(1.0, 1.6),
        shake=0.04,
        base_rotation=R_IC.inv(),
        base_position=(0.105, 0.075, -0.4),
    )
    frames, frame_times, data = board_capture(motion, R_IC, LEVER_ARM, offset=OFFSET, duration=12.0, seed=3)
    path = tmp / "run-1" / "stream.bin"
    write_stream_file(
        path,
        tmp / "work",
        frames,
        frame_times,
        data["gyro_times"],
        data["gyro"],
        data["accel"],
        device_id="synth-glasses",
    )
    return path


@pytest.fixture(scope="module")
def intrinsics_file(board_stream):
    out = board_stream.parent / "intrinsics.json"
    assert main(["intrinsics", str(board_stream), "--out", str(out)]) == 0
    return out


def test_intrinsics_from_a_board_capture_finds_the_camera(intrinsics_file):
    d = json.loads(intrinsics_file.read_text())

    assert d["kind"] == "calibrate-intrinsics"
    assert (d["deviceId"], d["width"], d["height"]) == ("synth-glasses", 640, 480)
    assert d["fx"] == pytest.approx(CAMERA["fx"], rel=0.01)
    assert d["fy"] == pytest.approx(CAMERA["fy"], rel=0.01)
    assert abs(d["cx"] - CAMERA["cx"]) < 2 and abs(d["cy"] - CAMERA["cy"]) < 2
    assert d["distortion"]["model"] == "radtan"
    assert d["distortion"]["k1"] == pytest.approx(DISTORTION["k1"], abs=0.03)
    assert d["reprojectionErrorPx"] < 0.5
    assert 8 <= d["framesUsed"] <= 60
    assert d["squareMm"] == 30.0


def test_intrinsics_json_holds_the_standard_deviations_and_the_coverage(intrinsics_file):
    d = json.loads(intrinsics_file.read_text())

    assert set(d["intrinsicsStd"]) == {"fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3"}
    # OpenCV now and then gives no finite deviation for fx even after retrying: it is then null, with a warning.
    std_fx = d["intrinsicsStd"]["fx"]
    if std_fx is None:
        assert any("uncertainty of fx could not be computed" in w for w in d["coverageWarnings"])
    else:
        assert 0 < std_fx < 0.01 * d["fx"]
    assert d["coverage"]["columns"] == 4 and d["coverage"]["rows"] == 3
    counts = np.array(d["coverage"]["cornerCounts"])
    assert counts.shape == (3, 4) and counts.sum() > 1000
    # This lively capture sweeps the board over the whole picture: no coverage gap, so k3 was fitted.
    assert not any(w.startswith("Few corners") for w in d["coverageWarnings"])
    assert d["k3Fixed"] is False and d["k3Reason"] is None


def test_intrinsics_from_a_board_capture_finds_the_imu_alignment(intrinsics_file):
    d = json.loads(intrinsics_file.read_text())

    rotation = np.array(d["T_imu_cam"])[:3, :3]
    assert d["timeOffsetS"] == pytest.approx(OFFSET, abs=0.003)  # IMU time = camera time + offset
    assert np.rad2deg(Rotation.from_matrix(rotation @ R_IC.as_matrix().T).magnitude()) < 1.5
    assert d["correlation"] > 0.9
    assert d["timeOffsetRefined"] is True and 0 < d["timeOffsetStdS"] < 0.002 and d["timeOffsetNote"] is None
    assert d["imuRateHz"] == 400
    assert d["input"] == "run-1/stream.bin"
    assert d["droppedImuSamples"] == {"gyro": 0, "accel": 0}


def test_intrinsics_from_a_lively_board_capture_estimates_the_translation(intrinsics_file):
    d = json.loads(intrinsics_file.read_text())

    translation = np.array(d["T_imu_cam"])[:3, 3]
    assert d["translationEstimated"] is True
    assert d["translationFailure"] is None
    # The camera's origin in the IMU frame, from rendered board poses (not R^T t: that is 3.8 mm away, so the
    # tolerance must stay under that to tell the two apart; runs differ, up to about 3.2 mm off).
    assert np.linalg.norm(translation - LEVER_ARM) < 0.0035
    assert max(d["translationStdM"]) < 0.005


def test_intrinsics_of_a_capture_with_repeated_imu_stamps_still_estimates_everything(
    board_stream, tmp_path, capsys
):
    stamped = tmp_path / "run-3" / "stream.bin"
    stamped.parent.mkdir()
    batches = with_repeated_imu_stamps(board_stream, stamped)

    code, _, err = run_main("intrinsics", stamped, capsys=capsys)

    d = json.loads((stamped.parent / "intrinsics.json").read_text())
    assert code == 0 and batches > 100
    assert d["droppedImuSamples"] == {"gyro": batches, "accel": batches}
    assert f"dropped {batches} gyro and {batches} accelerometer samples" in err
    # It prints where the corners were seen and how sure the intrinsics are. A k3 or deviation warning may
    # legitimately appear (the coverage sits near the k3 rule's limit), so only the alignment's are ruled out.
    assert "Corners seen per part of the image" in err and "Standard deviations: fx" in err
    assert "translation fit failed" not in err and "only the first estimate" not in err
    # Without dropping them the spline fit would have refused the stamps and left the translation at zero.
    assert d["translationEstimated"] is True and d["translationFailure"] is None
    assert d["timeOffsetS"] == pytest.approx(OFFSET, abs=0.003)
    assert d["fx"] == pytest.approx(CAMERA["fx"], rel=0.01)


def test_intrinsics_defaults_to_a_file_next_to_the_stream(board_stream, intrinsics_file):
    assert intrinsics_file.parent == board_stream.parent


def test_combine_of_a_board_capture_validates_and_has_the_phones_name(intrinsics_file, tmp_path, capsys):
    code, out, _ = run_main("combine", "--intrinsics", intrinsics_file, "--out", tmp_path, capsys=capsys)

    written = tmp_path / "synth-glasses_640x480.json"
    d = json.loads(written.read_text())
    validate(d)  # as strict as the phone's Kotlin parser
    assert code == 0 and "default" in out
    assert d["imu"]["isDefault"] is True
    assert d["timeOffsetS"] == pytest.approx(OFFSET, abs=0.003)
    assert d["fx"] == pytest.approx(CAMERA["fx"], rel=0.01)
    assert calibration_file_name(d) == written.name


def test_intrinsics_warns_when_the_board_stayed_in_the_middle_of_the_picture(tmp_path, capsys):
    # Twelve views of the board in the middle of the frame, from different tilts: a fine fit there, and
    # nothing at the edges. The IMU data is too short for the alignment, which gives up, but the intrinsics'
    # warnings come first.
    rng = np.random.default_rng(1)
    renderer = BoardRenderer()
    frames = [renderer.render(*look_at_board_pose(rng, distance=(0.3, 0.4)), rng=rng) for _ in range(12)]
    quiet = np.zeros((40, 3))
    path = tmp_path / "stream.bin"
    write_stream_file(path, tmp_path / "work", frames, np.arange(12) / 30.0, np.arange(40) / 100.0, quiet, quiet)

    code, _, err = run_main("intrinsics", path, capsys=capsys)

    assert "Corners seen per part of the image" in err
    assert "warning: Few corners (under 2%) in the image corners" in err
    assert "bring it into each corner and edge of the view" in err
    assert "closer so that it fills a third or more of the frame" in err
    assert code == 1 and "camera intervals" in err  # the alignment had too little to go on


def test_fix_k3_and_an_unrefined_offset_are_reported_on_screen_and_in_the_json(
    board_stream, tmp_path, capsys, monkeypatch
):
    monkeypatch.setattr(imu_align, "REFINE_S", 0.0003)  # a window the offset's minimum cannot be inside
    out = tmp_path / "intrinsics.json"

    code, stdout, err = run_main("intrinsics", board_stream, "--fix-k3", "--out", out, capsys=capsys)

    d = json.loads(out.read_text())
    assert code == 0
    assert d["k3Fixed"] is True and d["k3Reason"] == "asked for" and d["distortion"]["k3"] == 0.0
    assert "note: k3 is held at 0, not fitted (--fix-k3): asked for" in err
    assert "k3 fixed at 0;" in stdout
    assert d["timeOffsetStdS"] is None and d["timeOffsetRefined"] is False
    assert "edge of the window" in d["timeOffsetNote"]
    assert "warning: the time offset is only the first estimate, with no uncertainty" in err
    assert "(not refined)" in stdout


def test_k3_is_held_at_zero_by_default_when_the_coverage_has_gaps_and_fit_k3_overrides_it(tmp_path, capsys):
    rng = np.random.default_rng(1)
    renderer = BoardRenderer()
    frames = [renderer.render(*look_at_board_pose(rng, distance=(0.3, 0.4)), rng=rng) for _ in range(12)]
    quiet = np.zeros((40, 3))
    path = tmp_path / "stream.bin"
    write_stream_file(path, tmp_path / "work", frames, np.arange(12) / 30.0, np.arange(40) / 100.0, quiet, quiet)

    _, _, held = run_main("intrinsics", path, capsys=capsys)
    _, _, fitted = run_main("intrinsics", path, "--fit-k3", capsys=capsys)

    assert "warning: k3 is held at 0, not fitted: the coverage has gaps: top-left" in held
    assert "capture the board in every part of the frame to have k3 fitted (or force it with --fit-k3)" in held
    assert "k3 is fitted (asked for with --fit-k3)" in fitted and "held at 0" not in fitted


def test_fit_k3_and_fix_k3_exclude_each_other(tmp_path):
    with pytest.raises(SystemExit):
        main(["intrinsics", str(tmp_path / "stream.bin"), "--fit-k3", "--fix-k3"])


def test_intrinsics_of_a_capture_without_the_board_says_so(tmp_path, capsys):
    blank = [np.full((480, 640), 200, np.uint8)] * 10
    path = tmp_path / "stream.bin"
    gyro = np.zeros((40, 3))
    write_stream_file(path, tmp_path / "work", blank, np.arange(10) / 30.0, np.arange(40) / 100.0, gyro, gyro)

    code, _, err = run_main("intrinsics", path, capsys=capsys)

    assert code == 1 and "board corners" in err


def test_intrinsics_of_a_capture_without_a_gyro_says_so(tmp_path, capsys):
    path = tmp_path / "stream.bin"
    path.write_bytes(encode(DeviceInfo(json.dumps({"deviceId": "d"}))) + encode(Config(640, 480)))

    code, _, err = run_main("intrinsics", path, capsys=capsys)

    assert code == 1 and "gyro" in err


@pytest.fixture(scope="module")
def still_stream(tmp_path_factory):
    """200 s of the glasses lying still: IMU only, as the noise capture needs."""
    from convert_common import batch_imu

    path = tmp_path_factory.mktemp("still") / "run-2" / "stream.bin"
    path.parent.mkdir()
    times, gyro = still_recording(**GYRO, duration=200.0, seed=1)
    _, accel = still_recording(**ACCEL, duration=200.0, offset=(0.0, 0.0, 9.81), seed=2)
    ns = np.round((times - times[0]) * 1e9).astype(np.int64) + 7_000_000_000
    samples = []
    for t, g, a in zip(ns, gyro, accel):
        samples.append(ImuSample(IMU_GYRO, int(t), *map(float, g)))
        samples.append(ImuSample(IMU_ACCEL, int(t), *map(float, a)))
    with open(path, "wb") as f:
        f.write(encode(DeviceInfo(json.dumps({"deviceId": "synth-glasses"}))) + encode(Config(640, 480)))
        for batch in batch_imu(samples):
            f.write(encode(batch))
    return path


def test_imu_noise_from_a_still_capture(still_stream, capsys):
    code, _, _ = run_main("imu-noise", still_stream, capsys=capsys)

    d = json.loads((still_stream.parent / "imu-noise.json").read_text())
    assert code == 0 and d["kind"] == "calibrate-imu-noise"
    assert d["isDefault"] is False and d["rateHz"] == 400
    assert d["deviceId"] == "synth-glasses"
    assert d["droppedImuSamples"] == {"gyro": 0, "accel": 0}
    assert d["gyroNoiseDensity"] == pytest.approx(GYRO["white_density"], rel=0.3)
    assert d["gyroRandomWalk"] == pytest.approx(GYRO["walk_density"], rel=0.3)
    assert d["accelNoiseDensity"] == pytest.approx(ACCEL["white_density"], rel=0.3)
    assert d["input"] == "run-2/stream.bin"


def test_combine_of_a_board_capture_and_a_still_capture_has_measured_noise(
    intrinsics_file, still_stream, tmp_path, capsys
):
    run_main("imu-noise", still_stream, capsys=capsys)

    code, out, _ = run_main(
        "combine", "--intrinsics", intrinsics_file, "--noise", still_stream.parent / "imu-noise.json",
        "--out", tmp_path / "cal.json", capsys=capsys,
    )  # fmt: skip

    d = json.loads((tmp_path / "cal.json").read_text())
    validate(d)
    assert code == 0 and "measured" in out
    assert d["imu"]["isDefault"] is False and d["imu"]["rateHz"] == 400
    assert "run-2/stream.bin" in d["source"]


def test_imu_noise_of_a_short_capture_says_how_long_it_must_be(tmp_path, capsys):
    path = tmp_path / "stream.bin"
    samples = [
        ImuSample(kind, i * 2_500_000, 0.0, 0.0, 0.0) for i in range(4000) for kind in (IMU_GYRO, IMU_ACCEL)
    ]
    from convert_common import batch_imu

    with open(path, "wb") as f:
        f.write(encode(DeviceInfo(json.dumps({"deviceId": "d"}))) + encode(Config(640, 480)))
        for batch in batch_imu(samples):
            f.write(encode(batch))

    code, _, err = run_main("imu-noise", path, capsys=capsys)

    assert code == 1 and "3 minutes" in err
