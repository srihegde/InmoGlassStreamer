import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import charuco
from calib_synth import (
    CAMERA,
    DISTORTION,
    SIZE,
    BoardRenderer,
    camera_matrix,
    distortion_vector,
    look_at_board_pose,
)
from charuco import (
    BoardDetector,
    Detection,
    board_poses,
    calibrate_from_detections,
    calibrate_intrinsics,
    make_board,
    select_spread,
)


@pytest.fixture(scope="module")
def renderer():
    return BoardRenderer()


@pytest.fixture(scope="module")
def views(renderer):
    """15 images of the board from random poses, with the poses that made them."""
    rng = np.random.default_rng(1)
    poses = [look_at_board_pose(rng) for _ in range(15)]
    return [renderer.render(r, t, rng=rng) for r, t in poses], poses


def test_the_board_is_7_by_5_squares_of_30_mm_with_22_mm_markers():
    board = make_board()

    assert board.getChessboardSize() == (7, 5)
    assert board.getSquareLength() == pytest.approx(0.030)
    assert board.getMarkerLength() == pytest.approx(0.022)
    assert len(board.getIds()) == 17
    assert board.getDictionary().markerSize == 5
    assert board.getDictionary().bytesList.shape[0] == 100


def test_a_larger_shown_board_scales_squares_and_markers_together():
    board = make_board(square_mm=36.0)

    assert board.getSquareLength() == pytest.approx(0.036)
    assert board.getMarkerLength() == pytest.approx(0.036 * 22 / 30)


def test_calibration_recovers_the_intrinsics_from_15_poses(views):
    frames, _ = views

    result = calibrate_intrinsics(frames, make_board())

    assert result["fx"] == pytest.approx(CAMERA["fx"], rel=0.005)
    assert result["fy"] == pytest.approx(CAMERA["fy"], rel=0.005)
    assert abs(result["cx"] - CAMERA["cx"]) < 1.0
    assert abs(result["cy"] - CAMERA["cy"]) < 1.0
    assert result["reprojection_error_px"] < 0.3
    assert result["frames_used"] == 15
    assert (result["width"], result["height"]) == SIZE


def test_the_standard_deviations_of_the_intrinsics_come_with_the_result(views):
    result = calibrate_intrinsics(views[0], make_board(), fit_k3=True)

    assert set(result["std"]) == {"fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3"}
    # OpenCV now and then leaves the deviations of fx, fy, cx and cy NaN even after retrying: they are then
    # None, with a warning. The others always come.
    missing = {name for name, v in result["std"].items() if v is None}
    assert missing <= {"fx", "fy", "cx", "cy"}
    assert all(f"uncertainty of {name} could not be computed" in " ".join(result["warnings"]) for name in missing & {"fx", "fy"})
    assert all(0 < v < 50 for v in result["std"].values() if v is not None)
    # 15 clean views from many angles pin the focal length to well under a percent.
    for name in ("fx", "fy"):
        assert name in missing or result["std"][name] < 0.01 * result[name]


def test_the_intrinsics_are_solved_on_one_thread_and_the_thread_count_is_put_back(views, monkeypatch):
    # OpenCV 5.0's calibrateCameraExtended, run on 12 threads, gave NaN for the deviations of fx, fy, cx and
    # cy in a third to a half of the calls on the detections of a 60-view capture (26 of 40 calls), and on one
    # thread never (0 of 60). The race does not show on every set of views, so this checks the remedy: what
    # was asked of OpenCV, in order.
    import cv2

    events = []
    real_solve, real_threads = cv2.calibrateCameraExtended, cv2.setNumThreads

    def solve(*args, **kwargs):
        events.append("solve")
        return real_solve(*args, **kwargs)

    def threads(n):
        events.append(n)
        return real_threads(n)

    monkeypatch.setattr(cv2, "calibrateCameraExtended", solve)
    monkeypatch.setattr(cv2, "setNumThreads", threads)
    # The count it finds is not 1, or putting it back would prove nothing (OpenCV's own may be anything).
    monkeypatch.setattr(cv2, "getNumThreads", lambda: 7)

    calibrate_intrinsics(views[0], make_board())

    # One thread for the solve (more than one call if OpenCV gave a NaN deviation and it was retried),
    # then the count it found.
    assert events[0] == 1 and events[-1] == 7
    assert len(events) >= 3 and set(events[1:-1]) == {"solve"}


# A lens with a real k3, to tell a fitted k3 from a fixed one, and views that put the board over the whole picture.
K3_LENS = {**DISTORTION, "k3": 0.1}
BOARD_CENTRE = np.array([0.105, 0.075, 0.0])


def spread_pose(rng, centre_px, distance, tilt_deg=30.0):
    """A board-to-camera pose that shows the board's centre at [centre_px], [distance] metres away."""
    ray = np.linalg.inv(camera_matrix()) @ np.array([*centre_px, 1.0])
    tilt = np.deg2rad(rng.uniform(-tilt_deg, tilt_deg, 2))
    rotation = Rotation.from_euler("zyx", [rng.uniform(-np.pi, np.pi), tilt[0], tilt[1]]).as_matrix()
    return rotation, ray / ray[2] * distance - rotation @ BOARD_CENTRE


@pytest.fixture(scope="module")
def spread_detections():
    """Detections of the board all over the image (a 5 x 5 grid of positions, two distances), by a lens with k3 0.1."""
    rng = np.random.default_rng(1)
    renderer = BoardRenderer(distortion=K3_LENS)
    detector = BoardDetector(make_board())
    found = []
    for u in (40, 160, 320, 480, 600):
        for v in (30, 120, 240, 360, 450):
            for distance in (0.22, 0.3):
                detection = detector.detect(renderer.render(*spread_pose(rng, (u, v), distance), rng=rng))
                if detection is not None and len(detection.ids) >= charuco.MIN_CALIBRATION_CORNERS:
                    found.append(detection)
    return found


def test_k3_is_fitted_when_the_corners_were_seen_all_over_the_image(spread_detections):
    result = calibrate_from_detections(spread_detections, SIZE, make_board())

    assert not any("Few corners" in w for w in result["warnings"])
    assert result["k3_fixed"] is False and result["k3_reason"] is None
    assert result["k3"] == pytest.approx(0.1, abs=0.03)
    assert result["std"]["k3"] > 0


def test_k3_is_fixed_at_zero_when_the_coverage_has_gaps_and_the_reason_names_them(views):
    # The 15 views keep the board in the middle of the picture.
    result = calibrate_intrinsics(views[0], make_board())

    assert result["k3_fixed"] is True and result["k3"] == 0.0 and result["std"]["k3"] == 0.0
    assert result["k3_reason"].startswith("the coverage has gaps: ") and "top-left" in result["k3_reason"]
    assert result["fx"] == pytest.approx(CAMERA["fx"], rel=0.01)  # the rest is solved as before


def test_k3_can_be_forced_either_way(views, spread_detections):
    board = make_board()
    fitted_anyway = calibrate_intrinsics(views[0], board, fit_k3=True)
    fixed_anyway = calibrate_from_detections(spread_detections, SIZE, board, fit_k3=False)
    fitted = calibrate_from_detections(spread_detections, SIZE, board)

    assert fitted_anyway["k3_fixed"] is False and fitted_anyway["k3_reason"] is None
    assert fitted_anyway["std"]["k3"] > 0  # central views only, but k3 was fitted as asked
    assert fixed_anyway["k3_fixed"] is True and fixed_anyway["k3_reason"] == "asked for"
    assert fixed_anyway["k3"] == 0.0
    # The lens has k3 0.1, so holding it at 0 leaves a visibly worse fit.
    assert fixed_anyway["reprojection_error_px"] > 1.5 * fitted["reprojection_error_px"]


def nan_deviations(monkeypatch, calls_with_nan):
    """Make calibrateCameraExtended give NaN deviations of fx and fy on its first [calls_with_nan] calls, as
    OpenCV 5.0 does now and then; returns the list the calls are counted in. The real solver runs once, until
    its deviations are finite (it can give a NaN of its own), and its result is handed out from then on, so
    the count is of the calls the code under test made, not of OpenCV's own NaNs."""
    import cv2

    real = cv2.calibrateCameraExtended
    calls = []
    solved = []

    def flaky(*args, **kwargs):
        if not solved:
            for _ in range(20):
                result = real(*args, **kwargs)
                if np.all(np.isfinite(np.asarray(result[5], dtype=float).reshape(-1)[:9])):
                    break
            solved.append(result)
        result = [r.copy() if isinstance(r, np.ndarray) else r for r in solved[0]]
        calls.append(1)
        if len(calls) <= calls_with_nan:
            std = np.array(result[5], dtype=float).copy()
            std[:2] = np.nan
            result[5] = std
        return tuple(result)

    monkeypatch.setattr(cv2, "calibrateCameraExtended", flaky)
    return calls


def test_a_nan_deviation_from_opencv_is_got_over_by_calibrating_again(views, monkeypatch):
    calls = nan_deviations(monkeypatch, calls_with_nan=3)

    result = calibrate_intrinsics(views[0], make_board())

    assert len(calls) == 4  # three NaN results, then a finite one
    assert all(v is not None and np.isfinite(v) for v in result["std"].values())
    assert result["fx"] == pytest.approx(CAMERA["fx"], rel=0.005)


def test_a_deviation_that_stays_nan_becomes_none_and_a_warning_not_a_json_nan(views, monkeypatch):
    nan_deviations(monkeypatch, calls_with_nan=10_000)

    result = calibrate_intrinsics(views[0], make_board())

    assert result["std"]["fx"] is None and result["std"]["fy"] is None and result["std"]["cx"] is not None
    assert any("uncertainty of fx could not be computed" in w for w in result["warnings"])
    assert "NaN" not in json.dumps(result)


def test_calibration_counts_where_the_corners_were_seen(views):
    result = calibrate_intrinsics(views[0], make_board())

    coverage = np.array(result["coverage"])
    assert coverage.shape == (3, 4)  # rows, columns
    detector = BoardDetector(make_board())
    assert coverage.sum() == sum(len(d.ids) for d in map(detector.detect, views[0]))


def test_calibration_names_the_gaps_in_the_coverage_and_the_remedy(views):
    # The 15 views keep the board in the middle of the image: the corners and edges are bare.
    result = calibrate_intrinsics(views[0], make_board())

    text = " ".join(result["warnings"])
    assert result["warnings"] and "every part of the frame" in text
    assert "top-left" in text and "bottom-right" in text


def test_corner_coverage_counts_corners_per_cell_of_a_4_by_3_grid():
    # 640x480: columns are 160 px wide, rows 160 px tall.
    corners = np.array(
        [[10, 10], [170, 10], [630, 10], [10, 170], [330, 250], [330, 300], [639, 479], [640.0, 480.0]],
        dtype=np.float32,
    )
    detection = Detection(corners, np.arange(len(corners), dtype=np.int32))

    counts = charuco.corner_coverage([detection, detection], SIZE)

    assert counts.tolist() == [[2, 2, 0, 2], [2, 0, 4, 0], [0, 0, 0, 4]]


def test_a_capture_with_the_corners_all_over_the_image_gets_no_coverage_warning():
    even = np.array([[100, 100, 100, 100]] * 3)

    assert charuco.coverage_warnings(even, 460.0, 458.0, {"fx": 2.0, "fy": 2.0}) == []


def test_the_real_capture_that_failed_gets_every_gap_named():
    # Corners per cell of the first real glasses capture, top row first: edges and corners nearly empty.
    real = np.array([[10, 179, 558, 111], [159, 1807, 6411, 1528], [25, 120, 648, 214]])

    warnings = charuco.coverage_warnings(real, 400.1, 408.3, {"fx": 6.4, "fy": 6.6})

    text = " ".join(warnings)
    for cell in ("top-left (0.1%)", "top-right (0.9%)", "bottom-left (0.2%)", "bottom-right (1.8%)"):
        assert cell in text
    for cell in ("top centre-left (1.5%)", "left (1.4%)", "bottom centre-left (1.0%)"):
        assert cell in text
    assert "top centre-right" not in text and "right (13.0%)" not in text  # these hold over 2%
    assert "fx is uncertain by 1.6% (+-6.4 px)" in text and "fy is uncertain by 1.6%" in text
    assert "closer so that it fills a third or more of the frame" in text


def test_a_focal_length_within_one_percent_gets_no_warning_of_its_own():
    even = np.array([[100, 100, 100, 100]] * 3)

    assert charuco.coverage_warnings(even, 400.0, 400.0, {"fx": 3.9, "fy": 3.9}) == []
    assert len(charuco.coverage_warnings(even, 400.0, 400.0, {"fx": 3.9, "fy": 4.1})) == 1


def test_a_focal_deviation_that_could_not_be_computed_is_a_warning_not_a_pass():
    even = np.array([[100, 100, 100, 100]] * 3)

    warnings = charuco.coverage_warnings(even, 400.0, 400.0, {"fx": None, "fy": 1.0})

    assert len(warnings) == 1 and "uncertainty of fx could not be computed" in warnings[0]


def test_an_empty_coverage_has_nothing_to_say_about_cells():
    assert charuco.coverage_warnings(np.array([[0] * 4] * 3), 400.0, 400.0, {"fx": 1.0, "fy": 1.0}) == []


def test_calibration_recovers_the_distortion(views):
    frames, _ = views

    result = calibrate_intrinsics(frames, make_board())

    assert result["k1"] == pytest.approx(DISTORTION["k1"], abs=0.03)
    assert result["k2"] == pytest.approx(DISTORTION["k2"], abs=0.1)
    assert abs(result["p1"]) < 0.002 and abs(result["p2"]) < 0.002


def test_calibration_names_the_numbers_a_calibration_json_needs(views):
    result = calibrate_intrinsics(views[0], make_board())

    assert set(result) == {
        "fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3", "reprojection_error_px", "frames_used",
        "width", "height", "std", "coverage", "warnings", "k3_fixed", "k3_reason",
    }  # fmt: skip
    numbers = {
        k: v for k, v in result.items() if k not in ("std", "coverage", "warnings", "k3_fixed", "k3_reason")
    }
    assert all(isinstance(v, (int, float)) for v in numbers.values())


def test_too_few_frames_with_the_board_is_refused_with_the_count(views):
    blank = np.full((SIZE[1], SIZE[0]), 255, np.uint8)

    with pytest.raises(ValueError, match=r"Only 5 frames"):
        calibrate_intrinsics([*views[0][:5], blank, blank], make_board())


def test_no_frames_is_refused():
    with pytest.raises(ValueError, match="No frames"):
        calibrate_intrinsics([], make_board())


def test_a_frame_with_a_few_corners_is_not_used_for_the_intrinsics(renderer, views):
    # The board is mostly out of view: fewer than 12 corners, so the frame must not count.
    peeking = renderer.render(np.eye(3), np.array([-0.43, -0.1, 0.4]), rng=np.random.default_rng(2))
    detection = BoardDetector(make_board()).detect(peeking)
    assert detection is not None and 4 <= len(detection.ids) < charuco.MIN_CALIBRATION_CORNERS

    result = calibrate_intrinsics([*views[0], peeking], make_board())

    assert result["frames_used"] == 15


def test_a_wild_detection_is_dropped_once(views):
    board = make_board()
    detector = BoardDetector(board)
    detections = [detector.detect(f) for f in views[0]]
    bad = detections[3]
    rng = np.random.default_rng(5)
    detections[3] = Detection(bad.corners + rng.normal(0, 6.0, bad.corners.shape).astype(np.float32), bad.ids)

    result = calibrate_from_detections(detections, SIZE, board)

    assert result["frames_used"] == 14
    assert result["fx"] == pytest.approx(CAMERA["fx"], rel=0.005)
    assert result["reprojection_error_px"] < 0.3


def test_many_frames_are_cut_to_at_most_60(views):
    frames, _ = views

    result = calibrate_intrinsics(frames * 6, make_board())  # 90 frames, 15 different

    assert 8 <= result["frames_used"] <= 60
    assert result["fx"] == pytest.approx(CAMERA["fx"], rel=0.005)


def test_the_subsample_keeps_the_views_that_differ_most(monkeypatch):
    rng = np.random.default_rng(3)
    grid = np.stack(np.meshgrid(np.arange(6), np.arange(4)), axis=-1).reshape(-1, 2).astype(np.float32) * 20.0
    ids = np.arange(24, dtype=np.int32)

    def view(centre, scale, angle=0.0):
        rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        return Detection((grid * scale) @ rotation.T + np.array(centre, np.float32), ids)

    near_duplicates = [view((320 + rng.normal(0, 1), 240 + rng.normal(0, 1)), 1.0) for _ in range(90)]
    distinct = [view((100, 80), 1.0), view((560, 80), 0.6), view((100, 400), 1.5), view((560, 400), 1.0, 0.7)]

    chosen = select_spread([*near_duplicates, *distinct], SIZE, limit=8)

    assert len(chosen) == 8
    assert {90, 91, 92, 93} <= set(chosen)


def test_board_poses_recover_the_camera_pose_in_the_board_frame(views):
    frames, poses = views
    board = make_board()
    detector = BoardDetector(board)

    found = board_poses([detector.detect(f) for f in frames], board, camera_matrix(), distortion_vector())

    assert len(found.indices) == 15
    for index, rotation, position in zip(found.indices, found.rotations, found.positions):
        rotation_cb, translation_cb = poses[index]
        angle = Rotation.from_matrix(rotation @ rotation_cb).magnitude()  # camera-to-board times board-to-camera
        assert np.rad2deg(angle) < 0.3
        assert np.linalg.norm(position - (-rotation_cb.T @ translation_cb)) < 0.003


def test_board_poses_skip_frames_without_enough_corners(renderer):
    blank = np.full((SIZE[1], SIZE[0]), 255, np.uint8)
    board = make_board()
    detector = BoardDetector(board)
    face_on = renderer.render(np.eye(3), np.array([-0.105, -0.075, 0.4]), rng=np.random.default_rng(2))

    found = board_poses(
        [detector.detect(blank), detector.detect(face_on), None], board, camera_matrix(), distortion_vector()
    )

    assert list(found.indices) == [1]


def test_a_shown_board_of_another_size_gives_metric_positions_by_that_size():
    renderer = BoardRenderer(square_mm=36.0)
    board = make_board(square_mm=36.0)
    rotation, translation = np.eye(3), np.array([-0.126, -0.09, 0.5])

    image = renderer.render(rotation, translation, rng=np.random.default_rng(2))
    found = board_poses([BoardDetector(board).detect(image)], board, camera_matrix(), distortion_vector())

    assert np.linalg.norm(found.positions[0] - (-rotation.T @ translation)) < 0.005
