"""The ChArUco board, finding it in images, and what the images say: the camera's intrinsics and the
board's pose in each frame.

The board is fixed: 7 x 5 squares of 30 mm, with 22 mm markers from DICT_5X5_100. board.pdf prints it at
true scale, and `calibrate.py board` writes a PNG to show on a screen. Intrinsics do not depend on the
board's size (a shown board is rarely the right size), but the metric poses do: make_board takes the
size the squares really have.
"""

from dataclasses import dataclass
from typing import Iterable, Sequence

import cv2
import numpy as np

from quality import K3_ASKED, MAX_FOCAL_STD_SHARE

SQUARES_X, SQUARES_Y = 7, 5
SQUARE_MM = 30.0
MARKER_MM = 22.0
DICTIONARY = cv2.aruco.DICT_5X5_100

# A frame needs this many board corners to count for the intrinsics, and fewer for a pose.
MIN_CALIBRATION_CORNERS = 12
MIN_POSE_CORNERS = 8
MIN_CALIBRATION_FRAMES = 8
MAX_CALIBRATION_FRAMES = 60
# A view whose own error is this many times the median (and at least MIN_OUTLIER_PX) is left out once.
OUTLIER_FACTOR = 3.0
MIN_OUTLIER_PX = 1.0
# A board pose whose corners reproject worse than this (RMS) is not used.
MAX_POSE_ERROR_PX = 2.0
# Where the corners were seen: a grid of 4 columns by 3 rows over the image, and a cell on the grid's border
# (corners and edges) with less than this share of all the corners is a part of the lens the capture missed.
COVERAGE_COLUMNS, COVERAGE_ROWS = 4, 3
MIN_BORDER_CELL_SHARE = 0.02
# An intrinsics solve whose focal length is uncertain by more than MAX_FOCAL_STD_SHARE (quality.py) is not
# to be trusted.


@dataclass(frozen=True)
class Detection:
    """The board's chessboard corners found in one image: pixel positions and the corners' board ids."""

    corners: np.ndarray  # (n, 2) float32
    ids: np.ndarray  # (n,) int32


@dataclass(frozen=True)
class BoardPoses:
    """The board's pose in the frames that have one, as the camera's pose in the board frame.

    [indices] are positions in the list of frames the poses came from. [rotations] are camera-to-board
    orientations (columns are the camera's axes in board coordinates) and [positions] the camera's
    origin in board coordinates, in metres.
    """

    indices: np.ndarray  # (m,) int
    rotations: np.ndarray  # (m, 3, 3)
    positions: np.ndarray  # (m, 3)


def make_board(square_mm: float = SQUARE_MM):
    """The board in metres. [square_mm] is the size a square really has, 30 mm for the printed board."""
    square_m = square_mm / 1000.0
    dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARY)
    return cv2.aruco.CharucoBoard((SQUARES_X, SQUARES_Y), square_m, square_m * MARKER_MM / SQUARE_MM, dictionary)


class BoardDetector:
    """Finds the board in grayscale or colour images."""

    def __init__(self, board):
        self._detector = cv2.aruco.CharucoDetector(board)

    def detect(self, image: np.ndarray) -> Detection | None:
        """The board's corners in [image], or None if fewer than four are found."""
        corners, ids, _, _ = self._detector.detectBoard(image)
        if corners is None or len(corners) < 4:
            return None
        return Detection(corners.reshape(-1, 2).astype(np.float32), ids.reshape(-1).astype(np.int32))


def calibrate_intrinsics(frames: Iterable[np.ndarray], board, fit_k3: bool | None = None) -> dict:
    """The camera matrix and radtan distortion that [frames] (images of the board) imply.

    Returns fx, fy, cx, cy, k1, k2, p1, p2, k3, reprojection_error_px (RMS over every corner used),
    frames_used, the image width and height, and:
      - `std`: OpenCV's standard deviation of each of fx, fy, cx, cy, k1, k2, p1, p2, k3 (None for one it
        could not compute; 0 for a k3 that was fixed);
      - `coverage`: the number of corners seen in each cell of a COVERAGE_ROWS x COVERAGE_COLUMNS grid over
        the image, as lists, top row first;
      - `warnings`: what the coverage and the standard deviations say about the capture (empty if all is well);
      - `k3_fixed` and `k3_reason`: whether k3 was held at 0 and why (see below; None if it was fitted).
    Raises ValueError if fewer than MIN_CALIBRATION_FRAMES frames show MIN_CALIBRATION_CORNERS corners or more.

    k3, the highest radial term, is only fitted where the corners were seen all over the image; with gaps
    in the coverage it trades off against k1 and k2 and the distortion overfits, so by default (fit_k3 None)
    it is fixed at 0 when the coverage has warnings. True or False asks for k3 fitted or fixed regardless.
    """
    detector = BoardDetector(board)
    detections, size = [], None
    for frame in frames:
        size = (frame.shape[1], frame.shape[0])
        detections.append(detector.detect(frame))
    if size is None:
        raise ValueError("No frames to calibrate from")
    return calibrate_from_detections(detections, size, board, fit_k3)


def calibrate_from_detections(
    detections: Sequence[Detection | None], size: tuple[int, int], board, fit_k3: bool | None = None
) -> dict:
    """calibrate_intrinsics for detections already made. [size] is the image (width, height)."""
    usable = [d for d in detections if d is not None and len(d.ids) >= MIN_CALIBRATION_CORNERS]
    if len(usable) < MIN_CALIBRATION_FRAMES:
        raise ValueError(
            f"Only {len(usable)} frames show {MIN_CALIBRATION_CORNERS} or more board corners "
            f"(of {len(detections)}); at least {MIN_CALIBRATION_FRAMES} are needed. "
            "Show the whole board, well lit, at different distances and angles."
        )
    coverage = corner_coverage(usable, size)
    corners, edges = _sparse_cells(coverage)
    if fit_k3 is None:
        fix_k3 = bool(corners or edges)
        k3_reason = f"the coverage has gaps: {', '.join(corners + edges)}" if fix_k3 else None
    else:
        fix_k3 = not fit_k3
        k3_reason = K3_ASKED if fix_k3 else None
    chosen = select_spread(usable, size, MAX_CALIBRATION_FRAMES)
    views = [_view(board, usable[i]) for i in chosen]
    rms, camera, distortion, rvecs, tvecs, std = _calibrate(views, size, fix_k3)
    errors = [_view_error(v, camera, distortion, r, t) for v, r, t in zip(views, rvecs, tvecs)]
    threshold = max(OUTLIER_FACTOR * float(np.median(errors)), MIN_OUTLIER_PX)
    kept = [v for v, e in zip(views, errors) if e <= threshold]
    if len(kept) < len(views) and len(kept) >= MIN_CALIBRATION_FRAMES:
        views = kept
        rms, camera, distortion, _, _, std = _calibrate(views, size, fix_k3)
    k1, k2, p1, p2, k3 = (float(x) for x in distortion.reshape(-1)[:5])
    std = {name: float(x) if np.isfinite(x) else None for name, x in zip(_PARAMETER_NAMES, std)}
    return {
        "fx": float(camera[0, 0]), "fy": float(camera[1, 1]), "cx": float(camera[0, 2]), "cy": float(camera[1, 2]),
        "k1": k1, "k2": k2, "p1": p1, "p2": p2, "k3": k3,
        "reprojection_error_px": float(rms), "frames_used": len(views),
        "width": size[0], "height": size[1],
        "std": std, "coverage": coverage.tolist(),
        "warnings": coverage_warnings(coverage, float(camera[0, 0]), float(camera[1, 1]), std),
        "k3_fixed": fix_k3, "k3_reason": k3_reason,
    }  # fmt: skip


def corner_coverage(detections: Sequence[Detection], size: tuple[int, int]) -> np.ndarray:
    """How many corners fall in each cell of a COVERAGE_ROWS x COVERAGE_COLUMNS grid over an image of
    [size] (width, height), as an int array (rows, columns), top row first."""
    counts = np.zeros((COVERAGE_ROWS, COVERAGE_COLUMNS), dtype=int)
    for detection in detections:
        x, y = detection.corners[:, 0], detection.corners[:, 1]
        columns = np.clip((x / size[0] * COVERAGE_COLUMNS).astype(int), 0, COVERAGE_COLUMNS - 1)
        rows = np.clip((y / size[1] * COVERAGE_ROWS).astype(int), 0, COVERAGE_ROWS - 1)
        np.add.at(counts, (rows, columns), 1)
    return counts


def _sparse_cells(coverage: np.ndarray) -> tuple[list[str], list[str]]:
    """The border cells of the coverage grid that hold under MIN_BORDER_CELL_SHARE of all the corners, named
    with their share: (the corner cells, the other edge cells)."""
    total = int(coverage.sum())
    row_names, column_names = ("top", "middle", "bottom"), ("left", "centre-left", "centre-right", "right")
    corners, edges = [], []
    if not total:
        return corners, edges
    for row in range(COVERAGE_ROWS):
        for column in range(COVERAGE_COLUMNS):
            on_row_edge = row in (0, COVERAGE_ROWS - 1)
            on_column_edge = column in (0, COVERAGE_COLUMNS - 1)
            if not (on_row_edge or on_column_edge) or coverage[row, column] >= MIN_BORDER_CELL_SHARE * total:
                continue
            share = f"{100.0 * coverage[row, column] / total:.1f}%"
            if on_row_edge and on_column_edge:
                corners.append(f"{row_names[row]}-{column_names[column]} ({share})")
            elif on_row_edge:
                edges.append(f"{row_names[row]} {column_names[column]} ({share})")
            else:
                edges.append(f"{column_names[column]} ({share})")
    return corners, edges


def coverage_warnings(coverage: np.ndarray, fx: float, fy: float, std: dict) -> list[str]:
    """What [coverage] (corner_coverage's counts) and the focal lengths' standard deviations say against
    trusting the intrinsics: the border cells (the corners and the edges of the grid) with under
    MIN_BORDER_CELL_SHARE of the corners, and a focal length uncertain by over MAX_FOCAL_STD_SHARE."""
    warnings = []
    corners, edges = _sparse_cells(coverage)
    advice = (
        "capture the board in every part of the frame: bring it into each corner and edge of the view, "
        "and closer so that it fills a third or more of the frame"
    )
    limit = f"{MIN_BORDER_CELL_SHARE * 100:.0f}%"
    if corners:
        warnings.append(f"Few corners (under {limit}) in the image corners {', '.join(corners)}: {advice}")
    if edges:
        warnings.append(f"Few corners (under {limit}) at the image edges {', '.join(edges)}: {advice}")
    for name, value in (("fx", fx), ("fy", fy)):
        if std[name] is None:
            warnings.append(f"The uncertainty of {name} could not be computed, so it cannot be trusted")
        elif std[name] > MAX_FOCAL_STD_SHARE * value:
            warnings.append(
                f"{name} is uncertain by {100.0 * std[name] / value:.1f}% (+-{std[name]:.1f} px), over "
                f"{MAX_FOCAL_STD_SHARE * 100:.0f}%: capture the board in every part of the frame, at several "
                "distances and tilts"
            )
    return warnings


def board_poses(
    detections: Sequence[Detection | None], board, camera_matrix: np.ndarray, distortion: np.ndarray
) -> BoardPoses:
    """The camera's pose in the board frame for each detection with enough corners and a good fit."""
    indices, rotations, positions = [], [], []
    for i, detection in enumerate(detections):
        if detection is None or len(detection.ids) < MIN_POSE_CORNERS:
            continue
        solution = _solve_pose(board, detection, camera_matrix, distortion)
        if solution is None:
            continue
        rotation_cb, translation = solution  # board-to-camera
        rotation = rotation_cb.T
        indices.append(i)
        rotations.append(rotation)
        positions.append(-rotation @ translation)
    return BoardPoses(
        np.array(indices, dtype=int), np.array(rotations).reshape(-1, 3, 3), np.array(positions).reshape(-1, 3)
    )


def camera_arrays(result: dict) -> tuple[np.ndarray, np.ndarray]:
    """The camera matrix and the distortion vector (k1, k2, p1, p2, k3) of calibrate_intrinsics's result."""
    matrix = np.array([[result["fx"], 0.0, result["cx"]], [0.0, result["fy"], result["cy"]], [0.0, 0.0, 1.0]])
    return matrix, np.array([result[k] for k in ("k1", "k2", "p1", "p2", "k3")], dtype=np.float64)


def _view(board, detection: Detection) -> tuple[np.ndarray, np.ndarray]:
    object_points, image_points = board.matchImagePoints(detection.corners, detection.ids)
    return object_points.reshape(-1, 3).astype(np.float32), image_points.reshape(-1, 2).astype(np.float32)


_PARAMETER_NAMES = ("fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3")


# calibrateCameraExtended is run again, up to this many times, if it gives a non-finite deviation.
MAX_CALIBRATION_ATTEMPTS = 6


def _calibrate(views, size, fix_k3=False):
    """calibrateCameraExtended: (RMS error, camera matrix, distortion, rvecs, tvecs, standard deviations of
    the parameters in _PARAMETER_NAMES order and then OpenCV's others). k3 stays 0 if [fix_k3].

    OpenCV 5.0's calibrateCameraExtended sometimes returns NaN for the standard deviations of fx, fy, cx
    and cy for the very same views: a third of the calls on 12 threads (a race), far fewer on one but still
    some. So it runs on one thread, and again (the rest of the result is the same each time) until the
    deviations are finite; if they never are, they stay NaN and the caller makes them None."""
    threads = cv2.getNumThreads()
    cv2.setNumThreads(1)
    try:
        for _ in range(MAX_CALIBRATION_ATTEMPTS):
            rms, camera, distortion, rvecs, tvecs, std, _, _ = cv2.calibrateCameraExtended(
                [v[0] for v in views],
                [v[1] for v in views],
                size,
                None,
                None,
                flags=cv2.CALIB_FIX_K3 if fix_k3 else 0,
            )
            std = std.reshape(-1)
            if np.all(np.isfinite(std[: len(_PARAMETER_NAMES)])):
                break
    finally:
        cv2.setNumThreads(threads)
    return rms, camera, distortion, rvecs, tvecs, std


def _view_error(view, camera, distortion, rvec, tvec) -> float:
    projected, _ = cv2.projectPoints(view[0], rvec, tvec, camera, distortion)
    return float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - view[1]) ** 2, axis=1))))


def select_spread(detections: Sequence[Detection], size: tuple[int, int], limit: int) -> list[int]:
    """At most [limit] indices whose views differ most: farthest-point sampling over where the board is
    in the image, how big it looks and how foreshortened it is."""
    if len(detections) <= limit:
        return list(range(len(detections)))
    features = np.array([_view_features(d, size) for d in detections])
    span = features.max(axis=0) - features.min(axis=0)
    features = (features - features.min(axis=0)) / np.where(span > 0, span, 1.0)
    chosen = [int(np.argmax([len(d.ids) for d in detections]))]
    distance = np.linalg.norm(features - features[chosen[0]], axis=1)
    while len(chosen) < limit:
        chosen.append(int(np.argmax(distance)))
        distance = np.minimum(distance, np.linalg.norm(features - features[chosen[-1]], axis=1))
    return sorted(chosen)


def _view_features(detection: Detection, size: tuple[int, int]) -> list[float]:
    points = detection.corners.astype(np.float64)
    centre = points.mean(axis=0)
    covariance = np.cov((points - centre).T)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    major = eigenvectors[:, 1]
    angle = np.arctan2(major[1], major[0])
    return [
        centre[0] / size[0], centre[1] / size[1],
        float(np.log(max(eigenvalues[1], 1e-6))),  # the size, as the spread of the corners
        float(np.sqrt(max(eigenvalues[0], 0.0) / max(eigenvalues[1], 1e-6))),  # a tilted board is narrower
        np.cos(2 * angle), np.sin(2 * angle),
    ]  # fmt: skip


def _solve_pose(board, detection: Detection, camera_matrix, distortion):
    """The board-to-camera (rotation matrix, translation) that fits [detection], or None if it fits badly."""
    object_points, image_points = _view(board, detection)
    try:
        ok, rvec, tvec = cv2.solvePnP(
            object_points, image_points, camera_matrix, distortion, flags=cv2.SOLVEPNP_IPPE
        )
    except cv2.error:
        return None
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(object_points, image_points, camera_matrix, distortion, rvec, tvec)
    if _view_error((object_points, image_points), camera_matrix, distortion, rvec, tvec) > MAX_POSE_ERROR_PX:
        return None
    return cv2.Rodrigues(rvec)[0], tvec.reshape(3)
