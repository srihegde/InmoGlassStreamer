import math

import numpy as np
import pytest

from coverage_bands import ALONG_NORMAL, ABSENT, COVERED, GAP_EDGE, UNCLEAR, classify, coverage_by_band


def plane(x_max=1.0, z=0.0, step=0.01):
    """A grid of points on the plane at height [z], 1 m deep in y and [x_max] long in x."""
    xs = np.arange(0.0, x_max + step / 2, step)
    ys = np.arange(0.0, 1.0 + step / 2, step)
    x, y = np.meshgrid(xs, ys)
    return np.column_stack([x.ravel(), y.ravel(), np.full(x.size, z)])


def label_at(classes, ref, point):
    return classes.labels[np.argmin(np.linalg.norm(ref - point, axis=1))]


def test_bands_split_covered_near_miss_and_absent():
    path = np.array([[0.0, 0.0, 0.0]])
    ref = np.array([[0.5, 0.0, 0.0], [1.2, 0.0, 0.0], [1.7, 0.0, 0.0], [3.0, 0.0, 0.0]])
    # Exact, 8 cm off (near miss), 3 cm off (covered), and nothing near the 3 m point (absent).
    ours = np.array([[0.5, 0.0, 0.0], [1.2, 0.08, 0.0], [1.7, 0.03, 0.0]])

    rows = {row["band"]: row for row in coverage_by_band(classify(ours, ref), ref, path)}

    assert list(rows) == ["all", "0-1 m", "1-1.5 m", "1.5-2 m", "2+ m"]
    assert rows["all"]["covered"] == pytest.approx(0.5)
    assert rows["all"]["near_miss"] == pytest.approx(0.25)
    assert rows["all"]["absent"] == pytest.approx(0.25)
    assert rows["all"]["share_of_miss"] == pytest.approx(1.0)
    assert rows["1-1.5 m"]["share_of_reference"] == pytest.approx(0.25)
    assert rows["1-1.5 m"]["near_miss"] == pytest.approx(1.0)
    assert rows["1-1.5 m"]["share_of_miss"] == pytest.approx(0.5)
    # Four points in a row have no plane, so the near miss can't be split.
    assert rows["1-1.5 m"]["unclear"] == pytest.approx(1.0)
    assert rows["1-1.5 m"]["planar"] == 0.0
    assert rows["2+ m"]["absent"] == pytest.approx(1.0)
    assert rows["2+ m"]["share_of_miss"] == pytest.approx(0.5)
    assert rows["0-1 m"]["share_of_miss"] == 0.0


def test_empty_band_reports_nan_shares():
    path = np.array([[0.0, 0.0, 0.0]])
    ref = np.array([[0.5, 0.0, 0.0], [0.6, 0.0, 0.0]])

    rows = {row["band"]: row for row in coverage_by_band(classify(ref.copy(), ref), ref, path)}

    assert rows["2+ m"]["share_of_reference"] == 0.0
    assert math.isnan(rows["2+ m"]["covered"])
    assert math.isnan(rows["all"]["along_normal"])  # no near misses at all
    assert rows["2+ m"]["share_of_miss"] == 0.0
    assert rows["all"]["covered"] == pytest.approx(1.0)


def test_surface_moved_along_its_normal_is_along_normal():
    ref = plane()
    ours = ref + [0.0, 0.0, 0.08]  # the same floor, 8 cm too high

    classes = classify(ours, ref)

    # Away from the floor's border: the normal comes from a patch about 25 cm across here (80 points
    # of a 5 cm grid), which is lopsided and less planar near the border.
    inside = np.all((ref[:, :2] >= 0.2) & (ref[:, :2] <= 0.8), axis=1)
    assert np.all(classes.labels[inside] == ALONG_NORMAL)
    assert np.all(classes.planarity[inside] > 0.7)
    assert not np.any(classes.labels == GAP_EDGE)


def test_fringe_of_a_missing_region_is_gap_edge():
    ref = plane()
    ours = plane(x_max=0.5)  # only the first half of the floor, in the right place

    classes = classify(ours, ref)

    assert label_at(classes, ref, [0.3, 0.5, 0.0]) == COVERED
    assert label_at(classes, ref, [0.6, 0.5, 0.0]) == GAP_EDGE  # 10 cm past our edge, 6 cm from the absent part
    assert label_at(classes, ref, [0.9, 0.5, 0.0]) == ABSENT
    assert not np.any(classes.labels == ALONG_NORMAL)
    near = (classes.labels != COVERED) & (classes.labels != ABSENT)
    assert np.all(classes.near_absent[near])  # the whole fringe is within 10 cm of the absent half
    assert not np.any(classes.near_absent[~near])


def test_near_miss_without_a_plane_is_unclear():
    ref = np.column_stack([np.arange(0.0, 1.0, 0.01), np.zeros(100), np.zeros(100)])  # a line, not a surface
    ours = ref + [0.0, 0.0, 0.08]

    classes = classify(ours, ref)

    assert np.all(classes.labels == UNCLEAR)
    assert np.all(classes.planarity < 0.5)
