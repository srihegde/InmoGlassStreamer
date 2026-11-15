import re
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

import board_sheet
from charuco import BoardDetector, make_board

COMMITTED = Path(__file__).resolve().parents[1] / "board.pdf"
A4_LANDSCAPE_PT = (841.89, 595.28)


def media_box(path) -> tuple[float, float]:
    match = re.search(rb"/MediaBox \[ 0 0 ([\d.]+) ([\d.]+) \]", Path(path).read_bytes())
    return float(match.group(1)), float(match.group(2))


def image_size(path) -> tuple[int, int]:
    data = Path(path).read_bytes()
    return int(re.search(rb"/Width (\d+)", data).group(1)), int(re.search(rb"/Height (\d+)", data).group(1))


def test_the_page_is_a4_landscape_at_the_given_density():
    page = board_sheet.render_page(7)

    assert page.shape == (210 * 7, 297 * 7)
    assert page.dtype == np.uint8


def test_the_squares_are_30_mm_at_true_scale():
    page = board_sheet.render_page(7)

    detection = BoardDetector(make_board()).detect(page)

    assert detection is not None and len(detection.ids) == 24  # every inner corner of 7 x 5 squares
    by_id = dict(zip(detection.ids.tolist(), detection.corners))
    # Corners 0 and 1 are side by side on the board's first row of inner corners: one square apart.
    assert np.linalg.norm(by_id[1] - by_id[0]) == pytest.approx(30 * 7, abs=0.5)
    assert np.linalg.norm(by_id[6] - by_id[0]) == pytest.approx(30 * 7, abs=0.5)  # the next row


def test_the_scale_bar_is_100_mm():
    p = 7
    page = board_sheet.render_page(p)
    top = 15 * p + 150 * p  # below the board

    def longest_dark_run(row) -> int:
        best = run = 0
        for dark in row < 128:
            run = run + 1 if dark else 0
            best = max(best, run)
        return best

    # The longest unbroken dark line below the board is the bar (the text's letters are short).
    longest = max(longest_dark_run(row) for row in page[top:])

    assert longest == pytest.approx(100 * p, abs=2)


def test_the_board_is_centred_with_room_around_it():
    p = 7
    page = board_sheet.render_page(p)
    dark = np.argwhere(page[: (15 + 150) * p] < 128)

    assert dark[:, 1].min() == pytest.approx((297 - 210) / 2 * p, abs=1)
    assert dark[:, 1].max() == pytest.approx((297 + 210) / 2 * p, abs=2)
    assert dark[:, 0].min() == pytest.approx(15 * p, abs=1)


@pytest.mark.parametrize("p", [7, 14])
def test_everything_stays_10_mm_inside_the_page_edges(p):
    # Printers do not reach the edges, so anything nearer would be cut off at 100%.
    page = board_sheet.render_page(p)
    rows, columns = np.nonzero(page < 200)

    assert columns.min() >= 10 * p and columns.max() < (297 - 10) * p
    assert rows.min() >= 10 * p and rows.max() < (210 - 10) * p


def test_a_density_that_is_not_a_multiple_of_7_is_refused():
    with pytest.raises(ValueError, match="multiple of 7"):
        board_sheet.render_page(10)


def test_the_pdf_is_a4_landscape_and_small(tmp_path):
    path = tmp_path / "board.pdf"

    board_sheet.write_sheet(path)

    assert path.read_bytes().startswith(b"%PDF")
    assert media_box(path) == pytest.approx(A4_LANDSCAPE_PT, abs=0.05)
    assert path.stat().st_size < 100_000


def test_the_png_is_the_page(tmp_path):
    path = tmp_path / "board.png"

    board_sheet.write_sheet(path)

    with Image.open(path) as image:
        assert image.size == (297 * 7, 210 * 7)


def test_other_extensions_are_refused(tmp_path):
    with pytest.raises(ValueError, match="pdf or .png"):
        board_sheet.write_sheet(tmp_path / "board.jpg")


def test_the_committed_board_pdf_is_the_current_a4_sheet(tmp_path):
    regenerated = tmp_path / "board.pdf"
    board_sheet.write_sheet(regenerated)

    assert COMMITTED.is_file(), "run: calibrate.py board --out tools/calibration/board.pdf"
    assert media_box(COMMITTED) == pytest.approx(A4_LANDSCAPE_PT, abs=0.05)
    # The files differ in a time stamp, but the sheet is the same image of the same size.
    assert image_size(COMMITTED) == image_size(regenerated) == (297 * 14, 210 * 14)
