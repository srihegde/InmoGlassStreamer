"""The calibration board as a sheet: board.pdf to print at true scale, or a PNG to show on a screen.

A4 landscape, the 7 x 5 board of 30 mm squares in the middle, and below it a bar of 100 mm to check the scale
(on paper: print at 100%, "actual size"; on a screen: measure the bar and give `calibrate.py intrinsics
--square-mm` the squares' real size, 30 mm times measured / 100). Everything stays 10 mm inside the page's
edges, since printers do not reach them and the sheet must print at 100 % without being shrunk.
"""

from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from charuco import SQUARE_MM, SQUARES_X, SQUARES_Y, make_board

PAGE_MM = (297, 210)  # A4 landscape
BOARD_TOP_MM = 15
BAR_MM = 100
# The markers are 22 mm = 7 cells of 22/7 mm, so a whole number of pixels per cell needs a multiple of 7 px/mm.
PDF_PX_PER_MM = 14
PNG_PX_PER_MM = 7
_MM_PER_INCH = 25.4


def render_page(px_per_mm: int = PDF_PX_PER_MM) -> np.ndarray:
    """The sheet as a grayscale image, [px_per_mm] pixels to the millimetre (a multiple of 7)."""
    if px_per_mm % 7:
        raise ValueError("px_per_mm must be a multiple of 7")
    p = px_per_mm
    page = np.full((PAGE_MM[1] * p, PAGE_MM[0] * p), 255, dtype=np.uint8)
    board_mm = (SQUARES_X * SQUARE_MM, SQUARES_Y * SQUARE_MM)
    board = make_board().generateImage(
        (round(board_mm[0] * p), round(board_mm[1] * p)), marginSize=0, borderBits=1
    )
    left, top = round((PAGE_MM[0] - board_mm[0]) / 2 * p), BOARD_TOP_MM * p
    page[top : top + board.shape[0], left : left + board.shape[1]] = board

    # The scale bar, with a tick at each end, under the board's left edge.
    bar_y = top + board.shape[0] + 12 * p
    bar_x = left
    thickness = max(p // 2, 2)
    cv2.rectangle(page, (bar_x, bar_y), (bar_x + BAR_MM * p, bar_y + thickness - 1), 0, -1)
    for x in (bar_x, bar_x + BAR_MM * p - thickness):
        cv2.rectangle(page, (x, bar_y - 3 * p), (x + thickness - 1, bar_y + thickness + 3 * p - 1), 0, -1)
    _text(page, "100 mm: this bar must measure 100 mm", (bar_x + (BAR_MM + 6) * p, bar_y + 2 * p), p)
    _text(
        page, "ChArUco 7x5 squares, 30 mm squares, 22 mm markers, DICT_5X5_100 (OpenCV)", (left, bar_y + 12 * p), p
    )
    _text(page, "Print at 100% (actual size), not fit to page.", (left, bar_y + 18 * p), p)
    return page


def write_sheet(path) -> None:
    """Writes the sheet to [path]: a .pdf at true scale on A4 (dpi set so that 1 mm is 1 mm), or a .png."""
    path = Path(path)
    suffix = path.suffix.lower()
    if suffix == ".pdf":
        px_per_mm = PDF_PX_PER_MM
    elif suffix == ".png":
        px_per_mm = PNG_PX_PER_MM
    else:
        raise ValueError(f"The sheet is written as .pdf or .png, not {path.suffix or 'without an extension'}")
    page = render_page(px_per_mm)
    path.parent.mkdir(parents=True, exist_ok=True)
    if suffix == ".pdf":
        # Black and white only: a 1-bit image keeps the file small.
        Image.fromarray(page > 127).save(path, "PDF", resolution=px_per_mm * _MM_PER_INCH)
    else:
        Image.fromarray(page).save(path)


def _text(page: np.ndarray, text: str, origin: tuple[int, int], px_per_mm: int) -> None:
    cv2.putText(
        page, text, origin, cv2.FONT_HERSHEY_SIMPLEX, px_per_mm / 7 * 0.8, 0, max(px_per_mm // 4, 1), cv2.LINE_AA
    )
