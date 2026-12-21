#!/usr/bin/env python3
"""Generate the A4 ChArUco board used for camera calibration.

Print charuco_a4.png at 100% / actual size (no "fit to page"), then measure
one square with a ruler: the tools take the measured size, not the nominal.
"""
import cv2
import numpy as np
from PIL import Image

DPI = 300
COLS, ROWS = 7, 5  # squares
SQUARE_MM, MARKER_MM = 33.0, 25.0
DICT = cv2.aruco.DICT_4X4_50
PAGE_MM = (297.0, 210.0)  # A4 landscape


def mm(v):
    return int(round(v * DPI / 25.4))


def make():
    board = cv2.aruco.CharucoBoard(
        (COLS, ROWS), SQUARE_MM / 1000, MARKER_MM / 1000, cv2.aruco.getPredefinedDictionary(DICT)
    )
    bw, bh = mm(COLS * SQUARE_MM), mm(ROWS * SQUARE_MM)
    page = np.full((mm(PAGE_MM[1]), mm(PAGE_MM[0])), 255, np.uint8)
    x0, y0 = (page.shape[1] - bw) // 2, (page.shape[0] - bh) // 2
    page[y0 : y0 + bh, x0 : x0 + bw] = board.generateImage((bw, bh), marginSize=0)

    # Alignment ticks on the board's centre lines and edges, outside the pattern.
    t, w = mm(6), 3
    cx, cy = x0 + bw // 2, y0 + bh // 2
    for x in (x0, cx, x0 + bw):
        cv2.line(page, (x, y0 - mm(2) - t), (x, y0 - mm(2)), 0, w)
        cv2.line(page, (x, y0 + bh + mm(2)), (x, y0 + bh + mm(2) + t), 0, w)
    for y in (y0, cy, y0 + bh):
        cv2.line(page, (x0 - mm(2) - t, y), (x0 - mm(2), y), 0, w)
        cv2.line(page, (x0 + bw + mm(2), y), (x0 + bw + mm(2) + t, y), 0, w)

    # 100 mm scale bar and spec in the bottom margin.
    by = y0 + bh + mm(12)
    cv2.line(page, (x0, by), (x0 + mm(100), by), 0, w)
    for k in range(11):
        h = mm(3) if k % 5 == 0 else mm(1.5)
        cv2.line(page, (x0 + mm(10 * k), by - h), (x0 + mm(10 * k), by), 0, w)
    text = f"ChArUco {COLS}x{ROWS} sq {SQUARE_MM:g}mm mk {MARKER_MM:g}mm 4X4_50 | print 100% | 100 mm bar"
    cv2.putText(page, text, (x0 + mm(105), by), cv2.FONT_HERSHEY_SIMPLEX, 1.1, 0, 2, cv2.LINE_AA)
    return board, page


def self_check(board, page):
    corners, ids, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(page)
    expected = (COLS - 1) * (ROWS - 1)
    assert ids is not None and len(ids) == expected, f"detected {0 if ids is None else len(ids)}/{expected}"


MARKER_SHEET_MM = 180.0  # black square edge
LINE_U_MM = 10.0  # tape alignment line, 20 mm left of the marker
MARKER_U_MM, MARKER_V_MM = 30.0, 15.0


def make_marker_sheet(marker_id):
    """One large ArUco on A4 landscape, laid flat on the floor.

    Page top = far from the car. The vertical line on the left is aligned with
    the tape measure's edge; the short lines at the marker's near and far edges
    reach that line so the tape can be read there.
    """
    page = np.full((mm(PAGE_MM[1]), mm(PAGE_MM[0])), 255, np.uint8)
    u0, v0, s = mm(MARKER_U_MM), mm(MARKER_V_MM), mm(MARKER_SHEET_MM)
    page[v0 : v0 + s, u0 : u0 + s] = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(DICT), marker_id, s
    )
    w, lu = 4, mm(LINE_U_MM)
    cv2.line(page, (lu, 0), (lu, page.shape[0]), 0, w)
    for v in (v0, v0 + s):  # far and near edge reading lines
        cv2.line(page, (0, v), (u0 - mm(3), v), 0, w)

    font, tx = cv2.FONT_HERSHEY_SIMPLEX, u0 + s + mm(8)
    lines = [
        (f"ID {marker_id}", 4.0, 10),
        ("", 1, 1),
        ("   FORWARD (away from car)", 1.0, 2),
        ("", 1, 1),
        ("Left line: align with", 1.0, 2),
        ("the tape measure edge.", 1.0, 2),
        ("Read the tape where the", 1.0, 2),
        ("NEAR edge line meets it.", 1.0, 2),
        ("", 1, 1),
        (f"Black square {MARKER_SHEET_MM:g} mm.", 1.0, 2),
        ("Print 100%, measure it.", 1.0, 2),
        ("Tape all 4 corners flat.", 1.0, 2),
    ]
    y = v0 + mm(12)
    for text, scale, thick in lines:
        if "FORWARD" in text:
            cv2.arrowedLine(page, (tx + mm(3), y), (tx + mm(3), y - mm(9)), 0, 5, tipLength=0.35)
        if text:
            cv2.putText(page, text, (tx, y), font, scale, 0, thick, cv2.LINE_AA)
        y += int(42 * scale) + mm(2)
    cv2.putText(page, "FAR", (mm(1), v0 - mm(2)), font, 0.9, 0, 2, cv2.LINE_AA)
    cv2.putText(page, "NEAR", (mm(1), v0 + s + mm(6)), font, 0.9, 0, 2, cv2.LINE_AA)
    return page


def check_marker_sheet(page, marker_id):
    _, ids, _ = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICT)).detectMarkers(page)
    assert ids is not None and ids.ravel().tolist() == [marker_id], f"sheet {marker_id}: detected {ids}"


if __name__ == "__main__":
    import os

    here = os.path.dirname(os.path.abspath(__file__))
    board, page = make()
    self_check(board, page)
    outputs = {"charuco_a4.png": page}
    for i in range(4):
        outputs[f"floor_marker_{i}.png"] = make_marker_sheet(i)
        check_marker_sheet(outputs[f"floor_marker_{i}.png"], i)
    for name, img in outputs.items():
        Image.fromarray(img).save(os.path.join(here, name), dpi=(DPI, DPI))
        print(f"wrote {name} ({img.shape[1]}x{img.shape[0]} px @ {DPI} dpi)")
