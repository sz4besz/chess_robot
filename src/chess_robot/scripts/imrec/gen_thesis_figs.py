#!/usr/bin/env python3

from pathlib import Path

import cv2 as cv
import numpy as np

from imrec import CORNER_IDS, create_aruco_detector, get_marker_map, map_board_positions


BASE_DIR = Path(__file__).resolve().parent
IMAGE_PATH = BASE_DIR / "latest_image" / "calib_frame.png"
OUTPUT_DIR = BASE_DIR / "results" / "thesis_figs"

CELL_PX = 100  # 10x8 -> 800x1000 px, 8x8 -> 800x800 px

GRID_10X8_CORNERS = [
    [-0.5 / 7.0, -0.5 / 9.0],
    [1.0 + 0.5 / 7.0, -0.5 / 9.0],
    [1.0 + 0.5 / 7.0, 1.0 + 0.5 / 9.0],
    [-0.5 / 7.0, 1.0 + 0.5 / 9.0],
]

BOARD_CORNERS = [
    [-0.5 / 7.0, 0.5 / 9.0],
    [1.0 + 0.5 / 7.0, 0.5 / 9.0],
    [1.0 + 0.5 / 7.0, 1.0 - 0.5 / 9.0],
    [-0.5 / 7.0, 1.0 - 0.5 / 9.0],
]

MARKER_POSITIONS_10X8 = {
    "0-A8": (0, 0),
    "2-H8": (7, 0),
    "3-H1": (7, 9),
    "1-A1": (0, 9),
}


def warp_to_rect(frame, marker_map, norm_corners, width, height):
    src = np.asarray(map_board_positions(marker_map, norm_corners), dtype=np.float32)
    dst = np.asarray(
        [[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]],
        dtype=np.float32,
    )
    matrix = cv.getPerspectiveTransform(src, dst)
    return cv.warpPerspective(frame, matrix, (width, height), flags=cv.INTER_CUBIC)


def save_image(name, image):
    path = OUTPUT_DIR / name
    if not cv.imwrite(str(path), image):
        raise RuntimeError(f"Could not write figure: {path}")


def save_corners_offset_figure(rect_10x8):
    h_10x8, w_10x8 = rect_10x8.shape[:2]
    canvas = rect_10x8.copy()

    x0, x1 = 4, w_10x8 - 5
    y0, y1 = CELL_PX, 9 * CELL_PX
    cv.rectangle(canvas, (x0, y0), (x1, y1), (0, 0, 0), 8, cv.LINE_AA)
    cv.rectangle(canvas, (x0, y0), (x1, y1), (255, 0, 255), 4, cv.LINE_AA)

    offsets = [
        ((50, 50), (x0, 50), (x0, y0), "x: -0.5/7", "y: 0.5/9"),
        ((w_10x8 - 50, 50), (x1, 50), (x1, y0), "x: 1+0.5/7", "y: 0.5/9"),
        ((w_10x8 - 50, h_10x8 - 50), (x1, h_10x8 - 50), (x1, y1), "x: 1+0.5/7", "y: 1-0.5/9"),
        ((50, h_10x8 - 50), (x0, h_10x8 - 50), (x0, y1), "x: -0.5/7", "y: 1-0.5/9"),
    ]

    for m_pt, mid_pt, c_pt, x_lbl, y_lbl in offsets:
        cv.arrowedLine(canvas, m_pt, mid_pt, (0, 0, 0), 7, cv.LINE_AA, tipLength=0.28)
        cv.arrowedLine(canvas, m_pt, mid_pt, (0, 220, 255), 3, cv.LINE_AA, tipLength=0.28)
        cv.arrowedLine(canvas, mid_pt, c_pt, (0, 0, 0), 7, cv.LINE_AA, tipLength=0.28)
        cv.arrowedLine(canvas, mid_pt, c_pt, (0, 220, 255), 3, cv.LINE_AA, tipLength=0.28)

        cv.circle(canvas, m_pt, 10, (0, 0, 0), -1, cv.LINE_AA)
        cv.circle(canvas, m_pt, 7, (0, 220, 255), -1, cv.LINE_AA)
        cv.circle(canvas, c_pt, 11, (0, 0, 0), -1, cv.LINE_AA)
        cv.circle(canvas, c_pt, 8, (255, 0, 255), -1, cv.LINE_AA)

        is_left = mid_pt[0] == x0
        is_top = mid_pt[1] < c_pt[1]
        tx = 112 if is_left else w_10x8 - 235
        x_pos = (tx, 42 if is_top else h_10x8 - 28)
        y_pos = (tx, 76 if is_top else h_10x8 - 62)

        for txt, pos in [(x_lbl, x_pos), (y_lbl, y_pos)]:
            cv.putText(canvas, txt, pos, cv.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 5, cv.LINE_AA)
            cv.putText(canvas, txt, pos, cv.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv.LINE_AA)

    save_image("fig_board_corners_offset.png", canvas)


def save_combined_figure(rect_10x8):
    h_10x8, w_10x8 = rect_10x8.shape[:2]
    canvas = rect_10x8.copy()

    grid_color = (255, 190, 0)
    for col in range(1, 8):
        x = col * CELL_PX
        cv.line(canvas, (x, 0), (x, h_10x8), (0, 0, 0), 3, cv.LINE_AA)
        cv.line(canvas, (x, 0), (x, h_10x8), grid_color, 1, cv.LINE_AA)
    for row in range(1, 10):
        y = row * CELL_PX
        cv.line(canvas, (0, y), (w_10x8, y), (0, 0, 0), 3, cv.LINE_AA)
        cv.line(canvas, (0, y), (w_10x8, y), grid_color, 1, cv.LINE_AA)

    m_pts = np.asarray([
        [50, 50],
        [w_10x8 - 50, 50],
        [w_10x8 - 50, h_10x8 - 50],
        [50, h_10x8 - 50],
    ])
    cv.polylines(canvas, [m_pts], True, (0, 0, 0), 5, cv.LINE_AA)
    cv.polylines(canvas, [m_pts], True, (0, 220, 255), 2, cv.LINE_AA)

    x0, x1 = 4, w_10x8 - 5
    y0, y1 = CELL_PX, 9 * CELL_PX
    cv.rectangle(canvas, (x0, y0), (x1, y1), (0, 0, 0), 8, cv.LINE_AA)
    cv.rectangle(canvas, (x0, y0), (x1, y1), (255, 0, 255), 4, cv.LINE_AA)

    for row in range(10):
        for col in range(8):
            cx, cy = int((col + 0.5) * CELL_PX), int((row + 0.5) * CELL_PX)
            color = (0, 190, 0) if 1 <= row <= 8 else (0, 0, 230)
            cv.circle(canvas, (cx, cy), 8, (0, 0, 0), -1, cv.LINE_AA)
            cv.circle(canvas, (cx, cy), 5, color, -1, cv.LINE_AA)

    offsets = [
        ((50, 50), (x0, 50), (x0, y0), "x: -0.5/7", "y: 0.5/9"),
        ((w_10x8 - 50, 50), (x1, 50), (x1, y0), "x: 1+0.5/7", "y: 0.5/9"),
        ((w_10x8 - 50, h_10x8 - 50), (x1, h_10x8 - 50), (x1, y1), "x: 1+0.5/7", "y: 1-0.5/9"),
        ((50, h_10x8 - 50), (x0, h_10x8 - 50), (x0, y1), "x: -0.5/7", "y: 1-0.5/9"),
    ]

    for m_pt, mid_pt, c_pt, x_lbl, y_lbl in offsets:
        cv.arrowedLine(canvas, m_pt, mid_pt, (0, 0, 0), 6, cv.LINE_AA, tipLength=0.28)
        cv.arrowedLine(canvas, m_pt, mid_pt, (0, 220, 255), 3, cv.LINE_AA, tipLength=0.28)
        cv.arrowedLine(canvas, mid_pt, c_pt, (0, 0, 0), 6, cv.LINE_AA, tipLength=0.28)
        cv.arrowedLine(canvas, mid_pt, c_pt, (0, 220, 255), 3, cv.LINE_AA, tipLength=0.28)

        cv.circle(canvas, m_pt, 8, (0, 0, 0), -1, cv.LINE_AA)
        cv.circle(canvas, m_pt, 5, (0, 220, 255), -1, cv.LINE_AA)
        cv.circle(canvas, c_pt, 9, (0, 0, 0), -1, cv.LINE_AA)
        cv.circle(canvas, c_pt, 6, (255, 0, 255), -1, cv.LINE_AA)

        is_left = mid_pt[0] == x0
        is_top = mid_pt[1] < c_pt[1]
        tx = 108 if is_left else w_10x8 - 225
        x_pos = (tx, 34 if is_top else h_10x8 - 18)
        y_pos = (tx, 84 if is_top else h_10x8 - 72)

        for txt, pos in [(x_lbl, x_pos), (y_lbl, y_pos)]:
            cv.putText(canvas, txt, pos, cv.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 5, cv.LINE_AA)
            cv.putText(canvas, txt, pos, cv.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2, cv.LINE_AA)

    save_image("fig_combined_10x8.png", canvas)


def main():
    frame = cv.imread(str(IMAGE_PATH))
    if frame is None:
        raise FileNotFoundError(f"Could not read calibration image: {IMAGE_PATH}")

    detector = create_aruco_detector()
    marker_corners, ids, _ = detector(frame)
    marker_map = get_marker_map(marker_corners, ids)
    if any(marker_id not in marker_map for marker_id in CORNER_IDS):
        raise RuntimeError(f"Missing ArUco markers 0-3; found {sorted(marker_map)}")

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Kivasalt 10x8-as alap (a 10x8-as rács maga a kép széle)
    w_10x8, h_10x8 = 8 * CELL_PX, 10 * CELL_PX
    rect_10x8 = warp_to_rect(frame, marker_map, GRID_10X8_CORNERS, w_10x8, h_10x8)

    # --- Ábra 1: 10x8 rács + 8x8 játéktér kiemelése + jelölők ---
    fig_grid = rect_10x8.copy()
    grid_color = (255, 190, 0)

    for col in range(1, 8):
        x = col * CELL_PX
        cv.line(fig_grid, (x, 0), (x, h_10x8), (0, 0, 0), 4, cv.LINE_AA)
        cv.line(fig_grid, (x, 0), (x, h_10x8), grid_color, 2, cv.LINE_AA)
    for row in range(1, 10):
        y = row * CELL_PX
        cv.line(fig_grid, (0, y), (w_10x8, y), (0, 0, 0), 4, cv.LINE_AA)
        cv.line(fig_grid, (0, y), (w_10x8, y), grid_color, 2, cv.LINE_AA)

    cv.rectangle(fig_grid, (2, CELL_PX), (w_10x8 - 3, 9 * CELL_PX), (0, 0, 0), 9, cv.LINE_AA)
    cv.rectangle(fig_grid, (2, CELL_PX), (w_10x8 - 3, 9 * CELL_PX), (255, 0, 255), 5, cv.LINE_AA)

    m_pts = np.asarray([
        [int(0.5 * CELL_PX), int(0.5 * CELL_PX)],
        [int(7.5 * CELL_PX), int(0.5 * CELL_PX)],
        [int(7.5 * CELL_PX), int(9.5 * CELL_PX)],
        [int(0.5 * CELL_PX), int(9.5 * CELL_PX)],
    ])
    cv.polylines(fig_grid, [m_pts], True, (0, 0, 0), 7, cv.LINE_AA)
    cv.polylines(fig_grid, [m_pts], True, (0, 220, 255), 3, cv.LINE_AA)

    for label, (col, row) in MARKER_POSITIONS_10X8.items():
        cx, cy = int((col + 0.5) * CELL_PX), int((row + 0.5) * CELL_PX)
        cv.circle(fig_grid, (cx, cy), 12, (0, 0, 0), -1, cv.LINE_AA)
        cv.circle(fig_grid, (cx, cy), 8, (0, 220, 255), -1, cv.LINE_AA)
        tx = cx + 16 if col == 0 else cx - 105
        ty = cy + 8
        cv.putText(fig_grid, label, (tx, ty), cv.FONT_HERSHEY_SIMPLEX, 0.85, (0, 0, 0), 5, cv.LINE_AA)
        cv.putText(fig_grid, label, (tx, ty), cv.FONT_HERSHEY_SIMPLEX, 0.85, (0, 220, 255), 2, cv.LINE_AA)

    save_image("fig_10x8_grid.png", fig_grid)

    # --- Ábra 2: 80 mezőközéppont (64 zöld, 16 piros) a kivasalt 10x8-as képen ---
    fig_centers = rect_10x8.copy()
    for row in range(10):
        for col in range(8):
            cx, cy = int((col + 0.5) * CELL_PX), int((row + 0.5) * CELL_PX)
            color = (0, 190, 0) if 1 <= row <= 8 else (0, 0, 230)
            cv.circle(fig_centers, (cx, cy), 13, (0, 0, 0), -1, cv.LINE_AA)
            cv.circle(fig_centers, (cx, cy), 9, color, -1, cv.LINE_AA)

    save_image("fig_tile_centers.png", fig_centers)

    # --- Ábra 3: Kivasalt 8x8-as játéktér (BOARD_CORNERS -> osztályozó bemenete) ---
    size_8x8 = 8 * CELL_PX
    fig_8x8 = warp_to_rect(frame, marker_map, BOARD_CORNERS, size_8x8, size_8x8)
    for i in range(1, 8):
        pos = i * CELL_PX
        cv.line(fig_8x8, (pos, 0), (pos, size_8x8), (0, 0, 0), 4, cv.LINE_AA)
        cv.line(fig_8x8, (pos, 0), (pos, size_8x8), (0, 220, 0), 2, cv.LINE_AA)
        cv.line(fig_8x8, (0, pos), (size_8x8, pos), (0, 0, 0), 4, cv.LINE_AA)
        cv.line(fig_8x8, (0, pos), (size_8x8, pos), (0, 220, 0), 2, cv.LINE_AA)

    save_image("fig_8x8_warped.png", fig_8x8)

    # --- Ábra 4: Félmezős eltolások a 8x8-as sarkokhoz ---
    save_corners_offset_figure(rect_10x8)

    # --- Ábra 5: Összevont 10x8-as ábra (rács + pontok + eltolás nyilak) ---
    save_combined_figure(rect_10x8)


if __name__ == "__main__":
    main()