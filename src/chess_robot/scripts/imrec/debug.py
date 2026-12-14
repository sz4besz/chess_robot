#!/usr/bin/env python3

import os

import cv2 as cv
import numpy as np

from imrec import BOARD_SIZE, CORNER_IDS, imrec, map_board_positions


BASE_DIR = os.path.dirname(os.path.abspath(__file__))
IMAGE_DIR = os.path.join(BASE_DIR, "testImages")
RESULTS_DIR = os.path.join(BASE_DIR, "results")
MODEL_PATH = os.path.join(BASE_DIR, "chess_brain.pth")
CALIB_IMAGE = os.path.join(BASE_DIR, "latest_image", "calib_frame.png")
IMAGE_NAMES = ["all"]
BOARD_CORNERS = [
    [-0.5 / 7.0, 0.5 / 9.0],
    [1.0 + 0.5 / 7.0, 0.5 / 9.0],
    [1.0 + 0.5 / 7.0, 1.0 - 0.5 / 9.0],
    [-0.5 / 7.0, 1.0 - 0.5 / 9.0],
]
TILE_CENTERS = [
    [column / 7.0, (row + 1.0) / 9.0]
    for row in range(8)
    for column in range(8)
]
LABELED_SQUARES = {"a8", "h8", "a1", "h1", "e4", "d5"}
IMAGE_EXTENSIONS = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}


def save_image(path, image):
    if not cv.imwrite(path, image):
        raise RuntimeError(f"Could not write debug image: {path}")


def draw_piece_detection(warped, grid, fen):
    board = []
    for fen_row in fen.split("/"):
        row = []
        for char in fen_row:
            if char.isdigit():
                row.extend([""] * int(char))
            else:
                row.append(char)
        board.append(row)

    pieces = warped.copy()
    for r, row in enumerate(board):
        for c, piece in enumerate(row):
            if not piece:
                continue
            x1, x2 = grid[c:c + 2]
            y1, y2 = grid[r:r + 2]
            cv.rectangle(pieces, (x1, y1), (x2, y2), (0, 255, 0), 2)
            size, _ = cv.getTextSize(piece, cv.FONT_HERSHEY_SIMPLEX, 1.0, 2)
            x = x1 + (x2 - x1 - size[0]) // 2
            y = y1 + (y2 - y1 + size[1]) // 2
            for color, thickness in (((0, 0, 0), 4), ((0, 255, 255), 2)):
                cv.putText(
                    pieces, piece, (x, y), cv.FONT_HERSHEY_SIMPLEX, 1.0,
                    color, thickness, cv.LINE_AA,
                )
    return pieces


def process_image(name, vision, image_dir, output_dir):
    path = os.path.join(image_dir, name)
    image = cv.imread(path)
    if image is None:
        raise FileNotFoundError(f"Could not read test image: {path}")

    corners, ids, marker_map = vision.detect_markers_map(image)
    if ids is None or any(marker_id not in marker_map for marker_id in CORNER_IDS):
        raise RuntimeError(f"Missing board markers in {name}")

    fen = vision.get_board(image)
    tcp_payload = vision.get_tcp_centers(image, marker_map)
    if fen is None or tcp_payload is None:
        raise RuntimeError(f"imrec could not process {name}")
    tcp_points = [tuple(map(float, item.split(","))) for item in tcp_payload.split()]
    if len(tcp_points) != 64:
        raise RuntimeError(f"Expected 64 TCP centers for {name}, got {len(tcp_points)}")

    output_path = os.path.join(output_dir, f"test_{os.path.splitext(name)[0]}")
    os.makedirs(output_path, exist_ok=True)
    save_image(
        os.path.join(output_path, "debug_01_aruco.png"),
        cv.aruco.drawDetectedMarkers(image.copy(), corners, ids),
    )

    pixel_centers = map_board_positions(marker_map, TILE_CENTERS)
    if pixel_centers is None:
        raise RuntimeError(f"Could not calculate tile centers for {name}")
    centers = image.copy()
    for point in pixel_centers:
        cv.circle(centers, tuple(map(int, np.round(point))), 4, (0, 0, 255), -1)
    save_image(os.path.join(output_path, "debug_02_centers.png"), centers)

    board_corners = map_board_positions(marker_map, BOARD_CORNERS)
    if board_corners is None:
        raise RuntimeError(f"Could not calculate board corners for {name}")
    destination = np.float32(
        [[0, 0], [BOARD_SIZE, 0], [BOARD_SIZE, BOARD_SIZE], [0, BOARD_SIZE]]
    )
    warped = cv.warpPerspective(
        image,
        cv.getPerspectiveTransform(board_corners, destination),
        (BOARD_SIZE, BOARD_SIZE),
    )
    save_image(os.path.join(output_path, "debug_03_warped.png"), warped)

    grid = np.linspace(0, BOARD_SIZE, 9).astype(int)
    grid_image = warped.copy()
    for point in grid:
        cv.line(grid_image, (point, 0), (point, BOARD_SIZE), (255, 0, 0), 2)
        cv.line(grid_image, (0, point), (BOARD_SIZE, point), (255, 0, 0), 2)
    save_image(os.path.join(output_path, "debug_04_grid.png"), grid_image)
    save_image(
        os.path.join(output_path, "debug_05_piece_detection.png"),
        draw_piece_detection(warped, grid, fen),
    )

    tcp_image = cv.aruco.drawDetectedMarkers(image.copy(), corners, ids)
    for index, (pixel, tcp) in enumerate(zip(pixel_centers, tcp_points)):
        x, y = map(int, np.round(pixel))
        cv.circle(tcp_image, (x, y), 4, (0, 0, 255), -1)
        row, column = divmod(index, 8)
        square = f"{'abcdefgh'[column]}{'87654321'[row]}"
        if square in LABELED_SQUARES:
            cv.putText(
                tcp_image,
                f"{square}: {tcp[0]:.3f},{tcp[1]:.3f}",
                (x + 5, y - 5),
                cv.FONT_HERSHEY_SIMPLEX,
                0.38,
                (0, 255, 0),
                1,
                cv.LINE_AA,
            )
    save_image(os.path.join(output_path, "debug_06_tcp_centers.png"), tcp_image)

    print(f"\n[{name}] FEN: {fen}")
    print(f"[{name}] TCP centers (a8 to h1):\n{tcp_payload}")
    print(f"[{name}] Debug images saved to {output_path}")


def main():
    vision = imrec(MODEL_PATH, calib_img_path=CALIB_IMAGE)
    image_names = IMAGE_NAMES
    if IMAGE_NAMES == ["all"]:
        image_names = sorted(
            name for name in os.listdir(IMAGE_DIR)
            if os.path.isfile(os.path.join(IMAGE_DIR, name))
            and os.path.splitext(name)[1].lower() in IMAGE_EXTENSIONS
        )
    for name in image_names:
        process_image(name, vision, IMAGE_DIR, RESULTS_DIR)


if __name__ == "__main__":
    main()
