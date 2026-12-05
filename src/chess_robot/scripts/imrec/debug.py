#!/usr/bin/env python3

import argparse
import os

import cv2 as cv
import numpy as np

from imrec import BOARD_SIZE, get_board_corners_algebraic, imrec


BASE_PATH = "/home/mates/onlab/src/chess_robot/scripts/imrec"
IMAGE_DIR = os.path.join(BASE_PATH, "testImages")
TESTS_DIR = os.path.join(BASE_PATH, "results")
MODEL_PATH = os.path.join(BASE_PATH, "chess_brain.pth")
CALIB_IMAGE = os.path.join(BASE_PATH, "latest_image", "calib_frame.png")
TEST_IMAGES = ["latest_frame.png"]

EXPECTED_FENS = {
    "test1.png": "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR",
    "test2.png": "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR",
    "test3.png": "rnbqkbnr/pppp1ppp/8/4p3/4P3/8/PPPP1PPP/RNBQKBNR",
    "test4.png": "rnbqkbnr/pppp1ppp/8/4p3/3PP3/8/PPP2PPP/RNBQKBNR",
    "test5.png": "8/8/rnbqkbnr/pppppppp/PPPPPPPP/RNBQKBNR/8/8",
    "test6.png": "2b1k1n1/rn1q1b1r/p1p1p2P/1pp2pp1/1PPPP1Pp/P2K1P2/R1B2B1R/1N2Q1N1",
    "test7.png": "4k3/rnbq1bnr/p3p3/1ppp1ppP/1PPPPPPp/P2K4/RNB2BNR/4Q3",
}


def detect_markers(image, vision):
    corners, ids, marker_map = vision.detect_markers_map(image)
    detected_ids = [] if ids is None else ids.flatten().tolist()
    if ids is None or len(ids) < 4:
        raise RuntimeError(
            f"Expected four ArUco markers, detected {detected_ids}"
        )

    missing_ids = set(range(4)) - marker_map.keys()
    if missing_ids:
        raise RuntimeError(
            f"Missing marker IDs {sorted(missing_ids)}; "
            f"detected {sorted(marker_map)}"
        )

    return corners, ids, marker_map


def get_tile_centers(marker_map):
    tile_centers = []
    for row in range(8):
        logical_row = 7.0 - row
        u = (logical_row + 1.0) / 9.0
        for column in range(8):
            v = float(column) / 7.0
            a_rail = marker_map[1] + u * (
                marker_map[0] - marker_map[1]
            )
            h_rail = marker_map[3] + u * (
                marker_map[2] - marker_map[3]
            )
            tile_centers.append(a_rail + v * (h_rail - a_rail))

    return np.asarray(tile_centers, dtype=np.float32)


def fen_to_matrix(fen):
    matrix = []
    for fen_row in fen.split("/"):
        row = []
        for character in fen_row:
            if character.isdigit():
                row.extend(["empty"] * int(character))
            else:
                row.append(character)
        matrix.append(row)
    return matrix


def save_image(path, image):
    if not cv.imwrite(path, image):
        raise RuntimeError(f"Could not write debug image: {path}")


def process_batch_image(image_name, vision, image_dir, output_dir):
    output_path = os.path.join(output_dir, os.path.splitext(image_name)[0])
    os.makedirs(output_path, exist_ok=True)

    image_path = os.path.join(image_dir, image_name)
    source = cv.imread(image_path)
    if source is None:
        raise FileNotFoundError(f"Could not read image: {image_path}")
    print(f"\n[{image_name}] Processing {source.shape[1]}x{source.shape[0]} image")

    corners, ids, marker_map = detect_markers(source, vision)
    print(f"[{image_name}] ArUco markers: {ids.flatten().tolist()}")
    save_image(
        os.path.join(output_path, "debug_01_aruco.png"),
        cv.aruco.drawDetectedMarkers(source.copy(), corners, ids),
    )

    pixel_centers = get_tile_centers(marker_map)
    tcp_payload = vision.get_tcp_centers(source, marker_map)
    if tcp_payload is None:
        raise RuntimeError(
            f"[{image_name}] Could not calculate TCP centers"
        )
    tcp_points = np.asarray(
        [
            [float(value) for value in point.split(",")]
            for point in tcp_payload.split()
        ],
        dtype=np.float32,
    )
    if len(tcp_points) != 64:
        raise RuntimeError(
            f"[{image_name}] Expected 64 TCP centers, got {len(tcp_points)}"
        )

    centers_image = source.copy()
    for point in pixel_centers:
        cv.circle(
            centers_image,
            (int(round(point[0])), int(round(point[1]))),
            4,
            (0, 0, 255),
            -1,
        )
    save_image(os.path.join(output_path, "debug_02_centers.png"), centers_image)

    board_corners = get_board_corners_algebraic(corners, ids)
    if board_corners is None:
        raise RuntimeError(f"[{image_name}] Could not calculate board corners")
    destination = np.float32(
        [
            [0, 0],
            [BOARD_SIZE, 0],
            [BOARD_SIZE, BOARD_SIZE],
            [0, BOARD_SIZE],
        ]
    )
    perspective = cv.getPerspectiveTransform(board_corners, destination)
    warped = cv.warpPerspective(
        source,
        perspective,
        (BOARD_SIZE, BOARD_SIZE),
    )
    save_image(os.path.join(output_path, "debug_03_warped.png"), warped)

    grid_points = np.linspace(0, BOARD_SIZE, 9).astype(int)
    grid_image = warped.copy()
    for point in grid_points:
        cv.line(grid_image, (point, 0), (point, BOARD_SIZE), (255, 0, 0), 2)
        cv.line(grid_image, (0, point), (BOARD_SIZE, point), (255, 0, 0), 2)
    save_image(os.path.join(output_path, "debug_04_grid.png"), grid_image)

    fen = vision.get_board(source)
    if fen is None:
        raise RuntimeError(f"[{image_name}] Could not detect the board FEN")
    board_matrix = fen_to_matrix(fen)
    pieces_image = warped.copy()
    for row_index, row in enumerate(board_matrix):
        for column_index, piece in enumerate(row):
            if piece == "empty":
                continue

            x1, x2 = grid_points[column_index:column_index + 2]
            y1, y2 = grid_points[row_index:row_index + 2]
            cv.rectangle(
                pieces_image,
                (x1, y1),
                (x2, y2),
                (0, 255, 0),
                2,
            )
            text_size, _ = cv.getTextSize(
                piece,
                cv.FONT_HERSHEY_SIMPLEX,
                1.0,
                2,
            )
            text_x = x1 + (x2 - x1 - text_size[0]) // 2
            text_y = y1 + (y2 - y1 + text_size[1]) // 2
            cv.putText(
                pieces_image,
                piece,
                (text_x, text_y),
                cv.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 0, 0),
                4,
                cv.LINE_AA,
            )
            cv.putText(
                pieces_image,
                piece,
                (text_x, text_y),
                cv.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 255, 255),
                2,
                cv.LINE_AA,
            )
    save_image(
        os.path.join(output_path, "debug_05_piece_detection.png"),
        pieces_image,
    )

    expected_fen = EXPECTED_FENS.get(image_name)
    if expected_fen is None:
        print(f"[{image_name}] Detected FEN: {fen} (no expected FEN configured)")
    else:
        result = "CORRECT" if fen == expected_fen else "FAILED"
        print(f"[{image_name}] {result}")
        if result == "FAILED":
            print(f"Detected: {fen}")

    print(f"[{image_name}] TCP centers (a8 to h1):\n{tcp_payload}")
    print(f"[{image_name}] Debug images saved to {output_path}")
    return fen


def main():
    parser = argparse.ArgumentParser(
        description="Run board and TCP debug overlays using the production vision code."
    )
    parser.add_argument("--model", default=MODEL_PATH)
    parser.add_argument("--calib", default=CALIB_IMAGE)
    parser.add_argument("--image-dir", default=IMAGE_DIR)
    parser.add_argument("--output-dir", default=TESTS_DIR)
    parser.add_argument(
        "--image",
        action="append",
        dest="images",
        help="Image filename to process; may be supplied more than once.",
    )
    args = parser.parse_args()

    vision = imrec(args.model, calib_img_path=args.calib)
    for image_name in args.images or TEST_IMAGES:
        process_batch_image(
            image_name,
            vision,
            args.image_dir,
            args.output_dir,
        )


if __name__ == "__main__":
    main()
