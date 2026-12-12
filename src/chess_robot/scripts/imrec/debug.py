#!/usr/bin/env python3

import argparse
import glob
import os

import cv2 as cv
import numpy as np

from imrec import (
    BOARD_SIZE,
    ROBOT_MARKER_COORDS,
    imrec,
)


BASE_PATH = "/home/mates/onlab/src/chess_robot/scripts/imrec"
IMAGE_DIR = os.path.join(BASE_PATH, "testImages")
TESTS_DIR = os.path.join(BASE_PATH, "results")
MODEL_PATH = os.path.join(BASE_PATH, "chess_brain.pth")
CALIB_IMAGE = os.path.join(BASE_PATH, "latest_image", "calib_frame.png")
LATEST_IMAGE = os.path.join(BASE_PATH, "latest_image", "latest_frame.png")

EXPECTED_FENS = {
    "calib_frame_backup.png": "8/8/8/8/8/8/8/8",
    "calib_frame.png": "8/8/8/8/8/8/8/8",
    "latest_frame.png": "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR",
}
MARKER_IDS = (0, 1, 2, 3)
BOARD_CORNER_MARKER_IDS = (0, 2, 3, 1)
FILES = ["a", "b", "c", "d", "e", "f", "g", "h"]
RANKS = ["8", "7", "6", "5", "4", "3", "2", "1"]


def detect_markers(image, vision):
    corners, ids, marker_map = vision.detect_markers_map(image)
    detected_ids = [] if ids is None else ids.flatten().tolist()
    if ids is None or len(ids) < 4:
        raise RuntimeError(
            f"Expected four ArUco markers, detected {detected_ids}"
        )

    missing_ids = set(MARKER_IDS) - marker_map.keys()
    if missing_ids:
        raise RuntimeError(
            f"Missing marker IDs {sorted(missing_ids)}; "
            f"detected {sorted(marker_map)}"
        )

    return corners, ids, marker_map


def get_marker_plane_transform(marker_map):
    try:
        marker_centers = np.float32(
            [marker_map[marker_id] for marker_id in BOARD_CORNER_MARKER_IDS]
        )
    except KeyError:
        return None

    # Normalized marker quad in A8, H8, H1, A1 order.
    normalized_corners = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    return cv.getPerspectiveTransform(normalized_corners, marker_centers)


def map_board_positions(marker_map, positions):
    transform = get_marker_plane_transform(marker_map)
    if transform is None:
        return None

    positions = np.asarray([positions], dtype=np.float32)
    return cv.perspectiveTransform(positions, transform)[0]


def get_tile_centers(marker_map):
    # File markers align with a/h centers; rank markers sit one square beyond
    # the outer ranks (10x8 virtual grid).
    tile_positions = [
        [column / 7.0, (row + 1.0) / 9.0]
        for row in range(8)
        for column in range(8)
    ]
    return map_board_positions(marker_map, tile_positions)


def get_board_corners(marker_map):
    left_edge = -0.5 / 7.0
    right_edge = 1.0 + 0.5 / 7.0
    top_edge = 0.5 / 9.0
    bottom_edge = 1.0 - 0.5 / 9.0

    board_corners = [
        [left_edge, top_edge],
        [right_edge, top_edge],
        [right_edge, bottom_edge],
        [left_edge, bottom_edge],
    ]
    return map_board_positions(marker_map, board_corners)


def get_tcp_points(marker_map, vision):
    """Project current tile centers directly into robot base coordinates.

    Because the camera is fixed above the table plane, H_calib already maps
    any pixel on the table plane directly to robot (X, Y) coordinates—even
    when the board is slid or rotated.
    """
    pixel_centers = get_tile_centers(marker_map)
    if pixel_centers is None:
        return None

    return cv.perspectiveTransform(
        pixel_centers[None],
        vision.H_calib,
    )[0]


def get_marker_tcp_points(marker_map, vision):
    marker_pixels = np.float32(
        [marker_map[marker_id] for marker_id in MARKER_IDS]
    )
    projected = cv.perspectiveTransform(
        marker_pixels[None],
        vision.H_calib,
    )[0]
    return {
        marker_id: projected[index]
        for index, marker_id in enumerate(MARKER_IDS)
    }


def get_rigid_marker_model():
    measured = {
        marker_id: np.asarray(ROBOT_MARKER_COORDS[marker_id], dtype=np.float64)
        for marker_id in MARKER_IDS
    }

    file_edges = np.asarray([
        measured[2] - measured[0],
        measured[3] - measured[1],
    ])
    rank_edges = np.asarray([
        measured[1] - measured[0],
        measured[3] - measured[2],
    ])
    file_vector = np.mean(file_edges, axis=0)
    rank_vector = np.mean(rank_edges, axis=0)
    file_axis = file_vector / np.linalg.norm(file_vector)
    rank_axis = rank_vector - np.dot(rank_vector, file_axis) * file_axis
    rank_axis /= np.linalg.norm(rank_axis)
    if np.dot(rank_axis, rank_vector) < 0:
        rank_axis = -rank_axis

    width = np.mean(np.linalg.norm(file_edges, axis=1))
    height = np.mean(np.linalg.norm(rank_edges, axis=1))
    center = np.mean(list(measured.values()), axis=0)
    half_file = file_axis * width / 2
    half_rank = rank_axis * height / 2

    return {
        0: center - half_file - half_rank,
        2: center + half_file - half_rank,
        3: center + half_file + half_rank,
        1: center - half_file + half_rank,
    }


def fit_rigid_transform(source_points, measured_points):
    source_points = np.asarray(source_points, dtype=np.float64)
    measured_points = np.asarray(measured_points, dtype=np.float64)
    source_center = np.mean(source_points, axis=0)
    measured_center = np.mean(measured_points, axis=0)
    covariance = (source_points - source_center).T @ (
        measured_points - measured_center
    )
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T

    translation = measured_center - rotation @ source_center
    fitted_points = source_points @ rotation.T + translation
    residuals = np.linalg.norm(measured_points - fitted_points, axis=1)
    return rotation, translation, fitted_points, residuals


def get_rigid_tcp_centers(marker_map, vision):
    pixel_centers = get_tile_centers(marker_map)
    if pixel_centers is None:
        return None, None, None

    reference_markers = get_rigid_marker_model()
    measured_markers = get_marker_tcp_points(marker_map, vision)
    source_points = np.asarray(
        [reference_markers[marker_id] for marker_id in MARKER_IDS]
    )
    measured_points = np.asarray(
        [measured_markers[marker_id] for marker_id in MARKER_IDS]
    )
    rotation, translation, _, residuals = fit_rigid_transform(
        source_points,
        measured_points,
    )

    tile_points = []
    for row in range(8):
        for column in range(8):
            point = (
                reference_markers[0]
                + (column / 7.0)
                * (reference_markers[2] - reference_markers[0])
                + ((row + 1.0) / 9.0)
                * (reference_markers[1] - reference_markers[0])
            )
            tile_points.append(rotation @ point + translation)

    return pixel_centers, np.asarray(tile_points), residuals


def parse_tcp_payload(payload):
    if not payload:
        return None
    points = []
    for token in payload.strip().split():
        x_str, y_str = token.split(",")
        points.append([float(x_str), float(y_str)])
    return np.asarray(points, dtype=np.float32)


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


def render_tcp_overlay(
    source,
    corners,
    ids,
    marker_map,
    marker_tcp_map,
    pixel_centers,
    tcp_points,
):
    canvas = cv.aruco.drawDetectedMarkers(source.copy(), corners, ids)

    for marker_id in MARKER_IDS:
        center = marker_map[marker_id]
        x, y = int(round(center[0])), int(round(center[1]))
        robot_x, robot_y = marker_tcp_map[marker_id]
        calib_x, calib_y = ROBOT_MARKER_COORDS[marker_id]
        shift_mm = np.linalg.norm([robot_x - calib_x, robot_y - calib_y]) * 1000.0
        cv.circle(canvas, (x, y), 6, (255, 0, 255), -1)
        cv.putText(
            canvas,
            f"ID{marker_id} ({robot_x:.3f}, {robot_y:.3f}) d={shift_mm:.1f}mm",
            (x + 8, y - 8),
            cv.FONT_HERSHEY_SIMPLEX,
            0.40,
            (255, 255, 0),
            1,
            cv.LINE_AA,
        )

    shown_squares = {"a8", "h8", "a1", "h1", "e4", "d5"}
    for index, (pixel, tcp) in enumerate(zip(pixel_centers, tcp_points)):
        row, column = divmod(index, 8)
        square = f"{FILES[column]}{RANKS[row]}"
        x, y = int(round(pixel[0])), int(round(pixel[1]))
        cv.circle(canvas, (x, y), 4, (0, 0, 255), -1)
        if square not in shown_squares:
            continue

        cv.putText(
            canvas,
            f"{square}: {tcp[0]:.3f},{tcp[1]:.3f}",
            (x + 5, y - 5),
            cv.FONT_HERSHEY_SIMPLEX,
            0.38,
            (0, 255, 0),
            1,
            cv.LINE_AA,
        )

    return canvas


def process_batch_image(
    image_path,
    vision,
    output_dir,
    output_name=None,
    max_marker_residual_mm=3.0,
):
    image_name = os.path.basename(image_path)
    if output_name is None:
        output_name = os.path.splitext(image_name)[0]
    output_path = os.path.join(output_dir, output_name)
    os.makedirs(output_path, exist_ok=True)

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
    if pixel_centers is None:
        raise RuntimeError(f"[{image_name}] Could not calculate tile centers")

    projective_tcp_points = get_tcp_points(marker_map, vision)
    if projective_tcp_points is None:
        raise RuntimeError(f"[{image_name}] Could not calculate projective TCP centers")
    pixel_centers, tcp_points, residuals = get_rigid_tcp_centers(marker_map, vision)
    if tcp_points is None:
        raise RuntimeError(f"[{image_name}] Could not calculate rigid-fit TCP centers")
    if len(tcp_points) != 64:
        raise RuntimeError(
            f"[{image_name}] Expected 64 TCP centers, got {len(tcp_points)}"
        )
    if not np.all(np.isfinite(tcp_points)):
        raise RuntimeError(f"[{image_name}] Rigid fit produced non-finite TCP centers")

    marker_tcp_map = get_marker_tcp_points(marker_map, vision)
    max_shift_mm = max(
        np.linalg.norm(marker_tcp_map[m_id] - ROBOT_MARKER_COORDS[m_id]) * 1000.0
        for m_id in MARKER_IDS
    )
    print(
        f"[{image_name}] Max marker shift from calibration: {max_shift_mm:.1f} mm"
    )
    residuals_mm = residuals * 1000.0
    max_residual_mm = float(np.max(residuals_mm))
    rms_residual_mm = float(np.sqrt(np.mean(residuals_mm ** 2)))
    marker_residuals = ", ".join(
        f"ID{marker_id}: {residuals_mm[index]:.2f} mm"
        for index, marker_id in enumerate(MARKER_IDS)
    )
    print(
        f"[{image_name}] Rigid-fit marker residuals: {marker_residuals}; "
        f"max={max_residual_mm:.2f} mm, RMS={rms_residual_mm:.2f} mm"
    )
    if max_residual_mm > max_marker_residual_mm:
        print(
            f"[{image_name}] WARNING: marker residual exceeds "
            f"{max_marker_residual_mm:.2f} mm"
        )

    center_differences_mm = (
        np.linalg.norm(projective_tcp_points - tcp_points, axis=1) * 1000.0
    )
    comparison_rms_mm = float(
        np.sqrt(np.mean(center_differences_mm ** 2))
    )
    print(
        f"[{image_name}] Rigid fit vs projective centers: "
        f"max={np.max(center_differences_mm):.2f} mm, "
        f"RMS={comparison_rms_mm:.2f} mm"
    )

    # Cross-check against production vision.get_tcp_centers()
    prod_payload = vision.get_tcp_centers(source, marker_map)
    prod_points = parse_tcp_payload(prod_payload)
    if prod_points is not None and len(prod_points) == 64:
        max_diff_mm = (
            np.max(np.linalg.norm(prod_points - tcp_points, axis=1)) * 1000.0
        )
        if max_diff_mm > 0.5:
            print(
                f"[{image_name}] WARNING: imrec.get_tcp_centers() differs from "
                f"direct H_calib by {max_diff_mm:.1f} mm "
                f"(check if H_board_shift is still in imrec.py!)"
            )
        else:
            print(
                f"[{image_name}] Production get_tcp_centers() matches "
                f"direct H_calib (max diff: {max_diff_mm:.2f} mm)"
            )

    tcp_payload = " ".join(
        f"{point[0]:.5f},{point[1]:.5f}" for point in tcp_points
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
    save_image(
        os.path.join(output_path, "debug_06_tcp_centers.png"),
        render_tcp_overlay(
            source,
            corners,
            ids,
            marker_map,
            marker_tcp_map,
            pixel_centers,
            tcp_points,
        ),
    )

    board_corners = get_board_corners(marker_map)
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
        print(f"[{image_name}] Detected FEN: {fen}")
    else:
        result = "CORRECT" if fen == expected_fen else "FAILED"
        print(f"[{image_name}] {result}")
        if result == "FAILED":
            print(f"Expected: {expected_fen}")
            print(f"Detected: {fen}")

    print(f"[{image_name}] TCP centers (a8 to h1):\n{tcp_payload}")
    print(f"[{image_name}] Debug images saved to {output_path}")
    return fen


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Run calibration, latest-frame, and optional batch-image "
            "diagnostics using the production vision code."
        )
    )
    parser.add_argument("--model", default=MODEL_PATH)
    parser.add_argument("--calib", default=CALIB_IMAGE)
    parser.add_argument("--latest", default=LATEST_IMAGE)
    parser.add_argument("--image-dir", default=IMAGE_DIR)
    parser.add_argument("--output-dir", default=TESTS_DIR)
    parser.add_argument(
        "--max-marker-residual-mm",
        type=float,
        default=3.0,
        help="Warn when a fitted marker residual exceeds this value.",
    )
    parser.add_argument(
        "--image",
        action="append",
        dest="images",
        help=(
            "Additional image filename from --image-dir; may be supplied "
            "more than once."
        ),
    )
    args = parser.parse_args()

    vision = imrec(args.model, calib_img_path=args.calib)
    process_batch_image(
        args.calib,
        vision,
        args.output_dir,
        max_marker_residual_mm=args.max_marker_residual_mm,
    )

    if os.path.exists(args.latest):
        process_batch_image(
            args.latest,
            vision,
            args.output_dir,
            max_marker_residual_mm=args.max_marker_residual_mm,
        )
    else:
        print(f"[INFO] Skipping missing latest frame: {args.latest}")

    for image_path in sorted(glob.glob(os.path.join(args.image_dir, "*"))):
        if not os.path.isfile(image_path):
            continue
        process_batch_image(
            image_path,
            vision,
            args.output_dir,
            output_name=os.path.join(
                "tests",
                os.path.splitext(os.path.basename(image_path))[0],
            ),
            max_marker_residual_mm=args.max_marker_residual_mm,
        )

    for image_name in args.images or []:
        image_path = os.path.join(args.image_dir, image_name)
        process_batch_image(
            image_path,
            vision,
            args.output_dir,
            output_name=os.path.join(
                "tests",
                os.path.splitext(image_name)[0],
            ),
            max_marker_residual_mm=args.max_marker_residual_mm,
        )


if __name__ == "__main__":
    main()