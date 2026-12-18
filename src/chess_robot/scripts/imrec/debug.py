#!/usr/bin/env python3

import os

import cv2 as cv
import numpy as np
import torch
from PIL import Image

from imrec import BOARD_SIZE, CORNER_IDS, generate_fen, imrec, map_board_positions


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
IMAGE_EXTENSIONS = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}


def save_image(path, image):
    if not cv.imwrite(path, image):
        raise RuntimeError(f"Could not write debug image: {path}")


def classify_board_with_confidences(vision, warped, grid):
    board = []
    piece_detections = []
    with torch.no_grad():
        for r in range(8):
            row_pieces = []
            for c in range(8):
                tile = cv.bilateralFilter(
                    warped[grid[r]:grid[r + 1], grid[c]:grid[c + 1]],
                    9,
                    75,
                    75,
                )
                pil_img = Image.fromarray(cv.cvtColor(tile, cv.COLOR_BGR2RGB))
                tensor = vision.transform(pil_img).unsqueeze(0).to(vision.device)
                probabilities = torch.softmax(vision.model(tensor), dim=1)[0]
                top_indices = torch.topk(probabilities, k=2).indices.tolist()
                piece = vision.classes[top_indices[0]]
                row_pieces.append(piece)
                if piece != "empty":
                    square = f"{'abcdefgh'[c]}{'87654321'[r]}"
                    piece_detections.append(
                        (
                            square,
                            piece,
                            float(probabilities[top_indices[0]].item()),
                            vision.classes[top_indices[1]],
                            float(probabilities[top_indices[1]].item()),
                        )
                    )
            board.append(row_pieces)

    return generate_fen(board), piece_detections


def draw_marker_square(image, corners, ids, marker_map):
    annotated = cv.aruco.drawDetectedMarkers(image.copy(), corners, ids)
    points = np.float32([marker_map[marker_id] for marker_id in CORNER_IDS])
    polygon = np.round(points).astype(np.int32)
    cv.polylines(annotated, [polygon], True, (0, 255, 255), 2, cv.LINE_AA)

    center = points.mean(axis=0)
    angles = {}
    for index, marker_id in enumerate(CORNER_IDS):
        point = points[index]
        to_previous = points[index - 1] - point
        to_next = points[(index + 1) % len(points)] - point
        cosine = np.dot(to_previous, to_next) / (
            np.linalg.norm(to_previous) * np.linalg.norm(to_next)
        )
        angle = float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))
        angles[marker_id] = angle

        label_point = point + 0.3 * (center - point)
        label = f"{angle:.1f} deg"
        origin = tuple(np.round(label_point).astype(int))
        cv.putText(
            annotated, label, origin, cv.FONT_HERSHEY_SIMPLEX, 0.55,
            (0, 0, 0), 3, cv.LINE_AA,
        )
        cv.putText(
            annotated, label, origin, cv.FONT_HERSHEY_SIMPLEX, 0.55,
            (0, 255, 255), 1, cv.LINE_AA,
        )

    return annotated, angles


def draw_piece_analysis(warped, grid, piece_detections):
    scale = 2
    board_image = cv.resize(
        warped,
        (warped.shape[1] * scale, warped.shape[0] * scale),
        interpolation=cv.INTER_CUBIC,
    )
    image = board_image

    for square, piece, confidence, second_piece, second_confidence in piece_detections:
        column = ord(square[0]) - ord("a")
        row = 8 - int(square[1])
        x1, x2 = (grid[column:column + 2] * scale).astype(int)
        y1, y2 = (grid[row:row + 2] * scale).astype(int)
        confidence = float(np.clip(confidence, 0.0, 1.0))
        color = (0, round(210 * confidence), round(210 * (1.0 - confidence)))
        labels = (
            square,
            f"1: {piece} {confidence:.1%}",
            f"2: {second_piece} {second_confidence:.1%}",
        )
        font_scale = 0.42
        thickness = 1
        text_sizes = [
            cv.getTextSize(label, cv.FONT_HERSHEY_SIMPLEX, font_scale, thickness)
            for label in labels
        ]
        text_width = max(size[0][0] for size in text_sizes)
        badge_x = x1 + 4
        badge_y = y1 + 4
        line_height = max(size[0][1] + size[1] for size in text_sizes)
        cv.rectangle(
            image,
            (badge_x, badge_y),
            (badge_x + text_width + 8, badge_y + line_height * 3 + 8),
            color,
            cv.FILLED,
        )
        for index, (label, (size, baseline)) in enumerate(zip(labels, text_sizes)):
            cv.putText(
                image,
                label,
                (badge_x + 4, badge_y + 4 + line_height * (index + 1) - baseline),
                cv.FONT_HERSHEY_SIMPLEX,
                font_scale,
                (255, 255, 255),
                thickness,
                cv.LINE_AA,
            )
        cv.rectangle(image, (x1, y1), (x2, y2), color, 2)
        piece_size, _ = cv.getTextSize(
            piece, cv.FONT_HERSHEY_SIMPLEX, 1.0, 2
        )
        piece_x = x1 + (x2 - x1 - piece_size[0]) // 2
        piece_y = y1 + (y2 - y1 + piece_size[1]) // 2
        cv.putText(
            image, piece, (piece_x, piece_y), cv.FONT_HERSHEY_SIMPLEX, 1.0,
            (0, 0, 0), 5, cv.LINE_AA,
        )
        cv.putText(
            image, piece, (piece_x, piece_y), cv.FONT_HERSHEY_SIMPLEX, 1.0,
            (0, 255, 255), 2, cv.LINE_AA,
        )

    return image


def process_image(name, vision, image_dir, output_dir):
    path = os.path.join(image_dir, name)
    image = cv.imread(path)
    if image is None:
        raise FileNotFoundError(f"Could not read test image: {path}")

    corners, ids, marker_map = vision.detect_markers_map(image)
    if ids is None or any(marker_id not in marker_map for marker_id in CORNER_IDS):
        raise RuntimeError(f"Missing board markers in {name}")

    output_path = os.path.join(output_dir, f"test_{os.path.splitext(name)[0]}")
    os.makedirs(output_path, exist_ok=True)


    marker_image, marker_angles = draw_marker_square(
        image, corners, ids, marker_map
    )
    save_image(os.path.join(output_path, "debug_01_aruco.png"), marker_image)
    print(f"\n[{name}] Interior angles between neighboring corner markers:")
    for marker_id in CORNER_IDS:
        print(f"  Marker {marker_id}: {marker_angles[marker_id]:.1f} deg")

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

    grid = np.linspace(0, BOARD_SIZE, 9).astype(int)
    fen, piece_detections = classify_board_with_confidences(vision, warped, grid)
    grid_image = warped.copy()
    for point in grid:
        cv.line(grid_image, (point, 0), (point, BOARD_SIZE), (255, 0, 0), 2)
        cv.line(grid_image, (0, point), (BOARD_SIZE, point), (255, 0, 0), 2)
    save_image(os.path.join(output_path, "debug_03_grid.png"), grid_image)
    analysis_image_path = os.path.join(
        output_path, "debug_04_piece_analysis.png"
    )
    save_image(
        analysis_image_path,
        draw_piece_analysis(warped, grid, piece_detections),
    )

    print(f"\n[{name}] FEN: {fen}")
    if piece_detections:
        print(f"[{name}] Highest and second highest class confidence per piece:")
        for square, piece, confidence, second_piece, second_confidence in piece_detections:
            print(
                f"  {square}: 1st {piece} {confidence:.1%}, "
                f"2nd {second_piece} {second_confidence:.1%}"
            )
    else:
        print(f"[{name}] No piece detections.")
    print(f"[{name}] Piece analysis image: {analysis_image_path}")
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
