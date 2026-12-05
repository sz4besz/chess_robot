#!/usr/bin/env python3

import argparse
import os

import cv2 as cv
import numpy as np


LATEST_IMAGE_DIR = "/home/mates/onlab/src/chess_robot/scripts/imrec/latest_image"
DEFAULT_CALIB_IMG = os.path.join(LATEST_IMAGE_DIR, "calib_frame.png")
DEFAULT_LATEST_IMG = os.path.join(LATEST_IMAGE_DIR, "latest_frame.png")
DEFAULT_CALIB_OUT = os.path.join(LATEST_IMAGE_DIR, "calib_tcp_overlay.png")
DEFAULT_LATEST_OUT = os.path.join(LATEST_IMAGE_DIR, "latest_tcp_overlay.png")

ROBOT_MARKER_COORDS = np.float32(
    [
        [0.1299, -0.0928],
        [-0.1741, -0.0979],
        [0.1299, -0.3378],
        [-0.1741, -0.3429],
    ]
)
FILES = ["a", "b", "c", "d", "e", "f", "g", "h"]
RANKS = ["8", "7", "6", "5", "4", "3", "2", "1"]


def get_aruco_detector():
    if hasattr(cv.aruco, "ArucoDetector"):
        aruco_dict = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50)
        detector = cv.aruco.ArucoDetector(
            aruco_dict,
            cv.aruco.DetectorParameters(),
        )
        return detector.detectMarkers

    aruco_dict = cv.aruco.Dictionary_get(cv.aruco.DICT_4X4_50)
    aruco_params = cv.aruco.DetectorParameters_create()
    return lambda image: cv.aruco.detectMarkers(
        image,
        aruco_dict,
        parameters=aruco_params,
    )


def get_marker_centers(image, detect_markers, label):
    corners, ids, _ = detect_markers(image)
    detected_ids = [] if ids is None else ids.flatten().tolist()
    if ids is None or len(ids) < 4:
        raise RuntimeError(
            f"[{label}] Expected four ArUco markers, detected {detected_ids}"
        )

    marker_map = {
        int(ids[index][0]): np.mean(corners[index][0], axis=0)
        for index in range(len(ids))
    }
    missing_ids = set(range(4)) - marker_map.keys()
    if missing_ids:
        raise RuntimeError(
            f"[{label}] Missing ArUco marker IDs {sorted(missing_ids)}; "
            f"detected {sorted(marker_map)}"
        )

    return corners, ids, marker_map


def get_calibration_transform(calib_image, detect_markers):
    _, _, marker_map = get_marker_centers(
        calib_image,
        detect_markers,
        "calib",
    )
    calib_pixels = np.float32([marker_map[index] for index in range(4)])
    H_calib, _ = cv.findHomography(calib_pixels, ROBOT_MARKER_COORDS)
    if H_calib is None:
        raise RuntimeError("[calib] Could not calculate calibration homography")

    return calib_pixels, H_calib


def get_tcp_points(image, calib_pixels, H_calib, detect_markers, label):
    corners, ids, marker_map = get_marker_centers(
        image,
        detect_markers,
        label,
    )
    current_pixels = np.float32([marker_map[index] for index in range(4)])
    H_board_shift, _ = cv.findHomography(current_pixels, calib_pixels)
    if H_board_shift is None:
        raise RuntimeError(f"[{label}] Could not calculate board-shift homography")

    # Map current pixels through calibration space into robot coordinates.
    H_active = H_calib @ H_board_shift
    tile_centers = []
    square_names = []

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
            square_names.append(f"{FILES[column]}{RANKS[row]}")

    pixel_centers = np.asarray(tile_centers, dtype=np.float32)
    tcp_points = cv.perspectiveTransform(
        pixel_centers[None],
        H_active,
    )[0]
    payload = " ".join(
        f"{point[0]:.5f},{point[1]:.5f}" for point in tcp_points
    )

    return {
        "corners": corners,
        "ids": ids,
        "marker_map": marker_map,
        "square_names": square_names,
        "pixel_centers": pixel_centers,
        "tcp_points": tcp_points,
        "payload": payload,
    }


def render_tcp_overlay(image, data):
    canvas = cv.aruco.drawDetectedMarkers(
        image.copy(),
        data["corners"],
        data["ids"],
    )

    for marker_id, center in data["marker_map"].items():
        x, y = int(round(center[0])), int(round(center[1]))
        robot_x, robot_y = ROBOT_MARKER_COORDS[marker_id]
        label = f"ID{marker_id} ({robot_x:.3f}, {robot_y:.3f})"
        cv.circle(canvas, (x, y), 6, (255, 0, 255), -1)
        cv.putText(
            canvas,
            label,
            (x + 8, y - 8),
            cv.FONT_HERSHEY_SIMPLEX,
            0.42,
            (255, 255, 0),
            1,
            cv.LINE_AA,
        )

    shown_squares = {"a8", "h8", "a1", "h1", "e4", "d5"}
    for name, pixel, tcp in zip(
        data["square_names"],
        data["pixel_centers"],
        data["tcp_points"],
    ):
        x, y = int(round(pixel[0])), int(round(pixel[1]))
        cv.circle(canvas, (x, y), 4, (0, 0, 255), -1)
        if name not in shown_squares:
            continue

        cv.putText(
            canvas,
            f"{name}: {tcp[0]:.3f},{tcp[1]:.3f}",
            (x + 5, y - 5),
            cv.FONT_HERSHEY_SIMPLEX,
            0.38,
            (0, 255, 0),
            1,
            cv.LINE_AA,
        )

    return canvas


def run_on_image(label, image_path, output_path, calib_pixels, H_calib, detect_markers):
    image = cv.imread(image_path)
    if image is None:
        raise FileNotFoundError(f"[{label}] Could not read image: {image_path}")

    data = get_tcp_points(
        image,
        calib_pixels,
        H_calib,
        detect_markers,
        label,
    )
    overlay = render_tcp_overlay(image, data)
    output_dir = os.path.dirname(output_path)
    if output_dir:
        os.makedirs(output_dir, exist_ok=True)
    if not cv.imwrite(output_path, overlay):
        raise RuntimeError(f"[{label}] Could not write overlay: {output_path}")

    print(f"\n=== [{label}] ===")
    print(f"Source  : {image_path}")
    print(f"Overlay : {output_path}")
    print(f"Resolution: {image.shape[1]}x{image.shape[0]}")
    print(f"Payload :\n{data['payload']}")
    return data


def main():
    parser = argparse.ArgumentParser(
        description="Check calibrated TCP centers on the calibration and latest frames."
    )
    parser.add_argument("--calib", default=DEFAULT_CALIB_IMG)
    parser.add_argument("--latest", default=DEFAULT_LATEST_IMG)
    parser.add_argument("--calib-out", default=DEFAULT_CALIB_OUT)
    parser.add_argument("--latest-out", default=DEFAULT_LATEST_OUT)
    args = parser.parse_args()

    calib_image = cv.imread(args.calib)
    if calib_image is None:
        raise FileNotFoundError(
            f"Could not read calibration image: {args.calib}"
        )

    detect_markers = get_aruco_detector()
    calib_pixels, H_calib = get_calibration_transform(
        calib_image,
        detect_markers,
    )
    run_on_image(
        "CALIB",
        args.calib,
        args.calib_out,
        calib_pixels,
        H_calib,
        detect_markers,
    )
    run_on_image(
        "LATEST",
        args.latest,
        args.latest_out,
        calib_pixels,
        H_calib,
        detect_markers,
    )


if __name__ == "__main__":
    main()
