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

ROBOT_MARKER_COORDS = np.float32([
    [ 0.1299, -0.0928],  # ArUco 0
    [-0.1741, -0.0979],  # ArUco 1
    [ 0.1299, -0.3378],  # ArUco 2
    [-0.1741, -0.3429]   # ArUco 3
])

FILES = ["a", "b", "c", "d", "e", "f", "g", "h"]
RANKS = ["8", "7", "6", "5", "4", "3", "2", "1"]


def get_aruco_detector():
    if hasattr(cv.aruco, "ArucoDetector"):
        aruco_dict = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50)
        aruco_params = cv.aruco.DetectorParameters()
        detector = cv.aruco.ArucoDetector(aruco_dict, aruco_params)
        return lambda img: detector.detectMarkers(img)

    aruco_dict = cv.aruco.Dictionary_get(cv.aruco.DICT_4X4_50)
    aruco_params = cv.aruco.DetectorParameters_create()
    return lambda img: cv.aruco.detectMarkers(img, aruco_dict, parameters=aruco_params)


def detect_four_markers(img, detect_fn, label="image"):
    corners, ids, _ = detect_fn(img)
    if ids is None or len(ids) < 4:
        detected = [] if ids is None else ids.flatten().tolist()
        raise RuntimeError(
            f"[{label}] Expected at least 4 ArUco markers, got: {detected}"
        )

    marker_map = {
        int(ids[i][0]): np.mean(corners[i][0], axis=0) for i in range(len(ids))
    }
    try:
        m0, m1, m2, m3 = marker_map[0], marker_map[1], marker_map[2], marker_map[3]
    except KeyError as exc:
        raise RuntimeError(
            f"[{label}] Missing required ArUco marker ID {exc}; "
            f"detected: {sorted(marker_map.keys())}"
        ) from exc

    return corners, ids, marker_map, (m0, m1, m2, m3)


def compute_calibration_homography(calib_img, detect_fn, robot_marker_coords=ROBOT_MARKER_COORDS):
    _, _, _, (m0, m1, m2, m3) = detect_four_markers(calib_img, detect_fn, label="calib")
    calib_pixels = np.float32([m0, m1, m2, m3])
    h_matrix, _ = cv.findHomography(calib_pixels, robot_marker_coords)
    if h_matrix is None:
        raise RuntimeError("[calib] cv.findHomography failed")
    return h_matrix


def compute_centers_and_tcp(img, h_matrix, detect_fn, label="frame"):
    corners, ids, marker_map, (m0, m1, m2, m3) = detect_four_markers(
        img, detect_fn, label=label
    )

    tile_centers_px = []
    square_names = []
    for r in range(8):
        r_logical = 7.0 - r
        for c in range(8):
            f_logical = float(c)
            u = (r_logical + 1.5) / 9.0
            v = f_logical / 7.0

            a_rail_pt = m1 + u * (m0 - m1)
            h_rail_pt = m3 + u * (m2 - m3)
            pixel_pt = a_rail_pt + v * (h_rail_pt - a_rail_pt)

            tile_centers_px.append(pixel_pt)
            square_names.append(f"{FILES[c]}{RANKS[r]}")

    pts_array = np.array([tile_centers_px], dtype=np.float32)
    tcp_pts = cv.perspectiveTransform(pts_array, h_matrix)[0]
    payload = " ".join([f"{pt[0]:.5f},{pt[1]:.5f}" for pt in tcp_pts])

    return {
        "corners": corners,
        "ids": ids,
        "marker_map": marker_map,
        "square_names": square_names,
        "pixel_centers": np.array(tile_centers_px, dtype=np.float32),
        "tcp_pts": tcp_pts,
        "payload": payload,
    }


def render_tcp_overlay(img, data):
    canvas = cv.aruco.drawDetectedMarkers(img.copy(), data["corners"], data["ids"])

    for marker_id, center_px in data["marker_map"].items():
        mx, my = int(round(center_px[0])), int(round(center_px[1]))
        rx, ry = ROBOT_MARKER_COORDS[marker_id]
        label = f"ID{marker_id} ({rx:.3f}, {ry:.3f})"
        cv.circle(canvas, (mx, my), 6, (255, 0, 255), -1)
        cv.putText(
            canvas,
            label,
            (mx + 8, my - 8),
            cv.FONT_HERSHEY_SIMPLEX,
            0.42,
            (0, 0, 0),
            2,
            cv.LINE_AA,
        )
        cv.putText(
            canvas,
            label,
            (mx + 8, my - 8),
            cv.FONT_HERSHEY_SIMPLEX,
            0.42,
            (255, 255, 0),
            1,
            cv.LINE_AA,
        )

    for name, px, tcp in zip(
        data["square_names"], data["pixel_centers"], data["tcp_pts"]
    ):
        u, v = int(round(px[0])), int(round(px[1]))
        cv.circle(canvas, (u, v), 4, (0, 0, 255), -1)

        if name in {"a8", "h8", "a1", "h1", "e4", "d5"}:
            txt = f"{name}: {tcp[0]:.3f},{tcp[1]:.3f}"
            cv.putText(
                canvas,
                txt,
                (u + 5, v - 5),
                cv.FONT_HERSHEY_SIMPLEX,
                0.38,
                (0, 0, 0),
                2,
                cv.LINE_AA,
            )
            cv.putText(
                canvas,
                txt,
                (u + 5, v - 5),
                cv.FONT_HERSHEY_SIMPLEX,
                0.38,
                (0, 255, 0),
                1,
                cv.LINE_AA,
            )

    return canvas


def run_on_image(tag, img_path, out_path, h_matrix, detect_fn):
    img = cv.imread(img_path)
    if img is None:
        print(f"[{tag}] Could not read image: {img_path}")
        return None

    data = compute_centers_and_tcp(img, h_matrix, detect_fn, label=tag)
    overlay = render_tcp_overlay(img, data)

    out_dir = os.path.dirname(out_path)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    if not cv.imwrite(out_path, overlay):
        raise RuntimeError(f"[{tag}] Failed to write output image: {out_path}")

    print(f"\n=== [{tag}] ===")
    print(f"Source  : {img_path}")
    print(f"Overlay : {out_path}")
    print(
        f"a8 (idx 0)  -> px=({data['pixel_centers'][0][0]:.1f}, {data['pixel_centers'][0][1]:.1f}), "
        f"tcp=({data['tcp_pts'][0][0]:.5f}, {data['tcp_pts'][0][1]:.5f})"
    )
    print(
        f"h1 (idx 63) -> px=({data['pixel_centers'][63][0]:.1f}, {data['pixel_centers'][63][1]:.1f}), "
        f"tcp=({data['tcp_pts'][63][0]:.5f}, {data['tcp_pts'][63][1]:.5f})"
    )
    print(f"Payload :\n{data['payload']}")
    return data


def main():
    parser = argparse.ArgumentParser(
        description="Compute tile centers and TCP coords on calib_frame and latest_frame."
    )
    parser.add_argument("--calib", default=DEFAULT_CALIB_IMG, help="Path to calib_frame.png")
    parser.add_argument("--latest", default=DEFAULT_LATEST_IMG, help="Path to latest_frame.png")
    parser.add_argument("--calib-out", default=DEFAULT_CALIB_OUT, help="Output path for calib overlay")
    parser.add_argument("--latest-out", default=DEFAULT_LATEST_OUT, help="Output path for latest overlay")
    args = parser.parse_args()

    calib_img = cv.imread(args.calib)
    if calib_img is None:
        raise FileNotFoundError(f"Could not read calibration image: {args.calib}")

    detect_fn = get_aruco_detector()
    h_matrix = compute_calibration_homography(calib_img, detect_fn)

    run_on_image("CALIB", args.calib, args.calib_out, h_matrix, detect_fn)
    run_on_image("LATEST", args.latest, args.latest_out, h_matrix, detect_fn)


if __name__ == "__main__":
    main()