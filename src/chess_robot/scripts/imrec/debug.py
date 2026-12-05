#!/usr/bin/env python3

import os
import torch
import torch.nn as nn
import cv2 as cv
import numpy as np
from torchvision import transforms, models
from PIL import Image

# --- CONFIGURATION ---
BASE_PATH = "/home/mates/onlab/src/chess_robot/scripts/imrec"
IMAGE_DIR = os.path.join(BASE_PATH, "testImages")
TESTS_DIR = os.path.join(BASE_PATH, "results")
MODEL_PATH = os.path.join(BASE_PATH, "chess_brain.pth")

TEST_IMAGES = ["latest_frame.png"]

EXPECTED_FENS = {
    "test1.png": "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR",        
    "test2.png": "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR",        
    "test3.png": "rnbqkbnr/pppp1ppp/8/4p3/4P3/8/PPPP1PPP/RNBQKBNR",      
    "test4.png": "rnbqkbnr/pppp1ppp/8/4p3/3PP3/8/PPP2PPP/RNBQKBNR",
    "test5.png": "8/8/rnbqkbnr/pppppppp/PPPPPPPP/RNBQKBNR/8/8",
    "test6.png": "2b1k1n1/rn1q1b1r/p1p1p2P/1pp2pp1/1PPPP1Pp/P2K1P2/R1B2B1R/1N2Q1N1",
    "test7.png": "4k3/rnbq1bnr/p3p3/1ppp1ppP/1PPPPPPp/P2K4/RNB2BNR/4Q3" 
}

ROBOT_MARKER_COORDS = np.float32([
    [ 0.1299, -0.0928],  # ArUco 0
    [-0.1741, -0.0979],  # ArUco 1
    [ 0.1299, -0.3378],  # ArUco 2
    [-0.1741, -0.3429]   # ArUco 3
])

class ChessResNet(nn.Module):
    def __init__(self, num_classes=13):
        super(ChessResNet, self).__init__()
        self.model = models.resnet18()
        self.model.fc = nn.Linear(self.model.fc.in_features, num_classes)
    def forward(self, x):
        return self.model(x)

# --- THE GEOMETRIC DEFINITIONS (MATCHING IMREC) ---

def calculate_tcp_centers(corners, ids):
    """
    Computes all 64 tile centers using homography from physical robot coordinates,
    exactly matching the logic in imrec.py's get_tcp_centers.
    Returns: (payload_string, pixel_centers) or (None, None) if verification fails.
    """
    marker_map = {ids[i][0]: np.mean(corners[i][0], axis=0) for i in range(len(ids))}
    try:
        m0, m1, m2, m3 = marker_map[0], marker_map[1], marker_map[2], marker_map[3]
    except KeyError:
        return None, None

    pixel_markers = np.float32([m0, m1, m2, m3])
    H_matrix, _ = cv.findHomography(pixel_markers, ROBOT_MARKER_COORDS)

    tile_centers_pixel = []
    for r in range(8):
        r_logical = 7.0 - r
        for c in range(8):
            f_logical = float(c)
            
            u = (r_logical + 1.0) / 9.0
            v = f_logical / 7.0
            
            a_rail_pt = m1 + u * (m0 - m1)
            h_rail_pt = m3 + u * (m2 - m3)
            pixel_pt = a_rail_pt + v * (h_rail_pt - a_rail_pt)
            tile_centers_pixel.append(pixel_pt)
            
    pts_array = np.array([tile_centers_pixel], dtype="float32")
    tcp_pts = cv.perspectiveTransform(pts_array, H_matrix)[0]
    
    payload = " ".join([f"{pt[0]:.5f},{pt[1]:.5f}" for pt in tcp_pts])
    return payload, tile_centers_pixel

def get_board_corners_algebraic(corners, ids):
    """Uses the Rail & Bridge method to find the 8x8 board corners"""
    marker_map = {ids[i][0]: np.mean(corners[i][0], axis=0) for i in range(len(ids))}
    try:
        m0, m1, m2, m3 = marker_map[0], marker_map[1], marker_map[2], marker_map[3]
    except KeyError: return None

    def get_pt(r, f):
        u = (r + 1.0) / 9.0
        v = f / 7.0
        a_rail_pt = m1 + u * (m0 - m1)
        h_rail_pt = m3 + u * (m2 - m3)
        return a_rail_pt + v * (h_rail_pt - a_rail_pt)

    return np.float32([
        get_pt(7.5, -0.5),
        get_pt(7.5, 7.5),
        get_pt(-0.5, 7.5),
        get_pt(-0.5, -0.5)
    ])

# --- UTILITIES ---
def generate_fen(matrix):
    fen_rows = []
    for row in matrix:
        empty_count = 0
        fen_row = ""
        for piece in row:
            if piece == 'empty': empty_count += 1
            else:
                if empty_count > 0:
                    fen_row += str(empty_count)
                    empty_count = 0
                fen_row += piece
        if empty_count > 0: fen_row += str(empty_count)
        fen_rows.append(fen_row)
    return "/".join(fen_rows)

def fen_to_matrix(fen_string):
    rows = fen_string.split('/')
    matrix = []
    for row in rows:
        matrix_row = []
        for char in row:
            if char.isdigit(): matrix_row.extend(['empty'] * int(char))
            else: matrix_row.append(char)
        matrix.append(matrix_row)
    return matrix

# --- PROCESSING ENGINE ---
def process_batch_image(img_name, model, classes, device, transform):
    img_id = os.path.splitext(img_name)[0]
    out_path = os.path.join(TESTS_DIR, img_id)
    os.makedirs(out_path, exist_ok=True)
    
    image_path = os.path.join(IMAGE_DIR, img_name)
    print(f"\n[{img_name}] Starting processing")
    print(f"[{img_name}] Image path: {image_path}")
    src = cv.imread(image_path)
    if src is None:
        print(f"[{img_name}] ERROR: OpenCV could not read image")
        return
    print(f"[{img_name}] Image loaded: {src.shape[1]}x{src.shape[0]}")

    # 1. ARUCO DETECTION
    try:
        aruco_dict = cv.aruco.Dictionary_get(cv.aruco.DICT_4X4_50)
        aruco_params = cv.aruco.DetectorParameters_create()
    except AttributeError as exc:
        print(f"[{img_name}] ERROR: OpenCV ArUco API is unavailable: {exc}")
        return
    corners, ids, _ = cv.aruco.detectMarkers(src, aruco_dict, parameters=aruco_params)

    if ids is None or len(ids) < 4:
        detected_ids = [] if ids is None else ids.flatten().tolist()
        print(
            f"[{img_name}] ERROR: Missing markers; "
            f"detected IDs: {detected_ids}, expected at least 4"
        )
        return
    print(f"[{img_name}] ArUco markers detected: {ids.flatten().tolist()}")

    aruco_debug = cv.aruco.drawDetectedMarkers(src.copy(), corners, ids)
    aruco_path = os.path.join(out_path, "debug_01_aruco.png")
    if not cv.imwrite(aruco_path, aruco_debug):
        print(f"[{img_name}] ERROR: Could not write {aruco_path}")

    # 2. RUN GEOMETRIC UTILITY DEF (TCP Centers)
    payload, pixel_centers = calculate_tcp_centers(corners, ids)
    if payload is None:
        print(
            f"[{img_name}] ERROR: Required marker IDs 0, 1, 2, and 3 "
            "were not all detected"
        )
        return
    print(f"[{img_name}] TCP centers calculated")

    centers_debug = src.copy()
    for pt in pixel_centers:
        cv.circle(centers_debug, (int(pt[0]), int(pt[1])), 4, (0, 0, 255), -1)
    centers_path = os.path.join(out_path, "debug_02_centers.png")
    if not cv.imwrite(centers_path, centers_debug):
        print(f"[{img_name}] ERROR: Could not write {centers_path}")

    # 3. ALGEBRAIC WARP
    rect = get_board_corners_algebraic(corners, ids)
    if rect is None:
        print(f"[{img_name}] ERROR: Could not calculate board corners")
        return
    M = cv.getPerspectiveTransform(rect, np.float32([[0,0], [900,0], [900,900], [0,900]]))
    warped = cv.warpPerspective(src, M, (900, 900))

    warped_path = os.path.join(out_path, "debug_03_warped.png")
    if not cv.imwrite(warped_path, warped):
        print(f"[{img_name}] ERROR: Could not write {warped_path}")

    # 4. GRID OVERLAY
    grid_pts = np.linspace(0, 900, 9).astype(int)
    grid_viz = warped.copy()
    for pt in grid_pts:
        cv.line(grid_viz, (pt, 0), (pt, 900), (255, 0, 0), 2)
        cv.line(grid_viz, (0, pt), (900, pt), (255, 0, 0), 2)
    grid_path = os.path.join(out_path, "debug_04_grid.png")
    if not cv.imwrite(grid_path, grid_viz):
        print(f"[{img_name}] ERROR: Could not write {grid_path}")

    # 5. CNN INFERENCE LOOP 
    board_matrix = []
    expected_matrix = fen_to_matrix(EXPECTED_FENS[img_name]) if img_name in EXPECTED_FENS else None

    for r in range(8):
        row_pieces = []
        for c in range(8):
            y1, y2 = grid_pts[r], grid_pts[r+1]
            x1, x2 = grid_pts[c], grid_pts[c+1]
            
            tile = cv.bilateralFilter(warped[y1:y2, x1:x2], d=9, sigmaColor=75, sigmaSpace=75)
            pil_img = Image.fromarray(cv.cvtColor(tile, cv.COLOR_BGR2RGB))
            input_tensor = transform(pil_img).unsqueeze(0).to(device)
            
            with torch.no_grad():
                logits = model(input_tensor)
                probs = torch.softmax(logits, dim=1)[0]
                _, idxs = torch.topk(probs, 1)
                final_label = classes[idxs[0].item()]
                row_pieces.append(final_label)

        board_matrix.append(row_pieces)
    print(f"[{img_name}] CNN inference completed")

    # 6. DETECTED PIECES OVERLAY
    pieces_debug = warped.copy()
    for r, row_pieces in enumerate(board_matrix):
        for c, piece in enumerate(row_pieces):
            if piece == "empty":
                continue

            x1, x2 = grid_pts[c], grid_pts[c + 1]
            y1, y2 = grid_pts[r], grid_pts[r + 1]
            cv.rectangle(pieces_debug, (x1, y1), (x2, y2), (0, 255, 0), 3)

            text = str(piece)
            text_size, _ = cv.getTextSize(
                text, cv.FONT_HERSHEY_SIMPLEX, 2.0, 4
            )
            text_x = x1 + (x2 - x1 - text_size[0]) // 2
            text_y = y1 + (y2 - y1 + text_size[1]) // 2
            cv.putText(
                pieces_debug,
                text,
                (text_x, text_y),
                cv.FONT_HERSHEY_SIMPLEX,
                2.0,
                (0, 0, 0),
                8,
                cv.LINE_AA,
            )
            cv.putText(
                pieces_debug,
                text,
                (text_x, text_y),
                cv.FONT_HERSHEY_SIMPLEX,
                2.0,
                (0, 255, 255),
                4,
                cv.LINE_AA,
            )

    pieces_path = os.path.join(out_path, "debug_05_piece_detection.png")
    if not cv.imwrite(pieces_path, pieces_debug):
        print(f"[{img_name}] ERROR: Could not write {pieces_path}")

    # --- LOGGING ---
    final_fen = generate_fen(board_matrix)
    is_correct = (img_name in EXPECTED_FENS and final_fen == EXPECTED_FENS[img_name])
    print(f"[{img_name}]: {'CORRECT' if is_correct else 'FAILED'}")
    if not is_correct:
        print(f"   Detected: {final_fen}")
        
    print("\n--- GEOMETRIC SYSTEM CALIBRATION DATA ---")
    print(f"TCP Centers Payload (A8 -> H1):\n{payload[:120]}... [TRUNCATED]")
    print("-----------------------------------------\n")

if __name__ == "__main__":
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Using device: {device}")
    print(f"Loading model: {MODEL_PATH}")
    checkpoint = torch.load(MODEL_PATH, map_location=device)
    print("Model checkpoint loaded")
    classes = checkpoint['classes']
    print(f"Loaded classes: {classes}")
    model = ChessResNet(num_classes=len(classes)).to(device)
    model.load_state_dict(checkpoint['model_state'])
    model.eval()
    print("Model weights loaded and evaluation mode enabled")
    
    tf = transforms.Compose([
        transforms.Resize((64, 64)),
        transforms.ToTensor(),
        transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225])
    ])
    
    print(f"Processing {len(TEST_IMAGES)} configured images")
    for img in TEST_IMAGES:
        process_batch_image(img, model, classes, device, tf)