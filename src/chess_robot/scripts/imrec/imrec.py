import cv2 as cv
import numpy as np
import torch
import torch.nn as nn
from PIL import Image
from torchvision import models, transforms

# ArUco marker positions in robot base coords (IDs 0, 1, 2, 3)
ROBOT_MARKER_COORDS = np.float32([
    [ 0.18434, -0.25986 ], # 0
    [-0.12082, -0.26374 ], # 1
    [ 0.18703, -0.49598 ], # 2
    [-0.11709, -0.50053 ], # 3
])
TILE_SIZE = 64
BOARD_SIZE = TILE_SIZE * 8
CORNER_IDS = (0, 2, 3, 1)  # A8, H8, H1, A1 order


class ChessResNet(nn.Module):
    def __init__(self, num_classes=13):
        super().__init__()
        self.model = models.resnet18()
        self.model.fc = nn.Linear(self.model.fc.in_features, num_classes)

    def forward(self, x):
        return self.model(x)


def get_marker_map(corners, ids):
    if ids is None:
        return {}
    return {int(ids[i][0]): np.mean(corners[i][0], axis=0) for i in range(len(ids))}


def map_board_positions(marker_map, positions):
    try:
        marker_pts = np.float32([marker_map[i] for i in CORNER_IDS])
    except KeyError:
        return None
    unit_quad = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    M = cv.getPerspectiveTransform(unit_quad, marker_pts)
    return cv.perspectiveTransform(np.asarray([positions], dtype=np.float32), M)[0]


def generate_fen(matrix):
    rows = []
    for row in matrix:
        empty, s = 0, ""
        for piece in row:
            if piece == "empty":
                empty += 1
            else:
                if empty:
                    s += str(empty)
                    empty = 0
                s += piece
        if empty:
            s += str(empty)
        rows.append(s)
    return "/".join(rows)


def create_aruco_detector():
    aruco = cv.aruco
    aruco_dict = (
        aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        if hasattr(aruco, "getPredefinedDictionary")
        else aruco.Dictionary_get(aruco.DICT_4X4_50)
    )
    params = (
        aruco.DetectorParameters()
        if hasattr(aruco, "DetectorParameters")
        else aruco.DetectorParameters_create()
    )
    if hasattr(aruco, "ArucoDetector"):
        return aruco.ArucoDetector(aruco_dict, params).detectMarkers
    return lambda img: aruco.detectMarkers(img, aruco_dict, parameters=params)


class imrec:
    def __init__(
        self,
        model_path,
        calib_img_path="/home/mates/onlab/src/chess_robot/scripts/imrec/latest_image/calib_frame.png",
    ):
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        checkpoint = torch.load(model_path, map_location=self.device)
        self.classes = checkpoint["classes"]
        self.model = ChessResNet(len(self.classes)).to(self.device)
        self.model.load_state_dict(checkpoint["model_state"])
        self.model.eval()
        print(f"Model classes loaded: {self.classes}")

        self.transform = transforms.Compose([
            transforms.Resize((TILE_SIZE, TILE_SIZE)),
            transforms.ToTensor(),
            transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
        ])

        self._aruco_detector = create_aruco_detector()

        # One-time calibration: map table plane pixels -> robot (X, Y)
        calib_img = cv.imread(calib_img_path)
        if calib_img is None:
            raise FileNotFoundError(f"Missing calibration image: {calib_img_path}")

        _, _, marker_map = self.detect_markers_map(calib_img)
        if not all(i in marker_map for i in range(4)):
            raise ValueError(f"Calibration image missing markers 0-3 (found {sorted(marker_map)})")

        calib_pixels = np.float32([marker_map[i] for i in range(4)])
        self.H_calib, _ = cv.findHomography(calib_pixels, ROBOT_MARKER_COORDS)
        if self.H_calib is None:
            raise RuntimeError("Failed to compute calibration homography")

    def detect_markers_map(self, image):
        corners, ids, _ = self._aruco_detector(image)
        return corners, ids, get_marker_map(corners, ids)

    def get_board(self, src):
        if src is None:
            return None

        _, _, marker_map = self.detect_markers_map(src)
        # Outer edges of the 8x8 board inside the 10x8 virtual marker grid
        corners = map_board_positions(marker_map, [
            [-0.5 / 7.0, 0.5 / 9.0],
            [1.0 + 0.5 / 7.0, 0.5 / 9.0],
            [1.0 + 0.5 / 7.0, 1.0 - 0.5 / 9.0],
            [-0.5 / 7.0, 1.0 - 0.5 / 9.0],
        ])
        if corners is None:
            return None

        dst = np.float32([[0, 0], [BOARD_SIZE, 0], [BOARD_SIZE, BOARD_SIZE], [0, BOARD_SIZE]])
        warped = cv.warpPerspective(src, cv.getPerspectiveTransform(corners, dst), (BOARD_SIZE, BOARD_SIZE))

        grid = np.linspace(0, BOARD_SIZE, 9).astype(int)
        board = []
        for r in range(8):
            row_pieces = []
            for c in range(8):
                tile = cv.bilateralFilter(warped[grid[r]:grid[r + 1], grid[c]:grid[c + 1]], 9, 75, 75)
                pil_img = Image.fromarray(cv.cvtColor(tile, cv.COLOR_BGR2RGB))
                tensor = self.transform(pil_img).unsqueeze(0).to(self.device)
                with torch.no_grad():
                    idx = self.model(tensor).argmax(dim=1).item()
                    row_pieces.append(self.classes[idx])
            board.append(row_pieces)

        return generate_fen(board)

    def get_tcp_centers(self, src, marker_map=None):
        if src is None:
            return None
        if marker_map is None:
            _, _, marker_map = self.detect_markers_map(src)

        tile_positions = [[c / 7.0, (r + 1.0) / 9.0] for r in range(8) for c in range(8)]
        pixel_centers = map_board_positions(marker_map, tile_positions)
        if pixel_centers is None:
            return None

        # Fixed camera: H_calib maps any table pixel directly to robot coords
        tcp_points = cv.perspectiveTransform(pixel_centers[None], self.H_calib)[0]
        return " ".join(f"{p[0]:.5f},{p[1]:.5f}" for p in tcp_points)