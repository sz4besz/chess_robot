import cv2 as cv
import numpy as np
import torch
import torch.nn as nn
from PIL import Image
from torchvision import models, transforms


# Marker positions in robot coordinates, ordered by ArUco ID.
ROBOT_MARKER_COORDS = np.float32(
    [
        [0.1299, -0.0928],
        [-0.1741, -0.0979],
        [0.1299, -0.3378],
        [-0.1741, -0.3429],
    ]
)
TILE_SIZE = 64
BOARD_SIZE = TILE_SIZE * 8


class ChessResNet(nn.Module):
    def __init__(self, num_classes=13):
        super(ChessResNet, self).__init__()
        self.model = models.resnet18()
        self.model.fc = nn.Linear(self.model.fc.in_features, num_classes)

    def forward(self, x):
        return self.model(x)


def get_board_corners_algebraic(corners, ids):
    return get_board_corners_from_map(get_marker_map(corners, ids))


def get_marker_map(corners, ids):
    if ids is None:
        return {}
    return {
        int(ids[index][0]): np.mean(corners[index][0], axis=0)
        for index in range(len(ids))
    }


def get_board_corners_from_map(marker_map):
    try:
        m0, m1, m2, m3 = (
            marker_map[0],
            marker_map[1],
            marker_map[2],
            marker_map[3],
        )
    except KeyError:
        return None

    def get_point(rank, file):
        u = (rank + 1.0) / 9.0
        v = file / 7.0
        a_rail_point = m1 + u * (m0 - m1)
        h_rail_point = m3 + u * (m2 - m3)
        return a_rail_point + v * (h_rail_point - a_rail_point)

    # Interpolate the board corners from the four marker centers.
    return np.float32(
        [
            get_point(7.5, -0.5),
            get_point(7.5, 7.5),
            get_point(-0.5, 7.5),
            get_point(-0.5, -0.5),
        ]
    )


def create_aruco_detector():
    aruco = getattr(cv, "aruco", None)
    if aruco is None:
        raise RuntimeError("OpenCV was built without ArUco support")

    if hasattr(aruco, "getPredefinedDictionary"):
        aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    else:
        aruco_dict = aruco.Dictionary_get(aruco.DICT_4X4_50)
    if hasattr(aruco, "DetectorParameters"):
        aruco_params = aruco.DetectorParameters()
    else:
        aruco_params = aruco.DetectorParameters_create()

    if hasattr(aruco, "ArucoDetector"):
        detector = aruco.ArucoDetector(aruco_dict, aruco_params)
        return detector.detectMarkers

    return lambda image: aruco.detectMarkers(
        image,
        aruco_dict,
        parameters=aruco_params,
    )


def generate_fen(matrix):
    fen_rows = []
    for row in matrix:
        empty_count = 0
        fen_row = ""
        for piece in row:
            if piece == "empty":
                empty_count += 1
            else:
                if empty_count > 0:
                    fen_row += str(empty_count)
                    empty_count = 0
                fen_row += piece

        if empty_count > 0:
            fen_row += str(empty_count)
        fen_rows.append(fen_row)

    return "/".join(fen_rows)


class imrec:
    def __init__(
        self,
        model_path,
        calib_img_path=(
            "/home/mates/onlab/src/chess_robot/scripts/imrec/"
            "latest_image/calib_frame.png"
        ),
    ):
        self.device = torch.device(
            "cuda" if torch.cuda.is_available() else "cpu"
        )
        checkpoint = torch.load(model_path, map_location=self.device)
        classes = checkpoint["classes"]
        self.model = ChessResNet(num_classes=len(classes)).to(self.device)
        self.model.load_state_dict(checkpoint["model_state"])
        self.model.eval()
        self.classes = classes
        print(f"Model classes loaded: {self.classes}")

        self.transform = transforms.Compose(
            [
                transforms.Resize((TILE_SIZE, TILE_SIZE)),
                transforms.ToTensor(),
                transforms.Normalize(
                    [0.485, 0.456, 0.406],
                    [0.229, 0.224, 0.225],
                ),
            ]
        )

        self._aruco_detector = create_aruco_detector()
        calib_img = cv.imread(calib_img_path)
        if calib_img is None:
            raise FileNotFoundError(
                f"Missing calibration image at {calib_img_path}"
            )

        _, ids, marker_map = self.detect_markers_map(calib_img)
        if ids is None or len(ids) < 4:
            detected_ids = [] if ids is None else ids.flatten().tolist()
            raise ValueError(
                f"Calibration image must contain ArUco markers 0-3; "
                f"detected {detected_ids}"
            )

        missing_ids = set(range(4)) - marker_map.keys()
        if missing_ids:
            raise ValueError(
                f"Calibration image is missing ArUco markers "
                f"{sorted(missing_ids)}"
            )

        self.calib_marker_pixels = np.float32(
            [marker_map[0], marker_map[1], marker_map[2], marker_map[3]]
        )
        self.H_calib, _ = cv.findHomography(
            self.calib_marker_pixels,
            ROBOT_MARKER_COORDS,
        )
        if self.H_calib is None:
            raise RuntimeError(
                "Could not calculate homography from calibration image"
            )

    def detect_markers_map(self, image):
        corners, ids, _ = self._aruco_detector(image)
        return corners, ids, get_marker_map(corners, ids)

    def get_board(self, src):
        if src is None:
            return None

        corners, ids, marker_map = self.detect_markers_map(src)

        if ids is None or len(ids) < 4:
            return None

        rect = get_board_corners_from_map(marker_map)
        if rect is None:
            return None

        destination = np.float32(
            [
                [0, 0],
                [BOARD_SIZE, 0],
                [BOARD_SIZE, BOARD_SIZE],
                [0, BOARD_SIZE],
            ]
        )
        transform = cv.getPerspectiveTransform(rect, destination)
        # Match each warped square to the model's 64-pixel input.
        warped = cv.warpPerspective(
            src,
            transform,
            (BOARD_SIZE, BOARD_SIZE),
        )

        grid_points = np.linspace(0, BOARD_SIZE, 9).astype(int)
        board_matrix = []

        for row in range(8):
            row_pieces = []
            for column in range(8):
                y1, y2 = grid_points[row], grid_points[row + 1]
                x1, x2 = grid_points[column], grid_points[column + 1]

                tile = cv.bilateralFilter(
                    warped[y1:y2, x1:x2],
                    d=9,
                    sigmaColor=75,
                    sigmaSpace=75,
                )
                pil_img = Image.fromarray(
                    cv.cvtColor(tile, cv.COLOR_BGR2RGB)
                )
                input_tensor = (
                    self.transform(pil_img).unsqueeze(0).to(self.device)
                )

                with torch.no_grad():
                    logits = self.model(input_tensor)
                    probs = torch.softmax(logits, dim=1)[0]
                    _, indices = torch.topk(probs, 1)
                    row_pieces.append(self.classes[indices[0].item()])

            board_matrix.append(row_pieces)

        return generate_fen(board_matrix)

    def get_tcp_centers(self, src, marker_map=None):
        if src is None:
            return None

        if marker_map is None:
            _, ids, marker_map = self.detect_markers_map(src)
            if ids is None or len(ids) < 4:
                return None

        try:
            m0, m1, m2, m3 = (
                marker_map[0],
                marker_map[1],
                marker_map[2],
                marker_map[3],
            )
        except KeyError:
            return None

        current_marker_pixels = np.float32([m0, m1, m2, m3])
        # Map this frame's marker positions back into calibration pixels.
        H_board_shift, _ = cv.findHomography(
            current_marker_pixels,
            self.calib_marker_pixels,
        )
        if H_board_shift is None:
            return None

        # Apply the calibration-to-robot transform after the board shift.
        H_active = self.H_calib @ H_board_shift
        tile_centers_pixel = []
        for row in range(8):
            logical_row = 7.0 - row
            for column in range(8):
                u = (logical_row + 1.0) / 9.0
                v = float(column) / 7.0
                a_rail_point = m1 + u * (m0 - m1)
                h_rail_point = m3 + u * (m2 - m3)
                pixel_point = a_rail_point + v * (
                    h_rail_point - a_rail_point
                )
                tile_centers_pixel.append(pixel_point)

        points_array = np.array([tile_centers_pixel], dtype="float32")
        tcp_points = cv.perspectiveTransform(points_array, H_active)[0]

        return " ".join(
            [f"{point[0]:.5f},{point[1]:.5f}" for point in tcp_points]
        )
