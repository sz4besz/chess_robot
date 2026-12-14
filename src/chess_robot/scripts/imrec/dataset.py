import os
import random
import shutil

import cv2 as cv
import numpy as np

BASE_PATH = "/home/mates/onlab/src/chess_robot/scripts/imrec"
PIECES_DIR = os.path.join(BASE_PATH, "chessPieces")
BG_TILES_DIR = os.path.join(BASE_PATH, "results/background_tiles")
DATASET_DIR = os.path.join(BASE_PATH, "dataset")
SAMPLES_PER_PIECE = 1500
TILE_SIZE = 64
FEN_MAP = {
    "bishop": "B", "king": "K", "knight": "N",
    "pawn": "P", "queen": "Q", "rook": "R",
}


def warp_tile(img, p=5):
    corners = np.float32([[0, 0], [TILE_SIZE, 0], [0, TILE_SIZE], [TILE_SIZE, TILE_SIZE]])
    warped = np.float32([
        [random.randint(0, p), random.randint(0, p)],
        [TILE_SIZE - random.randint(0, p), random.randint(0, p)],
        [random.randint(0, p), TILE_SIZE - random.randint(0, p)],
        [TILE_SIZE - random.randint(0, p), TILE_SIZE - random.randint(0, p)],
    ])
    return cv.warpPerspective(
        img, cv.getPerspectiveTransform(corners, warped), (TILE_SIZE, TILE_SIZE),
        borderValue=(255, 255, 255),
    )


def overlay_rgba(bg, fg, x, y):
    out = bg.copy()
    h, w = fg.shape[:2]
    x1, x2, y1, y2 = max(0, x), min(TILE_SIZE, x + w), max(0, y), min(TILE_SIZE, y + h)
    if y1 >= y2 or x1 >= x2:
        return out

    crop = fg[y1 - y:y2 - y, x1 - x:x2 - x]
    mask = crop[:, :, 3] > 0
    out[y1:y2, x1:x2][mask] = crop[:, :, :3][mask]
    return out


def augment_lighting(img):
    return cv.convertScaleAbs(img, alpha=random.uniform(0.7, 1.3), beta=random.randint(-30, 30))


def main():
    if os.path.exists(DATASET_DIR):
        shutil.rmtree(DATASET_DIR)
    for cls in list("PNBRQKpnbrqk") + ["empty"]:
        os.makedirs(os.path.join(DATASET_DIR, cls), exist_ok=True)
    bg_imgs = [cv.resize(cv.imread(os.path.join(BG_TILES_DIR, f)), (TILE_SIZE, TILE_SIZE))
               for f in os.listdir(BG_TILES_DIR) if f.endswith(".png")]
    for f in os.listdir(PIECES_DIR):
        if not f.lower().endswith(".png"):
            continue
        name = f.lower().replace("white", "").replace("black", "").replace(".png", "").strip("_")
        cls = FEN_MAP.get(name, "?")
        if not f.lower().startswith("white"):
            cls = cls.lower()
        icon = cv.imread(os.path.join(PIECES_DIR, f), cv.IMREAD_UNCHANGED)
        for i in range(SAMPLES_PER_PIECE):
            sz = int(52 * random.uniform(0.85, 1.15))
            token = cv.resize(icon, (sz, sz))
            rotation = cv.getRotationMatrix2D((sz // 2, sz // 2), random.uniform(-180, 180), 1.0)
            rotated = cv.warpAffine(token, rotation, (sz, sz), borderValue=(0, 0, 0, 0))
            off = (TILE_SIZE - sz) // 2
            background = random.choice(bg_imgs)
            img = overlay_rgba(background, rotated, off + random.randint(-12, 12), off + random.randint(-12, 12))
            img = warp_tile(img)
            if random.random() > 0.8:
                img = cv.GaussianBlur(img, (3, 3), 0)
            cv.imwrite(os.path.join(DATASET_DIR, f"{cls}/{cls}_{i}.jpg"), augment_lighting(img))

    for i in range(SAMPLES_PER_PIECE):
        img = augment_lighting(warp_tile(random.choice(bg_imgs)))
        cv.imwrite(os.path.join(DATASET_DIR, f"empty/empty_{i}.jpg"), img)


if __name__ == "__main__":
    main()