from pathlib import Path

import cv2 as cv
import numpy as np

# Replace these example values with your printed board's specifications.
SQUARES_X, SQUARES_Y = 5, 7
SQUARE_MM, MARKER_MM = 30.0, 15.0
DICTIONARY = cv.aruco.DICT_5X5_50
IMAGE_SIZE = (640, 480)

board = cv.aruco.CharucoBoard(
    (SQUARES_X, SQUARES_Y),
    SQUARE_MM,
    MARKER_MM,
    cv.aruco.getPredefinedDictionary(DICTIONARY),
)
# board.setLegacyPattern(True)  # For a matching legacy board.
detector = cv.aruco.CharucoDetector(board)

object_points = []
image_points = []
used_images = []

for path in sorted(Path("calibration_images").iterdir()):
    if path.suffix.lower() not in {".jpg", ".jpeg", ".png"}:
        continue
    gray = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
    if gray is None or gray.shape[::-1] != IMAGE_SIZE:
        raise ValueError(f"Expected a readable 800 x 600 image: {path}")

    corners, ids, _, _ = detector.detectBoard(gray)
    if ids is None or len(ids) < 6 or board.checkCharucoCornersCollinear(ids):
        print(f"Skipped {path.name}: too few usable corners")
        continue

    obj, img = board.matchImagePoints(corners, ids)
    object_points.append(obj)
    image_points.append(img)
    used_images.append(path.name)

if len(used_images) < 10:
    raise RuntimeError("Fewer than 10 usable views. Check the board settings and captures.")

rms, K, distortion, _, _, _, _, per_view = cv.calibrateCameraExtended(
    object_points, image_points, IMAGE_SIZE, None, None
)

width, height = IMAGE_SIZE
mid_x, mid_y = (width - 1) / 2, (height - 1) / 2

# Pixel coordinates of the frame boundaries through the image midpoint.
edges = np.array([
    [-0.5, mid_y], [width - 0.5, mid_y],
    [mid_x, -0.5], [mid_x, height - 0.5],
], dtype=np.float64).reshape(-1, 1, 2)

criteria = (
    cv.TERM_CRITERIA_COUNT | cv.TERM_CRITERIA_EPS,
    50,
    1e-10
)

xy = cv.undistortPoints(
    edges, K, distortion, criteria=criteria
)
rays = np.column_stack((xy.reshape(-1, 2), np.ones(4)))

def angle_deg(a, b):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b)), a @ b))

print(f"Used {len(used_images)} views. Reprojection RMS: {rms:.3f} px")
print("Camera matrix:\n", K)
print("Distortion [k1, k2, p1, p2, k3]:", distortion.ravel())
print(f"Horizontal FOV: {angle_deg(rays[0], rays[1]):.2f} deg")
print(f"Vertical FOV:   {angle_deg(rays[2], rays[3]):.2f} deg")

for index in np.argsort(per_view.ravel())[-3:][::-1]:
    print(f"Higher-error view: {used_images[index]} ({per_view[index, 0]:.3f} px)")

np.savez("ov3660_vga_calibration.npz", K=K, distortion=distortion,
         image_size=IMAGE_SIZE)
