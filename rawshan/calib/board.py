"""ChArUco board for hand-eye calibration: generate a printable PNG, detect it in an image."""
import os

import cv2
import numpy as np

DICT = cv2.aruco.DICT_5X5_100
SQUARES = (12, 9)       # columns, rows -- calib.io board "9x12" (rows x columns)
SQUARE_MM = 15.0        # measure the board with a ruler and put the real value here
MARKER_MM = 11.0


def make_board():
    dictionary = cv2.aruco.getPredefinedDictionary(DICT)
    return cv2.aruco.CharucoBoard(SQUARES, SQUARE_MM, MARKER_MM, dictionary)


def save_png(path, dpi=300, margin_mm=10.0):
    """Printable board: SQUARE_MM squares at `dpi` (print at 100%, check with a ruler)."""
    px_per_mm = dpi / 25.4
    margin = int(round(margin_mm * px_per_mm))
    w = int(round(SQUARES[0] * SQUARE_MM * px_per_mm)) + 2 * margin
    h = int(round(SQUARES[1] * SQUARE_MM * px_per_mm)) + 2 * margin
    img = make_board().generateImage((w, h), marginSize=margin)
    cv2.imwrite(path, img)
    print(f"{path}: {w}x{h} px. Печатать в масштабе 100%, квадрат = {SQUARE_MM:.0f} мм (проверить линейкой)")
    return img


def camera_matrix(intr):
    """3x3 K from Intrinsics (fx, fy, cx, cy)."""
    return np.array([[intr.fx, 0, intr.cx],
                     [0, intr.fy, intr.cy],
                     [0, 0, 1]], dtype=np.float64)


def detect(gray, K, dist=None, min_corners=6):
    """Board pose in the camera frame.

    gray -- 8-bit grayscale image; K -- 3x3 camera matrix;
    dist -- lens distortion coefficients (from calib_color), None = no distortion.
    Returns (T, n, err) or None if the board isn't found:
      T   -- 4x4 board -> camera, mm (P_camera = T @ P_board)
      n   -- number of chessboard corners used
      err -- mean reprojection error, px (good shot < 0.5, bad > 1)
    """
    min_corners = max(min_corners, 6)   # solvePnP needs at least 6 points
    board = make_board()
    ch_corners, ch_ids, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(gray)
    if ch_ids is None or len(ch_ids) < min_corners:
        return None
    obj_pts, img_pts = board.matchImagePoints(ch_corners, ch_ids)   # mm on the board <-> px in the image
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = tvec.ravel()
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
    err = np.linalg.norm(proj.reshape(-1, 2) - img_pts.reshape(-1, 2), axis=1).mean()
    return T, len(ch_ids), float(err)


if __name__ == "__main__":
    from rawshan.core.paths import DATA_DIR
    os.makedirs(DATA_DIR, exist_ok=True)
    save_png(os.path.join(DATA_DIR, "charuco_12x9_15mm.png"))