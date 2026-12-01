r"""Intrinsic calibration of the Ferret COLOR camera with the ChArUco board.

Why: the board is not readable on the IR image (projector dots), so hand-eye runs on
the color camera -- and its K / lens distortion are unknown (ferret_camera only gives the
depth intrinsics). Classic camera calibration: many views of a known flat board ->
cv2.calibrateCamera finds K (fx, fy, cx, cy) and distortion (k1, k2, p1, p2, k3).

Run with the web server STOPPED (it owns the camera), from the repo root:
    .\.venv\Scripts\python.exe rawshan\calib\calib_color.py
A window shows the color image with found corners. Move the board (or the arm) and press
SPACE to keep a view; Q / Esc to finish and calibrate. 15-25 views, different tilts
(up to ~40 deg), distances 20-45 cm, board also near the image corners.
Writes color_intrinsics.json next to this file.
"""
import json
import os
import sys
import time

import cv2
import numpy as np

from rawshan.calib import board
from rawshan.core.paths import DATA_DIR, calib_file

OUT_FILE = calib_file("color_intrinsics.json")
VIEWS_DIR = os.path.join(DATA_DIR, "color_calib_views")   # kept views, for a look afterwards
MIN_CORNERS = 40          # a view is kept only if at least this many corners were found
N_CORNERS = (board.SQUARES[0] - 1) * (board.SQUARES[1] - 1)


def find_points(gray, min_corners=MIN_CORNERS):
    """(obj_pts Nx3 mm, img_pts Nx2 px) of the board in one image, or None."""
    b = board.make_board()
    ch_corners, ch_ids, _, _ = cv2.aruco.CharucoDetector(b).detectBoard(gray)
    if ch_ids is None or len(ch_ids) < min_corners:
        return None
    obj, img = b.matchImagePoints(ch_corners, ch_ids)
    return obj.reshape(-1, 3).astype(np.float32), img.reshape(-1, 2).astype(np.float32)


def calibrate(views, image_size):
    """views: list of (obj_pts, img_pts); image_size: (width, height).

    Returns dict(K, dist, rms, per_view, n_views, image_size). rms -- overall reprojection
    error in px (good < 0.5); per_view -- the same for each view (outliers stand out).
    """
    if len(views) < 5:
        raise ValueError(f"нужно хотя бы 5 снимков, есть {len(views)}")
    obj = [v[0] for v in views]
    img = [v[1] for v in views]
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj, img, image_size, None, None)
    per_view = []
    for o, i, r, t in zip(obj, img, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, dist)
        per_view.append(float(np.linalg.norm(proj.reshape(-1, 2) - i, axis=1).mean()))
    return dict(K=K, dist=dist.ravel(), rms=float(rms), per_view=per_view,
                n_views=len(views), image_size=list(image_size))


def save(result, path=OUT_FILE):
    data = dict(K=result["K"].tolist(), dist=result["dist"].tolist(), rms=result["rms"],
                per_view=result["per_view"], n_views=result["n_views"], image_size=result["image_size"],
                board=dict(squares=list(board.SQUARES), square_mm=board.SQUARE_MM, marker_mm=board.MARKER_MM),
                created=time.strftime("%Y-%m-%d %H:%M:%S"))
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


def load(path=OUT_FILE):
    """(K 3x3, dist) saved by this script."""
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    return np.array(d["K"], dtype=np.float64), np.array(d["dist"], dtype=np.float64)


def main():
    from rawshan.hw.camera.ferret_camera import FerretCamera

    cam = FerretCamera()
    views, size = [], None
    win = "color calibration: SPACE = keep view, Q = finish"
    try:
        while True:
            f = cam.read(timeout_ms=500)
            if f is None:
                continue
            color = f.color_bgr
            gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
            size = (gray.shape[1], gray.shape[0])
            pts = find_points(gray, min_corners=6)
            show = color.copy()
            n = 0 if pts is None else len(pts[1])
            if pts is not None:
                for x, y in pts[1]:
                    cv2.circle(show, (int(x), int(y)), 3, (0, 255, 0) if n >= MIN_CORNERS else (0, 165, 255), -1)
            cv2.putText(show, f"corners {n}/{N_CORNERS}   kept {len(views)}", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
            cv2.imshow(win, show)
            key = cv2.waitKey(1) & 0xFF
            if key == ord(" "):
                if n >= MIN_CORNERS:
                    views.append(pts)
                    os.makedirs(VIEWS_DIR, exist_ok=True)
                    cv2.imwrite(os.path.join(VIEWS_DIR, f"calib_view_{len(views):02d}.png"), color)
                    print(f"снимок {len(views)}: {n} углов")
                else:
                    print(f"мало углов ({n} < {MIN_CORNERS}) -- не сохранено")
            elif key in (ord("q"), 27):
                break
    finally:
        cam.stop()
        cv2.destroyAllWindows()

    res = calibrate(views, size)
    K, d = res["K"], res["dist"]
    print(f"\nСнимков {res['n_views']}, ошибка перепроецирования {res['rms']:.3f} px (хорошо < 0.5)")
    print(f"fx={K[0, 0]:.2f} fy={K[1, 1]:.2f} cx={K[0, 2]:.2f} cy={K[1, 2]:.2f}")
    print("искажения k1 k2 p1 p2 k3:", np.round(d, 4))
    worst = sorted(enumerate(res["per_view"], 1), key=lambda t: -t[1])[:3]
    print("худшие снимки:", ", ".join(f"№{i}: {e:.2f} px" for i, e in worst))
    save(res)
    print(f"Сохранено: {OUT_FILE}")


if __name__ == "__main__":
    main()