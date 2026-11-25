"""Color camera <-> depth camera: where the depth sensor sits relative to the color camera.

Hand-eye is solved with the COLOR camera (the board can't be read on IR: the projector's dots
cover it), but scans are built from DEPTH. This finds T_depth_color (P_depth = T @ P_color, mm)
from the same hand-eye poses -- no extra session:

  * color: the board pose (solvePnP) -> the board plane: normal n_c, offset d_c (n.x = d);
  * depth: the same board's pixels (the board outline projected into the depth image with the
    current estimate, shrunk -- only the board, NOT the wall behind it: the board's thickness
    would go straight into the translation) -> a plane fit: n_d, d_d;
  * per pose: n_d = R n_c and d_d = d_c + n_d . t. Rotation from all normal pairs (Kabsch),
    translation by least squares. Needs the board tilted in two different directions (the
    normals must span 3D) -- the hand-eye poses are, by design (15-30 deg every way).
Iterated 3x: the first projection uses a guess, so it takes only the board's middle.

Depth points as the scan builds them: depth intrinsics of the camera, the camera's fixed depth
pattern subtracted (depth_pattern.apply_pattern), mm.
"""
import json
import os
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RESULT_FILE = os.path.join(HERE, "color_depth.json")
SHRINK = (0.45, 0.7, 0.75)        # part of the board outline used, per iteration (guess -> refined)
MIN_PIXELS = 2000
MIN_SPREAD = 0.15                 # smallest singular value of the stacked normals: tilt in 2 directions


def board_outline_mm():
    import board
    cols, rows = board.SQUARES
    w, h = cols * board.SQUARE_MM, rows * board.SQUARE_MM
    return np.array([[0, 0, 0], [w, 0, 0], [w, h, 0], [0, h, 0]], dtype=np.float64)


def plane_from_pose(T_cam_board):
    """Board plane in the camera frame: (n towards the camera, d) with n . x = d."""
    n = np.asarray(T_cam_board)[:3, 2].astype(np.float64)
    p = np.asarray(T_cam_board)[:3, 3].astype(np.float64)
    n /= np.linalg.norm(n)
    if n @ p > 0:
        n = -n
    return n, float(n @ p)


def fit_plane(P):
    """Robust plane through Nx3 points (two trimmed least-squares passes): (n towards origin, d)."""
    keep = np.ones(len(P), bool)
    for _ in range(3):
        c = P[keep].mean(axis=0)
        _, _, vt = np.linalg.svd(P[keep] - c, full_matrices=False)
        n = vt[2]
        r = (P - c) @ n
        s = 1.4826 * np.median(np.abs(r[keep] - np.median(r[keep]))) + 1e-6
        keep = np.abs(r) < 3 * s
    if n @ c > 0:
        n = -n
    return n, float(n @ c), float(np.std(((P[keep] - c) @ n)))


def depth_points(depth_mm, intr, mask):
    """Pixels of `mask` -> Nx3 mm in the depth camera frame (zeros = no depth, dropped)."""
    v, u = np.nonzero(mask & (depth_mm > 0))
    z = depth_mm[v, u].astype(np.float64)
    return np.c_[(u - intr["cx"]) / intr["fx"] * z, (v - intr["cy"]) / intr["fy"] * z, z]


def board_mask(T_cam_board, T_depth_color, intr, shape, shrink):
    """Pixels of the depth image inside the board outline (shrunk about its centre)."""
    import cv2
    pts = board_outline_mm()
    c = pts.mean(axis=0)
    pts = c + (pts - c) * shrink
    Pc = (np.asarray(T_cam_board) @ np.c_[pts, np.ones(4)].T)[:3]
    Pd = (T_depth_color @ np.vstack([Pc, np.ones(4)]))[:3]
    if (Pd[2] <= 0).any():
        return np.zeros(shape, bool)
    uv = np.c_[Pd[0] / Pd[2] * intr["fx"] + intr["cx"], Pd[1] / Pd[2] * intr["fy"] + intr["cy"]]
    m = np.zeros(shape, np.uint8)
    cv2.fillConvexPoly(m, np.round(uv).astype(np.int32), 1)
    return m > 0


def solve_planes(pairs):
    """pairs: [(n_c, d_c, n_d, d_d)] -> T_depth_color (4x4, mm) and per-pose residuals."""
    Nc = np.array([p[0] for p in pairs])
    Nd = np.array([p[2] for p in pairs])
    if len(pairs) < 3:
        raise ValueError("нужно хотя бы 3 позы")
    H = Nc.T @ Nd
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    sv = np.linalg.svd(Nd, compute_uv=False)
    if sv[-1] / np.sqrt(len(pairs)) < MIN_SPREAD:
        raise ValueError("наклоны доски слишком похожи -- нужны наклоны 20-30 градусов в разные стороны (влево/вправо "
                         "И вверх/вниз) на расстоянии, где глубина видит доску (< 32 см)")
    b = np.array([p[3] - p[1] for p in pairs])
    t, *_ = np.linalg.lstsq(Nd, b, rcond=None)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    ang = [float(np.degrees(np.arccos(np.clip((R @ p[0]) @ p[2], -1, 1)))) for p in pairs]
    dist = [float(p[3] - p[1] - p[2] @ t) for p in pairs]
    return T, dict(per_pose_deg=ang, per_pose_mm=dist, mean_deg=float(np.mean(ang)), max_deg=float(np.max(ang)),
                   mean_mm=float(np.mean(np.abs(dist))), max_mm=float(np.max(np.abs(dist))),
                   spread=float(sv[-1] / np.sqrt(len(pairs))))


def solve_from_images(poses, depths, intr, T0=None):
    """poses: list of T_cam_board (color, mm); depths: list of depth images (mm, as the scan uses
    them); intr: depth intrinsics dict. Returns (T_depth_color, residuals)."""
    T = np.eye(4) if T0 is None else np.array(T0, dtype=np.float64)
    res = None
    for shrink in SHRINK:
        pairs = []
        for Tcb, dep in zip(poses, depths):
            m = board_mask(Tcb, T, intr, dep.shape, shrink)
            P = depth_points(dep, intr, m)
            if len(P) < MIN_PIXELS:
                continue
            n_d, d_d, _ = fit_plane(P)
            n_c, d_c = plane_from_pose(Tcb)
            pairs.append((n_c, d_c, n_d, d_d))
        if len(pairs) < 3:
            raise ValueError(f"глубина видит доску только в {len(pairs)} позах -- датчик глубины не берёт дальше ~33 см, "
                             "снимайте ближе")
        T, res = solve_planes(pairs)
        res["n_used"] = len(pairs)
    return T, res


def solve_run(folder):
    """A hand-eye run (collect.py) with depth saved per pose -> T_depth_color."""
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "modules", "wall_scan_test"))
    from depth_pattern import apply_pattern
    with open(os.path.join(folder, "poses.json"), encoding="utf-8") as f:
        run = json.load(f)
    if not run.get("depth_intrinsics"):
        raise ValueError("в этом сборе нет глубины (старый collect.py) -- соберите позы заново")
    poses, depths = [], []
    for i, p in enumerate(run["poses"], start=1):
        fn = os.path.join(folder, f"pose_{i:02d}_depth.npy")
        if os.path.isfile(fn):
            poses.append(np.array(p["T_cam_board"]))
            depths.append(apply_pattern(np.load(fn).astype(np.float32)))
    return solve_from_images(poses, depths, run["depth_intrinsics"])


def save(T, res, path=RESULT_FILE):
    data = dict(T_depth_color=T.tolist(), T_color_depth=np.linalg.inv(T).tolist(), residuals=res,
                created=time.strftime("%Y-%m-%d %H:%M:%S"))
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


def load(path=RESULT_FILE):
    """T_color_depth (4x4, mm): P_color = T @ P_depth."""
    with open(path, encoding="utf-8") as f:
        return np.array(json.load(f)["T_color_depth"], dtype=np.float64)
