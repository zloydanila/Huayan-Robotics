"""Hand-eye (eye-in-hand) solver: where the camera sits on the arm's flange.

Each robot pose i gives two 4x4 transforms (mm):
  F_i = T_base_flange  -- flange pose in the robot base (from the controller)
  C_i = T_cam_board    -- board pose in the camera (board.detect)
The board does not move, so T_base_board = F_i @ X @ C_i is the same for every i, where
  X = T_flange_cam     -- what we are looking for (camera pose in the flange frame).
For two poses i, j that gives the classic  A X = X B  with
  A = inv(F_j) @ F_i   (flange motion),   B = C_j @ inv(C_i)   (board motion seen by the camera).
Solved by Park & Martin (1994): rotation first, from the rotation axes of all A / B pairs,
then translation by linear least squares.

The motions must include rotations about at least two DIFFERENT axes -- pure translations
(or rotations about one axis only) leave part of X undetermined; solve() refuses that.
"""
import itertools
import json
import time

import cv2
import numpy as np

MIN_ROT_DEG = 5.0       # pairs whose flange rotation is smaller than this carry no rotation info


def inv(T):
    """Inverse of a rigid 4x4 transform."""
    R, t = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def log_rot(R):
    """Rotation matrix -> rotation vector (axis * angle, rad)."""
    rvec, _ = cv2.Rodrigues(np.asarray(R, dtype=np.float64))
    return rvec.ravel()


def to_so3(M):
    """Nearest proper rotation matrix (removes numerical drift)."""
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def angle_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


def solve(flange_poses, board_poses):
    """X = T_flange_cam (4x4, mm) from N >= 3 pose pairs. Raises ValueError if the motions
    don't determine X (too few poses / no rotation / rotations about one axis only)."""
    F = [np.asarray(T, dtype=np.float64) for T in flange_poses]
    C = [np.asarray(T, dtype=np.float64) for T in board_poses]
    if len(F) != len(C):
        raise ValueError("разное число поз руки и поз доски")
    if len(F) < 3:
        raise ValueError(f"нужно хотя бы 3 позы, есть {len(F)}")

    pairs = []
    for i, j in itertools.combinations(range(len(F)), 2):
        A = inv(F[j]) @ F[i]
        B = C[j] @ inv(C[i])
        a, b = log_rot(A[:3, :3]), log_rot(B[:3, :3])
        if np.degrees(np.linalg.norm(a)) >= MIN_ROT_DEG:
            pairs.append((A, B, a, b))
    if len(pairs) < 2:
        raise ValueError("рука почти не поворачивалась между позами -- нужны наклоны камеры 15-30 градусов")

    # rotation: R_X maps the B rotation axes onto the A rotation axes (a = R_X b)
    M = sum(np.outer(b, a) for _, _, a, b in pairs)
    sv = np.linalg.svd(M, compute_uv=False)
    if sv[1] < 1e-3 * sv[0]:
        raise ValueError("все повороты вокруг одной оси -- наклоняйте камеру в разные стороны")
    w, V = np.linalg.eigh(M.T @ M)
    R_X = to_so3(V @ np.diag(1.0 / np.sqrt(w)) @ V.T @ M.T)

    # translation: (R_A - I) t_X = R_X t_B - t_A, stacked over all pairs
    lhs = np.vstack([A[:3, :3] - np.eye(3) for A, _, _, _ in pairs])
    rhs = np.concatenate([R_X @ B[:3, 3] - A[:3, 3] for A, B, _, _ in pairs])
    t_X, *_ = np.linalg.lstsq(lhs, rhs, rcond=None)

    X = np.eye(4)
    X[:3, :3] = R_X
    X[:3, 3] = t_X
    return X


def residuals(X, flange_poses, board_poses):
    """How well X explains the data: the board's pose in the robot base, computed from every
    pose, should be the same. Returns dict(per_pose_mm, per_pose_deg, mean_mm, max_mm,
    mean_deg, max_deg, board_in_base) -- per_pose_* is each pose's distance from the average
    (a bad shot stands out)."""
    Ts = [np.asarray(F) @ X @ np.asarray(C) for F, C in zip(flange_poses, board_poses)]
    t_mean = np.mean([T[:3, 3] for T in Ts], axis=0)
    R_mean = to_so3(sum(T[:3, :3] for T in Ts))
    mm = [float(np.linalg.norm(T[:3, 3] - t_mean)) for T in Ts]
    deg = [angle_deg(T[:3, :3], R_mean) for T in Ts]
    board = np.eye(4)
    board[:3, :3] = R_mean
    board[:3, 3] = t_mean
    return dict(per_pose_mm=mm, per_pose_deg=deg, mean_mm=float(np.mean(mm)), max_mm=float(np.max(mm)),
                mean_deg=float(np.mean(deg)), max_deg=float(np.max(deg)), board_in_base=board)


def save(path, X, res, n_poses, camera="color", intrinsics_file="color_intrinsics.json"):
    data = dict(T_flange_cam=X.tolist(), camera=camera, intrinsics_file=intrinsics_file, n_poses=n_poses,
                residual_mean_mm=res["mean_mm"], residual_max_mm=res["max_mm"],
                residual_mean_deg=res["mean_deg"], residual_max_deg=res["max_deg"],
                board_in_base=res["board_in_base"].tolist(), created=time.strftime("%Y-%m-%d %H:%M:%S"))
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


def load(path):
    """T_flange_cam (4x4, mm) saved by save()."""
    with open(path, encoding="utf-8") as f:
        return np.array(json.load(f)["T_flange_cam"], dtype=np.float64)