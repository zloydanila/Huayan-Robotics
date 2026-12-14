"""Camera geometry for scanning an object: where the depth camera is for a flange pose and back, a camera
pose that looks at a point, rays of the camera's pixels, depth image -> points.

Frames (mm): base = robot base; flange = the arm's flange (controller TCP pose [x, y, z, rx, ry, rz]);
depth = the Ferret depth camera (optical frame: +z forward, +x image right, +y image down).
    T_base_depth = T_base_flange @ T_flange_depth,   T_flange_depth = hand_eye @ color_depth
(rawshan/calib/to_base.calibration()).
"""
import math

import numpy as np

from rawshan.calib.collect import pose_to_T
from rawshan.calib.to_base import R_to_rpy


def flange_depth(calib) -> np.ndarray:
    """(T_flange_color, T_color_depth) from to_base.calibration() -> T_flange_depth (4x4 mm)."""
    X, CD = calib
    return np.asarray(X, dtype=float) @ np.asarray(CD, dtype=float)


def camera_T(flange_pose, T_flange_depth) -> np.ndarray:
    """Flange pose -> T_base_depth (4x4 mm)."""
    return pose_to_T(flange_pose) @ T_flange_depth


def flange_pose_for(T_base_depth, T_flange_depth) -> list:
    """The flange pose that puts the depth camera at T_base_depth."""
    T = np.asarray(T_base_depth, dtype=float) @ np.linalg.inv(T_flange_depth)
    return [float(v) for v in T[:3, 3]] + R_to_rpy(T[:3, :3])


def look_at(cam_pos, target, x_hint=None) -> np.ndarray:
    """T_base_depth with the camera at cam_pos and its optical axis through target. The roll (image x) is the
    one closest to x_hint (e.g. the current camera's x: the smallest turn of the wrist); without a hint or
    when it is along the axis, image x is kept horizontal."""
    # plain floats: called thousands of times per planning step, np.cross on 3-vectors is ~20x slower
    px, py, pz = (float(v) for v in cam_pos)
    zx, zy, zz = float(target[0]) - px, float(target[1]) - py, float(target[2]) - pz
    n = math.sqrt(zx * zx + zy * zy + zz * zz)
    zx, zy, zz = zx / n, zy / n, zz / n
    cands = [] if x_hint is None else [tuple(float(v) for v in x_hint)]
    cands += [(zy, -zx, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]          # z x up, then the base axes
    for hx, hy, hz in cands:
        k = hx * zx + hy * zy + hz * zz
        xx, xy, xz = hx - zx * k, hy - zy * k, hz - zz * k
        n = math.sqrt(xx * xx + xy * xy + xz * xz)
        if n > 0.2:
            break
    xx, xy, xz = xx / n, xy / n, xz / n
    T = np.eye(4)
    T[:3, 0] = (xx, xy, xz)
    T[:3, 1] = (zy * xz - zz * xy, zz * xx - zx * xz, zx * xy - zy * xx)      # z x x
    T[:3, 2] = (zx, zy, zz)
    T[:3, 3] = (px, py, pz)
    return T


def sample_pixels(intr: dict, nu: int, nv: int):
    """Integer pixel centres sampled from each bin, shared by ray casting and depth lookup."""
    u = ((np.arange(nu) + 0.5) * intr["width"] / nu).astype(int)
    v = ((np.arange(nv) + 0.5) * intr["height"] / nv).astype(int)
    return np.meshgrid(u, v)


def pixel_rays(intr: dict, nu: int, nv: int) -> np.ndarray:
    """Unit ray directions (camera frame) of an nu x nv grid of pixels over the whole image: (nu*nv, 3)."""
    uu, vv = sample_pixels(intr, nu, nv)
    d = np.stack([(uu - intr["cx"]) / intr["fx"], (vv - intr["cy"]) / intr["fy"], np.ones_like(uu)], axis=-1)
    d = d.reshape(-1, 3)
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def depth_to_points(depth_mm: np.ndarray, intr: dict, step: int = 1) -> np.ndarray:
    """Depth image (mm along the optical axis, 0 = none) -> points in the camera frame (mm), (N, 3)."""
    d = np.asarray(depth_mm, dtype=np.float64)[::step, ::step]
    vv, uu = np.mgrid[0:d.shape[0], 0:d.shape[1]]
    uu, vv = uu * step, vv * step
    ok = d > 0
    z = d[ok]
    return np.stack([(uu[ok] - intr["cx"]) / intr["fx"] * z, (vv[ok] - intr["cy"]) / intr["fy"] * z, z], axis=1)


def transform(T, pts) -> np.ndarray:
    pts = np.asarray(pts, dtype=float)
    return pts @ np.asarray(T)[:3, :3].T + np.asarray(T)[:3, 3]


def rotation_deg(Ra, Rb) -> float:
    c = (np.trace(np.asarray(Ra).T @ np.asarray(Rb)) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def rot_exp(v) -> np.ndarray:
    """Rotation vector (rad) -> rotation matrix (Rodrigues)."""
    v = np.asarray(v, dtype=float)
    th = float(np.linalg.norm(v))
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(th) * K + (1.0 - np.cos(th)) * K @ K


def rot_log(R) -> np.ndarray:
    """Rotation matrix -> rotation vector (rad), the shortest way (angle <= pi)."""
    R = np.asarray(R, dtype=float)
    th = float(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)))
    if th < 1e-9:
        return np.zeros(3)
    if np.pi - th < 1e-6:                               # half a turn: the axis from (R + I) / 2 = k k^T
        M = (R + np.eye(3)) / 2.0
        i = int(np.argmax(np.diag(M)))
        return M[:, i] / np.sqrt(M[i, i]) * th
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * np.sin(th))
    return w * th


def interp_T(Ta, Tb, t: float) -> np.ndarray:
    """The pose a straight move (MoveL) passes at fraction t: position along the line, orientation along the
    shortest turn. Interpolate the FLANGE (the controller moves the TCP = flange), not the camera."""
    Ta, Tb = np.asarray(Ta, dtype=float), np.asarray(Tb, dtype=float)
    T = np.eye(4)
    T[:3, :3] = Ta[:3, :3] @ rot_exp(t * rot_log(Ta[:3, :3].T @ Tb[:3, :3]))
    T[:3, 3] = Ta[:3, 3] + (Tb[:3, 3] - Ta[:3, 3]) * t
    return T
