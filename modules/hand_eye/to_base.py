"""Scan map / application path -> robot base coordinates.

    P_base = T_base_flange(shot 1) @ T_flange_color (hand_eye.json) @ T_color_depth (color_depth.json) @ P_cloud

The stitched cloud of a scan lives in the depth camera frame of its FIRST shot (pose graph node 0),
so the first shot's flange pose places the whole map. Heightmap cells go back to that cloud frame
through the plane frame saved next to the map (heightmap.npz: origin, u, v, n -- since 2026-11-26).

The scan stores TCP poses (ReadActTcpPos with the pendant's TCP); on our robot the TCP is zero, so
they ARE flange poses (Maxim, 2026-11-23). A run records nothing else -- if a TCP is ever set on the
pendant, this has to use forward kinematics of the joints instead.

Mm throughout, except the cloud (metres) where noted.
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def calibration():
    """(T_flange_color, T_color_depth) or None if either calibration file is missing."""
    import color_depth
    import solve as S
    he = os.path.join(HERE, "hand_eye.json")
    if not (os.path.isfile(he) and os.path.isfile(color_depth.RESULT_FILE)):
        return None
    return S.load(he), color_depth.load()


def pose_to_T(p):
    from collect import pose_to_T as f
    return f(p)


def base_from_cloud(run_dir, calib=None):
    """4x4 (mm): cloud frame of the scan (depth camera of shot 1, in MM) -> robot base. None without
    calibration or without the first shot's pose."""
    calib = calib or calibration()
    meta = os.path.join(run_dir, "shot_01", "meta.json")
    if calib is None or not os.path.isfile(meta):
        return None
    with open(meta, encoding="utf-8") as f:
        pose = json.load(f)["pose"]
    T_flange_color, T_color_depth = calib
    T = pose_to_T(pose) @ T_flange_color @ T_color_depth
    c = aim_correction()
    if c is not None:                       # measured systematic miss (point checks), added in the base
        T = T.copy()
        T[:3, 3] += c
    return T


AIM_FILE = os.path.join(HERE, "aim_correction.json")
CHECKS_FILE = os.path.join(HERE, "point_checks.json")


def aim_correction():
    """Base-frame shift (mm, 3) learnt from point checks, or None. Applies to everything map -> base."""
    if not os.path.isfile(AIM_FILE):
        return None
    with open(AIM_FILE, encoding="utf-8") as f:
        return np.array(json.load(f)["shift_base_mm"], dtype=float)


def miss_from_click(flange_pose, T_flange_cam, K, dist, px, py, target_base, normal_base):
    """The operator clicked (px, py) -- full-size color pixel -- where the detail REALLY is, with the
    camera pointed at target_base. Returns (detail point in base, miss vector in base = detail - target):
    the click's ray from the camera intersected with the wall plane through the target."""
    import cv2
    Tc = pose_to_T(flange_pose) @ np.asarray(T_flange_cam, dtype=float)
    x, y = cv2.undistortPoints(np.array([[[float(px), float(py)]]]), np.asarray(K, float),
                               None if dist is None else np.asarray(dist, float)).reshape(2)
    d = Tc[:3, :3] @ np.array([x, y, 1.0])
    C = Tc[:3, 3]
    n = np.asarray(normal_base, dtype=float)
    P = np.asarray(target_base, dtype=float)
    s = float((P - C) @ n) / float(d @ n)
    D = C + d * s
    return D, D - P


def map_frame(npz_path):
    """(origin_mm, u, v, n) of the heightmap's plane frame in the cloud frame, or None (old map)."""
    d = np.load(npz_path)
    if "frame_origin_m" not in d:
        return None
    return d["frame_origin_m"] * 1000.0, d["frame_u"], d["frame_v"], d["frame_n"]


def map_to_base(T_base_cloud, frame, u_mm, v_mm, h_mm):
    """Heightmap coordinates (u along the wall, v up, h towards the camera; mm, arrays) -> base xyz (mm)."""
    o, U, V, N = frame
    u_mm, v_mm, h_mm = (np.asarray(a, dtype=np.float64) for a in (u_mm, v_mm, h_mm))
    P = o + u_mm[..., None] * U + v_mm[..., None] * V + h_mm[..., None] * N
    return P @ T_base_cloud[:3, :3].T + T_base_cloud[:3, 3]


def normal_in_base(T_base_cloud, frame):
    """The wall normal (pointing out of the wall, towards where the camera was) in the base frame."""
    return T_base_cloud[:3, :3] @ frame[3]
