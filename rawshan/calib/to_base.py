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

from rawshan.core.paths import RUNS_DIR, calib_file


def camera_pair():
    """Load each file once. Legacy installations have no pair_id on either side."""
    from rawshan.calib import color_depth
    try:
        with open(calib_file("hand_eye.json"), encoding="utf-8") as f:
            he = json.load(f)
        with open(color_depth.RESULT_FILE, encoding="utf-8") as f:
            cd = json.load(f)
    except FileNotFoundError:
        return None, None
    if he.get("pair_id") != cd.get("pair_id"):
        raise RuntimeError("Разные серии hand_eye и color_depth. Восстановите оба файла из одной копии")
    return (np.array(he["T_flange_cam"], float), np.array(cd["T_color_depth"], float)), he.get("pair_id")


def calibration():
    """(T_flange_color, T_color_depth) or None if either calibration file is missing."""
    return camera_pair()[0]


def pose_to_T(p):
    from rawshan.calib.collect import pose_to_T as f
    return f(p)


def base_from_cloud(run_dir, calib=None, original: bool = False):
    """4x4 (mm): cloud frame of the scan (depth camera of shot 1, in MM) -> robot base. None without
    calibration or without the first shot's pose. If the robot was moved and the scan re-found from the
    new place (relocalize.py -> relocalized.json), THAT is the answer, unless original=True (the base the
    scan was made from)."""
    if os.path.isfile(os.path.join(run_dir, "wall.json")):
        ref = wall_reference(run_dir)
        if ref is None:
            return None
        d, T_patch_wall = ref
        Tb = base_from_cloud(d, calib, original)
        return None if Tb is None else Tb @ np.linalg.inv(T_patch_wall)
    if not original:
        rl = relocalized(run_dir)
        if rl is not None:
            return rl[0]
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


AIM_FILE = calib_file("aim_correction.json")        # learnt on this robot: not in git
CHECKS_FILE = calib_file("point_checks.json")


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


def stitch_rotation(flange_pose, calib=None):
    """Rotation base -> depth camera (3x3) for a scan's frames (the tool orientation is the same for all
    of them): what pose_graph_stitch needs to turn the robot's moves into camera-frame shifts exactly,
    instead of the 'camera axes = base axes up to signs' formula. None without calibration."""
    calib = calib or calibration()
    if calib is None:
        return None
    T_flange_color, T_color_depth = calib
    R = pose_to_T(flange_pose)[:3, :3] @ T_flange_color[:3, :3] @ T_color_depth[:3, :3]
    return R.T



# --- the robot moved since the scan (relocalize.py) ------------------------------------------------

def wall_reference(folder):
    """A wall (wall.json: patches placed in the frame of its first patch) is tied to the robot through ONE patch:
    the one tied most recently -- re-found after a move (relocalized.json) or else the latest scanned (the robot
    stood there last). Returns (that patch's scan folder, T patch -> wall in mm), or None (no patches)."""
    with open(os.path.join(folder, "wall.json"), encoding="utf-8") as f:
        w = json.load(f)
    runs = RUNS_DIR
    best = None
    for p in w.get("patches", []):
        d = os.path.join(runs, p["run"])
        r = p["run"]
        t = f"{r[0:4]}-{r[4:6]}-{r[6:8]} {r[9:11]}:{r[11:13]}:{r[13:15]}"     # scanned at
        fn = os.path.join(d, "relocalized.json")
        if os.path.isfile(fn):
            with open(fn, encoding="utf-8") as f:
                t = max(t, json.load(f).get("created", t))
        if best is None or t >= best[0]:
            T = np.array(p["T"], dtype=float)
            T[:3, 3] *= 1000.0
            best = (t, d, T)
    return None if best is None else (best[1], best[2])


def scan_dir_for(folder):
    """A wall folder -> the scan folder of its reference patch (wall_reference); a scan folder -> itself."""
    if not os.path.isfile(os.path.join(folder, "wall.json")):
        return folder
    ref = wall_reference(folder)
    return folder if ref is None else ref[0]


def scan_pose(folder):
    """The flange pose (orientation!) the map was seen from, in the robot's CURRENT base: the first shot of the
    scan (of the wall's reference patch), carried over a move if the scan was re-found since."""
    d = scan_dir_for(folder)
    with open(os.path.join(d, "shot_01", "meta.json"), encoding="utf-8") as f:
        pose = json.load(f)["pose"]
    return move_pose(base_moved(d), pose)


def relocalized(run_dir):
    """(T_base_cloud mm in the CURRENT base, created) if the scan was re-found after a move, else None."""
    fn = os.path.join(scan_dir_for(run_dir), "relocalized.json")
    if not os.path.isfile(fn):
        return None
    with open(fn, encoding="utf-8") as f:
        d = json.load(f)
    return np.array(d["T_base_cloud_mm"], dtype=float), d.get("created")


def base_moved(run_dir):
    """4x4 (mm): the scan's original base -> the current base (identity if not relocalized / unknown).
    For a wall: of its reference patch."""
    run_dir = scan_dir_for(run_dir)
    rl = relocalized(run_dir)
    T_old = base_from_cloud(run_dir, original=True)
    if rl is None or T_old is None:
        return np.eye(4)
    return rl[0] @ np.linalg.inv(T_old)


def R_to_rpy(R):
    """Inverse of collect.rpy_to_R (R = Rz @ Ry @ Rx, fixed axes): (rx, ry, rz) deg."""
    R = np.asarray(R, dtype=float)
    ry = np.degrees(np.arcsin(np.clip(-R[2, 0], -1.0, 1.0)))
    rx = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
    rz = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
    return [float(rx), float(ry), float(rz)]


def move_pose(M, pose):
    """A flange pose [x, y, z, rx, ry, rz] carried by the rigid move M (4x4, mm)."""
    T = np.asarray(M, dtype=float) @ pose_to_T(pose)
    return [float(v) for v in T[:3, 3]] + R_to_rpy(T[:3, :3])


def vertical_in_map(folder):
    """The robot's +Z (up -- true vertical if the robot's base is level) in the map's axes: (along u, along v,
    along the normal n towards the camera). None without calibration / an old map."""
    T = base_from_cloud(folder)
    npz = os.path.join(folder, "heightmap.npz")
    fr = map_frame(npz) if os.path.isfile(npz) else None
    if T is None or fr is None:
        return None
    z = T[:3, :3].T @ np.array([0.0, 0.0, 1.0])
    return float(z @ fr[1]), float(z @ fr[2]), float(z @ fr[3])


def wall_lean(folder):
    """The wall's lean from vertical, mm per metre of height: + = the top leans AWAY from the robot (the same sign
    as plumb.describe). From hand-eye: exact up to how level the robot's base stands. None if unknown."""
    z = vertical_in_map(folder)
    if z is None:
        return None
    zu, zv, zn = z
    return 1000.0 * zn / max(1e-9, float(np.hypot(zu, zv)))
