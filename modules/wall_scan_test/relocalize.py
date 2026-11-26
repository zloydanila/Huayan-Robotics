"""The robot was moved: find where it stands now relative to a scan it made before.

One camera frame from the new place (aimed at any part of the scanned wall, ~26 cm, best where
there are details: cracks, an edge, pits) is known in the NEW robot base (flange pose x hand-eye x
color<->depth). Found on the old scan's map, it ties the old map to the new base:

    T_newbase_cloud = T_newbase_frame @ inv(T_cloud_frame)

and then the trajectory, the dry run and "point the camera at" work from the new place.

Finding the frame on the map = patch_merge.register_patches (plane of the wall -> tilt and depth;
masked NCC of the high-passed relief + colour texture -> shift along the wall and rotation about
its normal; overlap -> depth offset/tilt), searched over the WHOLE map: after a move the shift
along the wall is unknown (the guess is "the robot didn't move" -- any move is just a far match).
A wall without details has no unique match: `info["ok"]` is False then, and nothing is trusted.

Units: clouds in metres (as the scans store them), 4x4 transforms in mm (as to_base.py).
"""
import json
import os
import time

import numpy as np
import open3d as o3d

MIN_SCORE = 0.35          # NCC of the best match (relief + texture, mean)
MIN_MARGIN = 0.08         # ... and better than the best match outside +-10 mm by this much (no look-alike)
MIN_OVERLAP_CM2 = 150.0   # the frame must overlap the map this much
FILE = "relocalized.json" # in the scan folder: the scan's map tied to a new robot position


def m_to_mm(T):
    T = np.array(T, dtype=float)
    T[:3, 3] *= 1000.0
    return T


def mm_to_m(T):
    T = np.array(T, dtype=float)
    T[:3, 3] /= 1000.0
    return T


def frame_cloud(depth_mm, color_bgr, ir_gray, intr: dict) -> o3d.geometry.PointCloud:
    """One capture -> point cloud (m, depth camera frame), the same processing as a scan frame."""
    import sys
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.dirname(os.path.dirname(here))
    for p in (os.path.join(repo, "modules", "ferret"), os.path.join(repo, "modules", "ferret", "tests", "single_shot")):
        if p not in sys.path:
            sys.path.insert(0, p)
    from single_shot_max_quality import process_capture
    from ferret_camera import Intrinsics
    from depth_pattern import apply_pattern
    from camera_color import fix_color
    keys = ("width", "height", "fx", "fy", "cx", "cy")
    return process_capture(apply_pattern(np.asarray(depth_mm, dtype=np.float32)), fix_color(color_bgr), ir_gray,
                           Intrinsics(**{k: intr[k] for k in keys}), depth_trunc_m=4.0)


def frame_cloud_from_shot(shot_dir: str) -> o3d.geometry.PointCloud:
    """A saved scan frame (shot_NN: depth_mm.npy, color.png, ir.png, meta.json) -> cloud (m)."""
    import cv2
    with open(os.path.join(shot_dir, "meta.json"), encoding="utf-8") as f:
        meta = json.load(f)
    return frame_cloud(np.load(os.path.join(shot_dir, "depth_mm.npy")), cv2.imread(os.path.join(shot_dir, "color.png")),
                       cv2.imread(os.path.join(shot_dir, "ir.png"), cv2.IMREAD_GRAYSCALE), meta["intrinsics"])


def locate(map_cloud_m: o3d.geometry.PointCloud, frame_m: o3d.geometry.PointCloud, init_frame_to_map_mm,
           search_mm: float = None, rot_deg: float = 4.0, cell_mm: float = 2.0, refine: bool = True):
    """Where the frame lies on the map: (T frame -> map cloud, mm 4x4; info). The search covers the
    whole map around the guess (search_mm default: the map's size)."""
    from patch_merge import register_patches
    P = np.asarray(map_cloud_m.points)
    if search_mm is None:
        ext = (P.max(axis=0) - P.min(axis=0)) * 1000.0
        search_mm = float(np.sort(ext)[-1]) + 200.0
    T, info = register_patches(map_cloud_m, frame_m, mm_to_m(init_frame_to_map_mm), search_mm=search_mm,
                               rot_deg=rot_deg, rot_step_deg=1.0, cell_mm=cell_mm, refine=refine)
    margin = info["score"] - info["second"]
    info["margin"] = round(float(margin), 3)
    info["ok"] = bool(info["score"] >= MIN_SCORE and margin >= MIN_MARGIN and info["overlap_cm2"] >= MIN_OVERLAP_CM2)
    if not info["ok"]:
        info["why"] = ("мало совпадение" if info["score"] < MIN_SCORE else
                       "похожих мест несколько -- наведите на участок с деталями" if margin < MIN_MARGIN else
                       "кадр почти не попадает на карту")
    return m_to_mm(T), info


def relocalize(run_dir: str, frame_m: o3d.geometry.PointCloud, T_newbase_frame_mm, T_oldbase_cloud_mm,
               map_ply: str = "stitched.ply", coarse_cell_mm: float = 4.0):
    """The scan's map -> the robot's NEW base. T_newbase_frame_mm: the frame's depth camera in the new base
    (flange pose x hand-eye x color<->depth). T_oldbase_cloud_mm: the map in the base it was scanned from
    (the guess: as if the robot had not moved). Returns (T_newbase_cloud_mm, info)."""
    A = o3d.io.read_point_cloud(os.path.join(run_dir, map_ply))
    init = np.linalg.inv(T_oldbase_cloud_mm) @ np.asarray(T_newbase_frame_mm)     # frame -> map if not moved
    t0 = time.monotonic()
    # coarse "where am I" over the whole map: 4 mm cells, no 0.1-deg refinement (~4x faster) ...
    T_map_frame, info = locate(A, frame_m, init, cell_mm=coarse_cell_mm, refine=coarse_cell_mm <= 2.0)
    if info["ok"]:
        # 2nd pass from the match found: a small window, fine rotation. The coarse pass starts from a guess
        # off by the whole move (metres, ~10 deg) -- its plane alignment and 1-deg rotation grid leave a few mm
        T2, info2 = locate(A, frame_m, T_map_frame, search_mm=30.0, rot_deg=1.0)
        if info2["ok"]:
            T_map_frame, info = T2, dict(info2, coarse_score=info["score"])
    T_newbase_cloud = np.asarray(T_newbase_frame_mm) @ np.linalg.inv(T_map_frame)
    moved = T_newbase_cloud @ np.linalg.inv(T_oldbase_cloud_mm)                 # old base -> new base
    info.update(seconds=round(time.monotonic() - t0, 1),
                moved_mm=round(float(np.linalg.norm(moved[:3, 3])), 1),
                moved_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(moved[:3, :3]) - 1) / 2, -1, 1)))), 2))
    return T_newbase_cloud, info


def save(run_dir: str, T_newbase_cloud_mm, info: dict):
    with open(os.path.join(run_dir, FILE), "w", encoding="utf-8") as f:
        json.dump(dict(T_base_cloud_mm=np.asarray(T_newbase_cloud_mm).tolist(), info=info,
                       created=time.strftime("%Y-%m-%d %H:%M:%S")), f, indent=2, ensure_ascii=False)


def load(run_dir: str):
    """(T_base_cloud_mm, created) if the scan was tied to a new robot position, else None."""
    fn = os.path.join(run_dir, FILE)
    if not os.path.isfile(fn):
        return None
    with open(fn, encoding="utf-8") as f:
        d = json.load(f)
    return np.array(d["T_base_cloud_mm"], dtype=float), d.get("created")


def relocalize_job(run_dir: str, raws: list, T_oldbase_cloud_mm, map_ply: str = "stitched.ply",
                   coarse_cell_mm: float = 4.0):
    """Worker-process body (picklable, plain data in / out): raws = [(depth_mm, color_bgr, ir_gray, intr dict,
    T_newbase_frame_mm)], the first frame is the reference. The frames are joined by the robot poses
    (hand-eye) into one wider patch -- two frames 13 cm apart pin the rotation about the wall normal ~2x
    better than one (tested 2026-11-26: 3.8 -> 2.4 mm at the wall). Returns (T_newbase_cloud_mm as list, info)."""
    T0 = np.asarray(raws[0][4], dtype=float)
    patch = frame_cloud(*raws[0][:4])
    for depth, color, ir, intr, Tk in raws[1:]:
        c = frame_cloud(depth, color, ir, intr)
        c.transform(mm_to_m(np.linalg.inv(T0) @ np.asarray(Tk, dtype=float)))
        patch += c
    patch = patch.voxel_down_sample(0.0015)
    T, info = relocalize(run_dir, patch, T0, np.asarray(T_oldbase_cloud_mm, dtype=float), map_ply, coarse_cell_mm)
    info["frames"] = len(raws)
    return np.asarray(T).tolist(), info


VERIFY_MAX_MM = 4.0      # the wall seen now vs where the map says it is: more than this = the robot was moved


def verify_job(run_dir: str, raw, T_base_cloud_mm, map_ply: str = "stitched.ply"):
    """Worker-process body: is the scan's tie to the robot still right? One frame (depth, color, ir, intr,
    T_base_frame mm) is found on the map in a SMALL window around where the tie puts it. Returns dict:
    matched (a unique match was found), shift_mm (mean displacement of the frame's points between the
    tie's placement and the wall's), score."""
    A = o3d.io.read_point_cloud(os.path.join(run_dir, map_ply))
    depth, color, ir, intr, T_frame = raw
    fr = frame_cloud(depth, color, ir, intr)
    init = np.linalg.inv(np.asarray(T_base_cloud_mm, float)) @ np.asarray(T_frame, float)
    # only the part of the map around where the frame should be (+ the search window): the whole wall made
    # the correlation ~8x bigger -- 50 s on a 2-patch wall (2026-11-26) for a +-40 mm check
    Pf = np.asarray(fr.points) * 1000.0
    Pf = Pf @ init[:3, :3].T + init[:3, 3]
    lo, hi = Pf.min(axis=0) - 80.0, Pf.max(axis=0) + 80.0
    A = A.crop(o3d.geometry.AxisAlignedBoundingBox(lo / 1000.0, hi / 1000.0))
    T, info = locate(A, fr, init, search_mm=40.0, rot_deg=1.5)
    P = np.asarray(fr.points)[::200] * 1000.0
    d = np.linalg.norm((P @ T[:3, :3].T + T[:3, 3]) - (P @ init[:3, :3].T + init[:3, 3]), axis=1)
    return dict(matched=bool(info["ok"]), shift_mm=round(float(d.mean()), 1), score=info["score"])
