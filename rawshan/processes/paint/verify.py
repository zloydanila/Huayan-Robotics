"""Is the part still where it was scanned? (review 2026-12-04, P0 item 2)

The spray plan is computed from the scan; between the scan and «Покрасить» the part may have been touched.
The path runs 18 cm off the surface: a part moved by 3-5 cm means the nozzle hits it or the paint misses.
The plaster dry run checks the wall at its first stroke (scan/relocalize.verify_job); this is the same for
a part:

  1. the camera goes to one of the scan's own views (shot_*/meta.json: a pose the arm has already been at
     with this part, re-checked with the GUN on the flange by collide.Checker), up first, across, down;
  2. one frame -> points in the base (hand-eye) -> what is above the table near the model;
  3. ICP of those points to the scan's model.ply (point to plane); the shift = mean displacement of the
     frame's points by the correction;
  4. back to where the run started (the path was checked from there), then the run itself.

Verdict: shift <= MAX_SHIFT_MM and a confident match -> go; a confident shift above that -> stop (scan the
part again); not confident (the camera saw too little of the part) -> the air run goes on with a warning,
painting stops.
"""
import glob
import json
import os

import numpy as np

MAX_SHIFT_MM = 3.0
MIN_FITNESS = 0.5            # share of the frame's part points that found the model within ICP_DIST_MM
MIN_POINTS = 1500            # part points in the frame (after thinning)
ICP_DIST_MM = 15.0
VOXEL_MM = 3.0
TABLE_BAND_MM = 12.0         # points this close to the table are the table
CROP_MM = 60.0               # the frame is cut to the model's box + this
SAFE_UP_MM = 60.0            # the move to the view: up to this above the higher of the two poses
VIEW_SPEED_MM_S = 60.0


def shot_poses(folder: str) -> list:
    out = []
    for m in sorted(glob.glob(os.path.join(folder, "shot_*", "meta.json"))):
        try:
            with open(m, encoding="utf-8") as f:
                out.append([float(v) for v in json.load(f)["pose"][:6]])
        except (OSError, ValueError, KeyError):
            continue
    return out


def view_route(start_pose, view_pose) -> list:
    """start -> up -> across (turning) -> down to the view: flange poses."""
    z = max(float(start_pose[2]), float(view_pose[2])) + SAFE_UP_MM
    up = list(start_pose[:2]) + [z] + list(start_pose[3:6])
    over = list(view_pose[:2]) + [z] + list(view_pose[3:6])
    return [up, over, list(view_pose[:6])]


def pick_view(folder: str, start_pose, checker=None, ik_ok=None):
    """The nearest of the scan's views reachable safely from start_pose. -> (route, why_not)."""
    poses = shot_poses(folder)
    if not poses:
        return None, "в скане нет снимков (shot_*/meta.json)"
    order = sorted(poses, key=lambda p: float(np.linalg.norm(np.subtract(p[:3], start_pose[:3]))))
    why = "ни один вид скана не годится"
    for p in order[:12]:
        route = view_route(start_pose, p)
        if checker is not None:
            rep = checker.check_route(start_pose, route)
            if not rep["ok"]:
                why = "к видам скана не проехать: " + rep["issues"][0][1]
                continue
        if ik_ok is not None:
            ok, t = ik_ok(route)
            if not ok:
                why = "к видам скана не проехать: " + t
                continue
        return route, ""
    return None, why


def verify_job(model_ply: str, depth_mm, intr: dict, T_base_depth, table: dict = None) -> dict:
    """Worker-process body. -> dict(matched, shift_mm, turn_deg, fitness, points)."""
    import open3d as o3d
    from rawshan.scan.object.cloud import object_cloud_job
    from rawshan.scan.object.geometry import transform
    M = np.asarray(o3d.io.read_point_cloud(model_ply).points) * 1000.0
    pc, _ = object_cloud_job(depth_mm, None, None, intr)
    P = transform(T_base_depth, np.asarray(pc, float) * 1000.0)
    return match(P, M, table)


def match(P_base_mm, model_mm, table: dict = None) -> dict:
    """A frame's points (base, mm) against the scan's model (mm): ICP, how far the frame's points move."""
    import open3d as o3d
    from rawshan.scan.object.geometry import rotation_deg, transform
    from rawshan.scan.object import table as TBL
    M = np.asarray(model_mm, float)
    P = np.asarray(P_base_mm, float)
    out = dict(matched=False, shift_mm=0.0, turn_deg=0.0, fitness=0.0, points=0)
    if len(M) < 1000:
        out["why"] = "в model.ply мало точек"
        return out
    lo, hi = M.min(axis=0) - CROP_MM, M.max(axis=0) + CROP_MM
    P = P[((P >= lo) & (P <= hi)).all(axis=1)] if len(P) else P.reshape(0, 3)
    if table is not None and len(P):
        P = P[TBL.height(table, P) > TABLE_BAND_MM]
    src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)).voxel_down_sample(VOXEL_MM)
    out["points"] = len(src.points)
    if len(src.points) < MIN_POINTS:
        out["why"] = f"камера видит мало детали ({len(src.points)} точек)"
        return out
    dst = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(M)).voxel_down_sample(VOXEL_MM)
    dst.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=4 * VOXEL_MM, max_nn=30))
    reg = o3d.pipelines.registration.registration_icp(
        src, dst, ICP_DIST_MM, np.eye(4), o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50))
    T = np.asarray(reg.transformation)
    S = np.asarray(src.points)
    d = np.linalg.norm(transform(T, S) - S, axis=1)
    # how well it fitted BEFORE the correction too: a part moved farther than ICP_DIST_MM finds nothing
    before = o3d.pipelines.registration.evaluate_registration(src, dst, ICP_DIST_MM, np.eye(4))
    out.update(shift_mm=round(float(d.mean()), 1), turn_deg=round(rotation_deg(np.eye(3), T[:3, :3]), 2),
               fitness=round(float(reg.fitness), 3), fitness_before=round(float(before.fitness), 3),
               rmse_mm=round(float(reg.inlier_rmse), 2))
    out["matched"] = reg.fitness >= MIN_FITNESS
    if not out["matched"]:
        out["why"] = (f"кадр не совпал с моделью ({reg.fitness:.2f}) -- деталь сдвинута больше чем на "
                      f"{ICP_DIST_MM:.0f} мм или другая деталь")
    return out


def verdict(r: dict):
    """-> ('ok' | 'moved' | 'unsure', text for the operator)."""
    if not r.get("matched"):
        why = r.get("why") or f"совпадение {r.get('fitness', 0):.2f}"
        if r.get("points", 0) >= MIN_POINTS and r.get("fitness_before", 1.0) < 0.2:
            return "moved", f"деталь не там, где по скану: {why}"
        return "unsure", f"сверка детали неуверенная: {why}"
    if r["shift_mm"] > MAX_SHIFT_MM:
        return "moved", (f"деталь сдвинута на {r['shift_mm']:.1f} мм (поворот {r['turn_deg']:.1f}°) после скана -- "
                         "снимите её заново («Скан детали») и постройте траекторию")
    return "ok", f"деталь на месте: расхождение со сканом {r['shift_mm']:.1f} мм (совпадение {r['fitness']:.2f})"
