"""A wall bigger than one scan: several scans ("patches") placed into one
frame and merged into one heightmap / fill plan.

Folder: tests/walls/<id>/
    wall.json       name, patches [{run, station, placed_by, T (4x4, patch -> wall), info}]
    merged.ply      all patches in the wall frame (downsampled)
    heightmap.npz / heightmap.png   -- the same files a single scan has, so
    fill_plan.fill_plan_for_run() works on a wall folder unchanged

How a patch is placed:
  * the first one defines the wall frame (T = identity);
  * same robot STATION as an already placed patch (the robot wasn't moved):
    the robot poses give the start (a few mm along the wall), the wall-based
    join refines it in a small window -- poses alone are off in DEPTH/TILT
    when the camera isn't square to the base axes (no hand-eye calibration);
  * a new station (robot moved): by the wall itself (patch_merge.register_patches)
    against everything placed so far, starting from "next to patch N on the
    left/right/above/below". Overlap with the neighbour should be >= 10 cm.
After every change all patches' depth offset/tilt are re-solved together from
all overlaps at once (seam_adjust.solve_corrections, patches = frames), so a
patch with two neighbours gets its tilt from both.
"""
import json
import os
import re
import time

import numpy as np
import open3d as o3d

from patch_merge import register_patches, plane_frame

WALLS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tests", "walls")
RUNS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tests", "debug_runs")
VOXEL_M = 0.0015
ORIENT_TOL_DEG = 0.3          # same station: tool orientation must match this well for pose placement
MIN_OVERLAP_WARN_MM = 100.0
DIRECTIONS = ("right", "left", "up", "down")


def _wall_dir(wid):
    if not re.match(r"^[A-Za-z0-9_-]{1,40}$", wid):
        raise ValueError("bad wall id")
    return os.path.join(WALLS_DIR, wid)


def list_walls():
    os.makedirs(WALLS_DIR, exist_ok=True)
    out = []
    for wid in sorted(os.listdir(WALLS_DIR), reverse=True):
        p = os.path.join(WALLS_DIR, wid, "wall.json")
        if os.path.isfile(p):
            with open(p, encoding="utf-8") as f:
                w = json.load(f)
            out.append(summary(w))
    return out


def summary(w):
    return {k: w.get(k) for k in ("id", "name", "created", "stations", "result")} | {
        "patches": [{k: p.get(k) for k in ("run", "station", "placed_by", "info")} for p in w["patches"]]}


def create_wall(name: str):
    wid = time.strftime("%Y%m%d_%H%M%S")
    d = _wall_dir(wid)
    os.makedirs(d, exist_ok=True)
    w = dict(id=wid, name=(name or "Стена").strip()[:60], created=time.strftime("%Y-%m-%d %H:%M"),
             stations=1, patches=[], result=None)
    _save(w)
    return summary(w)


def load_wall(wid):
    with open(os.path.join(_wall_dir(wid), "wall.json"), encoding="utf-8") as f:
        return json.load(f)


def _save(w):
    with open(os.path.join(_wall_dir(w["id"]), "wall.json"), "w", encoding="utf-8") as f:
        json.dump(w, f, indent=2, ensure_ascii=False)


def _run_info(run):
    d = os.path.join(RUNS_DIR, run)
    plan = json.load(open(os.path.join(d, "scan_plan.json"), encoding="utf-8"))
    pose0 = json.load(open(os.path.join(d, "shot_01", "meta.json")))["pose"]
    return plan, pose0


def _load_patch(run):
    pcd = o3d.io.read_point_cloud(os.path.join(RUNS_DIR, run, "stitched.ply"))
    return pcd.voxel_down_sample(VOXEL_M)


def _pose_transform(run_b, run_a, check_orientation: bool = True):
    """B -> A from the robot poses (same station). None if not applicable."""
    plan_a, pose_a = _run_info(run_a)
    plan_b, pose_b = _run_info(run_b)
    ca, cb = plan_a["calibration"], plan_b["calibration"]
    if (ca["distance"]["axis"], ca["distance"]["sign"]) != (cb["distance"]["axis"], cb["distance"]["sign"]):
        return None, "разная калибровка дистанции"
    if (plan_a["plan"]["x_axis"], plan_a["plan"]["y_axis"]) != (plan_b["plan"]["x_axis"], plan_b["plan"]["y_axis"]):
        return None, "разные оси скана"
    dang = max(abs((pose_a[k] - pose_b[k] + 180) % 360 - 180) for k in (3, 4, 5))
    if check_orientation and dang > ORIENT_TOL_DEG:
        return None, f"ориентация руки отличается на {dang:.1f}°"
    xa, ya, da, ds = plan_a["plan"]["x_axis"], plan_a["plan"]["y_axis"], ca["distance"]["axis"], ca["distance"]["sign"]
    d = np.subtract(pose_b[:3], pose_a[:3])
    T = np.eye(4)
    R = _camera_rotation(run_a, run_b)
    if R is not None:   # measured camera axes (camera_axes.py): correct in depth too
        T[:3, 3] = R @ d / 1000.0
        return T, "по осям камеры"
    T[:3, 3] = np.array([-d[xa], -d[ya], -ds * d[da]]) / 1000.0
    return T, ""


def _to_base():
    import sys
    he = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "hand_eye")
    if he not in sys.path:
        sys.path.insert(0, he)
    import to_base
    return to_base


def _base_reference(w, moved: bool):
    """Index of the wall patch whose robot-base placement is valid in the robot's CURRENT base, or
    (None, why). Not moved: the latest patch of the current station. Moved: a patch the robot was
    re-tied to from the new place (relocalized.json, the newest one)."""
    TB = _to_base()
    if TB.calibration() is None:
        return None, "камера не откалибрована на руке"
    if not moved:
        same = [i for i, p in enumerate(w["patches"]) if p["station"] == int(w.get("stations", 1))]
        return (same[-1], "") if same else (None, "нет участков с этого места")
    best, t_best = None, ""
    for i, p in enumerate(w["patches"]):
        rl = TB.relocalized(os.path.join(RUNS_DIR, p["run"]))
        if rl is not None and str(rl[1]) > t_best:
            best, t_best = i, str(rl[1])
    if best is None:
        return None, ("робот переставлен, но ни к одному участку стены не привязан с нового места -- "
                      "нажмите «Робот переставлен — привязаться» у одного из участков, потом добавляйте")
    return best, ""


def _base_transform(run_new, run_ref):
    """new patch -> reference patch (metres, 4x4) through the robot base: both scans' clouds are known in
    the base (hand-eye; the reference possibly re-tied after a move). ~1.5 mm along the wall."""
    TB = _to_base()
    Tb_new = TB.base_from_cloud(os.path.join(RUNS_DIR, run_new))
    Tb_ref = TB.base_from_cloud(os.path.join(RUNS_DIR, run_ref))
    if Tb_new is None or Tb_ref is None:
        return None
    T = np.linalg.inv(Tb_ref) @ Tb_new
    T[:3, 3] /= 1000.0
    return T


def _camera_rotation(*runs):
    """Base -> camera rotation measured inside the given scans (cached next to each scan; ~1 min the
    first time). Averaged over the scans that have it; None if none could be measured."""
    import camera_axes as CA
    Rs = []
    for run in runs:
        d = os.path.join(RUNS_DIR, run)
        est = CA.load_for_run(d)
        if est is None:
            try:
                est = CA.estimate_for_run(d)
            except Exception:
                est = None
        if est is not None and est.get("pairs_used", 0) >= 4 and est.get("resid_mm", 99) < 4.0:
            Rs.append(np.array(est["R"]))
    if not Rs:
        return None
    U, _, Vt = np.linalg.svd(sum(Rs))   # mean rotation
    return U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt


def _merged(w, clouds, exclude=None):
    m = o3d.geometry.PointCloud()
    for i, (p, c) in enumerate(zip(w["patches"], clouds)):
        if i == exclude:
            continue
        cc = o3d.geometry.PointCloud(c)
        cc.transform(np.array(p["T"]))
        m += cc
    return m


def _adjacent_init(w, clouds, neighbor: int, direction: str, new_cloud):
    """Rough placement: the new patch beside `neighbor`, overlapping ~MIN_OVERLAP_WARN_MM (searched +-250 mm)."""
    nb = o3d.geometry.PointCloud(clouds[neighbor])
    nb.transform(np.array(w["patches"][neighbor]["T"]))
    o, n, u, v = plane_frame(np.asarray(nb.points))
    pn = (np.asarray(nb.points) - o)
    pb = np.asarray(new_cloud.points)
    # camera orientation roughly the same at every station (perpendicular to the wall, not rolled):
    # B's extent measured along the wall's own u / v
    nu, nv = pn @ u * 1000, pn @ v * 1000
    bu, bv = (pb - pb.mean(axis=0)) @ u * 1000, (pb - pb.mean(axis=0)) @ v * 1000
    bw = np.percentile(bu, 99) - np.percentile(bu, 1)
    bh = np.percentile(bv, 99) - np.percentile(bv, 1)
    cu, cv = np.median(nu), np.median(nv)
    if direction == "right":
        cu = np.percentile(nu, 99) - MIN_OVERLAP_WARN_MM + bw / 2
    elif direction == "left":
        cu = np.percentile(nu, 1) + MIN_OVERLAP_WARN_MM - bw / 2
    elif direction == "up":
        cv = np.percentile(nv, 99) - MIN_OVERLAP_WARN_MM + bh / 2
    elif direction == "down":
        cv = np.percentile(nv, 1) + MIN_OVERLAP_WARN_MM - bh / 2
    target = o + (u * cu + v * cv) / 1000.0
    T = np.eye(4)
    T[:3, 3] = target - pb.mean(axis=0)
    return T


def add_patch(wid, run, moved: bool = False, neighbor: int = -1, direction: str = "right"):
    w = load_wall(wid)
    if any(p["run"] == run for p in w["patches"]):
        raise ValueError("этот скан уже в стене")
    if not os.path.isfile(os.path.join(RUNS_DIR, run, "stitched.ply")):
        raise ValueError("у скана нет stitched.ply")
    if direction not in DIRECTIONS:
        raise ValueError("направление: right/left/up/down")
    clouds = [_load_patch(p["run"]) for p in w["patches"]]
    new = _load_patch(run)
    if moved and w["patches"]:
        w["stations"] = int(w.get("stations", 1)) + 1
    station = int(w.get("stations", 1))
    info, placed_by = {}, "first"
    if not w["patches"]:
        T = np.eye(4)
    else:
        same = [i for i, p in enumerate(w["patches"]) if p["station"] == station]
        T = None
        # 1st choice: the robot base (hand-eye calibrated; after a move, re-tied to a patch). Exact to
        # ~1.5 mm by itself; the overlap then only refines it in a small window.
        ref, why_base = _base_reference(w, moved)
        Tb = None if ref is None else _base_transform(run, w["patches"][ref]["run"])
        if Tb is not None:
            init = np.array(w["patches"][ref]["T"]) @ Tb
            try:
                T, reg = register_patches(_merged(w, clouds), new, init, search_mm=30.0, rot_deg=1.0)
                c = np.asarray(new.points).mean(axis=0)
                shift = float(np.linalg.norm((T[:3, :3] @ c + T[:3, 3]) - (init[:3, :3] @ c + init[:3, 3])) * 1000)
                if reg.get("overlap_cm2", 0) < 50 or shift > 15.0:
                    T, reg = init, dict(note="без уточнения по перекрытию" + (f" (стена сдвигала на {shift:.0f} мм)"
                                                                               if shift > 15.0 else " (мало перекрытия)"))
                else:
                    reg["robot_vs_wall_mm"] = round(shift, 1)
            except Exception as e:
                T, reg = init, dict(note=f"без уточнения по перекрытию: {e}")
            placed_by = "robot"
            info.update(reg)
            info["reference"] = w["patches"][ref]["run"]
        elif moved and why_base.startswith("робот переставлен"):
            raise ValueError(why_base)          # calibrated, but not re-tied: refuse rather than guess
        if T is None and same and not moved:
            # Same station: the robot poses put the patch within a few mm ALONG the wall, but not in
            # depth/tilt -- the camera's optical axis isn't parallel to the base axis that holds the
            # distance (no hand-eye calibration yet), so a 10 cm move along the wall also changes the
            # depth by ~sin(angle) * 10 cm (seen: 8-9 mm, 13 mm/m on 2026-11-18 08:21/08:25).
            # -> poses = start, the wall itself = the answer, in a small search window.
            ref = same[-1]
            Tp, why = _pose_transform(run, w["patches"][ref]["run"])
            if Tp is not None:
                init = np.array(w["patches"][ref]["T"]) @ Tp
                T, reg = register_patches(_merged(w, clouds), new, init, search_mm=40.0, rot_deg=1.5)
                placed_by = "poses+wall"
                info.update(reg)
                if why:
                    info["poses"] = why
                # how far the wall moved the pose placement (small = poses and wall agree)
                c = np.asarray(new.points).mean(axis=0)
                info["pose_vs_wall_mm"] = round(float(np.linalg.norm((T[:3, :3] @ c + T[:3, 3]) - (init[:3, :3] @ c + init[:3, 3])) * 1000), 1)
            else:
                info["note"] = f"по позам нельзя ({why}) -- склейка по стене"
        if T is None:
            nbi = neighbor if 0 <= neighbor < len(w["patches"]) else len(w["patches"]) - 1
            Tp = None
            if same and not moved:   # same station, only the orientation changed: poses still give a close start
                Tp, _ = _pose_transform(run, w["patches"][same[-1]]["run"], check_orientation=False)
            if Tp is not None:
                init, search = np.array(w["patches"][same[-1]]["T"]) @ Tp, 80.0
            else:
                init, search = _adjacent_init(w, clouds, nbi, direction, new), 250.0
            T, reg = register_patches(_merged(w, clouds), new, init, search_mm=search, rot_deg=4.0)
            placed_by = "wall"
            info.update(reg)
    w["patches"].append(dict(run=run, station=station, placed_by=placed_by, T=np.asarray(T).tolist(), info=info))
    clouds.append(new)
    _rebuild(w, clouds)
    return summary(w)


def remove_patch(wid, index: int):
    w = load_wall(wid)
    if not 0 <= index < len(w["patches"]):
        raise ValueError("нет такого участка")
    if index == 0 and len(w["patches"]) > 1:
        raise ValueError("первый участок задаёт систему координат стены -- удалите сначала остальные")
    w["patches"].pop(index)
    clouds = [_load_patch(p["run"]) for p in w["patches"]]
    _rebuild(w, clouds)
    return summary(w)


def _rebuild(w, clouds):
    """Joint depth offset/tilt over all overlaps, then the merged cloud, heightmap and stats."""
    d = _wall_dir(w["id"])
    for name in os.listdir(d):
        if name.startswith("fill_"):
            os.remove(os.path.join(d, name))   # plans of the old geometry
    if not clouds:
        w["result"] = None
        _save(w)
        return
    placed = []
    for p, c in zip(w["patches"], clouds):
        cc = o3d.geometry.PointCloud(c)
        cc.transform(np.array(p["T"]))
        placed.append(cc)
    if len(placed) > 1:
        try:
            placed = _joint_depth(w, placed)
        except Exception as e:
            w.setdefault("warnings", []).append(f"общее выравнивание пропущено: {e}")
    merged = o3d.geometry.PointCloud()
    for c in placed:
        merged += c
    o3d.io.write_point_cloud(os.path.join(d, "merged.ply"), merged)
    from wall_heightmap import compute_wall_heightmap, CELL_SIZE_MM
    from fill_plan import save_heightmap_npz
    hm = compute_wall_heightmap(merged)
    save_heightmap_npz(hm, os.path.join(d, "heightmap.npz"), CELL_SIZE_MM)
    _save_png(hm, os.path.join(d, "heightmap.png"))
    from report import wall_stats
    st = wall_stats(hm["heightmap_mm"])
    u0, u1, v0, v1 = hm["extent_mm"]
    w["result"] = dict(heightmap=f"/rawshan/walls/{w['id']}/heightmap.png", std_mm=st["std_mm"],
                       p05_mm=st["p05_mm"], p95_mm=st["p95_mm"],
                       size_mm=[round(u1 - u0), round(v1 - v0)], updated=time.strftime("%Y-%m-%d %H:%M:%S"))
    _save(w)


def _joint_depth(w, placed):
    """All patches' offset/tilt along the wall normal from all overlaps at once (patch 0 fixed by the gauge)."""
    from seam_adjust import _plane_basis, solve_corrections, CELL_MM
    pts = [np.asarray(c.points) for c in placed]
    o, n, u, v = _plane_basis(np.vstack(pts))
    cells, centers = [], []
    allst = np.vstack([np.c_[(p - o) @ u, (p - o) @ v] for p in pts]) * 1000
    lo = allst.min(axis=0)
    shape = (int((allst[:, 1].max() - lo[1]) / CELL_MM) + 1, int((allst[:, 0].max() - lo[0]) / CELL_MM) + 1)
    for p in pts:
        d = p - o
        s, t, h = (d @ u) * 1000, (d @ v) * 1000, (d @ n) * 1000
        iu = ((s - lo[0]) / CELL_MM).astype(np.int64)
        iv = ((t - lo[1]) / CELL_MM).astype(np.int64)
        flat = iv * shape[1] + iu
        cnt = np.bincount(flat, minlength=shape[0] * shape[1])
        hs = np.bincount(flat, weights=h, minlength=shape[0] * shape[1])
        ss = np.bincount(flat, weights=s, minlength=shape[0] * shape[1])
        ts = np.bincount(flat, weights=t, minlength=shape[0] * shape[1])
        keep = np.nonzero(cnt >= 3)[0]
        cells.append({int(k): (hs[k] / cnt[k], ss[k] / cnt[k], ts[k] / cnt[k], 0.0, 0.0) for k in keep})
        centers.append((float(s.mean()), float(t.mean())))
    params, _, stats = solve_corrections(cells, centers, shared_bowl=False)
    # gauge in solve_corrections is "mean correction = 0"; re-reference to patch 0 (the wall frame)
    a0, b0, c0 = params[0]
    out = []
    for c, p, (a, b, cc), sc in zip(placed, pts, params, centers):
        d = p - o
        s, t = (d @ u) * 1000, (d @ v) * 1000
        sc0 = centers[0]
        corr = (a + b * (s - sc[0]) / 100 + cc * (t - sc[1]) / 100) - (a0 + b0 * (s - sc0[0]) / 100 + c0 * (t - sc0[1]) / 100)
        q = o3d.geometry.PointCloud()
        q.points = o3d.utility.Vector3dVector(p + (corr / 1000.0)[:, None] * n[None, :])
        if c.has_colors():
            q.colors = c.colors
        out.append(q)
    w["joint"] = dict(pairs=stats["pairs"], before_rms_mm=round(stats["before_rms_mm"], 3), after_rms_mm=round(stats["after_rms_mm"], 3))
    return out


def _save_png(hm, path):
    from report import save_heightmap_png
    u0, u1, v0, v1 = hm["extent_mm"]
    save_heightmap_png(hm["heightmap_mm"], hm["extent_mm"], path, title_prefix=f"стена {u1 - u0:.0f}×{v1 - v0:.0f} мм   ")
