"""Dry run of the application path: the arm drives the CAMERA along the strokes.

The camera's optical axis goes exactly through each path point (the yellow cross in the middle
of the color picture rides on the stroke), standoff_mm in front of the finished surface of the
stroke's level -- the scan distance, so the operator can watch on the live picture whether the
cross follows the strokes drawn on the plan. That checks the whole chain at once (scan ->
map -> plan -> path -> camera on the arm), before any nozzle exists; the nozzle later gets its
own offset instead of the camera's.

Orientation: the flange keeps the orientation of the scan's first shot (the camera faced the wall
like that, and every point of the path was seen from there). Between strokes the camera backs
off lift_mm along the wall normal, travels, and comes back.

Pure math + a reachability check of the whole route through the controller's IK (the same
judging as the scan's check, scan_region.py). No robot here.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "hand_eye"))

STANDOFF_MM = 260.0        # camera to the finished surface (the scan distance)
LIFT_MM = 30.0             # backing off for the moves between strokes
CLIP_MARGIN_MM = 10.0      # strokes are cut to where the flange WAS during the scan, + this
                           # (2026-11-26, scan 4x5: the map reaches half a frame beyond the shots' centres,
                           # and out there the fixed-orientation route hit the wrist singularity: J5 = -10)
STROKE_SPEED_MM_S = 40.0
TRAVEL_SPEED_MM_S = 60.0


def _clip_segment(a, b, lo, hi):
    """Liang-Barsky: the part of segment a-b inside the box [lo, hi] as (t0, t1), or None."""
    t0, t1 = 0.0, 1.0
    for k in range(3):
        d = b[k] - a[k]
        for p, q in ((-d, a[k] - lo[k]), (d, hi[k] - a[k])):
            if abs(p) < 1e-12:
                if q < 0:
                    return None
                continue
            r = q / p
            if p < 0:
                t0 = max(t0, r)
            else:
                t1 = min(t1, r)
            if t0 > t1:
                return None
    return t0, t1


def _clip_to_boxes(a, b, boxes):
    """The longest part (t0, t1) of segment a-b inside the UNION of boxes [(lo, hi)], or None."""
    iv = sorted(x for x in (_clip_segment(a, b, lo, hi) for lo, hi in boxes) if x is not None)
    if not iv:
        return None
    best, cur = None, list(iv[0])
    for t0, t1 in iv[1:] + [(2.0, 2.0)]:
        if t0 <= cur[1] + 1e-9:
            cur[1] = max(cur[1], t1)
            continue
        if best is None or cur[1] - cur[0] > best[1] - best[0]:
            best = tuple(cur)
        cur = [t0, t1]
    return best


def _inside(p, boxes, tol=1e-6):
    return any(all(lo[k] - tol <= p[k] <= hi[k] + tol for k in range(3)) for lo, hi in boxes)


def camera_route(traj: dict, flange_pose0, T_flange_cam, standoff_mm: float = STANDOFF_MM,
                 lift_mm: float = LIFT_MM, passes=(1,), clip_box=None, stats=None, stroke_filter=None,
                 tilts_deg=(10.0, -10.0, 20.0, -20.0)):
    """Flange waypoints [(pose6, speed, label)] that put the camera's optical axis through every
    stroke's start and end, standoff_mm away, flange orientation of flange_pose0 (rx, ry, rz kept).
    clip_box = (lo xyz, hi xyz) of flange positions: strokes are cut to it (stats gets the counts).
    stroke_filter(pose_a, pose_b) -> (t0, t1) or None: the usable part of a stroke (e.g. by the
    controller's IK, see ik_stroke_filter), applied after the box.
    tilts_deg: a stroke the filter can't take whole is tried with the camera turned by these angles about
    the vertical and about the horizontal along the wall (the axis still through the stroke's points) --
    near the map's edges the scan's orientation takes the wrist into its singularity (J5 ~ 0), a 10-20 deg
    turn moves it away. The turn covering the most of the stroke wins (none, if it is as good)."""
    from collect import pose_to_T
    if traj.get("in_base") is not True:
        raise ValueError("траектория не в координатах робота: " + str(traj.get("in_base")))
    R_f = pose_to_T(flange_pose0)[:3, :3]
    z_cam = R_f @ np.asarray(T_flange_cam)[:3, 2]           # the camera's viewing direction, base frame
    t_cam = R_f @ np.asarray(T_flange_cam)[:3, 3]           # camera centre relative to the flange, base frame
    n = np.asarray(traj["normal_base"], dtype=float)         # out of the wall
    n /= np.linalg.norm(n)
    if z_cam @ n > -0.5:
        raise ValueError("камера при скане не смотрела на стену (угол к нормали > 60°)")
    angles = list(flange_pose0[3:6])
    from to_base import R_to_rpy
    up = np.array([0.0, 0.0, 1.0])
    along = np.cross(up, n)
    along = along / np.linalg.norm(along) if np.linalg.norm(along) > 1e-6 else np.array([1.0, 0.0, 0.0])

    def _rot(axis, deg):
        a = np.radians(deg)
        k = np.asarray(axis, float)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K

    candidates = [np.eye(3)] + [_rot(ax, t) for t in tilts_deg for ax in (up, along)]

    def flange_for(point, extra=0.0, Rt=None):
        P = np.asarray(point, dtype=float) + n * extra          # lifted point (extra mm off the surface)
        Rt = np.eye(3) if Rt is None else Rt
        zc, tc = Rt @ z_cam, Rt @ t_cam                        # the camera turned by Rt (about its own centre)
        # along the camera axis, so that the axis passes through P at standoff from the surface:
        # the camera axis isn't exactly along the normal -> distance along the axis = standoff / cos
        cos = max(0.5, float(-zc @ n))
        C = P - zc * (standoff_mm / cos)
        ang = angles if Rt is candidates[0] or np.allclose(Rt, np.eye(3)) else R_to_rpy(Rt @ R_f)
        return [float(v) for v in (C - tc)] + list(ang)

    route = []
    for p in traj["passes"]:
        if passes and p["pass"] not in passes:
            continue
        for st in p["strokes"]:
            pts = st.get("base_mm")
            if not pts:
                continue
            a, b = pts[0], pts[-1]
            mp = st.get("pts") or [[0.0], [0.0]]
            ua, ub = mp[0][0], mp[-1][0]                            # the same ends on the map (u along the wall)
            if stats is not None:
                stats["strokes"] = stats.get("strokes", 0) + 1
            boxes = None if clip_box is None else (clip_box if isinstance(clip_box, list) else [clip_box])
            if boxes is not None:
                fa, fb = np.array(flange_for(a)[:3]), np.array(flange_for(b)[:3])
                seg = _clip_to_boxes(fa, fb, boxes)
                if seg is None or (seg[1] - seg[0]) * np.linalg.norm(fb - fa) < 10.0:
                    if stats is not None:
                        stats["dropped"] = stats.get("dropped", 0) + 1
                    continue
                if seg != (0.0, 1.0) and stats is not None:
                    stats["cut"] = stats.get("cut", 0) + 1
                A, B = np.asarray(a, float), np.asarray(b, float)
                a, b = (A + (B - A) * seg[0]).tolist(), (A + (B - A) * seg[1]).tolist()
                ua, ub = ua + (ub - ua) * seg[0], ua + (ub - ua) * seg[1]
            Rt = None
            if stroke_filter is not None and hasattr(stroke_filter, "evaluate") and len(candidates) > 1:
                L = math.dist(a, b)
                seg, seed = stroke_filter.evaluate(flange_for(a), flange_for(b))
                best = (seg, seed, None, 0.0 if seg is None else seg[1] - seg[0])
                if best[3] < 0.999:                              # not whole: try turning the camera
                    for Rc in candidates[1:]:
                        pa_, pb_ = flange_for(a, 0.0, Rc), flange_for(b, 0.0, Rc)
                        if boxes is not None and not all(_inside(np.array(q[:3]), boxes) for q in (
                                pa_, pb_, flange_for(a, lift_mm, Rc), flange_for(b, lift_mm, Rc))):
                            continue                         # the turn would take the flange out of the known-free space
                        sg, sd = stroke_filter.evaluate(pa_, pb_)
                        cov = 0.0 if sg is None else sg[1] - sg[0]
                        if cov > best[3] + 10.0 / max(L, 1.0):  # at least 1 cm more of the stroke
                            best = (sg, sd, Rc, cov)
                        if best[3] >= 0.999:                      # whole: no need to try the rest (IK calls)
                            break
                seg, seed, Rt, _ = best
                stroke_filter.commit(seed)
                if Rt is not None and stats is not None:
                    stats["tilted"] = stats.get("tilted", 0) + 1
                A, B = np.asarray(a, float), np.asarray(b, float)
                if seg is None or (seg[1] - seg[0]) * np.linalg.norm(B - A) < 10.0:
                    if stats is not None:
                        stats["dropped"] = stats.get("dropped", 0) + 1
                    continue
                if seg != (0.0, 1.0) and stats is not None:
                    stats["cut"] = stats.get("cut", 0) + 1
                a, b = (A + (B - A) * seg[0]).tolist(), (A + (B - A) * seg[1]).tolist()
                ua, ub = ua + (ub - ua) * seg[0], ua + (ub - ua) * seg[1]
            elif stroke_filter is not None:
                seg = stroke_filter(flange_for(a), flange_for(b))
                A, B = np.asarray(a, float), np.asarray(b, float)
                if seg is None or (seg[1] - seg[0]) * np.linalg.norm(B - A) < 10.0:
                    if stats is not None:
                        stats["dropped"] = stats.get("dropped", 0) + 1
                    continue
                if seg != (0.0, 1.0) and stats is not None:
                    stats["cut"] = stats.get("cut", 0) + 1
                a, b = (A + (B - A) * seg[0]).tolist(), (A + (B - A) * seg[1]).tolist()
                ua, ub = ua + (ub - ua) * seg[0], ua + (ub - ua) * seg[1]
            if stats is not None:     # where each stroke is, for the live view (map u/v + base points)
                stats.setdefault("segments", []).append(dict(
                    v=float(st["v"]), u0=float(ua), u1=float(ub), level=int(st.get("level", 1)),
                    surface_mm=st.get("surface_mm"), a=[float(x) for x in a], b=[float(x) for x in b],
                    route_idx=len(route) + 2))                        # the waypoint at the stroke's END
            route.append((flange_for(a, lift_mm, Rt), TRAVEL_SPEED_MM_S, f"проход {p['pass']}: к мазку на высоте {st['v']:.0f}"))
            route.append((flange_for(a, 0.0, Rt), TRAVEL_SPEED_MM_S, "подход"))
            route.append((flange_for(b, 0.0, Rt), STROKE_SPEED_MM_S, "мазок"))
            route.append((flange_for(b, lift_mm, Rt), TRAVEL_SPEED_MM_S, "отход"))
    if not route:
        raise ValueError("в траектории нет мазков")
    return route


def camera_pose_for_point(P, normal, flange_pose0, T_flange_cam, standoff_mm: float = STANDOFF_MM):
    """Flange pose (orientation of flange_pose0) with the camera's optical axis through base point P,
    standoff_mm from the surface (the same as for the strokes) -- the "point the camera at" check."""
    from collect import pose_to_T
    R_f = pose_to_T(flange_pose0)[:3, :3]
    z_cam = R_f @ np.asarray(T_flange_cam)[:3, 2]
    t_cam = R_f @ np.asarray(T_flange_cam)[:3, 3]
    n = np.asarray(normal, dtype=float)
    n /= np.linalg.norm(n)
    cos = float(-z_cam @ n)
    if cos < 0.5:
        raise ValueError("камера при скане не смотрела на стену (угол к нормали > 60°)")
    C = np.asarray(P, dtype=float) - z_cam * (standoff_mm / cos)
    return [float(v) for v in (C - t_cam)] + list(flange_pose0[3:6])


def save_map_view(run_dir: str, mode: str = "shape") -> dict:
    """A picture of the map WITHOUT axes (pixel = map cell, north up) for clicking a point in the panel:
    'shape' = deviation from the wall plane (separate -/+ scales), 'detail' = small defects (relief).
    Returns dict(png, extent)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from fill_plan import load_heightmap
    h, ext, cell = load_heightmap(run_dir)
    if mode == "detail":
        from relief import local_relief
        h = local_relief(h, cell)
    v = h[np.isfinite(h)]
    lo = min(float(np.percentile(v, 0.5)), -0.3) if v.size else -1.0
    hi = max(float(np.percentile(v, 99.5)), 0.3) if v.size else 1.0
    x = np.where(h < 0, h / -lo, h / hi)
    rgba = plt.get_cmap("RdBu_r")((np.clip(x, -1, 1) + 1) / 2)
    rgba[~np.isfinite(h)] = (0.85, 0.85, 0.85, 1.0)
    name = f"map_view_{mode}.png"
    plt.imsave(os.path.join(run_dir, name), np.flipud(rgba))
    return dict(png=name, extent=[round(float(e), 1) for e in ext], lo_mm=round(lo, 1), hi_mm=round(hi, 1))


def map_height(run_dir: str, u: float, v: float, radius_mm: float = 4.0):
    """Height of the map (mm, + towards the camera) around (u, v): median of the cells within radius."""
    from fill_plan import load_heightmap
    h, (u0, u1, v0, v1), cell = load_heightmap(run_dir)
    j, i = (u - u0) / cell, (v - v0) / cell
    r = max(1, int(round(radius_mm / cell)))
    ii, jj = int(round(i)), int(round(j))
    blk = h[max(0, ii - r): ii + r + 1, max(0, jj - r): jj + r + 1]
    if blk.size == 0 or not np.isfinite(blk).any():
        return None
    return float(np.nanmedian(blk))


def ik_stroke_filter(ik, start_joints, limits=None, step_mm: float = 10.0):
    """A stroke_filter for camera_route: samples the stroke every step_mm through the controller's IK
    (chained from the previous stroke's joints, the way the arm will drive) and keeps the LONGEST run
    of samples that are clear of red (no solution, |J5| < scan_region.J5_BAD_DEG, a joint near its limit).
    2026-11-26, scan 4x5: the map's corners took J5 down to 6-10 deg; the scan itself never went below 12.8."""
    import scan_region as SR
    state = {"seed": list(start_joints)}

    def evaluate(pa, pb):
        """(usable part (t0, t1) or None, the IK seed after the stroke) -- does NOT move the chain on."""
        n = max(1, int(math.ceil(math.dist(pa[:3], pb[:3]) / step_mm)))
        good = []
        seed = state["seed"]
        for k in range(n + 1):
            sol = ik(SR._lerp_pose(pa, pb, k / n), seed)
            pt = SR.ReachPoint(0, 0, 0)
            if sol is None:
                good.append(False)
                continue
            SR._judge(sol, limits, pt)
            good.append(pt.status != "bad")
            seed = list(sol)
        best, cur, start = (0, -1), 0, 0
        for k, g in enumerate(good):
            if g:
                if cur == 0:
                    start = k
                cur += 1
                if cur > best[1] - best[0] + 1:
                    best = (start, k)
            else:
                cur = 0
        if best[1] < 0:
            return None, seed
        return (best[0] / n, best[1] / n), seed

    def f(pa, pb):
        seg, seed = evaluate(pa, pb)
        state["seed"] = seed
        return seg

    def commit(seed):
        state["seed"] = list(seed)

    f.evaluate, f.commit = evaluate, commit
    return f


def route_check(route, ik, start_pose, start_joints, limits=None, joint_vmax=None, space=None,
                start_speed: float = 30.0, step_mm: float = 5.0):
    """Generator like scan_region.reach_job, for any route [(pose6, speed, label)]: one IK call per
    yield, returns dict(worst, issues=[(status, text)], calls). Straight lines, constant orientation."""
    import scan_region as SR
    seed = list(start_joints)
    first = ik(tuple(start_pose), seed)
    if first is not None:
        seed = list(first)
    issues, worst, calls = [], "ok", 1
    prev = tuple(start_pose)
    total = sum(max(1, math.ceil(math.dist(a[:3], b[:3]) / step_mm))
                for a, b in zip([tuple(start_pose)] + [r[0] for r in route], [r[0] for r in route]))
    done = 0
    for k, (pose, speed, label) in enumerate(route):
        dist = math.dist(prev[:3], pose[:3])
        n = max(1, math.ceil(dist / step_mm))
        v = start_speed if k == 0 else speed
        pt = SR.ReachPoint(k, 0, 0)
        for s in range(1, n + 1):
            p = SR._lerp_pose(prev, pose, s / n)
            sol = ik(p, seed)
            calls += 1
            done += 1
            yield done, total
            SR._judge_space(p, space, pt, "")
            if sol is None:
                pt.flag("bad", "недостижимо")
                break
            step = dist / n
            turn = [abs(sol[j] - seed[j]) for j in range(6)]
            j = max(range(6), key=lambda q: turn[q])
            rate = turn[j] * SR.REACH_STEP_MM / max(step, 1e-6)
            if rate > SR.JUMP_BAD_DEG:
                pt.flag("bad", f"резкий поворот J{j + 1} -- рядом сингулярность")
            elif rate > SR.JUMP_WARN_DEG:
                pt.flag("warn", f"быстрый поворот J{j + 1}")
            if joint_vmax is not None and step > 0:
                fr = max(turn[q] / step * v / max(joint_vmax[q], 1e-6) for q in range(6))
                if fr > SR.SPEED_BAD_FRAC:
                    pt.flag("bad", f"суставу нужно {fr * 100:.0f}% макс. скорости")
                elif fr > SR.SPEED_WARN_FRAC:
                    pt.flag("warn", f"суставу нужно {fr * 100:.0f}% макс. скорости")
            SR._judge(sol, limits, pt)
            seed = list(sol)
        if pt.status != "ok":
            issues.append((pt.status, f"{label} (точка {k + 1}): {pt.reason}"))
            if SR._RANK[pt.status] > SR._RANK[worst]:
                worst = pt.status
        prev = tuple(pose)
    return dict(worst=worst, issues=issues, calls=calls)


def load_traj(run_dir: str, layer: float, width: float, pass_mm: float, plumb: bool = False) -> dict:
    """The run's trajectory JSON (computed / cached by trajectory.py)."""
    from trajectory import trajectory_for_run
    s = trajectory_for_run(run_dir, layer, width, pass_mm, plumb=plumb)
    with open(os.path.join(run_dir, s["json"]), encoding="utf-8") as f:
        return json.load(f)


AWAY_MM = 80.0      # the known-free space reaches this much farther from the wall than the scan went (lifts, a
                    # pilaster level the camera backs off from) -- and NOT closer to it


def visited_boxes(folder: str, dist_axis: int, dist_sign: int, margin: float = CLIP_MARGIN_MM):
    """The space the arm KNOWS to be free, in the robot's current base: per scan, the box of its shots' flange
    positions (+margin; + AWAY_MM away from the wall). A wall: its scans from the robot place the wall is tied
    to now (to_base.wall_reference), carried over a move if re-tied. 2026-11-26: a wall's dry run had no such
    limit, went half a frame below the lowest shot and ran the arm into a pipe -- the IK check knows joints and
    singularities, not pipes."""
    import to_base as TB
    runs = [folder]
    if os.path.isfile(os.path.join(folder, "wall.json")):
        with open(os.path.join(folder, "wall.json"), encoding="utf-8") as f:
            w = json.load(f)
        ref_dir = TB.scan_dir_for(folder)
        ref = next((p for p in w["patches"] if os.path.basename(ref_dir) == p["run"]), None)
        root = os.path.dirname(ref_dir)
        runs = [os.path.join(root, p["run"]) for p in w["patches"] if ref is not None and p["station"] == ref["station"]]
        M = TB.base_moved(ref_dir)
    else:
        M = TB.base_moved(folder)
    boxes = []
    for d in runs:
        lo, hi = scan_flange_box(d, margin)
        if dist_sign > 0:
            hi[dist_axis] += AWAY_MM
        else:
            lo[dist_axis] -= AWAY_MM
        if not np.allclose(M, np.eye(4)):
            import itertools
            C = np.array([[x, y, z] for x, y, z in itertools.product(*zip(lo, hi))])
            C = C @ M[:3, :3].T + M[:3, 3]
            lo, hi = C.min(axis=0), C.max(axis=0)
        boxes.append((lo, hi))
    return boxes


def scan_flange_box(run_dir: str, margin: float = CLIP_MARGIN_MM):
    """(lo, hi) xyz of the flange positions of the scan's shots, widened by margin (the distance axis
    by more: the hold moved the arm along it and the pilaster level sits closer)."""
    import glob
    P = []
    for fn in glob.glob(os.path.join(run_dir, "shot_*", "meta.json")):
        with open(fn, encoding="utf-8") as f:
            P.append(json.load(f)["pose"][:3])
    P = np.array(P, dtype=float)
    return P.min(axis=0) - margin, P.max(axis=0) + margin


def first_shot_pose(run_dir: str):
    with open(os.path.join(run_dir, "shot_01", "meta.json"), encoding="utf-8") as f:
        return json.load(f)["pose"]


class LiveView:
    """What the operator sees during the dry run:
      * cross_uv(): where the camera's optical axis hits the wall, in map coordinates (u, v) --
        the red dot on the plan in the panel's pop-up;
      * project(): the strokes drawn INTO the live color picture (AR) -- if the calibration is
        right they stick to the wall while the camera moves and the yellow cross rides on them.
    Everything from the arm's current flange pose + the calibration; mm."""

    def __init__(self, segments, T_base_cloud, frame, T_flange_cam, K=None, dist=None, image_size=(1280, 800)):
        self.segs = segments
        self.T = np.asarray(T_base_cloud, dtype=float)
        o, U, V, N = frame
        self.o, self.U, self.V, self.N = (np.asarray(x, dtype=float) for x in (o, U, V, N))
        self.X = np.asarray(T_flange_cam, dtype=float)
        self.K = None if K is None else np.asarray(K, dtype=float)
        self.dist = None if dist is None else np.asarray(dist, dtype=float)
        self.size = image_size

    def camera(self, flange_pose):
        from collect import pose_to_T
        return pose_to_T(flange_pose) @ self.X              # camera -> base

    def cross_uv(self, flange_pose, surface_mm: float = 0.0):
        """(u, v) on the map where the optical axis meets the plane h = surface_mm; None if parallel."""
        Tc = self.camera(flange_pose)
        R, t = self.T[:3, :3], self.T[:3, 3]
        C = R.T @ (Tc[:3, 3] - t)                           # camera centre in the cloud frame
        z = R.T @ Tc[:3, 2]                                 # optical axis in the cloud frame
        p0 = self.o + self.N * float(surface_mm or 0.0)
        den = float(z @ self.N)
        if abs(den) < 1e-6:
            return None
        s = float((p0 - C) @ self.N) / den
        if s <= 0:
            return None
        P = C + z * s
        return float((P - self.o) @ self.U), float((P - self.o) @ self.V)

    def project(self, flange_pose, out_w: int, out_h: int, samples: int = 16):
        """Each segment as a pixel polyline in an out_w x out_h picture (the color image resized):
        [(i, [(x, y), ...])]; points behind the camera are dropped. Needs K (color intrinsics)."""
        import cv2
        if self.K is None:
            return []
        Tc = self.camera(flange_pose)
        Tinv = np.linalg.inv(Tc)
        K = self.K.copy()
        K[0, :] *= out_w / self.size[0]
        K[1, :] *= out_h / self.size[1]
        out = []
        for i, sg in enumerate(self.segs):
            A, B = np.asarray(sg["a"]), np.asarray(sg["b"])
            P = A + (B - A) * np.linspace(0, 1, samples)[:, None]
            Pc = (Tinv[:3, :3] @ P.T).T + Tinv[:3, 3]
            Pc = Pc[Pc[:, 2] > 10.0]
            if len(Pc) < 2:
                continue
            uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), K, self.dist)
            uv = uv.reshape(-1, 2)
            # finite and not absurdly far off the picture (the lens model goes wild far outside the frame)
            ok = np.isfinite(uv).all(axis=1) & (np.abs(uv[:, 0]) < 4 * out_w) & (np.abs(uv[:, 1]) < 4 * out_h)
            uv = uv[ok]
            if len(uv) >= 2:
                out.append((i, [(float(x), float(y)) for x, y in uv]))
        return out
