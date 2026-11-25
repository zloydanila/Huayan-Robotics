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
CLIP_MARGIN_MM = 30.0      # strokes are cut to where the flange WAS during the scan, + this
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


def camera_route(traj: dict, flange_pose0, T_flange_cam, standoff_mm: float = STANDOFF_MM,
                 lift_mm: float = LIFT_MM, passes=(1,), clip_box=None, stats=None, stroke_filter=None):
    """Flange waypoints [(pose6, speed, label)] that put the camera's optical axis through every
    stroke's start and end, standoff_mm away, flange orientation of flange_pose0 (rx, ry, rz kept).
    clip_box = (lo xyz, hi xyz) of flange positions: strokes are cut to it (stats gets the counts).
    stroke_filter(pose_a, pose_b) -> (t0, t1) or None: the usable part of a stroke (e.g. by the
    controller's IK, see ik_stroke_filter), applied after the box."""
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

    def flange_for(point, extra=0.0):
        P = np.asarray(point, dtype=float) + n * extra          # lifted point (extra mm off the surface)
        # along the camera axis, so that the axis passes through P at standoff from the surface:
        # the camera axis isn't exactly along the normal -> distance along the axis = standoff / cos
        cos = max(0.5, float(-z_cam @ n))
        C = P - z_cam * (standoff_mm / cos)
        return [float(v) for v in (C - t_cam)] + angles

    route = []
    for p in traj["passes"]:
        if passes and p["pass"] not in passes:
            continue
        for st in p["strokes"]:
            pts = st.get("base_mm")
            if not pts:
                continue
            a, b = pts[0], pts[-1]
            if stats is not None:
                stats["strokes"] = stats.get("strokes", 0) + 1
            if clip_box is not None:
                fa, fb = np.array(flange_for(a)[:3]), np.array(flange_for(b)[:3])
                seg = _clip_segment(fa, fb, clip_box[0], clip_box[1])
                if seg is None or (seg[1] - seg[0]) * np.linalg.norm(fb - fa) < 10.0:
                    if stats is not None:
                        stats["dropped"] = stats.get("dropped", 0) + 1
                    continue
                if seg != (0.0, 1.0) and stats is not None:
                    stats["cut"] = stats.get("cut", 0) + 1
                A, B = np.asarray(a, float), np.asarray(b, float)
                a, b = (A + (B - A) * seg[0]).tolist(), (A + (B - A) * seg[1]).tolist()
            if stroke_filter is not None:
                seg = stroke_filter(flange_for(a), flange_for(b))
                A, B = np.asarray(a, float), np.asarray(b, float)
                if seg is None or (seg[1] - seg[0]) * np.linalg.norm(B - A) < 10.0:
                    if stats is not None:
                        stats["dropped"] = stats.get("dropped", 0) + 1
                    continue
                if seg != (0.0, 1.0) and stats is not None:
                    stats["cut"] = stats.get("cut", 0) + 1
                a, b = (A + (B - A) * seg[0]).tolist(), (A + (B - A) * seg[1]).tolist()
            route.append((flange_for(a, lift_mm), TRAVEL_SPEED_MM_S, f"проход {p['pass']}: к мазку на высоте {st['v']:.0f}"))
            route.append((flange_for(a), TRAVEL_SPEED_MM_S, "подход"))
            route.append((flange_for(b), STROKE_SPEED_MM_S, "мазок"))
            route.append((flange_for(b, lift_mm), TRAVEL_SPEED_MM_S, "отход"))
    if not route:
        raise ValueError("в траектории нет мазков")
    return route


def ik_stroke_filter(ik, start_joints, limits=None, step_mm: float = 10.0):
    """A stroke_filter for camera_route: samples the stroke every step_mm through the controller's IK
    (chained from the previous stroke's joints, the way the arm will drive) and keeps the LONGEST run
    of samples that are clear of red (no solution, |J5| < scan_region.J5_BAD_DEG, a joint near its limit).
    2026-11-26, scan 4x5: the map's corners took J5 down to 6-10 deg; the scan itself never went below 12.8."""
    import scan_region as SR
    state = {"seed": list(start_joints)}

    def f(pa, pb):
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
        state["seed"] = seed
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
            return None
        return best[0] / n, best[1] / n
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


def load_traj(run_dir: str, layer: float, width: float, pass_mm: float) -> dict:
    """The run's trajectory JSON (computed / cached by trajectory.py)."""
    from trajectory import trajectory_for_run
    s = trajectory_for_run(run_dir, layer, width, pass_mm)
    with open(os.path.join(run_dir, s["json"]), encoding="utf-8") as f:
        return json.load(f)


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
