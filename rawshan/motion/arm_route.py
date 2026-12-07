"""Moving the arm along a route, safely -- shared by every process (and the station's own moves).

  * route_check(): the route through the controller's inverse kinematics before the arm moves -- red
    (no solution, singularity, joint limit, outside the safe space), yellow (close to it);
  * ik_stroke_filter(): the usable part of a straight move (a stroke) the same way;
  * visited_boxes(): the space the arm KNOWS to be free -- where its flange was while scanning. 2026-11-26
    the arm ran into a pipe half a frame below a wall's lowest shot: IK knows joints, not pipes. Rule:
    everything the arm does by itself happens only inside the space it has already been through;
  * camera_pose_for_point(), map_height(): "point the camera at a point of the map".

Moved here from processes/plaster/path_follow.py (2026-12-02) unchanged; path_follow keeps the plaster
strokes and imports these back.
"""
import json
import math
import os

import numpy as np

STANDOFF_MM = 260.0                 # camera to the surface (the scan distance)
MOVE_TO_START_SPEED_MM_S = 30.0     # the station's moves to a route's first point
CONFIRM_WINDOW_S = 10.0             # a long / red first move needs a 2nd press within this
MIN_RATE_STEP_MM = 1.0              # a joint's turn rate is measured over at least this much path (IK scatter)


CLIP_MARGIN_MM = 10.0      # strokes are cut to where the flange WAS during the scan, + this
                           # (2026-11-26, scan 4x5: the map reaches half a frame beyond the shots' centres,
                           # and out there the fixed-orientation route hit the wrist singularity: J5 = -10)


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


def camera_pose_for_point(P, normal, flange_pose0, T_flange_cam, standoff_mm: float = STANDOFF_MM):
    """Flange pose (orientation of flange_pose0) with the camera's optical axis through base point P,
    standoff_mm from the surface (the same as for the strokes) -- the "point the camera at" check."""
    from rawshan.calib.collect import pose_to_T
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


def map_height(run_dir: str, u: float, v: float, radius_mm: float = 4.0):
    """Height of the map (mm, + towards the camera) around (u, v): median of the cells within radius."""
    from rawshan.scan.wall_heightmap import load_heightmap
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
    from rawshan.scan import scan_region as SR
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
    yield, returns dict(worst, issues=[(status, text)], calls, statuses=[(status, reason) per route item]).
    Straight lines, constant orientation."""
    from rawshan.scan import scan_region as SR
    seed = list(start_joints)
    first = ik(tuple(start_pose), seed)
    if first is not None:
        seed = list(first)
    issues, worst, calls, statuses = [], "ok", 1, []
    prev = tuple(start_pose)
    total = sum(max(1, math.ceil(math.dist(a[:3], b[:3]) / step_mm),
                    math.ceil(SR.rotation_diff_deg(a, b) / SR.REACH_STEP_DEG))
                for a, b in zip([tuple(start_pose)] + [r[0] for r in route], [r[0] for r in route]))
    done = 0
    for k, (pose, speed, label) in enumerate(route):
        dist = math.dist(prev[:3], pose[:3])
        turn_deg = SR.rotation_diff_deg(prev, pose)
        n = max(1, math.ceil(dist / step_mm), math.ceil(turn_deg / SR.REACH_STEP_DEG))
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
            # joint turn per 5 mm of path -- or per 1 deg of the tool's own turn (5 mm ~ 1 deg): a tool turning
            # on the spot makes the wrist turn about as much, which is not a singularity; 5x more is
            # ... and never per less than MIN_RATE_STEP_MM: a CAM program has many 0.01-0.1 mm segments, and the
            # IK's own scatter (hundredths of a degree) divided by such a step looked like a singularity
            # (2026-12-03: 10 red points scattered over a 1870-line program, the arm drove through them all)
            span = max(step, turn_deg / n * SR.REACH_STEP_MM / SR.REACH_STEP_DEG, MIN_RATE_STEP_MM)
            rate = turn[j] * SR.REACH_STEP_MM / span
            SR.judge_turn(rate, j, pt, detail=f" (J{j + 1} {turn[j]:.2f}° на {step:.2f} мм)")
            if joint_vmax is not None and step > 0:
                frs = [turn[q] / max(step, MIN_RATE_STEP_MM) * v / max(joint_vmax[q], 1e-6) for q in range(6)]
                jf = max(range(6), key=lambda q: frs[q])
                fr = frs[jf]
                if fr > SR.SPEED_BAD_FRAC:
                    pt.flag("bad", f"суставу J{jf + 1} нужно {fr * 100:.0f}% макс. скорости (J5 {sol[4]:.0f}°)")
                elif fr > SR.SPEED_WARN_FRAC:
                    pt.flag("warn", f"суставу J{jf + 1} нужно {fr * 100:.0f}% макс. скорости (J5 {sol[4]:.0f}°)")
            SR._judge(sol, limits, pt)
            seed = list(sol)
        statuses.append((pt.status, pt.reason))
        if pt.status != "ok":
            issues.append((pt.status, f"{label} (точка {k + 1}): {pt.reason}"))
            if SR._RANK[pt.status] > SR._RANK[worst]:
                worst = pt.status
        prev = tuple(pose)
    return dict(worst=worst, issues=issues, calls=calls, statuses=statuses)


AWAY_MM = 80.0      # the known-free space reaches this much farther from the wall than the scan went (lifts, a
                    # pilaster level the camera backs off from) -- and NOT closer to it


def visited_boxes(folder: str, dist_axis: int, dist_sign: int, margin: float = CLIP_MARGIN_MM):
    """The space the arm KNOWS to be free, in the robot's current base: per scan, the box of its shots' flange
    positions (+margin; + AWAY_MM away from the wall). A wall: its scans from the robot place the wall is tied
    to now (to_base.wall_reference), carried over a move if re-tied. 2026-11-26: a wall's dry run had no such
    limit, went half a frame below the lowest shot and ran the arm into a pipe -- the IK check knows joints and
    singularities, not pipes."""
    from rawshan.calib import to_base as TB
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
