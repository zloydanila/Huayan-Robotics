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

# generic route pieces live in motion/arm_route.py (moved 2026-12-02); imported back for the strokes
from rawshan.motion.arm_route import (  # noqa: F401
    STANDOFF_MM, CLIP_MARGIN_MM, AWAY_MM, _clip_segment, _clip_to_boxes, _inside, camera_pose_for_point,
    map_height, ik_stroke_filter, route_check, visited_boxes, scan_flange_box, first_shot_pose,
)
from rawshan.scan.map_view import save_map_view  # noqa: F401

LIFT_MM = 30.0             # backing off for the moves between strokes
STROKE_SPEED_MM_S = 40.0
TRAVEL_SPEED_MM_S = 60.0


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
    from rawshan.calib.collect import pose_to_T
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
    from rawshan.calib.to_base import R_to_rpy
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
    pitch = float(traj.get("pitch_mm") or traj.get("width_mm") or 60.0)

    def missed(st, u_a, u_b, why):
        """What the robot will NOT do from here (review 2026-12-04 item 8): [v, u0, u1, litres, why]."""
        if stats is None or abs(u_b - u_a) < 5.0:
            return
        q = st.get("pts") or []
        per_mm = (sum(x[1] * (x[2] if len(x) > 2 else 1.0) for x in q) / len(q)) * pitch / 1e6 if q else 0.0
        lo, hi = min(u_a, u_b), max(u_a, u_b)
        stats.setdefault("missed", []).append([round(float(st["v"]), 1), round(float(lo), 1), round(float(hi), 1),
                                               round(per_mm * (hi - lo), 3), why])

    for p in traj["passes"]:
        if passes and p["pass"] not in passes:
            continue
        for st in p["strokes"]:
            pts = st.get("base_mm")
            mp = st.get("pts") or [[0.0], [0.0]]
            ua, ub = mp[0][0], mp[-1][0]                            # the same ends on the map (u along the wall)
            ua0, ub0 = ua, ub
            if stats is not None:
                stats["strokes"] = stats.get("strokes", 0) + 1
                stats["total_mm"] = stats.get("total_mm", 0.0) + abs(ub0 - ua0)
            if not pts:
                missed(st, ua0, ub0, "нет в координатах робота")
                continue
            a, b = pts[0], pts[-1]
            boxes = None if clip_box is None else (clip_box if isinstance(clip_box, list) else [clip_box])
            if boxes is not None:
                fa, fb = np.array(flange_for(a)[:3]), np.array(flange_for(b)[:3])
                seg = _clip_to_boxes(fa, fb, boxes)
                if seg is None or (seg[1] - seg[0]) * np.linalg.norm(fb - fa) < 10.0:
                    if stats is not None:
                        stats["dropped"] = stats.get("dropped", 0) + 1
                    missed(st, ua0, ub0, "рука там не была при скане")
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
                    missed(st, ua0, ub0, "не дотянуться")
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
                    missed(st, ua0, ub0, "не дотянуться")
                    continue
                if seg != (0.0, 1.0) and stats is not None:
                    stats["cut"] = stats.get("cut", 0) + 1
                a, b = (A + (B - A) * seg[0]).tolist(), (A + (B - A) * seg[1]).tolist()
                ua, ub = ua + (ub - ua) * seg[0], ua + (ub - ua) * seg[1]
            lo0, hi0, lo, hi = min(ua0, ub0), max(ua0, ub0), min(ua, ub), max(ua, ub)
            missed(st, lo0, lo, "вне зоны робота с этой стоянки")
            missed(st, hi, hi0, "вне зоны робота с этой стоянки")
            if stats is not None:     # where each stroke is, for the live view (map u/v + base points)
                stats["robot_mm"] = stats.get("robot_mm", 0.0) + (hi - lo)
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


def load_traj(run_dir: str, layer: float, width: float, pass_mm: float, plumb: bool = False) -> dict:
    """The run's trajectory JSON (computed / cached by trajectory.py)."""
    from rawshan.processes.plaster.trajectory import trajectory_for_run
    s = trajectory_for_run(run_dir, layer, width, pass_mm, plumb=plumb)
    with open(os.path.join(run_dir, s["json"]), encoding="utf-8") as f:
        return json.load(f)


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
        from rawshan.calib.collect import pose_to_T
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
