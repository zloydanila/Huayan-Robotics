"""A G-code program as a route of the arm (no robot): program points -> the UCS of the part -> the robot base,
the tool perpendicular to the UCS plane (3-axis milling), what route_check (rawshan/motion/arm_route.py)
runs through the controller's inverse kinematics.

  program point p (mm, program coordinates)  ->  UCS point  zero + p  ->  base point  ucs.from_ucs()
  tool orientation: tool +Z = -Z of the UCS (into the material), turned about its own axis to stay close to
  the flange's current turn (no needless J6 spin); constant along the whole program.
"""
import math

import numpy as np

from rawshan.processes.milling import ucs as U

RAPID_MM_S = 50.0        # the arm's speed on G0 (for the joint-speed check and the time estimate)
MAX_CHECK_POINTS = 6000  # IK calls budget: denser programs are checked at a coarser step


def tool_rpy(ucs, current_rpy=(180.0, 0.0, 0.0)):
    """Flange angles for the whole program: tool Z into the material, turned like the flange is now."""
    r0 = U.rot(*ucs[3:6]) @ np.diag([1.0, -1.0, -1.0])        # UCS turned 180 deg about its X: Z points down
    v = r0.T @ U.rot(*current_rpy)[:, 0]                        # the flange's X seen in that frame
    th = math.atan2(v[1], v[0])
    rz = np.array([[math.cos(th), -math.sin(th), 0], [math.sin(th), math.cos(th), 0], [0, 0, 1]])
    return U.rpy(r0 @ rz)


def program_route(prog, ucs, zero=(0.0, 0.0, 0.0), rpy=None, rapid_mm_s=RAPID_MM_S, max_points=MAX_CHECK_POINTS,
                  min_gap_mm=None):
    """-> (route [(pose6, speed_mm_s, label)], marks [(line, (x, y, z) in program mm)] per route item, step_mm).

    Each move's polyline is thinned to points at least `min_gap` apart (its end always kept) so the whole
    program fits in about max_points route items; route_check then interpolates between them at step_mm."""
    rpy = tuple(rpy) if rpy is not None else tool_rpy(ucs)
    total = sum(math.dist(a, b) for m in prog.moves for a, b in zip(m.pts, m.pts[1:]))
    min_gap = max(0.5, total / max(1, max_points)) if min_gap_mm is None else min_gap_mm
    route, marks = [], []
    zero = np.asarray(zero, float)
    for m in prog.moves:
        speed = rapid_mm_s if m.kind == "rapid" else m.feed / 60.0
        last = None
        for i, p in enumerate(m.pts[1:], 1):
            end = i == len(m.pts) - 1
            if not end and last is not None and math.dist(p, last) < min_gap:
                continue
            last = p
            base = U.from_ucs(ucs, zero + np.asarray(p, float))
            route.append(((*base, *rpy), speed, f"строка {m.line}"))
            marks.append((m.line, tuple(round(c, 3) for c in p)))
    return route, marks, max(5.0, min_gap)


RUN_RAPID_MM_S = 30.0       # G0 and the approach while running (first runs: slow)
RUN_MIN_GAP_MM = 1.0        # point-by-point MoveL: no stops closer than this (arcs: chord error ~0.01-0.03 mm)
SAFE_ABOVE_MM = 5.0         # the approach passes this much above the highest point of the program


def flange_pose(tip_pose, tcp):
    """Tip pose [x y z rx ry rz] -> the flange pose for the controller's default (zero) TCP."""
    r = U.rot(*tip_pose[3:6])
    return (*(np.asarray(tip_pose[:3], float) - r @ np.asarray(tcp[:3], float)).tolist(), *tip_pose[3:6])


def run_route(prog, ucs, zero, rpy, tcp, current_tip, lift_mm=0.0):
    """What the arm does on «Старт» / «Прогон в воздухе», as FLANGE poses for the station's route job:
    -> (route [(pose6, speed, label)], lines [program line per item, 0 = approach], pauses {item: text}).

    Approach first: straight up (UCS Z) to the safe height, over to above the first point, down to it --
    never a straight line from wherever the arm is through the part. lift_mm raises the whole program along
    UCS Z (the air run). M3/M4 ask to switch the spindle on, M0/M1 pause, M5 says it may be switched off."""
    z0 = np.asarray(zero, float) + [0.0, 0.0, lift_mm]
    route_t, marks, _ = program_route(prog, ucs, z0, rpy, rapid_mm_s=RUN_RAPID_MM_S, max_points=10 ** 9,
                                      min_gap_mm=RUN_MIN_GAP_MM)
    if not route_t:
        return [], [], {}
    route = [(pose, min(speed, RUN_RAPID_MM_S), lbl) for pose, speed, lbl in route_t]   # nothing faster for now
    lines = [ln for ln, _ in marks]
    top = max(p[2] for m in prog.moves for p in m.pts) + z0[2] + SAFE_ABOVE_MM
    cur_u = U.to_ucs(ucs, current_tip[:3])
    first_u = U.to_ucs(ucs, route[0][0][:3])
    safe = max(top, cur_u[2])
    pre = [U.from_ucs(ucs, (cur_u[0], cur_u[1], safe)), U.from_ucs(ucs, (first_u[0], first_u[1], safe))]
    route = [((*p, *rpy), RUN_RAPID_MM_S, "подход") for p in pre] + route
    lines = [0, 0] + lines
    # machine events -> pauses before the first route item of a later line
    pauses = {}
    for e in prog.events:
        text = None
        if e.kind == "spindle" and e.value and not lift_mm:
            text = f"строка {e.line}: включите шпиндель ({abs(e.value):.0f} об/мин) и нажмите «Продолжить»"
        elif e.kind == "pause":
            text = f"строка {e.line}: пауза в программе (M{e.value}) -- «Продолжить»"
        if text is None:
            continue
        k = next((i for i, ln in enumerate(lines) if ln > e.line), None)
        if k is not None and k not in pauses:
            pauses[k] = text
    route = [(flange_pose(p, tcp), v, lbl) for p, v, lbl in route]
    return route, lines, pauses

