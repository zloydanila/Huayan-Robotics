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


def program_route(prog, ucs, zero=(0.0, 0.0, 0.0), rpy=None, rapid_mm_s=RAPID_MM_S, max_points=MAX_CHECK_POINTS):
    """-> (route [(pose6, speed_mm_s, label)], marks [(line, (x, y, z) in program mm)] per route item, step_mm).

    Each move's polyline is thinned to points at least `min_gap` apart (its end always kept) so the whole
    program fits in about max_points route items; route_check then interpolates between them at step_mm."""
    rpy = tuple(rpy) if rpy is not None else tool_rpy(ucs)
    total = sum(math.dist(a, b) for m in prog.moves for a, b in zip(m.pts, m.pts[1:]))
    min_gap = max(0.5, total / max(1, max_points))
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
