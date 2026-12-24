"""A G-code program as a route of the arm (no robot): program points -> the UCS of the part -> the robot base,
the tool perpendicular to the UCS plane (3-axis milling), what route_check (rawshan/motion/arm_route.py)
runs through the controller's inverse kinematics.

  program point p (mm, program coordinates)  ->  UCS point  zero + p  ->  base point  ucs.from_ucs()
  tool orientation: tool +Z = -Z of the UCS (into the material), turned about its own axis to stay close to
  the flange's current turn (no needless J6 spin); constant along the whole program.
"""
import math

import numpy as np

from rawshan.processes.milling import gcode as G
from rawshan.processes.milling import ucs as U

RAPID_MM_S = 50.0        # the arm's speed on G0 (for the joint-speed check and the time estimate)
MAX_CHECK_POINTS = 6000  # IK calls budget: denser programs are checked at a coarser step


TILT_MAX_DEG = 45.0      # наклон фрезы от нормали детали, A и B -- каждый не больше


def _rx(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(b):
    c, s = math.cos(math.radians(b)), math.sin(math.radians(b))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def tilt_matrix(ucs, tilt=(0.0, 0.0)):
    """Поворот (в базе) на наклон фрезы: A -- вокруг оси X детали, B -- вокруг оси Y детали, градусы."""
    ru = U.rot(*ucs[3:6])
    return ru @ _rx(tilt[0]) @ _ry(tilt[1]) @ ru.T


def tool_rpy(ucs, current_rpy=(180.0, 0.0, 0.0), tilt=(0.0, 0.0)):
    """Flange angles for the whole program: tool Z into the material, tilted by (A, B) about the UCS X / Y
    (0, 0 = perpendicular), turned about its own axis like the flange is now."""
    r0 = tilt_matrix(ucs, tilt) @ U.rot(*ucs[3:6]) @ np.diag([1.0, -1.0, -1.0])   # UCS turned 180 deg about X
    v = r0.T @ U.rot(*current_rpy)[:, 0]                        # the flange's X seen in that frame
    th = math.atan2(v[1], v[0])
    rz = np.array([[math.cos(th), -math.sin(th), 0], [math.sin(th), math.cos(th), 0], [0, 0, 1]])
    return U.rpy(r0 @ rz)


def tilt_of(ucs, rpy):
    """Наклон фрезы (A, B), градусы, для позы фланца с углами rpy -- обратное к tool_rpy."""
    d = U.rot(*ucs[3:6]).T @ U.rot(*rpy)[:, 2]                  # ось фрезы в осях детали
    b = math.degrees(math.asin(max(-1.0, min(1.0, -d[0]))))
    a = math.degrees(math.atan2(d[1], -d[2]))
    return a, b


def rotate_steps(rpy_from, rpy_to, step_deg=1.0):
    """Углы фланца от rpy_from к rpy_to по кратчайшему повороту, шагом не больше step_deg (последний -- rpy_to)."""
    r0, r1 = U.rot(*rpy_from), U.rot(*rpy_to)
    rel = r0.T @ r1
    ang = math.acos(max(-1.0, min(1.0, (np.trace(rel) - 1.0) / 2.0)))
    if ang < 1e-6:
        return [tuple(rpy_to)]
    axis = np.array([rel[2, 1] - rel[1, 2], rel[0, 2] - rel[2, 0], rel[1, 0] - rel[0, 1]]) / (2.0 * math.sin(ang))
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    n = max(1, math.ceil(math.degrees(ang) / step_deg))
    out = []
    for i in range(1, n + 1):
        t = ang * i / n
        out.append(U.rpy(r0 @ (np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * (k @ k))))
    out[-1] = tuple(rpy_to)
    return out


class OutsideCutArea(RuntimeError):
    """Есть рез за границей корректного выпуклого контура UCS."""


CUT_EDGE_TOL = 0.5    # мм: обход ставит углы по габариту реза, а касание попадает в них с точностью до 0,2 мм


def require_cut_area(prog, zero, twist):
    """Check sampled cutting paths inside the convex UCS quadrilateral 1-2-4-3 (CUT_EDGE_TOL beyond its sides)."""
    corners = [(0., 0.), twist.p2[:2], twist.p4[:2], twist.p3[:2]]
    edges = []
    for i, (x, y) in enumerate(corners):
        b, c = corners[(i+1) % 4], corners[(i+2) % 4]
        dx, dy = b[0]-x, b[1]-y
        if not dx*(c[1]-y) > dy*(c[0]-x):
            raise RuntimeError("Проверьте углы UCS. Точки 1–2–4–3 должны образовывать выпуклый контур")
        length = math.hypot(dx, dy)
        edges.append((x, y, -dy/length, dx/length))
    for move in prog.moves:
        if move.kind != "cut":
            continue
        for p in move.pts:
            x, y = p[0]+zero[0], p[1]+zero[1]
            if any(not (x-a)*nx + (y-b)*ny >= -CUT_EDGE_TOL for a, b, nx, ny in edges):
                raise OutsideCutArea(f"Строка {move.line}: резание вне четырёх углов UCS "
                                   f"(X {x:.2f}, Y {y:.2f} мм). Проверьте ноль программы и размеры детали")


def entry_rapid(prog, from_line=0, *, zero=None):
    """First real rapid after leading no-ops, or a vertical retract on resume."""
    explicit_z = False
    for move in prog.moves:
        if move.kind != "rapid" or math.dist(move.pts[0], move.pts[-1]) >= 1e-6:
            if move.line >= from_line:
                if move.kind != "rapid" or move.pts[-1][2] < 0:
                    return None
                if zero is not None and explicit_z and move.pts[-1][2] + zero[2] <= 0:
                    surface_points(move, zero, None)
                return move
            break
        # A leading G0 Z0 changes no parser coordinates but explicitly sets
        # the height of the next XY rapid. Do not mask it as implicit Z.
        if move.rapid_z:
            explicit_z = True
            if zero is not None and move.line >= from_line:
                surface_points(move, zero, None, initial=True)
    if from_line:
        move = next((m for m in prog.moves if m.line >= from_line), None)
        if move and move.kind == "rapid":
            a, b = move.pts[0], move.pts[-1]
            if a[:2] == b[:2] and b[2] > max(0, a[2]):
                return move
    return None


def minimum_z(prog, zero, from_line=0):
    """Lowest programmed Z relative to the stock, before applying any air lift.

    The first G0 is reached from approach clearance. Its parser start (normally
    0,0,0) is not visited. Keep the start of an initial feed move and every
    intermediate arc sample. For a restart keep the previous depth in the
    clearance check, even on a retract.
    """
    entry = entry_rapid(prog)
    first_line = max(from_line, entry.line if entry else 0)
    return float(zero[2]) + min(p[2] for m in prog.moves if m.line >= first_line
                                for p in (m.pts[1:] if m is entry else m.pts))


def surface_points(move, zero, zcorr, initial=False):
    """Same sampling for IK and execution. Keep the original program coordinates for preview marks."""
    if move.kind == "rapid":
        a, b = move.pts[0], move.pts[-1]
        # Heights are relative to the local surface. A pure retract may start
        # below it, but a rapid traverse must not run through the material.
        if b[2] + zero[2] < 0 and (initial or b[2] < a[2]):
            raise RuntimeError(f"Строка {move.line}: спуск G0 ниже поверхности. Z программы {b[2]:+.3f} мм, "
                               f"смещение нуля {zero[2]:+.3f} мм → Z {b[2] + zero[2]:+.3f} мм. "
                               "Проверьте ноль Z. Для погружения нужен отдельный G1 с подачей F")
        if initial:
            # approach() has already traversed above the end of this G0.
            return [a, b]
        if a[:2] != b[:2] and min(a[2], b[2]) + zero[2] <= 0:
            z = min(a[2], b[2]) + zero[2]
            raise RuntimeError(f"Строка {move.line}: переход G0 по XY касается поверхности "
                               f"(минимум Z {z:+.3f} мм, смещение нуля {zero[2]:+.3f} мм). "
                               "Сначала отойдите по Z выше поверхности, затем перемещайтесь по XY. "
                               "Для погружения нужен отдельный G1 с подачей F")
    if hasattr(zcorr, "refine"):
        return zcorr.refine(move.pts, zero)
    return move.pts


def program_route(prog, ucs, zero=(0.0, 0.0, 0.0), rpy=None, rapid_mm_s=RAPID_MM_S, max_points=MAX_CHECK_POINTS,
                  min_gap_mm=None, across_moves=True, zcorr=None):
    """-> (route [(pose6, speed_mm_s, label)], marks [(line, (x, y, z) in program mm)] per route item, step_mm).

    The whole program's polyline is thinned to points at least `min_gap` apart -- ACROSS moves: a CAM program
    is thousands of 2-point G1 lines (2026-12-04, TEST_RELIEF2: 32837 of them, thinning inside a move kept
    every one -> 2.5 min of IK calls). Kept always: a change of speed (rapid / feed), the program's last point.
    So the program fits in about max_points route items; route_check then interpolates between them at step_mm.
    across_moves=False -- the old way (every move's first and last point kept): for a route the arm DRIVES
    point by point (run_route), where skipping a G1 end would cut a corner."""
    rpy = tuple(rpy) if rpy is not None else tool_rpy(ucs)
    total = sum(math.dist(a, b) for m in prog.moves for a, b in zip(m.pts, m.pts[1:]))
    min_gap = max(0.5, total / max(1, max_points)) if min_gap_mm is None else min_gap_mm
    route, marks = [], []
    zero = np.asarray(zero, float)
    # The UCS is fixed for the entire check. Preserve from_ucs's order of
    # operations (including the float conversions) at every retained point.
    origin, rotation = np.asarray(ucs[:3], float), U.rot(*ucs[3:6])
    pts = []                                            # (point, speed, line) of every move, in order
    entry = entry_rapid(prog, zero=zero)
    for m in prog.moves:
        if entry and m.line < entry.line:
            continue
        speed = rapid_mm_s if m.kind == "rapid" else m.feed / 60.0
        path = surface_points(m, zero, zcorr, initial=m is entry)
        n = len(path) - 1
        refined = n > len(m.pts) - 1
        for i, p in enumerate(path[1:], 1):
            pts.append((p, speed, m.line, i == 1 or i == n, refined))
    last, last_speed = None, None
    for i, (p, speed, line, bound, refined) in enumerate(pts):
        end = i == len(pts) - 1
        nxt_speed = pts[i + 1][1] if not end else None
        keep = (refined or end or last is None or speed != last_speed or nxt_speed != speed
                or (bound and not across_moves) or math.dist(p, last) >= min_gap)
        if not keep:
            continue
        last, last_speed = p, speed
        q = zero + np.asarray(p, float)
        if zcorr is not None:                           # поправка поверхности (четвёртая точка UCS)
            q = q + [0.0, 0.0, zcorr(q[0], q[1])]
        base = (origin + rotation @ q[:3]).tolist()
        route.append(((*base, *rpy), speed, f"строка {line}"))
        marks.append((line, tuple(round(c, 3) for c in p)))
    return route, marks, max(5.0, min_gap)


RUN_RAPID_MM_S = 30.0       # G0 and the approach while running (first runs: slow)
RUN_MIN_GAP_MM = 1.0        # point-by-point MoveL: no stops closer than this (arcs: chord error ~0.01-0.03 mm)
SAFE_ABOVE_MM = 5.0         # the approach passes this much above the highest point of the program


def require_frame(arm):
    """The queue targets TCP/Base. Coordinates read in another frame cannot be reused as flange/base."""
    for name, read in (("TCP", arm.read_cur_tcp), ("UCS", getattr(arm, "read_cur_ucs", None))):
        if read is None:  # simulated arm only has the base frame
            continue
        v = read()
        if len(v) != 6 or not np.allclose(v, 0.0, atol=1e-3):
            raise RuntimeError(f"Контроллер: ненулевой {name}. Для фрезеровки нужны базовые оси и нулевой TCP")


def require_orientation(pose, rpy):
    # With no measured cutter length a rotation at a contact has an unknown swept volume.
    turn = U.axis_angle_deg(pose, (0, 0, 0, *rpy))
    if not np.isfinite(pose).all() or not np.isfinite(rpy).all() or turn > 0.1:
        raise RuntimeError(f"Поворот фланца относительно рабочей позы {turn:.2f}°. "
                           "Нужна одинаковая ориентация при касаниях и старте (допуск 0,1°)")


def approach(prog, ucs, zero, current_tip, zcorr=None, from_line=0):
    """Tip waypoints in base. Travel in one plane parallel to the UCS, clear of the entire twist."""
    entry = entry_rapid(prog, from_line)
    first = entry or next(m for m in prog.moves if m.line >= from_line)
    cur = U.to_ucs(ucs, current_tip)
    start = np.add(zero, first.pts[0], dtype=float)
    peak = getattr(zcorr, "max_dz", 0.0)
    if zcorr is not None:
        # A camera pose may be outside the survey. Use the global peak for
        # retract and traversal. Every program point still has to be covered.
        if not hasattr(zcorr, "inside") or zcorr.inside(*cur[:2]):
            peak = max(peak, zcorr(*cur[:2]))
        peak = max(peak, zcorr(*start[:2]))
        start[2] += zcorr(*start[:2])
    top = max(p[2] for m in prog.moves for p in m.pts) + zero[2]
    safe = max(cur[2], max(0.0, top) + peak + SAFE_ABOVE_MM)
    targets = [("отход", (*cur[:2], safe)), ("переход", (*start[:2], safe))]
    # A CAM prologue G0 Z5 starts at an implicit Z0. Never touch that fictitious zero first.
    if entry is not None:
        x, y = np.add(zero[:2], first.pts[-1][:2])
        targets.append(("над первым G0", (x, y, safe)))
    else:
        targets.append(("подвод", start))
    prev = current_tip[:3]
    for label, q in targets:
        pt = U.from_ucs(ucs, q)
        if not np.isfinite(pt).all():
            raise RuntimeError("Некорректные координаты подхода")
        if math.dist(prev, pt) > 1e-4:
            yield label, pt
            prev = pt


def checked_route(prog, ucs, zero, rpy, current_tip, rapid=RUN_RAPID_MM_S, zcorr=None):
    route, marks, step = program_route(prog, ucs, zero, rpy, rapid_mm_s=rapid, zcorr=zcorr)
    pre, labels = [], []
    for label, p in approach(prog, ucs, zero, current_tip, zcorr):
        pre.append(((*p, *rpy), rapid, label))
        labels.append((0, tuple(np.subtract(U.to_ucs(ucs, p), zero))))
    return pre + route, labels + marks, step


def check_entry(arm, pose, cmds, limits, vmax, space, stopped):
    """Check the actual flange path now, including a changed starting pose, lift or resume line."""
    from rawshan.motion.arm_route import route_check
    route = []
    for c in cmds:
        if not c.get("approach"):
            break
        route.append((c["to"], c["speed"], c["approach"]))
    if not route:
        return
    from rawshan.processes.milling import wrist
    joints = arm.read_joint_pose()
    wrist.require_start(joints, limits)
    job = route_check(route, lambda p, seed: arm.inverse_kin(p, seed, (0.0,) * 6),
                      pose, joints, limits, vmax, space, start_speed=route[0][1])
    try:
        while not stopped():
            next(job)
        raise RuntimeError("Подход отменён кнопкой СТОП")
    except StopIteration as result:
        rep = result.value
    if rep["worst"] == "bad":
        reason = next(text for status, text in rep["issues"] if status == "bad")
        if "J6 в " in reason:
            reason += ". Ограничение на пути. Проверьте исходную позу. Не поворачивайте J6 у детали."
        raise RuntimeError(f"Подход недоступен. {reason}")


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
                                      min_gap_mm=RUN_MIN_GAP_MM, across_moves=False)
    if not route_t:
        return [], [], {}
    route = [(pose, min(speed, RUN_RAPID_MM_S), lbl) for pose, speed, lbl in route_t]   # nothing faster for now
    lines = [ln for ln, _ in marks]
    pre = [((*p, *rpy), RUN_RAPID_MM_S, label) for label, p in approach(prog, ucs, z0, current_tip)]
    route = pre + route
    lines = [0] * len(pre) + lines
    # machine events -> pauses before the first route item of a later line
    pauses = {}
    for e in prog.events:
        text = None
        if e.kind == "spindle" and e.start and not lift_mm:     # any M3 / M4, also without S
            text = f"строка {e.line}: включите шпиндель ({G.rpm_text(e.value)}) и нажмите «Продолжить»"
        elif e.kind == "pause":
            text = f"строка {e.line}: пауза в программе (M{e.value}) -- «Продолжить»"
        if text is None:
            continue
        k = next((i for i, ln in enumerate(lines) if ln > e.line), None)
        if k is not None and k not in pauses:
            pauses[k] = text
    route = [(flange_pose(p, tcp), v, lbl) for p, v, lbl in route]
    return route, lines, pauses

