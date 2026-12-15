"""Scan-region planning for the wall grid scan ("checkpoint 2" in README.md):
two opposite corners of the area to scan -> a serpentine grid of capture
points with at least the configured overlap between neighbours.

Pure math, no robot or camera -- testable offline. The caller (e.g.
tests/run_wall_scan.py) records the corners as TCP poses while the operator
jogs from the pendant, then feeds the resulting GridPlan into
WallScanCheckpoint1 (x/y axis, sign, step, cols, rows) and/or walks
GridPlan.waypoints() for a dry run.

Conventions:
  - A "corner" is where the CAMERA CENTRE points at that corner of the
    area. Each frame covers about half a frame beyond its centre, so the
    actually scanned area is larger than the corner-to-corner rectangle by
    roughly one frame in each direction.
  - Corners may be any two OPPOSITE corners, in any order: the scan starts
    at corner A and moves towards corner B along both wall axes. Row 0 runs
    from A's column towards B's column, then the serpentine flips direction
    every row.
  - Axes are the calibrated TCP axis indices (WallAxisCalibrator's
    wall_cal.x.axis / wall_cal.y.axis) -- never assumed to be TCP X/Y.
  - Translation only: both corners must have (nearly) the same tool
    orientation, because the stitch seeds each pair from TCP translation
    alone (see wall_scan_checkpoint1.py). A rotated corner is rejected.
"""
import math
from dataclasses import dataclass, asdict
from typing import List, Tuple

import numpy as np

MAX_REGION_MM = 800.0  # per wall axis -- a typo-sized region (metres) should fail loudly, not start moving
MAX_FRAMES = 60
MIN_SPAN_MM = 5.0  # corners closer than this along an axis -> a single row/column, not a near-zero step
MAX_ROTATION_DIFF_DEG = 2.0  # max rotation angle between the two corners (pendant jog jitter), no more

# Rough per-frame timings for the estimate shown to the operator --
# run_wall_scan.grab_frames() (0.2s flush + 15 frames at 30fps; processing
# runs in a background process while the arm moves) and
# WallScanCheckpoint1's settle wait (10 still frames + StandBy). Measured
# before the speed-up: ~10s per frame (30mm/s moves, 1s warm-up, 30 frames,
# processing in the loop).
_CAPTURE_S = 0.8
_SETTLE_S = 0.6
_ACCEL_S = 0.4  # per move: ramp up + braking profile vs. cruise at move_speed
_STITCH_PER_EDGE_S = 0.4


class PlanError(ValueError):
    """The corners can't be turned into a safe grid -- message is shown to the operator as is."""


@dataclass
class GridPlan:
    x_axis: int
    y_axis: int
    x_sign: int  # direction of row 0 along x_axis (A -> B)
    y_sign: int  # direction from row to row along y_axis (A -> B)
    cols: int
    rows: int
    step_x_mm: float  # 0.0 when cols == 1
    step_y_mm: float  # 0.0 when rows == 1
    span_x_mm: float  # corner-to-corner distance along x_axis
    span_y_mm: float
    start_pose: Tuple[float, ...]  # corner A, the first capture point
    move_speed_mm_s: float = 30.0  # WallScanCheckpoint1's X/Y move speed, for the time estimate

    @property
    def frames(self) -> int:
        return self.cols * self.rows

    def waypoints(self) -> List[Tuple[float, ...]]:
        """Capture points in scan order (serpentine), each a full 6-value
        TCP pose: start_pose with only the two wall axes offset. Same order
        WallScanCheckpoint1 visits them and pose_graph_stitch expects."""
        points = []
        for r in range(self.rows):
            col_order = range(self.cols) if r % 2 == 0 else range(self.cols - 1, -1, -1)
            for c in col_order:
                p = list(self.start_pose)
                p[self.x_axis] = self.start_pose[self.x_axis] + self.x_sign * c * self.step_x_mm
                p[self.y_axis] = self.start_pose[self.y_axis] + self.y_sign * r * self.step_y_mm
                points.append(tuple(p))
        return points

    def path_length_mm(self) -> float:
        return self.rows * (self.cols - 1) * self.step_x_mm + (self.rows - 1) * self.step_y_mm

    def estimate_s(self) -> float:
        edges = (self.rows * (self.cols - 1) + (self.rows - 1) * self.cols)  # neighbours + row-to-row links, roughly
        return (self.frames * (_CAPTURE_S + _SETTLE_S)
                + self.path_length_mm() / self.move_speed_mm_s + (self.frames - 1) * _ACCEL_S
                + edges * _STITCH_PER_EDGE_S)

    def summary_lines(self) -> List[str]:
        mins, secs = divmod(int(round(self.estimate_s())), 60)
        return [
            f"Область (по центру камеры): {self.span_x_mm:.0f} x {self.span_y_mm:.0f} мм",
            f"Сетка {self.cols} x {self.rows} = {self.frames} кадров, "
            f"шаг {self.step_x_mm:.0f} x {self.step_y_mm:.0f} мм",
            f"Путь руки ~{self.path_length_mm():.0f} мм, время ~{mins} мин {secs:02d} с",
        ]

    def to_dict(self) -> dict:
        d = asdict(self)
        d["start_pose"] = list(self.start_pose)
        d["frames"] = self.frames
        return d


def _sign(v: float) -> int:
    return -1 if v < 0 else 1


def _count(span_mm: float, max_step_mm: float) -> Tuple[int, float]:
    """How many evenly spaced capture points cover span_mm with no step
    larger than max_step_mm (i.e. overlap never below the target), and the
    resulting step. Spreads the points evenly instead of max-step-then-a-
    stub, so the last frame lands exactly on the far corner."""
    if span_mm < MIN_SPAN_MM:
        return 1, 0.0
    n = math.ceil(span_mm / max_step_mm - 1e-9) + 1
    return n, span_mm / (n - 1)


def _rot_matrix(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    """Elfin/CPS orientation: fixed (extrinsic) XYZ Euler angles -> R = Rz @ Ry @ Rx."""
    a, b, c = np.radians([rx_deg, ry_deg, rz_deg])
    rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return rz @ ry @ rx


def rotation_diff_deg(pose_a, pose_b) -> float:
    """Angle (deg) of the rotation between two TCP poses [X, Y, Z, Rx, Ry, Rz] --
    one number, independent of which Euler triple the controller happened to report."""
    if tuple(pose_a[3:6]) == tuple(pose_b[3:6]):
        return 0.0
    r = _rot_matrix(*pose_a[3:6]).T @ _rot_matrix(*pose_b[3:6])
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(r) - 1.0) / 2.0))))


def plan_grid(corner_a, corner_b, x_axis: int, y_axis: int, max_step_x_mm: float, max_step_y_mm: float,
              max_region_mm: float = MAX_REGION_MM, max_frames: int = MAX_FRAMES,
              move_speed_mm_s: float = 30.0) -> GridPlan:
    """Two opposite corners (6-value TCP poses) -> GridPlan, or PlanError
    with a human-readable reason. max_step_*_mm: the largest step that still
    keeps the target overlap (compute_overlap_step_mm/_y_mm)."""
    a, b = tuple(float(v) for v in corner_a), tuple(float(v) for v in corner_b)
    if len(a) != 6 or len(b) != 6:
        raise PlanError("Позы углов должны состоять из 6 чисел (X, Y, Z, Rx, Ry, Rz).")
    if x_axis == y_axis or not (0 <= x_axis < 3 and 0 <= y_axis < 3):
        raise PlanError("Калибровка осей стены неверна: оси X и Y должны быть разными линейными осями. "
                        "Перекалибруйте x/y.")
    if max_step_x_mm <= 0 or max_step_y_mm <= 0:
        raise PlanError("Шаг сетки должен быть больше нуля.")

    diff = rotation_diff_deg(a, b)
    if diff > MAX_ROTATION_DIFF_DEG:
        raise PlanError(f"Камера повёрнута между углами на {diff:.1f}°. "
                        "Скан умеет только параллельный сдвиг -- задайте углы без поворота.")

    dx, dy = b[x_axis] - a[x_axis], b[y_axis] - a[y_axis]
    span_x, span_y = abs(dx), abs(dy)
    if span_x > max_region_mm or span_y > max_region_mm:
        raise PlanError(f"Область {span_x:.0f} x {span_y:.0f} мм больше лимита "
                        f"{max_region_mm:.0f} мм по стороне.")

    cols, step_x = _count(span_x, max_step_x_mm)
    rows, step_y = _count(span_y, max_step_y_mm)
    if cols * rows > max_frames:
        raise PlanError(f"Получается {cols} x {rows} = {cols * rows} кадров, больше лимита {max_frames}. "
                        "Уменьшите область.")

    return GridPlan(x_axis=x_axis, y_axis=y_axis, x_sign=_sign(dx), y_sign=_sign(dy),
                    cols=cols, rows=rows, step_x_mm=step_x, step_y_mm=step_y,
                    span_x_mm=span_x, span_y_mm=span_y, start_pose=a, move_speed_mm_s=move_speed_mm_s)


def grid_from_start(start_pose, x_axis: int, x_sign: int, y_axis: int, y_sign: int,
                    cols: int, rows: int, step_x_mm: float, step_y_mm: float,
                    move_speed_mm_s: float = 30.0) -> GridPlan:
    """A fixed cols x rows grid from the current pose (the old --cols/--rows
    behaviour), as a GridPlan -- so dry runs and saved plan metadata work
    the same way in both modes."""
    if cols < 1 or rows < 1:
        raise PlanError("Сетка должна быть хотя бы 1 x 1.")
    sx = step_x_mm if cols > 1 else 0.0
    sy = step_y_mm if rows > 1 else 0.0
    return GridPlan(x_axis=x_axis, y_axis=y_axis, x_sign=x_sign, y_sign=y_sign, cols=cols, rows=rows,
                    step_x_mm=sx, step_y_mm=sy, span_x_mm=sx * (cols - 1), span_y_mm=sy * (rows - 1),
                    start_pose=tuple(float(v) for v in start_pose), move_speed_mm_s=move_speed_mm_s)


# --- reachability check before the arm moves -----------------------------------------
#
# The controller can solve inverse kinematics without moving the arm (HRIF_GetInverseKin,
# ~1 ms a call, works even with the drives off). We walk the whole route the scan will
# drive -- from where the arm is now to corner A, then the serpentine -- in short steps,
# each step seeded with the joints of the previous one, the way the controller itself
# follows a MoveL. A step where a joint suddenly turns a lot means the line passes
# close to a singularity: exactly where the controller stops with error 49x03.
# Measured on the robot 2026-11-23 (ik_probe.py): IK from the current pose returns the
# current joints within 0.15 deg; an unreachable pose -> code 20031; near J5 = 0 the
# wrist flips (J4/J6 turn 150-170 deg for a 100 mm move).
#
# Pure math: the IK is passed in as a function ik(pose, seed_joints) -> joints or None,
# so this runs against the real controller and against a fake in the tests alike.

REACH_STEP_MM = 5.0            # path sampling step
REACH_STEP_DEG = 1.0           # ... and per degree of tool turn (a turn on the spot is sampled too)
REACH_DEPTH_MM = 40.0          # also check each frame this much nearer to / farther from the wall
J5_BAD_DEG = 10.0              # |J5| below this = wrist singularity
J5_WARN_DEG = 20.0             # ... below this = close to it
JUMP_BAD_DEG = 5.0             # a joint turning more than this per 5 mm of path = singular / flips
JUMP_WARN_DEG = 2.0
LIMIT_BAD_DEG = 5.0            # a joint this close to its limit
LIMIT_WARN_DEG = 10.0
SPEED_BAD_FRAC = 0.9           # a joint needs > 90% of its max speed (ReadJointMaxVel) at the move's TCP speed
SPEED_WARN_FRAC = 0.6
SPACE_BAD_MM = 10.0            # closer than this to the Cartesian range / a safe plane (or beyond it)
SPACE_WARN_MM = 50.0
_RANK = {"ok": 0, "warn": 1, "bad": 2}


@dataclass
class ReachPoint:
    index: int                 # in scan order (GridPlan.waypoints())
    row: int
    col: int                   # physical column (serpentine undone)
    status: str = "ok"         # ok | warn | bad
    reason: str = ""
    j5_deg: float = None

    def flag(self, status: str, reason: str):
        if _RANK[status] > _RANK[self.status]:
            self.status, self.reason = status, reason


@dataclass
class ReachReport:
    points: List[ReachPoint]
    calls: int = 0
    max_speed_frac: float = 0.0

    def to_dict(self) -> dict:
        """For scan_plan.json: what the check predicted, to compare with what the arm did."""
        return dict(worst=self.worst, counts=self.counts(), calls=self.calls,
                    max_speed_pct=round(self.max_speed_frac * 100),
                    min_abs_j5=min((abs(p.j5_deg) for p in self.points if p.j5_deg is not None), default=None),
                    points=[dict(n=p.index + 1, s=p.status, why=p.reason,
                                 j5=None if p.j5_deg is None else round(p.j5_deg, 1)) for p in self.points])

    @property
    def worst(self) -> str:
        return max((p.status for p in self.points), key=lambda s: _RANK[s], default="ok")

    def counts(self) -> dict:
        out = {"ok": 0, "warn": 0, "bad": 0}
        for p in self.points:
            out[p.status] += 1
        return out


def _rpy_deg(r) -> Tuple[float, float, float]:
    """Inverse of _rot_matrix: R -> (rx, ry, rz) in degrees."""
    ry = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(math.cos(ry)) > 1e-9:
        rx, rz = math.atan2(r[2, 1], r[2, 2]), math.atan2(r[1, 0], r[0, 0])
    else:
        rx, rz = 0.0, math.atan2(-r[0, 1], r[1, 1])
    return math.degrees(rx), math.degrees(ry), math.degrees(rz)


def _lerp_pose(a, b, t: float) -> Tuple[float, ...]:
    """Straight-line pose between a and b; the orientation turns the shortest way (slerp), the way the
    controller's MoveL does. Interpolating the three Euler angles one by one went wrong near Ry = +-90
    (2026-12-03, milling a vertical part, Ry -82): Rx / Rz swing by tens of degrees for a tiny real turn and
    the check saw a "sharp J4 turn" the arm never makes. Same orientation -> a's angles unchanged."""
    out = [a[i] + (b[i] - a[i]) * t for i in range(3)]
    if tuple(a[3:6]) == tuple(b[3:6]):
        return tuple(out + [float(v) for v in a[3:6]])
    ra, rb = _rot_matrix(*a[3:6]), _rot_matrix(*b[3:6])
    rel = ra.T @ rb
    ang = math.acos(max(-1.0, min(1.0, (np.trace(rel) - 1.0) / 2.0)))
    if ang < 1e-7:
        return tuple(out + [float(v) for v in a[3:6]])
    if t >= 1.0:
        return tuple(out + [float(v) for v in b[3:6]])
    if math.pi - ang < 1e-6:                     # half turn: any axis is shortest -- take it from the symmetric part
        m = (rel + np.eye(3)) / 2.0
        axis = m[:, int(np.argmax(np.diag(m)))]
        axis = axis / np.linalg.norm(axis)
    else:
        axis = np.array([rel[2, 1] - rel[1, 2], rel[0, 2] - rel[2, 0], rel[1, 0] - rel[0, 1]]) / (2.0 * math.sin(ang))
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    th = ang * t
    r = ra @ (np.eye(3) + math.sin(th) * k + (1.0 - math.cos(th)) * (k @ k))
    return tuple(out + list(_rpy_deg(r)))


def _judge(joints, limits, point: ReachPoint, where: str = ""):
    """J5 near zero (wrist singularity) and joints near their limits."""
    j5 = joints[4]
    if point.j5_deg is None or abs(j5) < abs(point.j5_deg):
        point.j5_deg = j5
    if abs(j5) < J5_BAD_DEG:
        point.flag("bad", f"{where}J5 = {j5:.0f}° -- сингулярность запястья")
    elif abs(j5) < J5_WARN_DEG:
        point.flag("warn", f"{where}J5 = {j5:.0f}° -- близко к сингулярности запястья")
    if limits is not None:
        lo, hi = limits
        for n in range(6):
            margin = min(joints[n] - lo[n], hi[n] - joints[n])
            if margin < LIMIT_BAD_DEG:
                point.flag("bad", f"{where}J{n + 1} в {margin:.0f}° от предела")
            elif margin < LIMIT_WARN_DEG:
                point.flag("warn", f"{where}J{n + 1} в {margin:.0f}° от предела")


def judge_turn(rate: float, j: int, point: ReachPoint, where: str = "", detail: str = ""):
    """A joint turning fast per 5 mm of path (rate, deg) = the path passes near a singularity.
    J4-J6 (the wrist): yellow above JUMP_WARN_DEG, red above JUMP_BAD_DEG, as always.
    J1-J3 (base, shoulder, elbow): red already above JUMP_WARN_DEG. Measured on the robot
    2026-11-27 (E10-L, max-area scan): the step up to the last row was only yellow -- "fast turn
    of J3" -- and the controller stopped there with 49503: the arm was almost straight (elbow
    singularity at the edge of the reach), where a linear move is refused long before the IK
    stops giving a solution.
    detail: appended to the text, e.g. " (J2 0.03° на 0.02 мм)" -- shows a real swing from IK noise."""
    n = j + 1
    if j <= 2:
        if rate > JUMP_WARN_DEG:
            what = ("запястье над осью основания (сингулярность плеча)" if j == 0 else
                    "рука почти выпрямлена -- край досягаемости (сингулярность локтя)")
            point.flag("bad", f"{where}быстрый поворот J{n}: {what}, контроллер встанет с 49503{detail}")
        return
    if rate > JUMP_BAD_DEG:
        point.flag("bad", f"{where}резкий поворот J{n} -- рядом сингулярность запястья{detail}")
    elif rate > JUMP_WARN_DEG:
        point.flag("warn", f"{where}быстрый поворот J{n} -- запястье близко к сингулярности{detail}")


def _judge_space(pose, space, point: ReachPoint, where: str = ""):
    """Controller safety space: the Cartesian range (ReadMaxRange XYZ) and safe planes.
    space = dict(xyz_min=(3), xyz_max=(3), planes=[dict(name, p=(3), n=(3))]) -- a plane's
    allowed side is n . (x - p) >= 0. Any part may be missing."""
    if not space:
        return
    xyz = pose[:3]
    lo, hi = space.get("xyz_min"), space.get("xyz_max")
    if lo is not None and hi is not None:
        for k, ax in enumerate("XYZ"):
            m = min(xyz[k] - lo[k], hi[k] - xyz[k])
            if m < SPACE_BAD_MM:
                point.flag("bad", f"{where}{ax} = {xyz[k]:.0f} мм -- за пределом рабочей зоны контроллера")
            elif m < SPACE_WARN_MM:
                point.flag("warn", f"{where}{ax} в {m:.0f} мм от предела рабочей зоны")
    for pl in space.get("planes") or ():
        n = pl["n"]
        nn = math.sqrt(sum(v * v for v in n)) or 1.0
        d = sum((xyz[k] - pl["p"][k]) * n[k] for k in range(3)) / nn
        if d < SPACE_BAD_MM:
            point.flag("bad", f"{where}плоскость безопасности «{pl.get('name', '')}» в {d:.0f} мм -- RobotOutofSafeSpace")
        elif d < SPACE_WARN_MM:
            point.flag("warn", f"{where}плоскость безопасности «{pl.get('name', '')}» в {d:.0f} мм")


def reach_job(plan: GridPlan, ik, start_pose, start_joints, limits=None,
              depth_axis: int = None, depth_sign: int = 1, step_mm: float = REACH_STEP_MM,
              joint_vmax=None, speeds=(30.0, 100.0), space=None):
    """Generator: does ONE IK call per step and yields (done, total), then returns a
    ReachReport (StopIteration.value). The service advances it a few steps per control
    tick so the 30 Hz loop never stalls; tests just run it to the end (run_job()).

    limits = (joint_min[6], joint_max[6]) or None. depth_axis = the base axis "to the
    wall" and depth_sign its direction (+1: + along the axis = nearer): each frame is also
    checked REACH_DEPTH_MM nearer and farther, because the camera is driven to 26 cm from
    the wall before every frame, wherever the corner was.

    joint_vmax = max joint speeds (deg/s, ReadJointMaxVel) or None; speeds = (TCP speed of the
    move to corner 1, of the scan moves), mm/s: a joint needing more than SPEED_*_FRAC of its
    max at that speed faults the controller near a singularity. space: see _judge_space()."""
    route = [tuple(start_pose)] + plan.waypoints()
    points = []
    for i in range(plan.frames):
        r, k = divmod(i, plan.cols)
        points.append(ReachPoint(index=i, row=r, col=k if r % 2 == 0 else plan.cols - 1 - k))

    # (target point, pose, kind) for every IK call, in driving order
    tasks = []
    for seg in range(1, len(route)):
        a, b = route[seg - 1], route[seg]
        dist = math.dist(a[:3], b[:3])
        n = max(1, math.ceil(dist / step_mm))
        for s in range(1, n + 1):
            tasks.append((seg - 1, _lerp_pose(a, b, s / n), "path" if s < n else "frame", dist / n))
        if depth_axis is not None:
            for d in (-REACH_DEPTH_MM, REACH_DEPTH_MM):
                p = list(b)
                p[depth_axis] += d * depth_sign
                tasks.append((seg - 1, tuple(p), "depth", d))

    report = ReachReport(points=points)
    # the controller's own solution at the start pose: same branch as the arm is in now, and
    # no IK round-off (~0.15 deg) between the read joints and the first solved step
    first = ik(tuple(start_pose), list(start_joints))
    report.calls += 1
    seed = list(first) if first is not None else list(start_joints)
    rot_step = {}                               # legitimate joint turn per step from a change of orientation
    for seg in range(1, len(route)):
        n = max(1, math.ceil(math.dist(route[seg - 1][:3], route[seg][:3]) / step_mm))
        rot_step[seg - 1] = rotation_diff_deg(route[seg - 1], route[seg]) / n
    for done, (pi, pose, kind, extra) in enumerate(tasks):
        pt = points[pi]
        where = "по пути в угол 1: " if (pi == 0 and kind == "path") else (
            "по пути к кадру: " if kind == "path" else (
                (f"{'ближе к стене' if extra > 0 else 'дальше от стены'} на {abs(extra):.0f} мм: ") if kind == "depth" else ""))
        sol = ik(pose, seed)
        report.calls += 1
        _judge_space(pose, space, pt, where)
        if sol is None:
            pt.flag("bad", where + "недостижимо")
        elif kind == "depth":
            _judge(sol, limits, pt, where)      # a side check: does not move the seed along the route
        else:
            # joint turn per 5 mm of path, beyond what a change of tool orientation explains
            turn = max(abs(x - y) for x, y in zip(sol, seed))
            jump = max(0.0, turn - rot_step[pi]) * REACH_STEP_MM / max(extra, 1.0)
            j = max(range(6), key=lambda n: abs(sol[n] - seed[n]))
            judge_turn(jump, j, pt, where)
            if joint_vmax is not None and extra > 0:
                v = speeds[0] if pi == 0 else speeds[1]
                fr = [max(0.0, abs(sol[n] - seed[n]) - rot_step[pi]) / extra * v / max(joint_vmax[n], 1e-6)
                      for n in range(6)]
                jf = max(range(6), key=lambda n: fr[n])
                report.max_speed_frac = max(report.max_speed_frac, fr[jf])
                if fr[jf] > SPEED_BAD_FRAC:
                    pt.flag("bad", f"{where}J{jf + 1} нужно {fr[jf] * 100:.0f}% его макс. скорости при {v:.0f} мм/с -- "
                                   "контроллер встанет")
                elif fr[jf] > SPEED_WARN_FRAC:
                    pt.flag("warn", f"{where}J{jf + 1} нужно {fr[jf] * 100:.0f}% его макс. скорости")
            _judge(sol, limits, pt, where)
            seed = list(sol)
        yield done + 1, len(tasks)
    return report


def shift_candidates(budget_x=(-300.0, 300.0), budget_y=(-300.0, 300.0), step_mm: float = 100.0):
    """Area shifts (dx right, dy up, mm) in the page's 10 cm steps, smallest first, within budget."""
    out = []
    n = int(round(max(abs(v) for v in (*budget_x, *budget_y)) / step_mm))
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            dx, dy = i * step_mm, j * step_mm
            if (dx or dy) and budget_x[0] - 1e-6 <= dx <= budget_x[1] + 1e-6 and budget_y[0] - 1e-6 <= dy <= budget_y[1] + 1e-6:
                out.append((dx, dy))
    out.sort(key=lambda s: (abs(s[0]) + abs(s[1]), abs(s[1]), s))
    return out


def shift_job(plan: GridPlan, ik, start_joints, limits, shift_pose, candidates):
    """Generator like reach_job: for each candidate shift checks the FRAMES only (not the
    paths -- a quick first guess) and returns the first (dx, dy) where all frames are
    clear of warnings, or None. shift_pose(pose, dx, dy) -> pose moved along the wall."""
    pts = plan.waypoints()
    total = len(candidates) * len(pts)
    done = 0
    for dx, dy in candidates:
        seed, ok = list(start_joints), True
        for p in pts:
            sol = ik(shift_pose(p, dx, dy), seed)
            done += 1
            yield done, total
            probe = ReachPoint(0, 0, 0)
            if sol is None:
                ok = False
            else:
                _judge(sol, limits, probe)
                ok = probe.status == "ok"
                seed = list(sol)
            if not ok:
                done += len(pts) - pts.index(p) - 1
                break
        if ok:
            return dx, dy
    return None


def run_job(gen):
    """Runs a reach_job / shift_job generator to the end and returns its result."""
    while True:
        try:
            next(gen)
        except StopIteration as stop:
            return stop.value


# --- live probe: which way along the wall can the arm go from HERE ------------------------
#
# For the camera view while jogging / marking corners: from the current pose, walk 10 cm
# right / left / up / down along the wall in a few steps through the controller's IK and
# judge each direction like reach_job judges a path. The page paints the image edge on
# that side green / yellow / red, so the operator sees before marking a corner where the
# wrist would hit a singularity. ~20 IK calls (~25 ms), repeated every half second.

LIVE_PROBE_MM = 100.0
LIVE_PROBE_STEPS = 5
LIVE_DIRECTIONS = ("right", "left", "up", "down")


def live_probe_job(ik, pose, joints, limits, right_axis, up_axis,
                   probe_mm: float = LIVE_PROBE_MM, steps: int = LIVE_PROBE_STEPS, space=None):
    """Generator: one IK call per step (yields None), returns
    dict(j5=deg or None, here=(status, reason), dirs={direction: (status, reason)}).
    right_axis / up_axis = (base axis, sign) of the wall's "right" and "up" (wall calibration)."""
    first = ik(tuple(pose), list(joints))
    yield
    here = ReachPoint(0, 0, 0)
    if first is None:
        here.flag("bad", "контроллер не нашёл решения для текущей позы")
    else:
        _judge(first, limits, here)
    seed0 = list(first) if first is not None else list(joints)
    step_mm = probe_mm / steps
    dirs = {}
    for name in LIVE_DIRECTIONS:
        axis, sign = right_axis if name in ("right", "left") else up_axis
        if name in ("left", "down"):
            sign = -sign
        pt, seed = ReachPoint(0, 0, 0), list(seed0)
        for k in range(1, steps + 1):
            p = list(pose)
            p[axis] += sign * step_mm * k
            sol = ik(tuple(p), seed)
            yield
            _judge_space(p, space, pt, f"через {step_mm * k / 10:.0f} см: ")
            if sol is None:
                pt.flag("bad", f"через {step_mm * k / 10:.0f} см недостижимо")
                break
            rate = max(abs(x - y) for x, y in zip(sol, seed)) * REACH_STEP_MM / step_mm
            j = max(range(6), key=lambda n: abs(sol[n] - seed[n]))
            judge_turn(rate, j, pt, f"через {step_mm * k / 10:.0f} см: ")
            _judge(sol, limits, pt, f"через {step_mm * k / 10:.0f} см: ")
            seed = list(sol)
        dirs[name] = (pt.status, pt.reason)
    return dict(j5=None if first is None else first[4], here=(here.status, here.reason), dirs=dirs)


# --- reach map: the largest area this robot stand can scan ---------------------------------
#
# "Max area from one stand": from the current pose (camera at its working distance, facing
# the wall), probe a grid of camera-centre positions along the wall through the controller's
# IK -- same orientation, translation only, as a scan moves -- and judge every cell like
# reach_job judges a frame (J5 / limits / space, plus REACH_DEPTH_MM nearer and farther).
# The grid is grown outwards from the current cell (breadth first), each cell seeded with the
# joints of the neighbour it was reached from, so the map follows the arm's CURRENT branch and
# a wrist flip between two neighbours shows as red. Red cells are not grown past: what lies
# behind a singularity is not reachable by a straight scan from here anyway.
# Then largest_scan_rect() picks the biggest rectangle of green cells that is still a valid
# grid plan (MAX_REGION_MM, MAX_FRAMES). The plan it gives is a first guess on a coarse grid;
# the regular reach_job check (5 mm steps) still runs on it before any scan.

AREA_CELL_MM = 50.0            # grid step along the wall
AREA_HALF_W_MM = 500.0         # probed this far right and left of the current pose
AREA_HALF_H_MM = 450.0         # ... and up and down


def reach_map_job(ik, pose, joints, limits, right_axis, up_axis, cell_mm: float = AREA_CELL_MM,
                  half_w_mm: float = AREA_HALF_W_MM, half_h_mm: float = AREA_HALF_H_MM,
                  depth_axis: int = None, depth_sign: int = 1, space=None, corner=None):
    """Generator: one IK call per step, yields (done, total_estimate); returns dict(
    nx, ny  -- cells right/left and up/down of the centre (grid is (2nx+1) x (2ny+1)),
    cell_mm, status -- [row][col] 'ok'/'warn'/'bad'/None (None = not reached), row 0 = lowest,
    col 0 = leftmost, the current pose at [ny][nx]; why -- same layout, reason text or '';
    j5 -- same layout, deg or None; calls).
    right_axis / up_axis = (base axis, sign) of the wall's "right" / "up" (wall calibration);
    depth_axis / depth_sign as in reach_job.
    corner=(sx, sy): the current pose is a CORNER of the wanted area and the scan goes from it
    only towards sx (+1 right / -1 left) and sy (+1 up / -1 down), up to MAX_REGION_MM: e.g.
    (1, 1) -- the camera at the bottom-left corner, the area right of and above it. The arm never
    goes to the other two sides, which the operator, who put the camera there, has already seen.
    corner=True means (1, 1). The grid is (MAX_REGION_MM / cell + 1) cells each way, laid out as
    always (col 0 = leftmost, row 0 = lowest), the current pose at the corner cell (nx, ny)."""
    if corner is True:
        corner = (1, 1)
    if corner:
        sx, sy = (1 if corner[0] > 0 else -1), (1 if corner[1] > 0 else -1)
        corner = (sx, sy)
        W = H = int(round(MAX_REGION_MM / cell_mm)) + 1
        nx, ny = (0 if sx > 0 else W - 1), (0 if sy > 0 else H - 1)
    else:
        nx, ny = int(round(half_w_mm / cell_mm)), int(round(half_h_mm / cell_mm))
        W, H = 2 * nx + 1, 2 * ny + 1
    status = [[None] * W for _ in range(H)]
    why = [[""] * W for _ in range(H)]
    j5 = [[None] * W for _ in range(H)]
    sols = {}
    total = W * H * (3 if depth_axis is not None else 1)
    done = 0

    def cell_pose(c, r):
        p = list(pose)
        p[right_axis[0]] += right_axis[1] * (c - nx) * cell_mm
        p[up_axis[0]] += up_axis[1] * (r - ny) * cell_mm
        return tuple(p)

    first = ik(tuple(pose), list(joints))
    done += 1
    yield done, total
    pt = ReachPoint(0, 0, 0)
    sol_grid = [[None] * W for _ in range(H)]
    _judge_space(pose, space, pt)
    if first is None:
        pt.flag("bad", "контроллер не нашёл решения для текущей позы")
    else:
        _judge(first, limits, pt)
    status[ny][nx], why[ny][nx] = pt.status, pt.reason
    j5[ny][nx] = None if first is None else first[4]
    if first is None:
        return dict(nx=nx, ny=ny, cell_mm=cell_mm, status=status, why=why, j5=j5, calls=done, corner=corner,
                    sols=sol_grid)
    sols[(nx, ny)] = list(first)
    sol_grid[ny][nx] = list(first)
    queue = [(nx, ny)]
    qi = 0
    while qi < len(queue):
        c0, r0 = queue[qi]
        qi += 1
        if status[r0][c0] == "bad":
            continue                                    # do not grow past a red cell
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            c, r = c0 + dc, r0 + dr
            if not (0 <= c < W and 0 <= r < H) or status[r][c] is not None:
                continue
            p = cell_pose(c, r)
            seed = sols[(c0, r0)]
            sol = ik(p, seed)
            done += 1
            yield done, total
            pt = ReachPoint(0, 0, 0)
            _judge_space(p, space, pt)
            if sol is None:
                pt.flag("bad", "недостижимо")
            else:
                turn = max(abs(x - y) for x, y in zip(sol, seed))
                rate = turn * REACH_STEP_MM / cell_mm   # joint turn per 5 mm of wall, as in reach_job
                jn = max(range(6), key=lambda n: abs(sol[n] - seed[n]))
                judge_turn(rate, jn, pt)
                _judge(sol, limits, pt)
                j5[r][c] = sol[4]
                sols[(c, r)] = list(sol)
                sol_grid[r][c] = list(sol)
                if depth_axis is not None and pt.status != "bad":
                    for d in (-REACH_DEPTH_MM, REACH_DEPTH_MM):
                        q = list(p)
                        q[depth_axis] += d * depth_sign
                        ds = ik(tuple(q), sol)
                        done += 1
                        yield done, total
                        where = f"{'ближе к стене' if d > 0 else 'дальше от стены'} на {abs(d):.0f} мм: "
                        _judge_space(q, space, pt, where)
                        if ds is None:
                            pt.flag("bad", where + "недостижимо")
                        else:
                            _judge(ds, limits, pt, where)
            status[r][c], why[r][c] = pt.status, pt.reason
            queue.append((c, r))
    # a margin of one cell from red / never-reached cells: the coarse grid can't see what lies
    # between two cells, and a scan frame right next to the edge of the reach is where the arm
    # stretches (robot 2026-11-27: 49503 on the row next to "unreachable")
    edge = [[False] * W for _ in range(H)]
    for r in range(H):
        for c in range(W):
            if status[r][c] in ("ok", "warn"):
                for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    cc, rr = c + dc, r + dr
                    if 0 <= cc < W and 0 <= rr < H and status[rr][cc] in ("bad", None):
                        edge[r][c] = True
    for r in range(H):
        for c in range(W):
            if edge[r][c] and status[r][c] == "ok":
                status[r][c] = "warn"
                why[r][c] = "рядом с недостижимым / красным (запас 1 клетка)"
    return dict(nx=nx, ny=ny, cell_mm=cell_mm, status=status, why=why, j5=j5, calls=done, corner=corner,
                sols=sol_grid)


def largest_scan_rect(area: dict, frame_w_mm: float, frame_h_mm: float, max_step_x_mm: float,
                      max_step_y_mm: float, allow_warn: bool = False):
    """The biggest rectangle of reachable cells of reach_map_job()'s result that is still a
    valid scan plan: centre span <= MAX_REGION_MM per axis, frames <= MAX_FRAMES (counted the
    way plan_grid counts them). Biggest = largest scanned area, i.e. the centre span plus one
    frame each way; ties -> the one whose centre is nearest the current pose.
    Returns dict(c0, c1, r0, r1 (inclusive cell indices), span_w_mm, span_h_mm, area_m2, cols,
    rows, frames, dx0_mm, dx1_mm, dy0_mm, dy1_mm (corners relative to the current pose along
    the wall: right / up), limit_right, limit_up (why it stops there, text)) or None if no
    cell is usable. A corner map (reach_map_job(corner=(sx, sy))): the current cell is the
    rectangle's corner, the rectangle lies towards (sx, sy) from it. limit_h / limit_v: why it
    can't grow one more cell along that direction (sideways / up or down)."""
    corner = area.get("corner")
    if corner is True:
        corner = (1, 1)
    st, cell = area["status"], area["cell_mm"]
    nx, ny = area["nx"], area["ny"]
    H, W = len(st), len(st[0])
    good = {"ok"} | ({"warn"} if allow_warn else set())
    # prefix sums of "bad or unknown" cells: a rectangle is usable when it holds none
    pre = [[0] * (W + 1) for _ in range(H + 1)]
    for r in range(H):
        for c in range(W):
            pre[r + 1][c + 1] = pre[r][c + 1] + pre[r + 1][c] - pre[r][c] + (0 if st[r][c] in good else 1)

    def blocked(r0, r1, c0, c1):
        return pre[r1 + 1][c1 + 1] - pre[r0][c1 + 1] - pre[r1 + 1][c0] + pre[r0][c0]

    best, best_key = None, None
    def r1_range(r0):
        if not corner:
            return range(r0, H)
        return range(r0, H) if corner[1] > 0 else (range(ny, ny + 1) if r0 <= ny else range(0))

    def c1_range(c0):
        if not corner:
            return range(c0, W)
        return range(c0, W) if corner[0] > 0 else (range(nx, nx + 1) if c0 <= nx else range(0))

    r0s = range(H) if not corner else (range(ny, ny + 1) if corner[1] > 0 else range(0, ny + 1))
    c0s = range(W) if not corner else (range(nx, nx + 1) if corner[0] > 0 else range(0, nx + 1))
    for r0 in r0s:
        for r1 in r1_range(r0):
            span_h = (r1 - r0) * cell
            if span_h > MAX_REGION_MM + 1e-6:
                break
            rows = _count(span_h, max_step_y_mm)[0]
            if corner and rows % 2 == 0:
                continue            # odd rows only: the serpentine then ends in the OPPOSITE corner
            for c0 in c0s:
                if blocked(r0, r1, c0, c0):
                    continue
                for c1 in c1_range(c0):
                    span_w = (c1 - c0) * cell
                    if span_w > MAX_REGION_MM + 1e-6 or blocked(r0, r1, c0, c1):
                        break
                    cols = _count(span_w, max_step_x_mm)[0]
                    if cols * rows > MAX_FRAMES:
                        break
                    area_mm2 = (span_w + frame_w_mm) * (span_h + frame_h_mm)
                    off = ((c0 + c1) / 2 - nx) ** 2 + ((r0 + r1) / 2 - ny) ** 2
                    key = (round(area_mm2), -off)
                    if best_key is None or key > best_key:
                        best_key = key
                        best = dict(c0=c0, c1=c1, r0=r0, r1=r1, span_w_mm=span_w, span_h_mm=span_h,
                                    area_m2=area_mm2 / 1e6, cols=cols, rows=rows, frames=cols * rows,
                                    dx0_mm=(c0 - nx) * cell, dx1_mm=(c1 - nx) * cell,
                                    dy0_mm=(r0 - ny) * cell, dy1_mm=(r1 - ny) * cell)
    if best is not None:
        sx, sy = corner if corner else (1, 1)
        best["limit_h"] = _limit_reason(area, best, "h", sx, max_step_x_mm, max_step_y_mm)
        best["limit_v"] = _limit_reason(area, best, "v", sy, max_step_x_mm, max_step_y_mm)
        best["limit_right"], best["limit_up"] = best["limit_h"], best["limit_v"]   # older name
    return best


# --- how far the robot may be moved to go on from where the scan ended ------------------------
#
# A corner scan ends in the opposite corner E. To go on, the robot (its table) is moved along the
# wall, re-found on the scan (relocalize.py: the camera must see the scanned wall 13 cm to both
# sides) and the camera is brought back to E. Moving the robot by d along the wall is, for the arm,
# the same as the wall point moving by -d: so from E we walk BACK along the wall (towards the
# scanned area) through the IK and see how far the arm still reaches. Assumes the robot is moved
# parallel to the wall at the same distance (a table slid sideways / a lift raised).

MOVE_PROBE_STEP_MM = 50.0
MOVE_PROBE_MAX_MM = 1500.0
RELOC_INSIDE_MM = 150.0        # the re-find point: this far inside the scan from E (13 cm frames + margin)


def move_budget_job(ik, end_pose, seed, limits, axis, sign, space=None,
                    step_mm: float = MOVE_PROBE_STEP_MM, max_mm: float = MOVE_PROBE_MAX_MM):
    """Generator (one IK call per step, yields None): from the scan's end pose E walk BACK, i.e.
    towards -sign along the base axis `axis`, until the arm stops reaching it (red / yellow, judged
    like everything else). Returns dict(reach_mm -- how far back it is still green,
    budget_mm -- how far the robot may be moved towards +sign so that E and the re-find point
    RELOC_INSIDE_MM inside the scan stay reachable with one step of margin, why -- what stops it)."""
    pt_seed = list(seed)
    reach, why = 0.0, "край проверки"
    k = 0
    while (k + 1) * step_mm <= max_mm + 1e-6:
        k += 1
        p = list(end_pose)
        p[axis] -= sign * k * step_mm
        sol = ik(tuple(p), pt_seed)
        yield
        pt = ReachPoint(0, 0, 0)
        _judge_space(p, space, pt)
        if sol is None:
            pt.flag("bad", "недостижимо")
        else:
            rate = max(abs(x - y) for x, y in zip(sol, pt_seed)) * REACH_STEP_MM / step_mm
            judge_turn(rate, max(range(6), key=lambda n: abs(sol[n] - pt_seed[n])), pt)
            _judge(sol, limits, pt)
        if pt.status != "ok":
            why = pt.reason or pt.status
            break
        reach = k * step_mm
        pt_seed = list(sol)
    budget = max(0.0, reach - RELOC_INSIDE_MM - step_mm)
    return dict(reach_mm=reach, budget_mm=budget, why=why)


def _limit_reason(area, rect, side, sign, max_step_x_mm, max_step_y_mm):
    """Why the rectangle can't grow one more cell sideways (side 'h', towards sign: +1 right /
    -1 left) or vertically ('v', +1 up / -1 down): the first non-green cell on that edge (its
    reason), the end of the probed grid, or the plan's own limits."""
    st, why, cell = area["status"], area["why"], area["cell_mm"]
    H, W = len(st), len(st[0])
    if side == "h":
        c = rect["c1"] + 1 if sign > 0 else rect["c0"] - 1
        if not 0 <= c < W:
            return "край проверенной зоны"
        cells = [(r, c) for r in range(rect["r0"], rect["r1"] + 1)]
        span_w, span_h = (rect["c1"] + 1 - rect["c0"]) * cell, (rect["r1"] - rect["r0"]) * cell
    else:
        r = rect["r1"] + 1 if sign > 0 else rect["r0"] - 1
        if not 0 <= r < H:
            return "край проверенной зоны"
        cells = [(r, c) for c in range(rect["c0"], rect["c1"] + 1)]
        span_w, span_h = (rect["c1"] - rect["c0"]) * cell, (rect["r1"] + 1 - rect["r0"]) * cell
    for r, c in cells:
        if st[r][c] == "bad":
            return why[r][c] or "недостижимо"
        if st[r][c] is None:
            return "за сингулярностью / недостижимо"
        if st[r][c] == "warn":
            w = why[r][c] or ""
            return "у края досягаемости (запас 5 см)" if "запас" in w else "жёлтое: " + w
    if max(span_w, span_h) > MAX_REGION_MM + 1e-6:
        return f"больше {MAX_REGION_MM / 10:.0f} см за один скан"
    if _count(span_w, max_step_x_mm)[0] * _count(span_h, max_step_y_mm)[0] > MAX_FRAMES:
        return f"больше {MAX_FRAMES} кадров за один скан"
    return ""
