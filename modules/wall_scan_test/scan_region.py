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
MAX_ROTATION_DIFF_DEG = 2.0  # Rx/Ry/Rz may differ this much between corners (pendant jog jitter), no more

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


def _angle_diff_deg(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)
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
