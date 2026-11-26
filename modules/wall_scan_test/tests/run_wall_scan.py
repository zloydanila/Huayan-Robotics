"""Standalone launcher for the wall grid scan (wall_scan_checkpoint1.py) --
the same scan standoff_calibrate_ui.py runs on Shift+T, without the
interactive calibration UI around it, plus scan-region selection by two
corners (scan_region.py, "checkpoint 2" in README.md).

Prerequisite: a calibration saved with 'c' in standoff_calibrate_ui.py FOR
THE CURRENT physical setup (robot + camera mount + wall). Only the axis/sign
data is used -- which robot axis is "towards the wall", "left/right",
"up/down". The saved pose is NOT used (unlike 'l').

Two modes:
  Region (default): the operator jogs from the pendant to two OPPOSITE
      corners of the area and presses 1 / 2 in the preview window (corner =
      where the camera centre points). The grid size, step and direction
      are computed from the corners (scan_region.plan_grid), the arm moves
      back to corner 1 by itself, approaches the wall and scans.
  Fixed grid (--cols/--rows given): the old behaviour, a cols x rows grid
      starting from wherever the arm is now, direction from calibration.

Nothing moves before ENTER is pressed in the console. --dry-run drives the
arm slowly through every grid point WITHOUT distance hold or capture, to
check the route before a real scan.

Abort at any moment: 'q'/ESC in the preview window, Ctrl+C in the console,
an obstacle in frame, a robot error, or any distance-hold fault -> plain
stop (never an e-stop call, same project rule as standoff_safety.py). The
physical e-stop stays the operator's job.

Usage (from the repo root):
    .\\.venv\\Scripts\\python.exe modules\\wall_scan_test\\tests\\run_wall_scan.py
    .\\.venv\\Scripts\\python.exe modules\\wall_scan_test\\tests\\run_wall_scan.py --dry-run
    .\\.venv\\Scripts\\python.exe modules\\wall_scan_test\\tests\\run_wall_scan.py --cols 3 --rows 2
"""
import argparse
import concurrent.futures
import json
import os
import sys
import time

import numpy as np
import cv2
import open3d as o3d

_HERE = os.path.dirname(os.path.abspath(__file__))
_WALL_SCAN_DIR = os.path.dirname(_HERE)
_MODULES_DIR = os.path.dirname(_WALL_SCAN_DIR)
for _p in (os.path.join(_MODULES_DIR, "ferret"),
           os.path.join(_MODULES_DIR, "ferret", "tests", "single_shot"),
           os.path.join(_MODULES_DIR, "standoff_safety"),
           os.path.join(_MODULES_DIR, "elfin"),
           _WALL_SCAN_DIR):
    sys.path.insert(0, _p)

from pyorbbecsdk import OBDepthPrecisionLevel  # noqa: E402
from ferret_camera import FerretCamera  # noqa: E402
from standoff_safety import (  # noqa: E402
    center_distance_mm, check_protrusion, SafetyMonitor, StandoffController, Calibration, AXIS_NAMES,
    STATE_READY, STATE_RUNNING, STATE_FAULT,
)
from elfin_arm import ElfinArm, ElfinError  # noqa: E402
from wall_scan_checkpoint1 import (  # noqa: E402
    WallScanCheckpoint1, compute_overlap_step_mm, compute_overlap_step_y_mm, OVERLAP_FRACTION, X_SPEED_MM_S,
    PHASE_CAPTURE, PHASE_MOVING_X, PHASE_MOVING_Y, PHASE_STABILIZING, PHASE_STITCHING, PHASE_DONE, PHASE_FAILED,
)
from scan_region import plan_grid, grid_from_start, PlanError, GridPlan  # noqa: E402
from wall_heightmap import compute_wall_heightmap, show_heightmap  # noqa: E402
from standoff_calibrate_ui import colorize_depth, CALIBRATION_FILE  # noqa: E402
from capture_ui import show_cloud  # noqa: E402
from single_shot_max_quality import process_capture, _reject_glitched_frames  # noqa: E402
from ferret_camera import Intrinsics  # noqa: E402

ELFIN_HOST_DEFAULT = "192.168.157.2"
ELFIN_PORT_DEFAULT = 10003
WARMUP_SECONDS = 8.0
APPROACH_STABLE_FRAMES = 15  # consecutive frames within tolerance before the scan starts (~0.5s at 30fps)
APPROACH_TIMEOUT_S = 60.0
SCAN_TIMEOUT_S = 1800.0
MOVE_SPEED_MM_S = 50.0  # MoveL back to corner 1
MOVE_ACC_MM_S2 = 50.0
DRY_RUN_SPEED_MM_S = 30.0
PREVIEW_W, PREVIEW_H = 480, 300
CAPTURE_FRAMES = 15  # frames averaged per capture. Was 30 (1s); 15 raises per-pixel noise by ~sqrt(2) (~0.013 -> ~0.018mm, see PRECISION_FINDINGS) -- far below the mm-level the wall map works at
CAPTURE_FLUSH_S = 0.2  # frames discarded right before a capture: anything still queued from while the arm was moving. Was a 1s "warm-up" -- the projector stays on the whole scan, so it isn't warming up
PROCESS_WORKERS = max(2, min(6, (os.cpu_count() or 4) - 4))   # 12 cores -> 6 (2026-11-26: 2 -> 6 workers: 21 -> 13 s per 12 frames)


# --- Background processing (runs in a separate PROCESS) ----------------------
#
# process_capture() (IR-guided denoise ~1.8s + outlier removal ~0.3s) used to
# run inside the control loop, with the arm standing still waiting for it.
# Now the loop only GRABS the frames (~0.5s) and hands them to a worker
# process; the arm drives to the next point while the previous capture is
# processed. A process, not a thread: heavy numpy/Open3D work in a thread can
# still stall the control loop, and that loop must refresh the arm's SpeedL
# command well inside its 0.5s watchdog.

def _process_job(depth_avg, color_bgr, ir_avg, intr: dict, depth_trunc_m: float):
    """Worker-process body: the same max-quality pipeline as the live
    capture. Returns plain arrays (Open3D objects don't cross processes).
    The camera's fixed depth pattern (depth_pattern.npz, if calibrated) is
    subtracted first; the raw depth saved to debug_runs stays uncorrected."""
    from depth_pattern import apply_pattern
    from camera_color import fix_color
    pcd = process_capture(apply_pattern(depth_avg), fix_color(color_bgr), ir_avg, Intrinsics(**intr), depth_trunc_m=depth_trunc_m)
    pts = np.asarray(pcd.points, dtype=np.float32)
    cols = np.asarray(pcd.colors, dtype=np.float32) if pcd.has_colors() else None
    return pts, cols


def _warm_up_worker():
    cv2.setNumThreads(2)        # several workers in parallel: each one shouldn't grab every core for OpenCV
    return True


class LazyCloud:
    """A capture whose point cloud is still being computed in the worker
    pool. WallScanCheckpoint1 keeps it as is and calls .get() only when it
    stitches (see _stitch_all)."""

    def __init__(self, future):
        self._future = future
        self._pcd = None

    def get(self) -> o3d.geometry.PointCloud:
        if self._pcd is None:
            pts, cols = self._future.result()
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pts.astype(np.float64))
            if cols is not None:
                pcd.colors = o3d.utility.Vector3dVector(cols.astype(np.float64))
            self._pcd = pcd
        return self._pcd


def grab_frames(cam, n_frames: int, flush_s: float):
    """Fast capture for a still arm: drop frames queued during the move,
    grab n_frames, reject glitched frames (decided on a 4x-subsampled stack
    -- same rule as single_shot_max_quality, ~20x cheaper), average depth
    per pixel ignoring invalid zeros, average IR, keep the last colour."""
    t_end = time.monotonic() + flush_s
    while time.monotonic() < t_end:
        cam.read(timeout_ms=200)
    h, w = cam.intrinsics.height, cam.intrinsics.width
    stack = np.zeros((n_frames, h, w), dtype=np.float32)
    ir_acc = np.zeros((h, w), dtype=np.float32)
    color = None
    got = 0
    while got < n_frames:
        f = cam.read(timeout_ms=500)
        if f is None:
            continue
        stack[got] = f.depth_mm
        ir_acc += f.ir_gray
        color = f.color_bgr
        got += 1
    keep = _reject_glitched_frames(stack[:, ::4, ::4])
    if keep.sum() == 0:
        keep[:] = True
    stack = stack[keep]
    valid = stack > 0
    cnt = valid.sum(axis=0)
    depth = np.zeros((h, w), dtype=np.float32)
    ok = cnt > 0
    depth[ok] = (np.where(valid, stack, 0.0).sum(axis=0)[ok] / cnt[ok]).astype(np.float32)
    ir = (ir_acc / got).astype(np.uint8)
    return depth, color, ir

PHASE_RU = {
    PHASE_CAPTURE: "снимок",
    PHASE_MOVING_X: "движение вдоль ряда",
    PHASE_MOVING_Y: "переход на следующий ряд",
    PHASE_STABILIZING: "ждём, пока рука успокоится",
    PHASE_STITCHING: "сшивка",
}


class Abort(Exception):
    """Raised to stop the run cleanly: the caller stops the arm and exits."""


def load_axes(path: str) -> dict:
    if not os.path.exists(path):
        raise SystemExit(
            f"Калибровка не найдена: {os.path.normpath(path)}\n"
            "Сначала откалибруйте в standoff_calibrate_ui.py (r/e, x/e, y/e) и сохраните клавишей c.")
    with open(path, "r") as f:
        data = json.load(f)
    for key in ("distance", "wall_x", "wall_y"):
        if key not in data:
            raise SystemExit(f"В файле калибровки нет раздела '{key}' -- пересохраните калибровку клавишей c.")
    axes = {data["distance"]["axis"], data["wall_x"]["axis"], data["wall_y"]["axis"]}
    if len(axes) != 3:
        raise SystemExit("В калибровке две роли получили одну и ту же ось робота -- перекалибруйте r, x, y.")
    return data


def show_preview(frame, dist_mm, lines, warn: str = "", footer: str = "q / ESC - stop") -> int:
    """Colour + depth side by side with status lines. Text is ASCII/Cyrillic
    via cv2.putText (Hershey fonts have no Cyrillic -- keep on-image text
    in English/ASCII; details go to the console)."""
    color = cv2.resize(frame.color_bgr, (PREVIEW_W, PREVIEW_H))
    depth = cv2.resize(colorize_depth(frame.depth_mm), (PREVIEW_W, PREVIEW_H))
    canvas = np.hstack([color, depth])
    cx, cy = PREVIEW_W // 2, PREVIEW_H // 2
    cv2.drawMarker(canvas, (cx, cy), (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
    dist_text = f"{dist_mm / 10.0:.1f} cm" if dist_mm is not None else "-- cm"
    cv2.putText(canvas, f"Dist: {dist_text}", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    y = 56
    for line in lines:
        cv2.putText(canvas, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        y += 26
    if warn:
        cv2.putText(canvas, warn, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
    cv2.putText(canvas, footer, (10, PREVIEW_H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    cv2.imshow("Wall scan", canvas)
    return cv2.waitKey(1) & 0xFF


def read_frame(cam):
    frame = None
    while frame is None:
        frame = cam.read(timeout_ms=200)
    return frame


def read_sensors(cam, arm, safety):
    """One frame + pose + centre distance + full-frame obstacle check, for
    phases where the PROGRAM is moving the arm. Raises Abort on an obstacle,
    a robot error/e-stop or a lost robot connection."""
    frame = read_frame(cam)
    try:
        pose = arm.read_tcp_pose().as_tuple()
        state = arm.read_state()
    except ElfinError as e:
        raise Abort(f"потеряна связь с роботом: {e}")
    if state.error or state.emergency_stop:
        raise Abort(f"робот в ошибке / e-stop (код {state.error_code})")
    dist_mm = center_distance_mm(frame.depth_mm)
    if dist_mm is not None:
        prot = safety.update(check_protrusion(frame.depth_mm, dist_mm))
        if prot.is_protruding:
            raise Abort(f"препятствие в кадре на {prot.closest_mm / 10.0:.1f} см")
    return frame, pose, dist_mm


def pick_region(cam, arm, x_axis: int, y_axis: int, max_step_x: float, max_step_y: float):
    """Operator jogs from the pendant (this program sends NO motion here) and
    marks two opposite corners. Returns a GridPlan, or None if cancelled."""
    print("\n=== Выбор области скана ===")
    print("Двигайте руку С ПУЛЬТА (программа сейчас ничего не двигает).")
    print("Наведите центр камеры (жёлтый крестик) на первый угол области -> клавиша 1,")
    print("затем на противоположный угол -> клавиша 2. r - сбросить, Enter - принять, q - выход.")
    corner_a = corner_b = None
    plan, plan_err = None, ""
    while True:
        frame = read_frame(cam)
        try:
            pose = arm.read_tcp_pose().as_tuple()
        except ElfinError as e:
            raise Abort(f"потеряна связь с роботом: {e}")
        dist_mm = center_distance_mm(frame.depth_mm)

        lines = [f"Corner 1: {'SET' if corner_a else '--'}   Corner 2: {'SET' if corner_b else '--'}"]
        if plan is not None:
            lines.append(f"Grid {plan.cols}x{plan.rows} = {plan.frames} frames, "
                         f"{plan.span_x_mm:.0f}x{plan.span_y_mm:.0f} mm")
            lines.append("ENTER - accept")
        key = show_preview(frame, dist_mm, lines, warn=("PLAN ERROR, see console" if plan_err else ""),
                           footer="1 / 2 - mark corner   r - reset   ENTER - accept   q - quit")

        if key in (ord('q'), 27):
            return None
        if key == ord('r'):
            corner_a = corner_b = None
            plan, plan_err = None, ""
            print("Углы сброшены.")
        elif key in (ord('1'), ord('2')):
            if key == ord('1'):
                corner_a = pose
            else:
                corner_b = pose
            print(f"Угол {chr(key)}: {AXIS_NAMES[x_axis]}={pose[x_axis]:+.1f}  "
                  f"{AXIS_NAMES[y_axis]}={pose[y_axis]:+.1f}  (дистанция "
                  f"{(dist_mm or 0) / 10.0:.1f} см)")
            plan, plan_err = None, ""
            if corner_a and corner_b:
                try:
                    plan = plan_grid(corner_a, corner_b, x_axis, y_axis, max_step_x, max_step_y,
                                     move_speed_mm_s=X_SPEED_MM_S)
                    for line in plan.summary_lines():
                        print("  " + line)
                except PlanError as e:
                    plan_err = str(e)
                    print(f"  [!] {plan_err}")
        elif key == 13 and plan is not None:  # Enter
            return plan


MAX_REPEAT_SHIFT_MM = 100.0


def repeat_region(run_dir: str, shift_mm, x_axis: int, y_axis: int, max_step_x: float, max_step_y: float):
    """Corners of a previous scan (its scan_plan.json), optionally shifted by
    shift_mm = (along the row axis, along the row-to-row axis), in robot-axis
    mm -- for repeatability tests: same region scanned again, exactly, or
    deliberately offset so frame seams land elsewhere on the wall. Refuses
    if the saved plan used different wall axes than the current calibration
    (corners from another setup would point somewhere else entirely)."""
    path = os.path.join(run_dir, "scan_plan.json")
    if not os.path.exists(path):
        raise Abort(f"нет {path}")
    with open(path, encoding="utf-8") as f:
        p = json.load(f)["plan"]
    if p["x_axis"] != x_axis or p["y_axis"] != y_axis:
        raise Abort("оси стены в том скане другие, чем в текущей калибровке -- повтор невозможен")
    sx, sy = float(shift_mm[0]), float(shift_mm[1])
    if abs(sx) > MAX_REPEAT_SHIFT_MM or abs(sy) > MAX_REPEAT_SHIFT_MM:
        raise Abort(f"сдвиг больше {MAX_REPEAT_SHIFT_MM:.0f} мм -- для повтора не нужен, задайте углы заново")
    a = list(p["start_pose"])
    b = list(a)
    b[x_axis] += p["x_sign"] * p["span_x_mm"]
    b[y_axis] += p["y_sign"] * p["span_y_mm"]
    for c in (a, b):
        c[x_axis] += sx
        c[y_axis] += sy
    print(f"\nПовтор области из {os.path.normpath(run_dir)}, сдвиг {sx:+.0f} / {sy:+.0f} мм "
          f"по осям {AXIS_NAMES[x_axis]} / {AXIS_NAMES[y_axis]}")
    try:
        return plan_grid(a, b, x_axis, y_axis, max_step_x, max_step_y, move_speed_mm_s=X_SPEED_MM_S)
    except PlanError as e:
        raise Abort(str(e))


def move_and_watch(cam, arm, safety, target_pose, speed_mm_s: float, label: str):
    """Absolute MoveL to target_pose, polling camera + robot state while it
    runs, so an obstacle or robot error stops it (move_to_pose alone is
    fire-and-forget and wait_motion_done() can't see the camera)."""
    arm.wait_until_ready()  # a MoveL sent while the robot is still stopping/jogging is rejected (code 20018)
    arm.move_to_pose(target_pose, speed_mm_s=speed_mm_s, acc_mm_s2=MOVE_ACC_MM_S2)
    t0 = time.monotonic()
    current = arm.read_tcp_pose().as_tuple()
    dist_to_go = float(np.linalg.norm(np.subtract(target_pose[:3], current[:3])))
    deadline = t0 + dist_to_go / speed_mm_s + 15.0
    while True:
        frame, pose, dist_mm = read_sensors(cam, arm, safety)
        key = show_preview(frame, dist_mm, [label])
        if key in (ord('q'), 27):
            raise Abort("остановлено оператором")
        if time.monotonic() - t0 > 0.5 and arm.is_motion_done():
            return
        if time.monotonic() > deadline:
            raise Abort(f"{label}: рука не доехала за отведённое время")


def dry_run(cam, arm, safety, plan: GridPlan, speed_mm_s: float):
    points = plan.waypoints()
    print(f"\n--- Сухой прогон: {len(points)} точек, {speed_mm_s:.0f} мм/с, без съёмки ---")
    for i, p in enumerate(points, 1):
        print(f"  точка {i}/{len(points)}")
        move_and_watch(cam, arm, safety, p, speed_mm_s, f"Dry run: point {i}/{len(points)}")
    print("Сухой прогон завершён, все точки достижимы.")


def approach(cam, arm, controller, safety):
    """Distance hold until the camera sits within tolerance of target_mm for
    APPROACH_STABLE_FRAMES frames in a row."""
    print(f"\n--- Подъезд к {controller.target_mm:.0f} мм ---")
    stable = 0
    deadline = time.monotonic() + APPROACH_TIMEOUT_S
    while stable < APPROACH_STABLE_FRAMES:
        if time.monotonic() > deadline:
            raise Abort(f"не удалось выйти на дистанцию за {APPROACH_TIMEOUT_S:.0f} с")
        frame, pose, dist_mm = read_sensors(cam, arm, safety)
        decision = controller.update(pose, dist_mm)
        if decision.action == "speed":
            arm.set_speed_along_axis(decision.axis, decision.speed_mm_s)
        elif decision.action == "stop" or controller.state == STATE_FAULT:
            raise Abort(f"удержание дистанции: {controller.fault_reason}")
        if controller.state != STATE_RUNNING:
            stable = 0  # lost signal -> RECOVERING sweep is running, wait for it
        elif dist_mm is not None and abs(dist_mm - controller.target_mm) <= controller.tolerance_mm:
            stable += 1
        else:
            stable = 0
        key = show_preview(frame, dist_mm, [f"Approach: {controller.state}  stable {stable}/{APPROACH_STABLE_FRAMES}"])
        if key in (ord('q'), 27):
            raise Abort("остановлено оператором")
    arm.set_speed_along_axis(controller.calibration.axis, 0.0)
    print(f"Дистанция {controller.target_mm:.0f} мм достигнута.")


def scan(cam, arm, controller, safety, cp, capture_fn):
    frame, pose, dist_mm = read_sensors(cam, arm, safety)
    cp.start(capture_fn, pose)
    deadline = time.monotonic() + SCAN_TIMEOUT_S
    total = cp.x_steps * cp.y_steps
    while cp.state not in (PHASE_DONE, PHASE_FAILED):
        if time.monotonic() > deadline:
            raise Abort(f"скан не завершился за {SCAN_TIMEOUT_S:.0f} с")
        frame, pose, dist_mm = read_sensors(cam, arm, safety)
        if cp.state == PHASE_STITCHING:
            show_preview(frame, dist_mm, [f"[{total}/{total}] stitching... (can take a while)"])
            print("\n--- Сшивка ---")
        cp.update(pose, dist_mm, controller, arm)
        status = f"[{cp._shot_index}/{total}] row {cp._row + 1}/{cp.y_steps}: {cp.state}"
        if cp.state in PHASE_RU:
            print(f"\r{status} -- {PHASE_RU[cp.state]}        ", end="", flush=True)
        key = show_preview(frame, dist_mm, [status])
        if key in (ord('q'), 27):
            raise Abort("остановлено оператором")
    print()
    if cp.state == PHASE_FAILED:
        raise Abort(f"скан прерван: {cp.fail_reason}")


def main():
    ap = argparse.ArgumentParser(description="Standalone wall grid scan (checkpoint 1/2)")
    ap.add_argument("--host", default=ELFIN_HOST_DEFAULT)
    ap.add_argument("--port", type=int, default=ELFIN_PORT_DEFAULT)
    ap.add_argument("--cols", type=int, default=None, help="фиксированная сетка: кадров в ряду (без выбора углов)")
    ap.add_argument("--rows", type=int, default=None, help="фиксированная сетка: рядов вниз (без выбора углов)")
    ap.add_argument("--dry-run", action="store_true", help="проехать по точкам сетки медленно, без съёмки")
    ap.add_argument("--repeat", default=None, metavar="RUN_DIR",
                    help="повторить область прошлого скана (углы из его scan_plan.json), без выбора углов")
    ap.add_argument("--shift", type=float, nargs=2, default=(0.0, 0.0), metavar=("ALONG_MM", "ROWS_MM"),
                    help="с --repeat: сдвинуть оба угла по оси ряда и по оси между рядами (мм, по осям робота)")
    ap.add_argument("--calibration", default=CALIBRATION_FILE, help="файл калибровки, сохранённый клавишей c")
    ap.add_argument("--target", type=float, default=None, help="дистанция до стены, мм (по умолчанию из калибровки)")
    ap.add_argument("--no-view", action="store_true", help="не открывать 3D и карту высот в конце")
    ap.add_argument("--frames", type=int, default=CAPTURE_FRAMES, help="кадров камеры на один снимок (усреднение)")
    ap.add_argument("--overlap", type=float, default=OVERLAP_FRACTION,
                    help=f"перекрытие соседних снимков, доля (по умолчанию {OVERLAP_FRACTION})")
    args = ap.parse_args()
    if not 0.2 <= args.overlap <= 0.8:
        raise SystemExit("--overlap должен быть от 0.2 до 0.8")

    data = load_axes(args.calibration)
    d, wx, wy = data["distance"], data["wall_x"], data["wall_y"]
    target_mm = args.target if args.target is not None else float(d.get("target_mm", 260.0))
    fixed_grid = args.cols is not None or args.rows is not None

    run_dir = os.path.join(_HERE, "debug_runs", time.strftime("%Y%m%d_%H%M%S"))
    result = None

    print(f"Подключение к Elfin {args.host}:{args.port} ...")
    with ElfinArm(args.host, args.port) as arm, \
         FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM) as cam:
        print(f"Elfin подключён (сервоприводы включены, рука стоит). Камера: {cam.device_name()}")
        print(f"Прогрев проектора ({WARMUP_SECONDS:.0f} с)...")
        t_end = time.time() + WARMUP_SECONDS
        while time.time() < t_end:
            cam.read(timeout_ms=500)

        max_step_x = compute_overlap_step_mm(cam.intrinsics, target_mm, args.overlap)
        max_step_y = compute_overlap_step_y_mm(cam.intrinsics, target_mm, args.overlap)
        safety = SafetyMonitor()

        # Worker processes for capture processing -- started now so their
        # (slow, ~seconds on Windows) spawn happens while the operator is
        # still picking corners, not on the first capture.
        pool = concurrent.futures.ProcessPoolExecutor(max_workers=PROCESS_WORKERS)
        for _ in range(PROCESS_WORKERS):
            pool.submit(_warm_up_worker)
        ci = cam.intrinsics
        intr_dict = dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)

        def capture_fn():
            depth, color, ir = grab_frames(cam, args.frames, CAPTURE_FLUSH_S)
            future = pool.submit(_process_job, depth, color, ir, intr_dict, 4.0)
            raw = dict(depth_avg=depth, color_bgr=color, ir_avg=ir, intrinsics=ci, depth_trunc_m=4.0)
            return LazyCloud(future), raw

        try:
            if fixed_grid:
                pose = arm.read_tcp_pose().as_tuple()
                plan = grid_from_start(pose, wx["axis"], wx["sign"], wy["axis"], -wy["sign"],  # calibrated Y sign = "up"; grid goes down
                                       args.cols or 3, args.rows or 2, max_step_x, max_step_y,
                                       move_speed_mm_s=X_SPEED_MM_S)
            elif args.repeat:
                plan = repeat_region(args.repeat, args.shift, wx["axis"], wy["axis"], max_step_x, max_step_y)
            else:
                plan = pick_region(cam, arm, wx["axis"], wy["axis"], max_step_x, max_step_y)
                cv2.destroyAllWindows()
                if plan is None:
                    print("Отменено, рука не двигалась.")
                    return

            print("\n=== Параметры скана ===")
            print(f"Калибровка от: {data.get('saved_at', '?')} ({os.path.normpath(args.calibration)})")
            print(f"Ось к стене: {AXIS_NAMES[d['axis']]} (знак {d['sign']:+d}), цель {target_mm:.0f} мм")
            print(f"Вдоль ряда: {AXIS_NAMES[plan.x_axis]} ({plan.x_sign:+d}), "
                  f"между рядами: {AXIS_NAMES[plan.y_axis]} ({plan.y_sign:+d}), перекрытие >= {OVERLAP_FRACTION:.0%}")
            for line in plan.summary_lines():
                print(line)
            if not fixed_grid:
                print("Сначала рука сама вернётся в угол 1 (по прямой, 50 мм/с).")
            if args.dry_run:
                print("РЕЖИМ СУХОГО ПРОГОНА: без удержания дистанции и без съёмки.")
            print("Если калибровка делалась НЕ на этой установке -- прервите (Ctrl+C) и откалибруйте заново.")
            os.makedirs(run_dir, exist_ok=True)
            with open(os.path.join(run_dir, "scan_plan.json"), "w") as f:
                json.dump(dict(plan=plan.to_dict(), target_mm=target_mm, dry_run=args.dry_run,
                               repeat_of=args.repeat, shift_mm=list(args.shift) if args.repeat else None,
                               calibration=data), f, indent=2, ensure_ascii=False)

            input("\nПалец на e-stop. Нажмите Enter, чтобы рука начала движение (Ctrl+C - отмена)... ")

            arm.stop()  # nothing should be running, but never start a MoveL on top of a leftover SpeedL
            arm.wait_until_ready()  # ...and wait for that stop to finish: FSM 27 RobotStopping rejects new motion
            if not fixed_grid:
                move_and_watch(cam, arm, safety, plan.start_pose, MOVE_SPEED_MM_S, "Moving to corner 1")

            if args.dry_run:
                dry_run(cam, arm, safety, plan, DRY_RUN_SPEED_MM_S)
                return

            pose = arm.read_tcp_pose().as_tuple()
            controller = StandoffController(target_mm=target_mm)
            controller.calibration = Calibration(axis=d["axis"], sign=d["sign"], origin_mm=pose[d["axis"]],
                                                 correlation=d.get("correlation", 0.0))
            controller.state = STATE_READY
            cp = WallScanCheckpoint1(
                x_axis=plan.x_axis, x_sign=plan.x_sign, step_mm=plan.step_x_mm,
                y_axis=plan.y_axis, y_sign=plan.y_sign, y_step_mm=plan.step_y_mm,
                dist_axis=d["axis"], dist_sign=d["sign"],
                x_steps=plan.cols, y_steps=plan.rows, debug_dir=run_dir,
            )
            controller.start()
            approach(cam, arm, controller, safety)
            arm.stop()  # hand the robot over to the scan state machine with no speed command still ramping
            arm.wait_until_ready()
            print(f"\n--- Скан {plan.cols}x{plan.rows} --- (данные: {os.path.normpath(run_dir)})")
            t_scan = time.monotonic()
            scan(cam, arm, controller, safety, cp, capture_fn)
            result = cp.result
            dt = time.monotonic() - t_scan
            print(f"Скан + сшивка: {dt:.0f} с ({dt / plan.frames:.1f} с на кадр)")
        except Abort as e:
            print(f"\n[СТОП] {e}")
        except KeyboardInterrupt:
            print("\n[СТОП] Ctrl+C")
        except ElfinError as e:
            print(f"\n[СТОП] ошибка робота: {e}")
        finally:
            arm.stop()
            cv2.destroyAllWindows()
            pool.shutdown(wait=False, cancel_futures=True)

        if result is not None:
            out_ply = os.path.join(run_dir, "stitched.ply")
            o3d.io.write_point_cloud(out_ply, result)
            print(f"\nГотово: {len(result.points)} точек, сохранено в {os.path.normpath(out_ply)}")

    # Robot disconnected and camera closed before any blocking viewer opens.
    if result is None:
        return
    try:
        heightmap = compute_wall_heightmap(result)
        stats = heightmap["stats"]
        print(f"Карта высот: std={stats['std_mm']:.2f} мм, 5-95% = {stats['p05_mm']:+.1f}..{stats['p95_mm']:+.1f} мм, "
              f"min/max = {stats['min_mm']:+.1f}/{stats['max_mm']:+.1f} мм")
    except Exception as e:
        heightmap = None
        print(f"[!] Карта высот не построилась: {e}")
    if not args.no_view:
        show_cloud(result, "color")
        if heightmap is not None:
            show_heightmap(heightmap, title="Wall heightmap")


if __name__ == "__main__":
    main()
