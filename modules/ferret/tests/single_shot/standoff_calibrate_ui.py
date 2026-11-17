"""Elfin + Ferret standoff-hold calibration/demo (project roadmap step 2:
"adaptive standoff" -- robot holds the sensor at a fixed distance from the
wall) PLUS a preliminary step towards wall-scan sweep testing (project
roadmap step 3): manual calibration of the left/right (X) and up/down (Y)
wall-plane axes, via modules/wall_scan_test/wall_axis_calibration.py. This
script is just the glue: read the robot's TCP pose (via
modules/elfin/elfin_arm.py) and the live distance (via
modules/standoff_safety/standoff_safety.py), feed both into a
StandoffController, and execute whatever Decision it returns. All
calibration/limit/recovery logic lives in standoff_safety.py -- see that
module's README.md for the state machine; see modules/elfin/README.md for
why elfin_arm.py never makes a safety decision itself.

Distance-hold workflow:
    1. Manually position the Elfin TCP (from its own pendant/teach box) so
       the Ferret is roughly perpendicular to the wall at ~26cm.
    2. Run this script. It connects to both the camera and the robot, and
       shows live distance + the robot's current TCP pose (X/Y/Z/Rx/Ry/Rz).
    3. Press 'r' to start calibration, then jog ONE axis back and forth from
       the Elfin's own pendant (not this script) -- whichever axis changes
       the distance reading.
    4. Press 'e' ("ready") once done jogging. Locks in which axis controls
       distance, its sign, and the current position as the calibration
       origin (centre of the safe travel range).
    5. Press 's' to start closed-loop standoff holding. Travel is hard-
       limited to +/-SAFETY_LIMIT_MM from the calibration origin; on any
       fault (limit exceeded, or a lost-signal recovery sweep that could not
       reacquire the distance within those same limits) the robot just
       stops -- see standoff_safety.py's module docstring on why this never
       escalates to an e-stop/safeguard call -- and the script demands a
       fresh calibration (back to step 3).

Wall-axis calibration workflow (independent of distance-hold state -- usable
any time, in any order relative to the above):
    1. Press 'x' to start X (left/right) calibration, then jog the robot
       left/right from the Elfin pendant.
    2. Press 'e' to confirm (same key as distance calibration -- 'e' always
       confirms whichever calibration is currently in progress).
    3. Press 'y' to start Y (up/down) calibration, then jog up/down.
    4. Press 'e' to confirm.
    Preliminary step only, per project roadmap -- no movement along X/Y
    happens yet, this just identifies and locks in which TCP axis is which
    and which jog direction is positive. See
    modules/wall_scan_test/README.md for why this is explicitly test-only
    infrastructure, not the eventual production approach.

Checkpoint 1 workflow (requires X and Y wall-axis calibration AND distance
hold ('s') to already be running -- see
modules/wall_scan_test/wall_scan_checkpoint1.py for the full state machine):
    1. Press 'T' (capital) once X, Y are calibrated and distance hold is
       STATE_RUNNING. Captures a first frame, then moves along the
       calibrated X axis by a step sized for 50% overlap (computed from the
       camera's FOV at the current target distance) WHILE distance hold
       keeps correcting concurrently, waits for both the X position and the
       distance reading to settle, captures a second frame, stitches the two
       clouds using the actual measured TCP displacement (no ICP -- see
       wall_scan_test/README.md's "Метод сшивки" section for why, informed
       by how research/sl_sensor's SL Sensor paper does it), and opens the
       result in the same 3D viewer as capture_ui.py.
    2. Progress is shown in the status panel and printed to the console;
       this step blocks the UI during each capture (frame averaging takes a
       few seconds, same as a normal capture_ui.py capture).

Save/load workflow (skip re-jogging on the next run):
    1. Press 'c' once distance, X, and Y calibration are all done (any order,
       doesn't need distance hold running). Writes one JSON file
       (CALIBRATION_FILE, under modules/wall_scan_test/tests/) with the
       distance/X/Y calibration data AND the current TCP pose.
    2. Next session, press 'l' (requires distance hold NOT running, and no
       checkpoint 1 in progress). Moves the robot to the saved TCP pose via
       an absolute HRIF_MoveL (see elfin_arm.py's move_to_pose()), waits for
       it to arrive, then restores the calibration directly -- no need to
       manually jog any axis again. Still press 's' afterwards to actually
       start distance hold (loading only restores state/position, same as
       after a fresh calibration).

6. 'q' quits (stops any motion first).

Usage (from modules/ferret/tests/single_shot, using the repo-root .venv):
    ../../../../.venv/Scripts/python.exe standoff_calibrate_ui.py
    ../../../../.venv/Scripts/python.exe standoff_calibrate_ui.py --host 192.168.157.2
"""
import argparse
import json
import os
import sys
import time
from typing import Optional

import numpy as np
import cv2

_MODULES_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(_MODULES_DIR, "ferret"))
sys.path.insert(0, os.path.join(_MODULES_DIR, "standoff_safety"))
sys.path.insert(0, os.path.join(_MODULES_DIR, "elfin"))
sys.path.insert(0, os.path.join(_MODULES_DIR, "wall_scan_test"))

from pyorbbecsdk import OBDepthPrecisionLevel
from ferret_camera import FerretCamera
from standoff_safety import (
    center_distance_mm, check_protrusion, SafetyMonitor, CENTER_DISTANCE_ROI,
    StandoffController, Calibration, AXIS_NAMES,
    STATE_IDLE, STATE_CALIBRATING, STATE_READY, STATE_RUNNING, STATE_RECOVERING, STATE_AVOIDING, STATE_FAULT,
)
from elfin_arm import ElfinArm, ElfinError
from wall_axis_calibration import WallAxisCalibrator, AxisCalibration
from wall_scan_checkpoint1 import (
    WallScanCheckpoint1, compute_overlap_step_mm, compute_overlap_step_y_mm,
    PHASE_IDLE, PHASE_CAPTURE, PHASE_MOVING_X, PHASE_MOVING_Y, PHASE_STABILIZING, PHASE_STITCHING,
    PHASE_DONE, PHASE_FAILED,
)
from single_shot_max_quality import average_depth_frames, process_capture
from capture_ui import show_cloud
from wall_heightmap import compute_wall_heightmap, show_heightmap

ELFIN_HOST_DEFAULT = "192.168.157.2"
ELFIN_PORT_DEFAULT = 10003

TILE_W, TILE_H = 480, 300
WARMUP_SECONDS = 8.0
CHECKPOINT1_CAPTURE_FRAMES = 30  # same default as capture_ui.py's CAPTURE_FRAMES
CHECKPOINT1_X_STEPS = 3  # grid width: 3 captures per row
CHECKPOINT1_Y_STEPS = 2  # grid height: 2 rows, sweeping downward (see wall_cal.y's sign handling in the 'T' handler)

CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "..", "..", "wall_scan_test", "tests", "saved_calibration.json")


def save_calibration(path: str, controller: StandoffController, wall_cal: WallAxisCalibrator, pose: tuple):
    """Dumps everything needed to skip re-jogging next session into one JSON
    file: the distance-axis calibration (controller.calibration), the X/Y
    wall-plane calibration (wall_cal.x/.y), and the TCP pose at save time --
    load_calibration() uses that saved pose as the target for an absolute
    move_to_pose(), so the operator doesn't have to manually jog back to
    roughly the same spot before the axis calibrations (which are
    position-relative -- origin_mm, sign -- not meaningful from an arbitrary
    other spot in front of the wall) are valid again.

    Requires controller.calibration (distance axis) and both wall_cal.x/.y
    (left-right/up-down) to already be set -- a partial calibration isn't
    useful to resume from, so this refuses rather than writing an
    incomplete file.
    """
    if controller.calibration is None or wall_cal.x is None or wall_cal.y is None:
        raise ValueError("Cannot save: distance, X, and Y calibration must all be done first "
                          "(r/e, x/e, y/e)")
    data = dict(
        saved_at=time.strftime("%Y-%m-%d %H:%M:%S"),
        pose=list(pose),
        distance=dict(axis=controller.calibration.axis, sign=controller.calibration.sign,
                      origin_mm=controller.calibration.origin_mm, correlation=controller.calibration.correlation,
                      target_mm=controller.target_mm),
        wall_x=dict(axis=wall_cal.x.axis, sign=wall_cal.x.sign, origin_mm=wall_cal.x.origin_mm),
        wall_y=dict(axis=wall_cal.y.axis, sign=wall_cal.y.sign, origin_mm=wall_cal.y.origin_mm),
    )
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    print(f"Calibration saved to {os.path.normpath(path)}")


def load_calibration(path: str, controller: StandoffController, wall_cal: WallAxisCalibrator, arm: ElfinArm):
    """Reverse of save_calibration(): drives the robot back to the saved TCP
    pose via an absolute move_to_pose() + wait_motion_done() (HRIF_MoveL --
    see elfin_arm.py's move_to_pose() docstring for why an absolute Cartesian
    move, not a replay of relative jog steps, is the right primitive here),
    then restores controller.calibration/state and wall_cal.x/.y directly
    from the file -- skipping the whole interactive r/e, x/e, y/e jog
    sequence entirely.

    controller.state is set to STATE_READY (not STATE_RUNNING) after
    loading -- same state confirm_calibration() leaves it in -- so the
    operator still presses 's' to actually start distance hold, same as
    after a fresh calibration; this function only restores the calibration
    data and position, it doesn't auto-start motion beyond the move itself.
    """
    with open(path, "r") as f:
        data = json.load(f)

    print(f"Loading calibration saved at {data.get('saved_at', '?')} -- moving to saved pose...")
    arm.move_to_pose(tuple(data["pose"]))
    arm.wait_motion_done()

    d = data["distance"]
    controller.calibration = Calibration(axis=d["axis"], sign=d["sign"], origin_mm=d["origin_mm"],
                                          correlation=d["correlation"])
    controller.target_mm = d["target_mm"]
    controller.state = STATE_READY
    controller.fault_reason = ""

    wx, wy = data["wall_x"], data["wall_y"]
    wall_cal.x = AxisCalibration(axis=wx["axis"], sign=wx["sign"], origin_mm=wx["origin_mm"])
    wall_cal.y = AxisCalibration(axis=wy["axis"], sign=wy["sign"], origin_mm=wy["origin_mm"])
    wall_cal.step = "done"

    print("Calibration loaded and robot moved to saved pose. Press 's' to start distance hold.")


def run_capture(cam: FerretCamera, n_frames: int = CHECKPOINT1_CAPTURE_FRAMES, depth_trunc_m: float = 4.0):
    """Same max-quality single-shot capture as capture_ui.py's run_capture()
    -- duplicated locally (not imported from capture_ui.py) to avoid pulling
    in that module's Open3D deviation-analysis UI just for this one
    function; both call the same average_depth_frames()/process_capture()
    underneath."""
    depth_avg, color_bgr, ir_avg = average_depth_frames(cam, n_frames, warmup_seconds=1.0)
    pcd = process_capture(depth_avg, color_bgr, ir_avg, cam.intrinsics, depth_trunc_m=depth_trunc_m)
    raw = dict(depth_avg=depth_avg, color_bgr=color_bgr, ir_avg=ir_avg,
               intrinsics=cam.intrinsics, depth_trunc_m=depth_trunc_m)
    return pcd, raw


def colorize_depth(depth_mm: np.ndarray, max_mm: int = 5000) -> np.ndarray:
    depth_clipped = np.clip(depth_mm, 0, max_mm)
    depth_norm = cv2.normalize(depth_clipped, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    img = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
    img[depth_mm == 0] = [0, 0, 0]
    return img


def make_panel(img_bgr: np.ndarray, label: str) -> np.ndarray:
    panel = cv2.resize(img_bgr, (TILE_W, TILE_H))
    cv2.putText(panel, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return panel


def mark_distance_patch(depth_panel: np.ndarray):
    """Draws the same centre-patch box capture_ui.py draws, so it's visually
    obvious where center_distance_mm() is sampling on this panel too."""
    box_h, box_w = int(TILE_H * CENTER_DISTANCE_ROI), int(TILE_W * CENTER_DISTANCE_ROI)
    box_y, box_x = (TILE_H - box_h) // 2, (TILE_W - box_w) // 2
    cv2.rectangle(depth_panel, (box_x, box_y), (box_x + box_w, box_y + box_h), (255, 255, 255), 1)


def mark_protrusion(depth_panel: np.ndarray, depth_shape: tuple, closest_yx: tuple):
    py, px = closest_yx
    scale_y, scale_x = TILE_H / depth_shape[0], TILE_W / depth_shape[1]
    marker = (int(px * scale_x), int(py * scale_y))
    cv2.circle(depth_panel, marker, 10, (0, 0, 255), 2)
    cv2.line(depth_panel, (marker[0] - 14, marker[1]), (marker[0] + 14, marker[1]), (0, 0, 255), 2)
    cv2.line(depth_panel, (marker[0], marker[1] - 14), (marker[0], marker[1] + 14), (0, 0, 255), 2)


# Contextual Russian instruction line per state -- this is the one thing an
# operator actually needs to read right now; everything else on the panel is
# secondary diagnostics. \n separates lines so _put_multiline() can wrap it.
_INSTRUCTIONS = {
    STATE_IDLE: "Наведите камеру перпендикулярно стене на ~26 см,\nзатем нажмите [r] - начать калибровку оси.",
    STATE_CALIBRATING: "Калибровка идёт: подвигайте ОДНУ ось с пульта Elfin\nвперёд-назад (можно несколько проходов),\nпотом нажмите [e] - готово.",
    STATE_READY: "ГОТОВО! Ось дистанции определена (см. ниже).\nНажмите [s] - запустить удержание дистанции,\nили [r] - откалибровать заново.",
    STATE_RUNNING: "Удержание дистанции активно. [q] - остановить и выйти.",
    STATE_RECOVERING: "Сигнал дистанции потерян - идёт поиск (отъезд/подъезд).",
    STATE_AVOIDING: "Препятствие в кадре - отъезд на безопасное расстояние,\nвозврат к точке калибровки (если датчик пока не видит\nстену), затем медленный подъезд. Калибровка не нужна.",
    STATE_FAULT: "ОШИБКА - движение остановлено. Нажмите [r], чтобы\nоткалибровать заново.",
}


def _put_multiline(panel: np.ndarray, text: str, x: int, y: int, scale: float, color, thickness=1, line_h=16):
    for line in text.split("\n"):
        cv2.putText(panel, line, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness)
        y += line_h
    return y


_WALL_CAL_INSTRUCTIONS = {
    ("x", "waiting_move"): "Калибровка оси X: подвигайте роботом с пульта.",
    ("x", "waiting_second_move"): "Хорошо, робот остановлен. Теперь подвигайте\nвправо, затем нажмите [e] - готово.",
    ("y", "waiting_move"): "Калибровка оси Y: подвигайте роботом с пульта.",
    ("y", "waiting_second_move"): "Хорошо, робот остановлен. Теперь подвигайте\nвверх, затем нажмите [e] - готово.",
}


def make_status_panel(controller: StandoffController, dist_mm: Optional[float], pose, protrusion_text: str = "",
                       wall_cal: Optional[WallAxisCalibrator] = None,
                       checkpoint1: Optional[WallScanCheckpoint1] = None) -> np.ndarray:
    """Fourth tile of the 2x2 grid (same TILE_W x TILE_H as Color/Depth/IR)
    -- compact text layout: one contextual Russian instruction line for
    whatever the operator should do right now (_INSTRUCTIONS, or
    _WALL_CAL_INSTRUCTIONS while a wall-axis calibration step is active),
    plus secondary pose/calibration diagnostics below it.
    """
    panel = np.zeros((TILE_H, TILE_W, 3), dtype=np.uint8)
    y = 20
    cv2.putText(panel, "Standoff Control", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    y += 24
    dist_text = f"{dist_mm/10.0:.1f} cm" if dist_mm is not None else "-- cm"
    cv2.putText(panel, f"Dist: {dist_text}  State: {controller.state}", (10, y),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255) if controller.state == STATE_FAULT else (0, 255, 255), 1)
    y += 24

    checkpoint1_phase_ru = {
        PHASE_CAPTURE: "снимок...",
        PHASE_MOVING_X: "движение по X...",
        PHASE_MOVING_Y: "движение по Y (вниз, новая строка)...",
        PHASE_STABILIZING: "ожидание стабилизации позиции и дистанции...",
        PHASE_STITCHING: "сшивка сетки (adaptive GICP + pose graph)...",
    }

    just_confirmed = wall_cal.just_confirmed() if wall_cal is not None else ""
    if checkpoint1 is not None and checkpoint1.state in checkpoint1_phase_ru:
        progress = f"[{checkpoint1._shot_index}/{checkpoint1.x_steps * checkpoint1.y_steps}] строка {checkpoint1._row + 1}/{checkpoint1.y_steps}"
        text = f"Чекпоинт 1 {progress}: {checkpoint1_phase_ru[checkpoint1.state]}"
        y = _put_multiline(panel, text, 10, y, 0.4, (0, 255, 0), thickness=1, line_h=17)
    elif just_confirmed:
        # Briefly show "OK, calibration complete" right after confirming,
        # before falling back to the normal distance-state instruction --
        # see WallAxisCalibrator.just_confirmed()'s docstring.
        axis_ru = "X (влево-вправо)" if just_confirmed == "x" else "Y (вверх-вниз)"
        y = _put_multiline(panel, f"ОК, калибровка оси {axis_ru} завершена!", 10, y, 0.45, (0, 255, 0), thickness=2, line_h=20)
    elif wall_cal is not None and wall_cal.step in ("x", "y"):
        # Wall-axis calibration in progress takes priority over the usual
        # distance-state instruction -- it's what the operator needs to act
        # on right now. Text depends on both which axis (x/y) and which
        # phase (waiting_move/waiting_second_move) -- see
        # WallAxisCalibrator.phase_prompt()'s docstring for the two-step flow.
        key = (wall_cal.step, wall_cal.phase_prompt())
        y = _put_multiline(panel, _WALL_CAL_INSTRUCTIONS.get(key, ""), 10, y, 0.42, (255, 255, 0), thickness=1, line_h=17)
    else:
        instr_color = (0, 0, 255) if controller.state == STATE_FAULT else (255, 255, 0)
        y = _put_multiline(panel, _INSTRUCTIONS.get(controller.state, ""), 10, y, 0.42, instr_color, thickness=1, line_h=17)
    y += 8

    if wall_cal is not None and (wall_cal.x is not None or wall_cal.y is not None):
        x_text = f"X:{AXIS_NAMES[wall_cal.x.axis]}({wall_cal.x.sign:+d})" if wall_cal.x else "X:--"
        y_text = f"Y:{AXIS_NAMES[wall_cal.y.axis]}({wall_cal.y.sign:+d})" if wall_cal.y else "Y:--"
        cv2.putText(panel, f"Оси стены: {x_text}  {y_text}", (10, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 200, 255), 1)
        y += 18

    if pose is not None:
        pose_line = " ".join(
            f"{name}{'*' if controller.calibration and controller.calibration.axis == i else ''}:{pose[i]:+.1f}"
            for i, name in enumerate(AXIS_NAMES)
        )
        cv2.putText(panel, pose_line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (200, 200, 200), 1)
        y += 18

    if controller.state == STATE_FAULT:
        cv2.putText(panel, controller.fault_reason[:52], (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 0, 255), 1)
        y += 18
    elif controller.calibration is not None:
        cal = controller.calibration
        cv2.putText(panel, f"Ось: {AXIS_NAMES[cal.axis]}  sign={cal.sign:+d}  corr={cal.correlation:+.2f}  "
                            f"origin={cal.origin_mm:+.1f}мм", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 200, 255), 1)
        y += 18
        if controller._align_by_protrusion:
            cv2.putText(panel, "выравнивание по выступу (не по центру)", (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 165, 255), 1)
            y += 18

    if protrusion_text:
        cv2.putText(panel, protrusion_text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 255), 2)
        y += 18

    cv2.putText(panel, "[r]дист [e]ок [s]старт [x]ось X [y]ось Y [c]сохр [l]загр [T]чекпоинт1 [q]выход",
                (10, TILE_H - 38), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (120, 220, 120), 1)

    cv2.putText(panel, f"target {controller.target_mm/10:.1f}cm +/-{controller.tolerance_mm:.0f}mm  "
                        f"maxspeed {controller.max_correction_speed_mm_s:.0f}mm/s  limit +/-{controller.safety_limit_mm:.0f}mm  "
                        f"retreat +/-{controller.retreat_limit_mm:.0f}mm",
                (10, TILE_H - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (150, 150, 150), 1)
    return panel


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=ELFIN_HOST_DEFAULT)
    ap.add_argument("--port", type=int, default=ELFIN_PORT_DEFAULT)
    args = ap.parse_args()

    print(f"Connecting to Elfin at {args.host}:{args.port} ...")
    with ElfinArm(args.host, args.port) as arm, \
         FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM) as cam:
        print(f"Elfin connected. Camera: {cam.device_name()}")
        print(f"Warming up projector ({WARMUP_SECONDS:.0f}s)...")
        deadline = time.time() + WARMUP_SECONDS
        while time.time() < deadline:
            cam.read(timeout_ms=500)

        controller = StandoffController()
        safety = SafetyMonitor()
        wall_cal = WallAxisCalibrator()
        checkpoint1: Optional[WallScanCheckpoint1] = None

        print("Ready. r=calibrate distance, e=ready, s=start hold, "
              "x=calibrate X (left/right), y=calibrate Y (up/down), "
              "c=save calibration, l=load calibration (moves robot to saved pose), "
              "T=checkpoint 1 (capture+move+capture+stitch), q=quit.")

        while True:
            frame = cam.read(timeout_ms=200)
            if frame is None:
                continue

            try:
                pose = arm.read_tcp_pose().as_tuple()
            except ElfinError as e:
                print(f"[ERROR] Lost robot connection/state: {e}")
                pose = None

            dist_mm = center_distance_mm(frame.depth_mm)

            protrusion_text = ""
            protrusion_result = None
            if dist_mm is not None:
                protrusion_result = safety.update(check_protrusion(frame.depth_mm, dist_mm))
                if protrusion_result.is_protruding:
                    protrusion_text = f"! OBSTACLE {protrusion_result.closest_mm/10.0:.1f} cm in frame"
                    # Does NOT fault/demand recalibration -- see
                    # StandoffController.report_obstacle()'s docstring: the
                    # calibrated axis is still valid, so this just retreats
                    # to the safety limit and re-approaches slowly instead.
                    controller.report_obstacle()

            # --- Feed the state machine; execute whatever it decides ---
            if controller.state == STATE_CALIBRATING and pose is not None:
                controller.add_calibration_sample(pose, dist_mm)
            if wall_cal.step in ("x", "y") and pose is not None:
                wall_cal.add_sample(pose)
            checkpoint1_active = checkpoint1 is not None and checkpoint1.state not in (PHASE_IDLE, PHASE_DONE, PHASE_FAILED)
            if checkpoint1_active:
                # Checkpoint 1's MOVING/STABILIZING phases deliberately do NOT
                # drive distance-hold (fixed once at capture1, held off for
                # the move -- see wall_scan_checkpoint1.py's module
                # docstring), so skip controller.update() here too while
                # checkpoint 1 owns the robot.
                if pose is not None:
                    checkpoint1.update(pose, dist_mm, controller, arm)
            elif controller.state in (STATE_RUNNING, STATE_RECOVERING, STATE_AVOIDING) and pose is not None:
                try:
                    protrusion_mm = protrusion_result.closest_mm if protrusion_result is not None else None
                    decision = controller.update(pose, dist_mm, protrusion_mm)
                    if decision.action == "speed":
                        arm.set_speed_along_axis(decision.axis, decision.speed_mm_s)
                    elif decision.action == "stop":
                        arm.stop()  # plain stop only -- controller already set STATE_FAULT
                except ElfinError as e:
                    print(f"[ERROR] Motion step failed: {e}")
                    arm.stop()
                    controller.state = STATE_FAULT
                    controller.fault_reason = str(e)

            if checkpoint1 is not None and checkpoint1.state == PHASE_DONE:
                print(f"Checkpoint 1 stitch complete: {len(checkpoint1.result.points)} points. Opening viewer...")
                show_cloud(checkpoint1.result, "color")
                try:
                    heightmap_result = compute_wall_heightmap(checkpoint1.result)
                    stats = heightmap_result["stats"]
                    print(f"Heightmap: std={stats['std_mm']:.2f}mm p05/p95={stats['p05_mm']:+.1f}/"
                          f"{stats['p95_mm']:+.1f}mm range={stats['min_mm']:+.1f}/{stats['max_mm']:+.1f}mm")
                    show_heightmap(heightmap_result, title="Checkpoint 1 wall heightmap")
                except Exception as e:
                    print(f"[WARNING] Could not compute/show heightmap: {e}")
                checkpoint1 = None
            elif checkpoint1 is not None and checkpoint1.state == PHASE_FAILED:
                print(f"[ERROR] Checkpoint 1 failed: {checkpoint1.fail_reason}")
                checkpoint1 = None

            # --- Build the same 2x2 Color/Depth/IR/Status grid as capture_ui.py ---
            color_panel = make_panel(frame.color_bgr, "Color")
            depth_panel = make_panel(colorize_depth(frame.depth_mm), "Depth (colour-mapped)")
            ir_bgr = cv2.cvtColor(frame.ir_gray, cv2.COLOR_GRAY2BGR)
            ir_panel = make_panel(ir_bgr, "IR")
            mark_distance_patch(depth_panel)
            if protrusion_result is not None and protrusion_result.is_protruding:
                mark_protrusion(depth_panel, frame.depth_mm.shape, protrusion_result.closest_yx)

            status_panel = make_status_panel(controller, dist_mm, pose, protrusion_text, wall_cal, checkpoint1)

            top = np.hstack([color_panel, depth_panel])
            bottom = np.hstack([ir_panel, status_panel])
            canvas = np.vstack([top, bottom])
            if protrusion_text or controller.state == STATE_FAULT:
                cv2.rectangle(canvas, (0, 0), (canvas.shape[1] - 1, canvas.shape[0] - 1), (0, 0, 255), 6)

            cv2.imshow("Elfin Standoff Calibration", canvas)
            key = cv2.waitKey(1) & 0xFF

            if key == ord('q') or key == 27:
                if controller.state in (STATE_RUNNING, STATE_RECOVERING, STATE_AVOIDING):
                    arm.stop()
                break
            elif key == ord('r'):
                controller.begin_calibration()
            elif key == ord('e'):
                # 'e' confirms whichever calibration is currently in progress
                # -- distance takes priority if somehow both are active
                # (shouldn't normally happen, operator drives one at a time).
                if controller.state == STATE_CALIBRATING and pose is not None:
                    controller.confirm_calibration(pose)
                elif wall_cal.step == "x" and pose is not None:
                    wall_cal.confirm_x()
                elif wall_cal.step == "y" and pose is not None:
                    wall_cal.confirm_y()
            elif key == ord('s') and controller.state == STATE_READY:
                controller.start()
            elif key == ord('x'):
                wall_cal.begin_x()
            elif key == ord('y'):
                wall_cal.begin_y()
            elif key == ord('c'):
                if pose is None:
                    print("Cannot save calibration: no robot pose available right now.")
                else:
                    try:
                        save_calibration(CALIBRATION_FILE, controller, wall_cal, pose)
                    except ValueError as e:
                        print(f"Cannot save calibration: {e}")
            elif key == ord('l'):
                if controller.state in (STATE_RUNNING, STATE_RECOVERING, STATE_AVOIDING):
                    print("Cannot load calibration while distance hold is active -- stop it first.")
                elif checkpoint1_active:
                    print("Cannot load calibration while checkpoint 1 is running.")
                elif not os.path.exists(CALIBRATION_FILE):
                    print(f"No saved calibration found at {os.path.normpath(CALIBRATION_FILE)}")
                else:
                    try:
                        load_calibration(CALIBRATION_FILE, controller, wall_cal, arm)
                    except (ElfinError, OSError, KeyError, json.JSONDecodeError) as e:
                        print(f"[ERROR] Failed to load calibration: {e}")
            elif key == ord('T'):
                if checkpoint1 is not None and checkpoint1.state not in (PHASE_IDLE, PHASE_DONE, PHASE_FAILED):
                    print("Checkpoint 1 already running.")
                elif wall_cal.x is None:
                    print("Cannot start checkpoint 1: X axis not calibrated yet (press 'x').")
                elif wall_cal.y is None:
                    print("Cannot start checkpoint 1: Y axis not calibrated yet (press 'y').")
                elif controller.state != STATE_RUNNING:
                    print("Cannot start checkpoint 1: distance hold is not running (calibrate 'r'/'e' then 's') "
                          "-- needed once, before capture 1, to bring distance to target; hold is then turned "
                          "off for the X move itself, see wall_scan_test/README.md.")
                elif pose is None:
                    print("Cannot start checkpoint 1: no robot pose available right now.")
                else:
                    # Explicitly stop the distance axis before handing control
                    # to checkpoint 1 -- it won't call controller.update() any
                    # more, so any speed command still ramping down from the
                    # last normal-hold cycle should be cut now rather than
                    # left to elfin_arm's runtime_s watchdog.
                    arm.stop()
                    step_mm = compute_overlap_step_mm(cam.intrinsics, controller.target_mm)
                    y_step_mm = compute_overlap_step_y_mm(cam.intrinsics, controller.target_mm)
                    # wall_cal.y.sign is calibrated against an UPWARD jog (see
                    # wall_axis_calibration.py's "подвигайте вверх" prompt) --
                    # the grid is asked to sweep DOWN between rows, so negate it.
                    y_sign_down = -wall_cal.y.sign
                    debug_dir = os.path.join(
                        os.path.dirname(os.path.abspath(__file__)), "..", "..", "..",
                        "wall_scan_test", "tests", "debug_runs", time.strftime("%Y%m%d_%H%M%S"))
                    checkpoint1 = WallScanCheckpoint1(
                        x_axis=wall_cal.x.axis, x_sign=wall_cal.x.sign, step_mm=step_mm,
                        y_axis=wall_cal.y.axis, y_sign=y_sign_down, y_step_mm=y_step_mm,
                        dist_axis=controller.calibration.axis, dist_sign=controller.calibration.sign,
                        x_steps=CHECKPOINT1_X_STEPS, y_steps=CHECKPOINT1_Y_STEPS,
                        debug_dir=debug_dir,
                    )
                    checkpoint1.start(lambda: run_capture(cam), pose)
                    print(f"Checkpoint 1 started: {CHECKPOINT1_X_STEPS}x{CHECKPOINT1_Y_STEPS} grid, "
                          f"step={step_mm:.1f}mm y_step={y_step_mm:.1f}mm (50% overlap at {controller.target_mm:.0f}mm)")
                    print(f"Debug data (raw depth maps, clouds, meta) will be saved to: {os.path.normpath(debug_dir)}")

    cv2.destroyAllWindows()
    print("Done.")


if __name__ == "__main__":
    main()
