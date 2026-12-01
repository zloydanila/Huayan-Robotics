"""Standoff distance + wall X/Y axis calibration: save to / restore from one JSON file, and the
operator instructions shown for each calibration state.

Moved here from experiments/ferret/single_shot/standoff_calibrate_ui.py (2026-12-02) unchanged:
the robot service and the desktop calibration program share it.
"""
import json
import os
import time

from rawshan.core.paths import calib_file
from rawshan.hw.arm.elfin_arm import ElfinArm
from rawshan.calib.wall_axis_calibration import WallAxisCalibrator, AxisCalibration
from rawshan.motion.standoff_safety import (
    StandoffController, Calibration,
    STATE_IDLE, STATE_CALIBRATING, STATE_READY, STATE_RUNNING, STATE_RECOVERING, STATE_AVOIDING, STATE_FAULT,
)


CALIBRATION_FILE = calib_file("saved_calibration.json")   # this robot place: not in git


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


_WALL_CAL_INSTRUCTIONS = {
    ("x", "waiting_move"): "Калибровка оси X: подвигайте роботом с пульта.",
    ("x", "waiting_second_move"): "Хорошо, робот остановлен. Теперь подвигайте\nвправо, затем нажмите [e] - готово.",
    ("y", "waiting_move"): "Калибровка оси Y: подвигайте роботом с пульта.",
    ("y", "waiting_second_move"): "Хорошо, робот остановлен. Теперь подвигайте\nвверх, затем нажмите [e] - готово.",
}
