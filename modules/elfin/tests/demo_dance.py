r"""Show-off dance of the arm for a video: wide, fast, smooth joint moves around where the arm is now.

SAFETY -- this is a fast industrial arm:
  * nobody within reach of the arm; nothing within ~1 m around it (the moves sweep wide);
  * the camera cable must have slack for +-90 deg wrist turns;
  * the pendant's emergency stop within reach; Ctrl+C here = stop at once;
  * FIRST run with --preview (slow, the same path), look, and only then the fast one.

Run with the Rawshan server STOPPED (one program talks to the arm), from the repo root:
    .\.venv\Scripts\python.exe modules\elfin\tests\demo_dance.py --preview      # slow, check the space
    .\.venv\Scripts\python.exe modules\elfin\tests\demo_dance.py                # the show (60 deg/s)
    .\.venv\Scripts\python.exe modules\elfin\tests\demo_dance.py --speed 90     # faster (max 100)

What it does: steps back from the wall (saved Rawshan calibration, if any), then a choreography of
JOINT moves (MoveJ: no Cartesian singularity can stop it) relative to that pose, blended into one
continuous motion, and back to where it started. Every target is clipped to the joint limits read
from the controller, with a 15 deg margin.
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "vendor", "elfin-sdk"))
from elfin_arm import ElfinArm  # noqa: E402

HOST = "192.168.157.2"
LIMIT_MARGIN_DEG = 15.0
BACK_OFF_MM = 150.0
CALIBRATION = os.path.join(REPO, "modules", "wall_scan_test", "tests", "saved_calibration.json")

# (name, joint offsets J1..J6 in deg relative to the start pose, blend radius mm)
CHOREOGRAPHY = [
    ("панорама влево",        (-50,   0,   0,    0,   0,    0), 80),
    ("панорама вправо",       ( 50,   0,   0,    0,   0,    0), 80),
    ("в центр",               (  0,   0,   0,    0,   0,    0), 60),
    ("поклон",                (  0,  12, -20,    0,  25,    0), 60),
    ("подъём",                (  0, -12,  20,    0, -25,    0), 60),
    ("в центр",               (  0,   0,   0,    0,   0,    0), 40),
    ("взгляд влево-вверх",    (-25,  -8,  10,  -40,  20,  -60), 70),
    ("взгляд вправо-вниз",    ( 25,   8, -10,   40, -20,   60), 70),
    ("взгляд влево-вниз",     (-25,   8, -10,  -40, -20,   60), 70),
    ("взгляд вправо-вверх",   ( 25,  -8,  10,   40,  20,  -60), 70),
    ("в центр",               (  0,   0,   0,    0,   0,    0), 40),
    ("вращение запястья +",   (  0,   0,   0,    0,   0,  120), 40),
    ("вращение запястья -",   (  0,   0,   0,    0,   0, -120), 40),
    ("в центр",               (  0,   0,   0,    0,   0,    0), 40),
    ("волна 1",               (-35,  10, -15,   30,  15,   45), 90),
    ("волна 2",               ( 35, -10,  15,  -30, -15,  -45), 90),
    ("волна 3",               (-35, -10,  15,  -30,  15,   45), 90),
    ("волна 4",               ( 35,  10, -15,   30, -15,  -45), 90),
    ("финал",                 (  0,   0,   0,    0,   0,    0), 0),
]


def clip(target, q_min, q_max):
    out, clipped = [], False
    for t, lo, hi in zip(target, q_min, q_max):
        c = min(max(t, lo + LIMIT_MARGIN_DEG), hi - LIMIT_MARGIN_DEG)
        clipped |= abs(c - t) > 1e-6
        out.append(c)
    return out, clipped


def back_off_target(pose):
    """The start pose BACK_OFF_MM farther from the wall (Rawshan's saved distance calibration), or None."""
    try:
        with open(CALIBRATION, encoding="utf-8") as f:
            d = json.load(f)["distance"]
    except (OSError, KeyError, ValueError):
        return None
    p = list(pose)
    p[d["axis"]] += d["sign"] * BACK_OFF_MM          # sign +1: + along the axis = farther from the wall
    return p


def move_j(arm, joints, speed, acc, radius, cmd_id):
    pose = list(arm.read_tcp_pose().as_tuple())       # ignored with isJoint = 1
    ret = arm.cps.HRIF_MoveJ(arm.box_id, arm.rbt_id, pose, list(joints), "TCP", "Base", speed, acc, radius,
                             1, 0, 0, 0, str(cmd_id))
    if ret != 0:
        raise RuntimeError(f"MoveJ отказ, код {ret}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, default=60.0, help="скорость суставов, град/с (до 100)")
    ap.add_argument("--preview", action="store_true", help="медленно (20 град/с) -- проверить, что вокруг свободно")
    ap.add_argument("--loops", type=int, default=1, help="сколько раз повторить танец")
    a = ap.parse_args()
    speed = 20.0 if a.preview else max(5.0, min(a.speed, 100.0))
    acc = min(180.0, speed * 2.5)

    print(f"Подключение к {HOST}...")
    arm = ElfinArm(HOST)
    try:
        q_min, q_max = arm.read_joint_limits()           # (joint_min[6], joint_max[6]), deg
        start_pose = arm.read_tcp_pose().as_tuple()
        back = back_off_target(start_pose)
        print(f"Скорость {speed:.0f} град/с, ускорение {acc:.0f} град/с²{' (ПРЕДПРОСМОТР)' if a.preview else ''}.")
        print("Вокруг руки никого и ничего в радиусе ~1 м? Кабель камеры с запасом? Аварийный стоп под рукой?")
        if input("Enter -- поехали, что угодно другое -- выход: ").strip():
            return
        if back is not None:
            print(f"Отъезжаю от стены на {BACK_OFF_MM / 10:.0f} см...")
            arm.move_to_pose(back, speed_mm_s=60.0 if not a.preview else 30.0, acc_mm_s2=200.0)
            arm.wait_motion_done(timeout_s=30.0)
        home = list(arm.read_joint_pose())
        print("Старт от суставов", [round(v, 1) for v in home])
        n = 0
        for loop in range(max(1, a.loops)):
            for name, offs, radius in CHOREOGRAPHY:
                target, clipped = clip([h + o for h, o in zip(home, offs)], q_min, q_max)
                n += 1
                print(f"  {name}{'  (урезано по пределам)' if clipped else ''}")
                move_j(arm, target, speed, acc, radius, n)
            arm.wait_motion_done(timeout_s=180.0)
        if back is not None:
            print("Возвращаюсь к стене...")
            arm.move_to_pose(start_pose, speed_mm_s=30.0, acc_mm_s2=100.0)
            arm.wait_motion_done(timeout_s=30.0)
        print("Готово.")
    except KeyboardInterrupt:
        print("\nСТОП")
    finally:
        try:
            arm.stop()
        finally:
            arm.close()


if __name__ == "__main__":
    main()
