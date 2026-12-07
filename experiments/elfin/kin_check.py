"""Kinematics check: the controller's own FK / IK against our model of the Elfin E10-L
(rawshan/hw/arm/elfin_kinematics.py -- Huayan's URDF), which the station simulation uses in place of the
controller. Answers: is the model the arm we have (link lengths, joint zeros and directions, the flange's
frame)? If it is not, the simulation's reach / limits / singularities are off by as much.

Read-only and safe, like ik_probe.py: connects WITHOUT powering or enabling the arm and never sends a motion
command -- only HRIF_GetForwardKin / HRIF_GetInverseKin (a calculation on the controller). The arm does not move.

    .\\.venv\\Scripts\\python.exe experiments\\elfin\\kin_check.py

What it prints: for the current joints and ~20 joint sets around the workspace -- the controller's flange pose
and ours, the difference in mm and degrees; then the controller's IK of our poses. All differences under
~0.5 mm / 0.1 deg = the model is right. A constant turn about the flange's Z = only J6's zero differs (harmless
for reach and singularities); anything else -- write it into PROJECT_LOG and fix the model.
"""
import sys

import numpy as np

import rawshan.hw.arm  # noqa: F401  (puts vendor/elfin-sdk on sys.path for CPS)
from CPS import CPSClient  # noqa: E402
from rawshan.hw.arm import elfin_kinematics as K  # noqa: E402

HOST, PORT, BOX, RBT = "192.168.157.2", 10003, 0, 0
ZERO = [0.0] * 6           # TCP = the flange, UCS = the base: our model's flange pose

SETS = [[0, 0, 90, 0, 45, 0], [0, 0, 90, 0, -45, 0], [30, 0, 90, 0, 45, 0], [0, 20, 90, 0, 45, 0],
        [0, 0, 60, 0, 45, 0], [0, 0, 90, 30, 45, 0], [0, 0, 90, 0, 45, 30], [-45, -20, 110, 20, 60, -30],
        [60, 30, 70, -40, -50, 90], [10, -40, 130, 90, 30, 180], [-90, 10, 100, -90, 80, -120],
        [120, -30, 120, 45, -70, 45], [0, 45, 45, 0, 90, 0], [0, -45, 135, 180, 20, 0]]


def call(cps, fn, *args):
    res = []
    ret = fn(BOX, *args, res)
    out = []
    for v in res:
        try:
            out.append(float(v))
        except (TypeError, ValueError):
            pass
    return ret, out


def rot_diff_deg(a, b):
    Ra, Rb = K.rpy_to_R(*a[3:6]), K.rpy_to_R(*b[3:6])
    return float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1))))


def main():
    cps = CPSClient()
    print(f"Подключение к {HOST}:{PORT} (без включения питания руки)...")
    ret = cps.HRIF_Connect(BOX, HOST, PORT)
    if ret != 0:
        sys.exit(f"Не удалось подключиться: код {ret}")
    try:
        _, now = call(cps, cps.HRIF_ReadActJointPos, RBT)
        sets = [now[:6]] + SETS
        worst_p = worst_r = 0.0
        print(f"\nМодель: {K.MODEL}, {K.SOURCE}\n")
        print(f"{'суставы, °':44s} {'контроллер X Y Z Rx Ry Rz':54s} {'разница, мм / °':16s}")
        for q in sets:
            ret, fk = call(cps, cps.HRIF_GetForwardKin, RBT, [float(v) for v in q], ZERO, ZERO)
            if ret != 0 or len(fk) < 6:
                print(f"{q}: код {ret}")
                continue
            ours = K.fk(q)
            dp = float(np.linalg.norm(np.subtract(fk[:3], ours[:3])))
            dr = rot_diff_deg(fk, ours)
            worst_p, worst_r = max(worst_p, dp), max(worst_r, dr)
            print(f"{str([round(v, 1) for v in q]):44s} {str([round(v, 1) for v in fk[:6]]):54s} {dp:7.2f} / {dr:5.2f}")
            # the controller's IK of our pose, seeded at q: the same joints back?
            ret, sol = call(cps, cps.HRIF_GetInverseKin, RBT, ours, [float(v) for v in q], ZERO, ZERO)
            if ret == 0:
                dq = max(abs(a - b) for a, b in zip(sol[:6], q))
                if dq > 0.1:
                    print(f"    IK контроллера от нашей позы: {[round(v, 2) for v in sol[:6]]} (отличие {dq:.2f}°)")
            else:
                print(f"    IK контроллера от нашей позы: код {ret}")
        print(f"\nХудшее: {worst_p:.2f} мм, {worst_r:.2f}°  -> "
              f"{'модель совпадает' if worst_p < 0.5 and worst_r < 0.1 else 'НЕ СОВПАДАЕТ -- записать в PROJECT_LOG'}")
    finally:
        cps.HRIF_DisConnect(BOX)
        print("Отключено. Рука не двигалась.")


if __name__ == "__main__":
    main()
