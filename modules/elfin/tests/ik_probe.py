"""IK probe: what the controller's inverse kinematics (HRIF_GetInverseKin) gives on
THIS robot -- before building the pre-scan reachability check on top of it.

Read-only and safe: connects to the controller WITHOUT powering or enabling the
arm (no Connect2Box / Electrify / GrpEnable) and never sends a motion command.
The arm does not move.

Run from the repo root (press "Отключить" on the Rawshan page first, or stop the
server, so only one program talks to the controller):
    .\\.venv\\Scripts\\python.exe modules\\elfin\\tests\\ik_probe.py
"""
import os
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(REPO, "vendor", "elfin-sdk"))
from CPS import CPSClient  # noqa: E402

HOST, PORT, BOX, RBT = "192.168.157.2", 10003, 0, 0
BASE_UCS = [0.0] * 6      # poses from ReadActTcpPos / used by MoveL are in the base frame

cps = CPSClient()


def call(fn, *args):
    """HRIF_* call -> (return code, list of floats)."""
    res = []
    ret = fn(BOX, *args, res)
    out = []
    for v in res:
        try:
            out.append(float(v))
        except (TypeError, ValueError):
            pass
    return ret, out


def err_text(code):
    res = []
    cps.HRIF_GetErrorCodeStr(BOX, code, res)
    return res[0] if res else "?"


def fmt(values, n=6):
    return "[" + ", ".join(f"{v:8.2f}" for v in values[:n]) + "]"


def ik(pose, seed, tcp):
    return call(cps.HRIF_GetInverseKin, RBT, list(pose), list(seed), list(tcp), BASE_UCS)


def main():
    print(f"Подключение к {HOST}:{PORT} (без включения питания руки)...")
    ret = cps.HRIF_Connect(BOX, HOST, PORT)
    if ret != 0:
        sys.exit(f"Не удалось подключиться: код {ret} ({err_text(ret)})")
    try:
        _, fsm = call(cps.HRIF_ReadCurFSM, RBT)
        print(f"Состояние контроллера (FSM): {fsm[0]:.0f}   (33 = StandBy, 24 = выключены приводы, 20 = вне safe space)")

        _, joints = call(cps.HRIF_ReadActJointPos, RBT)
        _, pose = call(cps.HRIF_ReadActTcpPos, RBT)
        _, tcp = call(cps.HRIF_ReadCurTCP, RBT)
        _, ucs = call(cps.HRIF_ReadCurUCS, RBT)
        print("\n=== 1. Текущее состояние ===")
        print(f"Суставы J1..J6, °:        {fmt(joints)}")
        print(f"Поза TCP X,Y,Z,Rx,Ry,Rz:  {fmt(pose)}")
        print(f"TCP (камера от фланца):   {fmt(tcp)}")
        print(f"UCS (текущая):            {fmt(ucs)}")

        ret, rng = call(cps.HRIF_ReadMaxRange, RBT)
        print("\n=== 2. Лимиты ===")
        if ret == 0 and len(rng) >= 24:
            jmax, jmin, pmax, pmin = rng[0:6], rng[6:12], rng[12:18], rng[18:24]
            print(f"Суставы max, °:  {fmt(jmax)}")
            print(f"Суставы min, °:  {fmt(jmin)}")
            print(f"Зона XYZ max:    {fmt(pmax, 3)}")
            print(f"Зона XYZ min:    {fmt(pmin, 3)}")
            margins = [min(j - lo, hi - j) for j, lo, hi in zip(joints, jmin, jmax)]
            print(f"Запас до лимита сейчас, °: {fmt(margins)}")
        else:
            print(f"ReadMaxRange: код {ret} ({err_text(ret)}), данных {len(rng)}")

        print("\n=== 3. IK от текущей позы должна дать текущие суставы ===")
        ret, sol = ik(pose, joints, tcp)
        if ret == 0:
            diff = max(abs(a - b) for a, b in zip(sol, joints))
            print(f"IK: {fmt(sol)}   макс. отличие {diff:.3f}°  -> {'OK' if diff < 0.5 else 'НЕ СОВПАДАЕТ (TCP/UCS?)'}")
        else:
            print(f"IK вернула код {ret} ({err_text(ret)})")
        ret, fk = call(cps.HRIF_GetForwardKin, RBT, list(joints), list(tcp), BASE_UCS)
        if ret == 0:
            dpos = max(abs(a - b) for a, b in zip(fk[:3], pose[:3]))
            print(f"FK от текущих суставов: {fmt(fk)}   отличие по XYZ {dpos:.2f} мм")
        else:
            print(f"FK вернула код {ret} ({err_text(ret)})")

        print("\n=== 4. Заведомо недостижимая точка (X + 2 м) ===")
        far = list(pose)
        far[0] += 2000.0
        ret, sol = ik(far, joints, tcp)
        print(f"код {ret} ({err_text(ret) if ret else 'решение: ' + fmt(sol)})")

        print("\n=== 5. Сдвиги на 100 мм от текущей позы ===")
        for axis, name in ((0, "X"), (1, "Y"), (2, "Z")):
            for sign in (+1, -1):
                p = list(pose)
                p[axis] += sign * 100.0
                ret, sol = ik(p, joints, tcp)
                if ret == 0:
                    jump = max(abs(a - b) for a, b in zip(sol, joints))
                    print(f"{name}{'+' if sign > 0 else '-'}100: {fmt(sol)}   макс. поворот сустава {jump:6.1f}°")
                else:
                    print(f"{name}{'+' if sign > 0 else '-'}100: код {ret} ({err_text(ret)})")

        print("\n=== 6. Скорость ===")
        n = 50
        t0 = time.perf_counter()
        for _ in range(n):
            ik(pose, joints, tcp)
        ms = (time.perf_counter() - t0) / n * 1000.0
        print(f"{ms:.1f} мс на вызов IK -> ~{int(33 / ms) if ms > 0 else '?'} вызовов за такт цикла 30 Гц")
    finally:
        cps.HRIF_DisConnect(BOX)
        print("\nОтключено. Рука не двигалась.")


if __name__ == "__main__":
    main()
