r"""Фрезеровка: какой формат PushServoEsJ принимает наш контроллер. РУКА НЕ ДВИГАЕТСЯ.

Зачем (2026-12-14): поток (ServoEsJ) встал с 20007 «Command format error» на первой же пачке точек, даже после
уменьшения пачки. В PDF производителя (V1.1.1.1) ServoEsJ не описан, в CPS.py про nPointSize только «Point size,
maximum 500» -- непонятно, точки это или значения (точки x 6). Скрипт пробует варианты и пишет ответ контроллера.

Во всех вариантах отправляется ТЕКУЩАЯ поза суставов -- рука стоит на месте. После каждого варианта GrpStop.
Рука на аварийной кнопке на всякий случай.

Запуск из корня репо, сервер фрезеровщика ЗАКРЫТЬ (два клиента на один контроллер нельзя):
    Mac:     .venv-mac/bin/python experiments/milling/servo_format_try.py
    Windows: .\.venv\Scripts\python.exe experiments\milling\servo_format_try.py
Журнал: data/milling/servo_format_try_*.json. Пришлите весь вывод.
"""
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import path_try as PT  # noqa: E402  (связь, состояние, суставы -- оттуда)

cps, BOX, RBT = PT.cps, PT.BOX, PT.RBT
LOG = []


def err_text(n):
    e = []
    try:
        cps.HRIF_GetErrorCodeStr(BOX, n, e)
    except Exception:            # noqa: BLE001
        pass
    return e[0] if e else ""


def raw(cmd):
    """Строка команды контроллеру как есть -> (код, результат)."""
    res = []
    n = cps.g_clients[BOX].sendAndRecv(cmd, res)
    return n, list(res)


def show(what, cmd, n, res):
    s = cmd if len(cmd) <= 160 else cmd[:150] + f"... ({len(cmd)} символов)"
    print(f"  {what:34s} -> {'OK' if n == 0 else f'код {n} {err_text(n)}'}" + (f"  {res}" if res else ""))
    print(f"      {s}")
    LOG.append(dict(what=what, cmd=cmd, code=n, text=err_text(n) if n else "", result=res))


def read(fn, what):
    res = []
    n = fn(BOX, RBT, res)
    return n, res


def wait_standby(t=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < t:
        code, _ = PT.fsm()
        if code == PT.STANDBY:
            return True
        time.sleep(0.1)
    return False


def stop():
    cps.HRIF_GrpStop(BOX, RBT)
    ok = wait_standby()
    code, txt = PT.fsm()
    print(f"  GrpStop -> состояние {code} {txt}" + ("" if ok else "  (НЕ StandBy!)"))


def fmt(vals, nd):
    return ",".join(f"{v:.{nd}f}" for v in vals)


def esj_variant(title, size, vals, nd=4, servo_time=0.01, look=0.05):
    print(f"\n== ServoEsJ: {title}")
    if not wait_standby(1.0):
        print("  робот не в StandBy -- пропускаю")
        return
    n = cps.HRIF_InitServoEsJ(BOX, RBT)
    show("InitServoEsJ", f"InitServoEsJ,{RBT},;", n, [])
    n = cps.HRIF_StartServoEsJ(BOX, RBT, servo_time, look)
    show(f"StartServoEsJ({servo_time}, {look})", f"StartServoEsJ,{RBT},{servo_time},{look},;", n, [])
    n, r = read(cps.HRIF_ReadServoEsJState, "state")
    show("ReadServoEsJState (до)", f"ReadServoEsJState,{RBT},;", n, r)
    cmd = f"PushServoEsJ,{RBT},{size},{fmt(vals, nd)},;"
    n, r = raw(cmd)
    show(f"PushServoEsJ size={size}", cmd, n, r)
    time.sleep(0.3)
    n2, r2 = read(cps.HRIF_ReadServoEsJState, "state")
    show("ReadServoEsJState (после)", f"ReadServoEsJState,{RBT},;", n2, r2)
    j = PT.joints()
    print(f"  суставы после: {PT.fmt(j)}")
    stop()


def servoj_try(j):
    print("\n== ServoJ (старый, документированный): StartServo(0.02, 0.1) + 10 x PushServoJ(текущие суставы)")
    if not wait_standby(1.0):
        print("  робот не в StandBy -- пропускаю")
        return
    n = cps.HRIF_StartServo(BOX, RBT, 0.02, 0.1)
    show("StartServo(0.02, 0.1)", f"StartServo,{RBT},0.02,0.1,;", n, [])
    codes = []
    t0 = time.monotonic()
    for k in range(10):
        codes.append(cps.HRIF_PushServoJ(BOX, RBT, [round(v, 4) for v in j]))
        time.sleep(max(0.0, t0 + 0.02 * (k + 1) - time.monotonic()))
    print(f"  PushServoJ x10 -> коды {codes}" + ("" if not any(codes) else f"  ({err_text(next(c for c in codes if c))})"))
    LOG.append(dict(what="PushServoJ x10", codes=codes))
    print(f"  суставы после: {PT.fmt(PT.joints())}")
    stop()


def main():
    n = cps.HRIF_Connect(BOX, PT.HOST, 10003)
    try:
        ok = n == 0 and cps.HRIF_IsConnected(BOX) and len(PT.call(cps.HRIF_ReadCurFSM, BOX, RBT)) > 0
    except Exception:            # noqa: BLE001
        ok = False
    if not ok:
        print(f"\nНЕТ СВЯЗИ с контроллером {PT.HOST}:10003 (connect={n}). Сервер фрезеровщика закрыт?")
        cps.HRIF_DisConnect(BOX)
        return
    try:
        for fn, what in ((cps.HRIF_ReadVersion, "версия"), (cps.HRIF_ReadRobotModel, "модель")):
            try:
                c, r = read(fn, what)
                print(f"{what}: {r if c == 0 else f'код {c}'}")
                LOG.append(dict(what=what, code=c, result=r))
            except Exception as e:   # noqa: BLE001
                print(f"{what}: не прочитано ({e})")
        print("быстрые команды (fast port):", [c for c in cps.g_clients[BOX].fast_cmd_list if "Servo" in c] or "нет Servo*")
        code, txt = PT.fsm()
        print("состояние:", code, txt)
        if code != PT.STANDBY:
            print("Робот не в StandBy (33): снимите аварию / включите на пульте и запустите снова.")
            return
        j = PT.joints()
        print("суставы сейчас:", PT.fmt(j))
        if input("\nРука НЕ должна двигаться: везде отправляется текущая поза. Enter -- начать, n -- выход: ").strip().lower() == "n":
            return
        esj_variant("1 точка, size = 1 (как сейчас в потоке)", 1, j)
        esj_variant("1 точка, size = 6 (число значений)", 6, j)
        esj_variant("1 точка, size = 1, 2 знака", 1, j, nd=2)
        esj_variant("2 точки, size = 2", 2, j + j)
        esj_variant("2 точки, size = 12 (число значений)", 12, j + j)
        esj_variant("1 точка, size = 1, dServoTime 0.02 / lookahead 0.1", 1, j, servo_time=0.02, look=0.1)
        servoj_try(j)
    finally:
        try:
            cps.HRIF_GrpStop(BOX, RBT)
        finally:
            cps.HRIF_DisConnect(BOX)
        os.makedirs(PT.OUT, exist_ok=True)
        fn = os.path.join(PT.OUT, "servo_format_try_" + time.strftime("%Y%m%d_%H%M%S") + ".json")
        with open(fn, "w", encoding="utf-8") as f:
            json.dump(LOG, f, ensure_ascii=False, indent=1)
        print("\nжурнал:", os.path.relpath(fn, PT.ROOT))


if __name__ == "__main__":
    main()
