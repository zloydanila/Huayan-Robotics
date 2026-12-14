r"""Фрезеровка: как ускорить в разы. Проба на руке В ВОЗДУХЕ, две вещи:

1) Насколько медленна очередь MoveL на коротких отрезках (как у реального G-code, 0,05--0,2 мм): та же
   окружность R25 из отрезков 1 / 0,2 / 0,05 мм -- время и средняя скорость. Это объясняет «4 часа».
2) ServoEsJ -- потоковое движение по суставам: мы сами режем путь на точки через равное время (dServoTime),
   считаем суставы обратной кинематикой контроллера и подкладываем пачками до 500 точек. Контроллер ведёт
   руку точно по времени, без планировщика MoveL, -- скорость не зависит от длины отрезков G-code.

РУКА ДВИГАЕТСЯ. Фигуры -- от текущей позы, в горизонтальной плоскости базы, ориентация не меняется:
    зона X от 0 до +50 мм, Y от -25 до +25 мм от текущего положения, Z тот же.
Поставьте руку джогом в свободное место (над столом не ниже 5 см), рука на аварийной кнопке.

Запуск из корня репо, сервер фрезеровки ЗАКРЫТЬ (два клиента на один контроллер нельзя):
    .\.venv\Scripts\python.exe experiments\milling\servo_try.py
Журнал каждого прогона ServoEsJ: data/milling/servo_try_*.json. Что смотреть -- в конце файла и в выводе.
"""
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import path_try as PT  # noqa: E402  (связь, позы, очередь MoveL, окружность -- оттуда)

from rawshan.hw.arm.elfin_arm import servo_esj_points, servo_esj_ready  # noqa: E402

cps, BOX, RBT = PT.cps, PT.BOX, PT.RBT
OUT = PT.OUT
ZERO6 = [0.0] * 6               # TCP и UCS для обратной кинематики: поза фланца в базе (как у нас, TCP = 0)
S = dict(vel=30.0, acc=300.0, dt=0.01, look=0.05, jmax=60.0)
# vel -- скорость по пути, мм/с; acc -- разгон/торможение, мм/с²; dt -- dServoTime, с (шаг точек по времени);
# look -- dLookaheadTime, с; jmax -- больше этого (град/с) между соседними точками -- не поеду (сингулярность)
BATCH = 25                      # точек за один PushServoEsJ: 200 контроллер не принял (20007, 2026-12-14)


def ik(p, ref):
    r = PT.call(cps.HRIF_GetInverseKin, BOX, RBT, [round(v, 4) for v in p], [round(v, 4) for v in ref],
                ZERO6, ZERO6, what="GetInverseKin")
    return [float(v) for v in r[:6]]


def timed(xy, vel, acc, dt):
    """Ломаная (мм) -> точки через dt по времени: разгон, ход vel, торможение (трапеция по длине пути)."""
    seg = [math.dist(a, b) for a, b in zip(xy, xy[1:])]
    cum = np.r_[0.0, np.cumsum(seg)]
    L = float(cum[-1])
    ta = vel / acc
    la = 0.5 * acc * ta * ta
    if 2 * la > L:                                   # короткий путь: треугольник
        ta = math.sqrt(L / acc)
        la, vel = L / 2, acc * ta
    T = 2 * ta + (L - 2 * la) / vel
    out = []
    for i in range(int(math.ceil(T / dt)) + 1):
        t = min(i * dt, T)
        if t < ta:
            s = 0.5 * acc * t * t
        elif t > T - ta:
            s = L - 0.5 * acc * (T - t) ** 2
        else:
            s = la + vel * (t - ta)
        k = min(int(np.searchsorted(cum, s, side="right")) - 1, len(seg) - 1)
        u = (s - cum[k]) / seg[k] if seg[k] > 1e-9 else 0.0
        a, b = xy[k], xy[k + 1]
        out.append((a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u))
    return out, T


def servo(title, xy, stop_at=None):
    code, txt = PT.fsm()
    if code != PT.STANDBY:
        print(f"робот не готов: состояние {code} {txt} (нужно {PT.STANDBY} StandBy)")
        return
    p0, j0 = PT.pose(), PT.joints()
    pts, T = timed(xy, S["vel"], S["acc"], S["dt"])
    L = PT.length(xy)
    print(f"\n=== {title}: путь {L:.0f} мм, {len(pts)} точек через {S['dt'] * 1000:.0f} мс, "
          f"vel {S['vel']} мм/с, acc {S['acc']} мм/с², план {T:.1f} с ===")
    t = time.monotonic()
    js, ref = [], j0
    for x, y in pts:
        ref = ik([p0[0] + x, p0[1] + y, p0[2], *p0[3:6]], ref)
        js.append(ref)
    t_ik = time.monotonic() - t
    jj = np.array(js)
    rate = np.abs(np.diff(np.vstack([j0, jj]), axis=0)).max(axis=1) / S["dt"]
    print(f"  обратная кинематика: {len(js)} точек за {t_ik:.1f} с ({1000 * t_ik / len(js):.1f} мс на точку); "
          f"макс. скорость сустава {rate.max():.1f} град/с (сустав {int(np.argmax(np.abs(np.diff(np.vstack([j0, jj]), axis=0)).max(axis=0))) + 1})")
    if rate.max() > S["jmax"]:
        print(f"  БОЛЬШЕ {S['jmax']} град/с -- рядом сингулярность или скачок решения, не поеду. Сдвиньте руку.")
        return
    if input("  Enter -- ПОЕХАЛИ (рука на аварийной кнопке), n -- отмена: ").strip().lower() == "n":
        return
    PT.do(cps.HRIF_InitServoEsJ, BOX, RBT, what="InitServoEsJ")
    PT.do(cps.HRIF_StartServoEsJ, BOX, RBT, S["dt"], S["look"], what="StartServoEsJ")
    t0 = time.monotonic()
    k, n, log, busy, still, t_start, stopped = 0, len(js), [], 0, None, None, False
    try:
        while True:
            now = time.monotonic() - t0
            if k < n and not stopped:
                st = PT.call(cps.HRIF_ReadServoEsJState, BOX, RBT, what="ReadServoEsJState")
                if servo_esj_ready(st, k, min(BATCH, n - k)):
                    part = js[k:k + BATCH]
                    flat = servo_esj_points(k, part)
                    PT.do(cps.HRIF_PushServoEsJ, BOX, RBT, len(part), flat, what="PushServoEsJ")
                    log.append(dict(t=round(now, 3), push=k, n=len(part)))
                    k += len(part)
                else:
                    busy += 1
            code, _ = PT.fsm()
            p = PT.pose()
            log.append(dict(t=round(now, 3), fsm=code, pose=[round(v, 3) for v in p], frac=min(now / T, 1.0), idx=k))
            if t_start is None and math.dist(p[:3], p0[:3]) > 0.2:
                t_start = now
            if stop_at is not None and not stopped and now >= stop_at * T:
                cps.HRIF_GrpStop(BOX, RBT)
                stopped = True
                print(f"  [{now:6.2f} с] СТОП (GrpStop)")
            end = [p0[0] + pts[-1][0], p0[1] + pts[-1][1]]
            done = (k >= n or stopped) and (stopped or math.dist(p[:2], end) < 0.3)
            still = (still if still is not None else now) if done else None
            if still is not None and now - still > 0.5:
                break
            if now > T * 3 + 20:
                print("  слишком долго -- СТОП")
                cps.HRIF_GrpStop(BOX, RBT)
                break
            time.sleep(0.025)                            # ReadServoEsJState -- не чаще раза в 20 мс
    except KeyboardInterrupt:
        cps.HRIF_GrpStop(BOX, RBT)
        print("  Ctrl+C -- СТОП")
    except RuntimeError as e:
        cps.HRIF_GrpStop(BOX, RBT)
        print("  ОШИБКА:", e, "-- СТОП")
    code, txt = PT.fsm()
    print(f"  после: состояние {code} {txt}; очередь была занята {busy} раз")
    if code != PT.STANDBY:
        print("  рука не в StandBy -- GrpStop, чтобы выйти из ServoEsJ")
        cps.HRIF_GrpStop(BOX, RBT)
    PT.report(title, xy, p0, 0.0, [e for e in log if "pose" in e], t_start, 0.0, t_ik, [("servoEsJ", dict(S))])
    os.makedirs(OUT, exist_ok=True)
    fn = os.path.join(OUT, "servo_try_" + time.strftime("%Y%m%d_%H%M%S") + ".json")
    with open(fn, "w", encoding="utf-8") as f:
        json.dump(dict(title=title, params=S, start=p0, joints0=j0, plan_s=T, ik_s=t_ik, log=log), f, ensure_ascii=False)
    print("  журнал ServoEsJ:", os.path.relpath(fn, PT.ROOT))


def circle_xy(step):
    return PT.circle(25.0, step)


MENU = [
    ("очередь MoveL: окружность R25 из отрезков 1 мм (radius 0.3)",
     lambda: PT.run_queue("MoveL 1 мм", PT.lines(circle_xy(1.0)), 0.3)),
    ("очередь MoveL: окружность R25 из отрезков 0.2 мм (radius 0.05) -- как реальный G-code",
     lambda: PT.run_queue("MoveL 0.2 мм", PT.lines(circle_xy(0.2)), 0.05)),
    ("очередь MoveL: окружность R25 из отрезков 0.05 мм (radius 0.02)",
     lambda: PT.run_queue("MoveL 0.05 мм", PT.lines(circle_xy(0.05)), 0.02)),
    ("ServoEsJ: прямая 50 мм по X", lambda: servo("ServoEsJ прямая", PT.dense([(0, 0), (50, 0)], 0.2))),
    ("ServoEsJ: окружность R25 (путь из отрезков 0.05 мм)", lambda: servo("ServoEsJ окружность", circle_xy(0.05))),
    ("ServoEsJ: окружность, СТОП на 50 % -- встаёт ли сразу", lambda: servo("ServoEsJ стоп", circle_xy(0.05), 0.5)),
]


def main():
    n = cps.HRIF_Connect(BOX, PT.HOST, 10003)
    try:
        ok = n == 0 and cps.HRIF_IsConnected(BOX) and len(PT.call(cps.HRIF_ReadCurFSM, BOX, RBT)) > 0
    except Exception:            # noqa: BLE001 -- SDK бросает что угодно на мёртвом сокете
        ok = False
    if not ok:
        print(f"\nНЕТ СВЯЗИ с контроллером {PT.HOST}:10003 (connect={n}). Сервер фрезеровки закрыт? "
              f"ping {PT.HOST}? На маке sudo ~/rawshan-nat.sh.")
        cps.HRIF_DisConnect(BOX)
        return
    print("связь есть. Состояние:", PT.fsm(), "\nпоза:", PT.fmt(PT.pose()), "\nсуставы:", PT.fmt(PT.joints()))
    print("Фигуры от текущей позы: X 0..+50, Y -25..+25 мм, Z тот же. Проверьте, что там свободно.")
    PT.P["vel"] = S["vel"]
    try:
        while True:
            print()
            for i, (t, _) in enumerate(MENU, 1):
                print(f"{i} -- {t}")
            print(f"p -- параметры (сейчас vel {S['vel']} мм/с, acc {S['acc']}, dt {S['dt']} с, look {S['look']} с, "
                  f"jmax {S['jmax']} град/с; MoveL: acc {PT.P['acc']})   0 -- выход")
            c = input("> ").strip()
            if c == "0":
                break
            if c.lower() in ("p", "р"):
                for k in ("vel", "acc", "dt", "look", "jmax"):
                    s = input(f"  {k} [{S[k]}]: ").strip()
                    if s:
                        S[k] = float(s)
                PT.P["vel"] = S["vel"]
                continue
            if c.isdigit() and 1 <= int(c) <= len(MENU):
                try:
                    MENU[int(c) - 1][1]()
                except RuntimeError as e:
                    print("  ОШИБКА:", e)
                    cps.HRIF_GrpStop(BOX, RBT)
    finally:
        cps.HRIF_DisConnect(BOX)


if __name__ == "__main__":
    main()

# Что смотреть:
#  1--3: «ИТОГ ... движение N с (при постоянной V было бы M с)». Если 0.2 / 0.05 мм в разы медленнее 1 мм --
#        виновата очередь MoveL на коротких отрезках, и ServoEsJ это лечит.
#  4--5: вывод «обратная кинематика: ... мс на точку» (если десятки мс -- считать заранее, до пуска, или своей
#        кинематикой); «движение N с» против «план T с» -- должно совпадать; отклонение от фигуры -- точность;
#        нет ли рывка на старте и в конце.
#  6:    встала ли сразу по GrpStop и в каком состоянии контроллер после.
