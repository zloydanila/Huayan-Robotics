r"""Фрезеровка: проба движения «траекторией целиком» (InitPath / MovePathL) вместо MoveL по точкам.

Зачем: сейчас станция шлёт MoveL на каждую точку G-code и ждёт остановки -- рука встаёт в каждой точке.
Здесь контроллер получает весь путь сразу, сам планирует скорость (разгон, торможение перед углами) и
идёт без остановок. Скрипт проверяет это на простых фигурах В ВОЗДУХЕ и пишет, что получилось.

РУКА ДВИГАЕТСЯ. Фигуры строятся от текущей позы, в горизонтальной плоскости базы, ориентация не меняется:
    зона: X от -15 до +50 мм, Y от -25 до +50 мм от текущего положения, Z тот же.
Поставьте руку джогом в свободное место (над столом не ниже 5 см), рука на аварийной кнопке.

Запуск из корня репо, сервер Rawshan ЗАКРЫТЬ (два клиента на один контроллер нельзя):
    .\.venv\Scripts\python.exe experiments\milling\path_try.py
Журнал каждого прогона: data/milling/path_try_*.json
"""
import json
import math
import os
import time

import numpy as np

import rawshan.hw.arm  # noqa: F401  (puts vendor/elfin-sdk on sys.path for CPS)
from CPS import CPSClient  # noqa: E402
from rawshan.core.paths import DATA_DIR, REPO as ROOT  # noqa: E402

HOST, BOX, RBT = "192.168.157.2", 0, 0
UCS, TCP = "Base", "TCP"          # те же имена, что в нашем MoveL (elfin_arm.move_to_pose)
OUT = os.path.join(DATA_DIR, "milling")
STANDBY, MOVING = 33, 25          # коды ReadCurFSM
cps = CPSClient()
P = dict(vel=20.0, acc=1000.0, jerk=500.0, rmin=0.1, cfix=0, cvel=1.0)   # меняются клавишей p
# cfix -- флаг fixedPosure у MoveC. Проверено 2026-12-03: 0 = ориентация фиксирована (окружность 7,9 с при
# идеале 7,9, 0,03/0,14 мм); 1 = поворот инструмента по дуге, дуга ползёт ~2 мм/с. Docstring CPS.py врёт.
# cvel -- множитель скорости только для MoveC (оставлен для проб). acc 1000 по умолчанию (на 100 рывки).
# radius 0 InitPath не принимает (код 20006, проверено 2026-12-03): «точно по углам» = rmin


def call(fn, *args, what=""):
    res = []
    n = fn(*args, res)
    if n != 0:
        err = []
        cps.HRIF_GetErrorCodeStr(BOX, n, err)
        raise RuntimeError(f"{what or fn.__name__}: код {n} {err[0] if err else ''}")
    return res


def do(fn, *args, what=""):
    """A command without a result list."""
    n = fn(*args)
    if n != 0:
        err = []
        cps.HRIF_GetErrorCodeStr(BOX, n, err)
        raise RuntimeError(f"{what or fn.__name__}: код {n} {err[0] if err else ''}")


def pose():
    return [float(v) for v in call(cps.HRIF_ReadActTcpPos, BOX, RBT, what="ReadActTcpPos")[:6]]


def joints():
    return [float(v) for v in call(cps.HRIF_ReadActJointPos, BOX, RBT, what="ReadActJointPos")[:6]]


def fsm():
    r = call(cps.HRIF_ReadCurFSM, BOX, RBT, what="ReadCurFSM")
    return int(float(r[0])), (r[1] if len(r) > 1 else "")


def fmt(p, k=6):
    return "[" + ", ".join(f"{v:8.2f}" for v in p[:k]) + "]"


# --- фигуры: точки X,Y в мм от текущей позы ------------------------------------------------------

def dense(xy, step=1.0):
    """Ломаная -> точки не реже step мм (как у нас в G-code)."""
    out = [xy[0]]
    for a, b in zip(xy, xy[1:]):
        n = max(1, int(math.ceil(math.dist(a, b) / step)))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(1, n + 1)]
    return out


def square(step=1.0):
    return dense([(0, 0), (50, 0), (50, 50), (0, 50), (0, 0)], step)


def circle(r=25.0, step=1.0):
    n = max(8, int(math.ceil(2 * math.pi * r / step)))      # центр (r, 0): начинается и кончается в (0, 0)
    return [(r - r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n + 1)]


def length(xy):
    return sum(math.dist(a, b) for a, b in zip(xy, xy[1:]))


# --- один прогон ----------------------------------------------------------------------------------

def run(title, xy, radius, events=()):
    """events: [(доля пути 0..1, что сделать, описание)] -- override, пауза, стоп на ходу."""
    code, txt = fsm()
    if code != STANDBY:
        print(f"робот не готов: состояние {code} {txt} (нужно {STANDBY} StandBy)")
        return
    if radius <= 0:
        radius = P["rmin"]
    p0, j0 = pose(), joints()
    pts = [[p0[0] + x, p0[1] + y, p0[2], *p0[3:6]] for x, y in xy]
    L = length(xy)
    name = "rs_try"
    print(f"\n=== {title}: {len(pts)} точек, путь {L:.0f} мм, radius {radius} мм, "
          f"vel {P['vel']} acc {P['acc']} jerk {P['jerk']} ===")
    t = time.monotonic()
    do(cps.HRIF_InitPath, BOX, RBT, 1, name, 1.0, radius, P["vel"], P["acc"], P["jerk"], UCS, TCP, what="InitPath")
    try:
        do(cps.HRIF_SetPathRefJoints, BOX, RBT, name, j0, what="SetPathRefJoints")
    except RuntimeError as e:
        print("  (SetPathRefJoints не принят:", e, "-- продолжаю без него)")
    flat = [round(v, 4) for p in pts for v in p]
    for i in range(0, len(flat), 6 * 300):                     # пачками по 300 точек
        do(cps.HRIF_PushPathPoints, BOX, RBT, name, flat[i:i + 6 * 300], what="PushPathPoints")
    do(cps.HRIF_EndPushPathPoints, BOX, RBT, name, what="EndPushPathPoints")
    t_push = time.monotonic() - t
    # расчёт: ждём состояние L = 3 (готов); 5 -- ошибка; 4 подолгу -- значит MovePathL посчитает сам
    seen, t_calc0, since4 = [], time.monotonic(), None
    while True:
        r = call(cps.HRIF_ReadPathState, BOX, RBT, name, what="ReadPathState")
        sj, ej, sl, el = (int(float(v)) for v in (list(r) + [0, 0, 0, 0])[:4])
        if not seen or seen[-1] != (sj, sl):
            seen.append((sj, sl))
            print(f"  состояние пути: J={sj} L={sl}" + (f"  ошибки J={ej} L={el}" if ej or el else ""))
        if sl == 3:
            break
        if sl == 5:
            print("  ОШИБКА расчёта пути (L=5), код", el, "-- путь не выполняю")
            cleanup(name)
            return
        since4 = (since4 or time.monotonic()) if sl == 4 else None
        if since4 and time.monotonic() - since4 > 2.0:
            print("  L=4 (обучение завершено), расчёта не видно -- запускаю, MovePathL должна посчитать сама")
            break
        if time.monotonic() - t_calc0 > 120:
            print("  расчёт дольше 2 минут -- бросаю")
            cleanup(name)
            return
        time.sleep(0.2)
    t_calc = time.monotonic() - t_calc0
    print(f"  загрузка {t_push:.2f} с, расчёт {t_calc:.2f} с")
    if input("  Enter -- ПОЕХАЛИ (рука на аварийной кнопке), n -- отмена: ").strip().lower() == "n":
        cleanup(name)
        return
    t0 = time.monotonic()
    do(cps.HRIF_MovePathL, BOX, RBT, name, what="MovePathL")
    log, t_start = watch(t0, p0, L, events, progress=track_progress)
    report(title, xy, p0, radius, log, t_start, t_push, t_calc, seen)
    cleanup(name)


def track_progress():
    pr = call(cps.HRIF_ReadTrackProcess, BOX, RBT, what="ReadTrackProcess")
    return (float(pr[0]) if pr else 0.0), (int(float(pr[1])) if len(pr) > 1 else -1)


def watch(t0, p0, L, events, progress):
    """Poll progress / state / pose until the arm is back in StandBy after moving."""
    log, todo, t_start, still = [], sorted(events, key=lambda e: e[0]), None, None
    try:
        while True:
            now = time.monotonic() - t0
            frac, idx = progress()
            code, _ = fsm()
            p = pose()
            log.append(dict(t=round(now, 3), frac=frac, idx=idx, fsm=code, pose=[round(v, 3) for v in p]))
            if t_start is None and math.dist(p[:3], p0[:3]) > 0.2:
                t_start = now
            while todo and frac >= todo[0][0]:
                _, fn, what = todo.pop(0)
                print(f"  [{now:6.2f} с, {frac * 100:4.0f} %] {what}")
                fn()
                log.append(dict(t=round(time.monotonic() - t0, 3), event=what))
            # конец: StandBy держится 0,4 с (между командами MoveL он может мелькнуть на миг)
            still = (still if still is not None else now) if code == STANDBY else None
            if now > 2.0 and still is not None and now - still >= 0.4 and (frac > 0.999 or t_start is not None):
                break
            if now > L / P["vel"] * 4 + 60:
                print("  слишком долго -- СТОП")
                cps.HRIF_GrpStop(BOX, RBT)
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        cps.HRIF_GrpStop(BOX, RBT)
        print("  Ctrl+C -- СТОП")
    return log, t_start


def arc_pts(a, b, c, step=1.0):
    """Дуга через три точки a -> b -> c (как MoveC) -- точки не реже step мм, для сравнения с фигурой."""
    (ax, ay), (bx, by), (cx, cy) = a, b, c
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    ta, tb, tc = (math.atan2(y - uy, x - ux) for x, y in (a, b, c))
    ccw = (tb - ta) % (2 * math.pi) < (tc - ta) % (2 * math.pi)      # b лежит на пути от a к c против часовой
    sweep = (tc - ta) % (2 * math.pi) if ccw else -((ta - tc) % (2 * math.pi))
    n = max(4, int(math.ceil(abs(sweep) * r / step)))
    return [(ux + r * math.cos(ta + sweep * k / n), uy + r * math.sin(ta + sweep * k / n)) for k in range(1, n + 1)]


def lines(xy):
    """Ломаная -> команды MoveL на каждую вершину после первой."""
    return [dict(kind="L", to=q) for q in xy[1:]]


def run_queue(title, items, radius, events=()):
    """Команды MoveL / MoveC в ОЧЕРЕДИ контроллера: шлём, пока принимает, остальное подкладываем по ходу.
    items: [dict(kind="L", to=(x, y)) | dict(kind="C", via=(x, y), to=(x, y))] от текущей позы.
    Показывает: сколько команд контроллер держит наперёд, есть ли остановки, точность, пауза / СТОП."""
    code, txt = fsm()
    if code != STANDBY:
        print(f"робот не готов: состояние {code} {txt}")
        return
    p0, j0 = pose(), joints()
    n = len(items)
    fig, cur = [(0.0, 0.0)], (0.0, 0.0)
    for it in items:
        fig += arc_pts(cur, it["via"], it["to"]) if it["kind"] == "C" else [tuple(it["to"])]
        cur = tuple(it["to"])
    L = length(fig)
    kinds = "".join(it["kind"] for it in items)
    print(f"\n=== {title}: {n} команд ({kinds.count('L')} MoveL, {kinds.count('C')} MoveC), путь {L:.0f} мм, "
          f"radius {radius} мм, vel {P['vel']} acc {P['acc']} ===")
    if input("  Enter -- ПОЕХАЛИ (рука на аварийной кнопке), n -- отмена: ").strip().lower() == "n":
        return

    def full(q):
        return [p0[0] + q[0], p0[1] + q[1], p0[2], *p0[3:6]]

    t0 = time.monotonic()
    log, todo, t_start, still = [], sorted(events, key=lambda e: e[0]), None, None
    k, prev, rej, first_rej, ahead, stopped, rej_since = 0, (0.0, 0.0), 0, None, 0, None, None
    try:
        while True:
            now = time.monotonic() - t0
            # 1) подложить команды, пока контроллер их принимает
            while k < n and stopped is None:
                it = items[k]
                r = radius if k < n - 1 else 0.0              # последняя -- с остановкой
                if it["kind"] == "L":
                    ret = cps.HRIF_MoveL(BOX, RBT, full(it["to"]), j0, TCP, UCS, P["vel"], P["acc"], r,
                                         0, 0, 0, str(k + 1))
                else:   # fixedPosure (P['cfix'], 0 = фиксированная ориентация), 1 = дуга
                    ret = cps.HRIF_MoveC(BOX, RBT, full(prev), full(it["via"]), full(it["to"]), int(P["cfix"]), 1, 0,
                                         P["vel"] * P["cvel"], P["acc"], r, TCP, UCS, str(k + 1))
                if ret != 0:
                    rej += 1
                    if first_rej is None:
                        err = []
                        cps.HRIF_GetErrorCodeStr(BOX, ret, err)
                        first_rej = (k + 1, ret, err[0] if err else "", round(now, 2))
                        print(f"  [{now:6.2f} с] команда {k + 1} не принята: код {ret} {first_rej[2]} "
                              f"-- буду подкладывать по ходу")
                    rej_since = rej_since if rej_since is not None else now
                    break
                rej_since = None
                prev = tuple(it["to"])
                k += 1
            # 2) где рука
            r_id = call(cps.HRIF_ReadCurWaypointID, BOX, RBT, what="ReadCurWaypointID")
            try:
                cid = int(float(r_id[0]))
            except (ValueError, IndexError):
                cid = -1
            ahead = max(ahead, k - max(cid, 0))
            code, _ = fsm()
            p = pose()
            frac = max(cid, 0) / n
            log.append(dict(t=round(now, 3), frac=frac, idx=cid, sent=k, fsm=code, pose=[round(v, 3) for v in p]))
            if t_start is None and (math.dist(p[:3], p0[:3]) > 0.2 or cid >= 2):
                t_start = now
            while todo and frac >= todo[0][0] and stopped is None:
                _, fn, what = todo.pop(0)
                print(f"  [{now:6.2f} с, команда {cid}/{n}] {what}")
                fn()
                log.append(dict(t=round(time.monotonic() - t0, 3), event=what))
                if fn is stop:
                    stopped = (time.monotonic() - t0, pose())
            # 3) конец
            still = (still if still is not None else now) if code == STANDBY else None
            if stopped is not None:
                if time.monotonic() - t0 - stopped[0] > 3.0:          # 3 с после СТОП: поехала ли дальше?
                    q = pose()
                    print(f"     после СТОП за 3 с рука сдвинулась на {math.dist(stopped[1][:3], q[:3]):.2f} мм "
                          f"(0 -- очередь очищена), состояние {fsm()}")
                    break
            elif k >= n and still is not None and now - still >= 0.4 and t_start is not None:
                break
            if stopped is None and rej_since is not None and now - rej_since > 30:
                print("  команды не принимаются 30 с -- СТОП")
                cps.HRIF_GrpStop(BOX, RBT)
                break
            if stopped is None and k < n and still is not None and now - still >= 1.0 and rej_since is not None:
                print(f"  рука стоит, а команда {k + 1} всё не принимается (код {first_rej[1] if first_rej else '?'})"
                      " -- это не переполнение очереди, СТОП")
                cps.HRIF_GrpStop(BOX, RBT)
                break
            if now > L / P["vel"] * 4 + 180:
                print("  слишком долго -- СТОП")
                cps.HRIF_GrpStop(BOX, RBT)
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        cps.HRIF_GrpStop(BOX, RBT)
        print("  Ctrl+C -- СТОП")
    print(f"  очередь: отправлено {k} из {n}; наперёд контроллер держал до {ahead} команд; "
          + (f"первый отказ на команде {first_rej[0]} (код {first_rej[1]} {first_rej[2]}), отказов всего {rej}"
             if first_rej else "отказов не было -- все команды приняты"))
    report(title, fig, p0, radius, log, t_start, 0.0, 0.0, [("queue", dict(n=n, sent=k, ahead=ahead,
                                                                             first_reject=first_rej, rejects=rej))])


def run_pieces(title, pieces):
    """Куски по очереди: ("L", (x, y)) -- MoveL с остановкой в конце (острый угол), ("P", [(x, y), ...]) --
    плавный участок одним MovePathL (первая точка -- где рука будет к его началу). Пути MovePathL
    считаются ЗАРАНЕЕ, до старта, чтобы на стыках не ждать расчёта. Показывает точность и сколько рука
    стоит на каждом стыке."""
    code, txt = fsm()
    if code != STANDBY:
        print(f"робот не готов: состояние {code} {txt}")
        return
    p0, j0 = pose(), joints()
    fig = [(0.0, 0.0)]
    for kind, arg in pieces:
        fig += [tuple(arg)] if kind == "L" else [tuple(q) for q in arg[1:]]
    L = length(fig)
    print(f"\n=== {title}: {len(pieces)} кусков ({''.join(k for k, _ in pieces)}), путь {L:.0f} мм, "
          f"vel {P['vel']} acc {P['acc']} jerk {P['jerk']} ===")

    def full(q):
        return [p0[0] + q[0], p0[1] + q[1], p0[2], *p0[3:6]]

    names = {}
    for i, (kind, arg) in enumerate(pieces):          # заранее посчитать все MovePathL
        if kind != "P":
            continue
        nm = f"rs_p{i}"
        do(cps.HRIF_InitPath, BOX, RBT, 1, nm, 1.0, P["rmin"], P["vel"], P["acc"], P["jerk"], UCS, TCP,
           what="InitPath")
        try:
            do(cps.HRIF_SetPathRefJoints, BOX, RBT, nm, j0, what="SetPathRefJoints")
        except RuntimeError as e:
            print("  (SetPathRefJoints не принят:", e, ")")
        flat = [round(v, 4) for q in arg for v in full(q)]
        for k in range(0, len(flat), 6 * 300):
            do(cps.HRIF_PushPathPoints, BOX, RBT, nm, flat[k:k + 6 * 300], what="PushPathPoints")
        do(cps.HRIF_EndPushPathPoints, BOX, RBT, nm, what="EndPushPathPoints")
        names[i] = nm
    t_calc0 = time.monotonic()
    for i, nm in names.items():
        while True:
            r = call(cps.HRIF_ReadPathState, BOX, RBT, nm, what="ReadPathState")
            sl, el = (int(float(v)) for v in (list(r) + [0, 0, 0, 0])[2:4])
            if sl in (3, 4) and time.monotonic() - t_calc0 > 0.5:
                break
            if sl == 5:
                print(f"  ОШИБКА расчёта куска {i + 1} (L=5), код {el} -- не еду")
                for n2 in names.values():
                    cleanup(n2)
                return
            if time.monotonic() - t_calc0 > 120:
                print("  расчёт дольше 2 минут -- бросаю")
                for n2 in names.values():
                    cleanup(n2)
                return
            time.sleep(0.2)
    print(f"  пути посчитаны за {time.monotonic() - t_calc0:.1f} с")
    if input("  Enter -- ПОЕХАЛИ (рука на аварийной кнопке), n -- отмена: ").strip().lower() == "n":
        for n2 in names.values():
            cleanup(n2)
        return
    t0 = time.monotonic()
    log, t_start, gaps = [], None, []
    try:
        for i, (kind, arg) in enumerate(pieces):
            t_cmd = time.monotonic() - t0
            if kind == "L":
                n = cps.HRIF_MoveL(BOX, RBT, full(arg), j0, TCP, UCS, P["vel"], P["acc"], 0.0, 0, 0, 0, str(i + 1))
                if n != 0:
                    raise RuntimeError(f"MoveL куска {i + 1}: код {n}")
            else:
                do(cps.HRIF_MovePathL, BOX, RBT, names[i], what="MovePathL")
            started, still, t_move = False, None, None
            while True:                                   # ждать, пока кусок пройдёт и рука встанет
                now = time.monotonic() - t0
                code, _ = fsm()
                p = pose()
                log.append(dict(t=round(now, 3), frac=(i + 1) / len(pieces), idx=i + 1, fsm=code,
                                pose=[round(v, 3) for v in p]))
                if code != STANDBY:
                    started = True
                    t_move = t_move if t_move is not None else now
                if t_start is None and math.dist(p[:3], p0[:3]) > 0.2:
                    t_start = now
                still = (still if still is not None else now) if code == STANDBY else None
                if started and still is not None and now - still >= 0.3:
                    break
                if not started and now - t_cmd > 15:
                    raise RuntimeError(f"кусок {i + 1} не тронулся за 15 с")
                if now > L / P["vel"] * 4 + 90:
                    raise RuntimeError("слишком долго")
                time.sleep(0.04)
            gaps.append((i + 1, kind, round(t_move - t_cmd, 2) if t_move is not None else None))
    except KeyboardInterrupt:
        cps.HRIF_GrpStop(BOX, RBT)
        print("  Ctrl+C -- СТОП")
    except RuntimeError as e:
        cps.HRIF_GrpStop(BOX, RBT)
        print("  ОШИБКА:", e, "-- СТОП")
    print("  от команды до начала движения:", ", ".join(f"кусок {k} ({kd}) {g} с" for k, kd, g in gaps))
    report(title, fig, p0, 0.0, log, t_start, 0.0, 0.0, [("pieces", gaps)])
    for n2 in names.values():
        cleanup(n2)


def report(title, xy, p0, radius, log, t_start, t_push, t_calc, seen):
    mv = [e for e in log if "pose" in e]
    if len(mv) < 3:
        print("  мало данных")
        return
    t = np.array([e["t"] for e in mv])
    xyz = np.array([e["pose"][:3] for e in mv])
    v = np.r_[0, np.linalg.norm(np.diff(xyz, axis=0), axis=1) / np.maximum(np.diff(t), 1e-3)]
    moved = [i for i in range(len(mv)) if math.dist(xyz[i], p0[:3]) > 0.2]
    t_end = mv[moved[-1]]["t"] if moved else 0
    dur = t_end - (t_start or 0)
    L = length(xy)
    # отклонение от заданной ломаной (в плоскости XY) -- грубо: опрос ~10-20 раз в секунду по сети
    poly = np.array(xy, float)
    rel = xyz[:, :2] - np.array(p0[:2])
    dev = []
    for q in rel[moved] if moved else []:
        a, b = poly[:-1], poly[1:]
        ab = b - a
        u = np.clip(((q - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-9), 0, 1)
        dev.append(float(np.min(np.linalg.norm(a + ab * u[:, None] - q, axis=1))))
    # углы фигуры (поворот больше 30°) -- отклонение у углов (ближе 10 мм) и на сторонах отдельно
    corners = []
    for k in range(1, len(poly) - 1):
        a, b = poly[k] - poly[k - 1], poly[k + 1] - poly[k]
        na, nb = np.linalg.norm(a), np.linalg.norm(b)
        if na > 1e-9 and nb > 1e-9 and np.dot(a, b) / na / nb < math.cos(math.radians(30)):
            corners.append(poly[k])
    near = [min((np.linalg.norm(q - c) for c in corners), default=1e9) < 10 for q in (rel[moved] if moved else [])]
    mid = [i for i in moved if 0.05 < mv[i]["frac"] < 0.95]
    slow = sum(1 for i in mid if v[i] < 0.2 * P["vel"])
    print(f"\n  ИТОГ «{title}»: движение {dur:.1f} с (при постоянной {P['vel']} мм/с было бы {L / P['vel']:.1f} с)")
    print(f"  скорость: средняя {L / max(dur, 1e-3):.1f}, макс {v.max():.1f} мм/с; "
          f"замеров почти стоя в середине пути: {slow} из {len(mid)}")
    if dev:
        print(f"  отклонение от заданной фигуры: среднее {np.mean(dev):.2f}, макс {np.max(dev):.2f} мм"
)
        dc = [d for d, n in zip(dev, near) if n]
        ds = [d for d, n in zip(dev, near) if not n]
        if corners:
            print(f"    у углов (ближе 10 мм, {len(corners)} шт.): среднее {np.mean(dc) if dc else 0:.2f}, "
                  f"макс {max(dc, default=0):.2f} мм;  на сторонах: среднее {np.mean(ds) if ds else 0:.2f}, "
                  f"макс {max(ds, default=0):.2f} мм")
        far = int(np.argmax(dev))
        q = rel[moved][far]
        print(f"    дальше всего от фигуры в точке X {q[0]:.1f} Y {q[1]:.1f} (от начала)")
    print(f"  ReadTrackProcess: последнее {mv[-1]['frac']:.4f}, индекс {mv[-1]['idx']}; "
          f"конец в Z {xyz[-1][2] - p0[2]:+.2f} мм от начала")
    os.makedirs(OUT, exist_ok=True)
    fn = os.path.join(OUT, "path_try_" + time.strftime("%Y%m%d_%H%M%S") + ".json")
    with open(fn, "w", encoding="utf-8") as f:
        json.dump(dict(title=title, params=P, radius=radius, start=p0, figure=xy, states=seen, push_s=t_push,
                       calc_s=t_calc, log=log), f, ensure_ascii=False)
    print("  журнал:", os.path.relpath(fn, ROOT))


def cleanup(name):
    try:
        do(cps.HRIF_DelPath, BOX, RBT, name, what="DelPath")
    except RuntimeError as e:
        print("  (путь не удалён:", e, ")")


def override(x):
    return lambda: do(cps.HRIF_SetMovePathOverride, BOX, RBT, x, what="SetMovePathOverride")


def pause_continue():
    do(cps.HRIF_GrpInterrupt, BOX, RBT, what="GrpInterrupt")
    t = time.monotonic()
    p = pose()
    time.sleep(2.0)
    q = pose()
    print(f"     пауза: за 2 с сдвинулась на {math.dist(p[:3], q[:3]):.2f} мм, состояние {fsm()}")
    do(cps.HRIF_GrpContinue, BOX, RBT, what="GrpContinue")
    print(f"     продолжить через {time.monotonic() - t:.1f} с")


def stop():
    cps.HRIF_GrpStop(BOX, RBT)


# окружность R25 с центром (25, 0) двумя дугами; «стадион» 25 x 25 с полукругами R12.5 по бокам
STADIUM_CIRCLE = [dict(kind="C", via=(25, 25), to=(50, 0)), dict(kind="C", via=(25, -25), to=(0, 0))]
STADIUM_PTS = (dense([(0, 0), (25, 0)]) + arc_pts((25, 0), (37.5, 12.5), (25, 25))
               + dense([(25, 25), (0, 25)])[1:] + arc_pts((0, 25), (-12.5, 12.5), (0, 0)))
STADIUM = [dict(kind="L", to=(25, 0)), dict(kind="C", via=(37.5, 12.5), to=(25, 25)),
           dict(kind="L", to=(0, 25)), dict(kind="C", via=(-12.5, 12.5), to=(0, 0))]

MENU = [
    ("квадрат 50 мм, radius минимальный (углы почти точно)", lambda: run("квадрат r=0", square(), 0.0)),
    ("квадрат 50 мм, radius 2 мм (углы скруглены)", lambda: run("квадрат r=2", square(), 2.0)),
    ("окружность R25 из отрезков по 1 мм", lambda: run("окружность", circle(), 0.0)),
    ("квадрат только по 5 точкам в углах (стороны не дроблёные)",
     lambda: run("квадрат 5 точек", [(0, 0), (50, 0), (50, 50), (0, 50), (0, 0)], 0.0)),
    ("окружность, скорость на ходу: 30 % на 30 %, 100 % на 60 %",
     lambda: run("окружность override", circle(), 0.0, [(0.3, override(0.3), "override 30 %"),
                                                          (0.6, override(1.0), "override 100 %")])),
    ("окружность, пауза на 40 % (GrpInterrupt), 2 с, продолжить (GrpContinue)",
     lambda: run("окружность пауза", circle(), 0.0, [(0.4, pause_continue, "пауза")])),
    ("окружность, СТОП на 50 % (GrpStop)", lambda: run("окружность стоп", circle(), 0.0, [(0.5, stop, "СТОП")])),
    ("прямая 50 мм по X одним путём (точки через 1 мм)", lambda: run("прямая", dense([(0, 0), (50, 0)]), 0.0)),
    ("квадрат: 4 MoveL подряд без ожидания, radius 1 мм (вариант 2)",
     lambda: run_queue("квадрат MoveL r=1", lines([(0, 0), (50, 0), (50, 50), (0, 50), (0, 0)]), 1.0)),
    ("окружность R25 из 158 MoveL подряд (отрезки 1 мм), radius 0.3 мм",
     lambda: run_queue("окружность MoveL", lines(circle()), 0.3)),
    ("окружность R25 из двух дуг MoveC, radius 0.3 мм",
     lambda: run_queue("окружность MoveC", STADIUM_CIRCLE, 0.3)),
    ("«стадион»: прямая + дуга MoveC + прямая + дуга (стыки прямая-дуга), radius 0.5 мм",
     lambda: run_queue("стадион MoveL+MoveC", STADIUM, 0.5)),
    ("окружность из MoveL, пауза на 40 % (GrpInterrupt), 2 с, продолжить",
     lambda: run_queue("окружность MoveL пауза", lines(circle()), 0.3, [(0.4, pause_continue, "пауза")])),
    ("окружность из MoveL, СТОП на 50 % -- очищается ли очередь",
     lambda: run_queue("окружность MoveL стоп", lines(circle()), 0.3, [(0.5, stop, "СТОП")])),
    ("«стадион» одним MovePathL: прямые + дуги по касательной, острых углов нет",
     lambda: run("стадион MovePathL", STADIUM_PTS, 0.0)),
    ("«D»: прямая MoveL (стоп в углу) + полукруг MovePathL (стоп в углу) -- схема для острых углов",
     lambda: run_pieces("D: MoveL + MovePathL", [("L", (50, 0)), ("P", [(50, 0)] + arc_pts((50, 0), (25, 25), (0, 0)))])),
]


def main():
    n = cps.HRIF_Connect(BOX, HOST, 10003)
    try:
        ok = n == 0 and cps.HRIF_IsConnected(BOX) and len(call(cps.HRIF_ReadCurFSM, BOX, RBT, what="ReadCurFSM")) > 0
    except Exception:            # noqa: BLE001 -- the SDK throws all sorts on a dead socket
        ok = False
    if not ok:
        print(f"\nНЕТ СВЯЗИ с контроллером {HOST}:10003 (connect={n}). Сервер Rawshan закрыт? ping {HOST}? "
              "На маке sudo ~/rawshan-nat.sh.")
        cps.HRIF_DisConnect(BOX)
        return
    print("связь есть. Состояние:", fsm(), "\nпоза:", fmt(pose()), "\nсуставы:", fmt(joints()))
    print("Фигуры от текущей позы: X -15..+50, Y -25..+50 мм, Z тот же. Проверьте, что там свободно.")
    try:
        while True:
            print()
            for i, (t, _) in enumerate(MENU, 1):
                print(f"{i} -- {t}")
            print(f"p -- параметры (сейчас vel {P['vel']} мм/с, acc {P['acc']}, jerk {P['jerk']}, "
                  f"radius вместо 0: {P['rmin']} мм, MoveC: cfix {P['cfix']} cvel x{P['cvel']})   0 -- выход")
            c = input("> ").strip()
            if c == "0":
                break
            if c.lower() in ("p", "р"):
                for k in ("vel", "acc", "jerk", "rmin", "cfix", "cvel"):
                    s = input(f"  {k} [{P[k]}]: ").strip()
                    if s:
                        P[k] = float(s)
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
