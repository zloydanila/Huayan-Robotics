"""Фрезеровка: программа G-code -> очередь команд контроллера (MoveL / MoveC), как стойка ЧПУ:
G0 / G1 -> MoveL (прямая), G2 / G3 -> MoveC (дуга через три точки), стыки скругляются радиусом.

Почему так (пробы на роботе 2026-12-03, experiments/milling/path_try.py, PROJECT_LOG.md):
  * MoveL по одной с ожиданием остановки -- рука встаёт в каждой точке (square_circle.nc: 118 с вместо ~35);
  * MoveL подряд на дуге из отрезков 1 мм -- скорость пульсирует 2-10 мм/с, рука дёргается;
  * MovePathL -- плавно, но вписывает свою кривую без допуска: квадрат +-3..12 мм, прямую не считает;
  * MoveL + MoveC в очереди, acc 1000: окружность 7,9 с (идеал 7,9), «стадион» 6,6 с (6,4), 0,03-0,14 мм.

Подряд идущие G1, лежащие на одной прямой в пределах MERGE_TOL_MM (CAM-рельеф: тысячи отрезков по
0,02-0,5 мм), сливаются в одну MoveL: на каждом стыке рука сбрасывает скорость, а длинный ход она проходит
на полной подаче. Через M3 / M0 и смену скорости не сливается.

Винтовая дуга (G2/G3 со сменой третьей оси) -- MoveL по её точкам (MoveC плоский). Дуга больше ~170°
(и полный круг) делится на части: три точки MoveC должны однозначно задавать дугу.
"""
import bisect
import math

import numpy as np

from rawshan.processes.milling import gcode as G
from rawshan.processes.milling import ucs as U
from rawshan.processes.milling.check import (
    RUN_RAPID_MM_S, approach, entry_rapid, flange_pose, minimum_z, require_frame, surface_points,
)
from rawshan.processes.milling.twist import CHORD_ERROR_MM

ACC_MM_S2 = 1000.0          # на 100 мм/с² рука дёргается на коротких отрезках (проба 2026-12-03)
BLEND_MM = 0.3              # скругление стыков; не больше 0,4 длины соседних команд
RUN_MAX_MM_S = 30.0         # подача не быстрее (первые прогоны)
ARC_MAX_DEG = 170.0         # одна MoveC -- не больше этого
HELIX_MM = 0.01             # дуга со сменой третьей оси больше этого -- винтовая, MoveL
HELIX_GAP_MM = 1.0          # шаг точек винтовой дуги
MERGE_TOL_MM = 0.05         # точки G1 ближе этого к прямой -- одна MoveL (TEST_RELIEF2: 32835 -> 15727 команд)
FAST_APPROACH_MM = 1.0      # врезание G1 сверху: до этой высоты над поверхностью -- на скорости холостого хода
MERGE_MAX_PTS = 200         # не больше стольких G1 в одной MoveL (перебор при слиянии -- квадратичный)


def _circle(a, b, c):
    """Центр и радиус окружности через три точки в пространстве (None, если почти на одной прямой)."""
    a, b, c = (np.asarray(v, float) for v in (a, b, c))
    ab, ac = b - a, c - a
    n = np.cross(ab, ac)
    nn = float(n @ n)
    if nn < 1e-12:
        return None, None
    centre = a + (np.cross(n, ab) * (ac @ ac) + np.cross(ac, n) * (ab @ ab)) / (2 * nn)
    return centre, float(np.linalg.norm(a - centre))


def _arc_pieces(pts):
    """Плоская дуга (ломаная по дуге) -> [(via, end, i0, i1)] частей не больше ARC_MAX_DEG, точки из pts."""
    n = len(pts) - 1
    mid = pts[n // 2]
    length = sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))
    if math.dist(pts[0], pts[-1]) < 1e-6:                    # полный круг: радиус по противоположной точке
        r = math.dist(pts[0], mid) / 2
    else:
        _c, r = _circle(pts[0], mid, pts[-1])
    sweep = math.degrees(length / r) if r else 0.0
    k = max(1, int(math.ceil(sweep / ARC_MAX_DEG - 1e-9)))
    k = min(k, max(1, n // 2))                               # на каждую часть нужно хотя бы 2 отрезка
    cuts = [round(i * n / k) for i in range(k + 1)]
    return [(pts[(i0 + i1) // 2], pts[i1], i0, i1) for i0, i1 in zip(cuts, cuts[1:])]


def build(prog, ucs, zero, rpy, tcp, current_tip, lift_mm=0.0, max_feed=RUN_MAX_MM_S, rapid=RUN_RAPID_MM_S,
          blend=BLEND_MM, merge_tol=MERGE_TOL_MM, zcorr=None, from_line=0, spindle_on=None):
    """-> (cmds, pauses).

    cmds: [dict(kind "L" | "C", to=поза фланца, via=поза фланца (C), speed мм/с, radius мм, line, length мм)]
      -- в базе, для TCP контроллера по умолчанию (нулевого): кончик = фланец + TCP учтён здесь.
      Сначала подход: вверх по Z UCS до безопасной высоты, над первой точкой, вниз (line 0).
    pauses: {индекс команды: текст} -- перед ней рука стоит и ждёт «Продолжить» (M3/M4 при резке, M0/M1).
    lift_mm поднимает всю программу по Z UCS (прогон в воздухе). max_feed -- подача не быстрее (мм/с), rapid --
    скорость холостых ходов и подхода (мм/с). blend -- скругление стыков (мм), merge_tol -- допуск слияния
    почти прямых G1 (мм, 0 -- не сливать). zcorr(x, y) -> мм: поправка Z поверхности в осях UCS (четвёртая
    точка UCS, twist.py), None -- без неё.
    from_line > 0 -- продолжить со строки (после СТОП): ходы раньше неё пропускаются, подход -- к началу хода
    этой строки, последний спуск -- на подаче (там может быть материал); spindle_on -- обороты (0 -- не заданы), если шпиндель
    был включён до этой строки: перед спуском пауза «включите шпиндель»."""
    moves = [m for m in prog.moves if m.line >= from_line] if from_line else list(prog.moves)
    events = [e for e in prog.events if e.line >= from_line] if from_line else list(prog.events)
    z0 = np.asarray(zero, float) + [0.0, 0.0, lift_mm]
    rpy = tuple(rpy)
    if lift_mm and moves and minimum_z(prog, zero, from_line) + lift_mm <= 0:
        raise RuntimeError("Прогон в воздухе задевает поверхность. Проверьте ноль и величину смещения")

    def corrected(p):
        if zcorr is None:
            return tuple(p)
        return (p[0], p[1], p[2] + zcorr(z0[0] + p[0], z0[1] + p[1]))

    def pose(p):  # already compensated, in program coordinates
        base = U.from_ucs(ucs, z0 + p)
        return tuple(round(v, 4) for v in flange_pose((*base, *rpy), tcp))

    curved = zcorr is not None and getattr(zcorr, "z4", None) != 0
    if curved:
        merge_tol = min(merge_tol, CHORD_ERROR_MM)
    cmds = []
    entry = entry_rapid(prog, from_line, zero=z0)
    # Material top in program Z (без подъёма прогона в воздухе: в воздухе разгон и врезание -- как при резке).
    clear_z = FAST_APPROACH_MM - float(zero[2])
    for m in moves:
        speed = rapid if m.kind == "rapid" else min(m.feed / 60.0, max_feed)
        raw = surface_points(m, z0, zcorr, initial=m is entry)
        pts = [corrected(p) for p in raw]
        if len(pts) < 2 or all(math.dist(pts[0], p) < 1e-6 for p in pts[1:]):
            continue
        # A warped circle is generally not a circle. Follow the parser's chord-toleranced
        # polyline, without helix decimation. Untwisted parts retain native controller arcs.
        helix = m.arc and not curved and _helical(pts)
        if m.arc and not curved and not helix and len(pts) >= 3:
            for via, end, i0, i1 in _arc_pieces(pts):
                seg = pts[i0:i1 + 1]
                cmds.append(dict(kind="C", via=pose(via), to=pose(end), speed=speed, line=m.line,
                                 length=sum(math.dist(p, q) for p, q in zip(seg, seg[1:])), prog=end))
            continue
        last, raw_last = pts[0], raw[0]
        for i, p in enumerate(pts[1:], 1):                   # G0 / G1 (2 точки) и винтовые дуги (по точкам)
            end = i == len(pts) - 1
            if math.dist(p, last) < 1e-6:
                continue
            if not end and helix and math.dist(p, last) < HELIX_GAP_MM:
                continue
            za, zb = raw_last[2], raw[i][2]
            if m.kind != "rapid" and speed < rapid and za > clear_z + 1e-6 and zb < za:
                # Врезание сверху (CAM: G0 Z5, затем G1 вниз на подаче врезания): воздух до FAST_APPROACH_MM над
                # поверхностью -- на холостом ходу, дальше -- на подаче программы.
                t = min(1.0, (za - max(zb, clear_z)) / (za - zb))
                q = tuple(a + (b - a) * t for a, b in zip(last, p))
                cmds.append(dict(kind="L", to=pose(q), speed=rapid, line=m.line, length=math.dist(last, q), prog=q,
                                 rapid=True, frm=last, fast=True))
                last = q
                if t >= 1.0 or math.dist(p, last) < 1e-6:
                    raw_last = raw[i]
                    continue
            cmds.append(dict(kind="L", to=pose(p), speed=speed, line=m.line, length=math.dist(last, p), prog=p, rapid=m.kind == "rapid",
                             frm=last))
            last, raw_last = p, raw[i]
    if merge_tol > 0:
        cmds = _merge_lines(cmds, [e.line for e in events], merge_tol)
    if not cmds:
        return [], {}
    pre = []
    prev = current_tip[:3]
    for label, q in approach(prog, ucs, z0, current_tip, zcorr, from_line):
        pre.append(dict(kind="L", to=tuple(round(v, 4) for v in flange_pose((*q, *rpy), tcp)),
                        speed=rapid, line=0, length=math.dist(q, prev), approach=label))
        prev = q
    if entry is not None and cmds[0]["kind"] == "L":
        cmds[0]["length"] = math.dist(flange_pose((*prev, *rpy), tcp)[:3], cmds[0]["to"][:3])
    descent = pre and pre[-1]["approach"] == "подвод"
    if descent:
        # Начальный G1 и продолжение со строки могут начинаться прямо в материале.
        cut = next((c["speed"] for c in cmds if not c.get("rapid")), rapid)
        pre[-1]["speed"] = min(rapid, cut)
    lines = [c["line"] for c in cmds]
    start_before_descent = descent and moves[0].kind != "rapid" and not lift_mm and any(
        e.kind == "spindle" and e.start and e.line <= lines[0] for e in events)
    cmds = pre + cmds
    # Событие относится к следующему ходу или ходу на той же строке.
    # Запрос M3/M4 и разгон G4 должны предшествовать первому спуску в материал.
    pauses = {}
    if from_line and spindle_on is not None and not lift_mm and pre:     # продолжение резки: шпиндель -- до спуска
        pauses[len(pre) - 1] = (f"продолжение со строки {from_line}: включите шпиндель ({G.rpm_text(spindle_on)}) "
                                "и нажмите «Продолжить» -- дальше спуск к месту остановки")
    terminal_prompt = False
    for e in events:
        k = len(pre) + bisect.bisect_left(lines, e.line)
        if k == len(pre) and start_before_descent:
            k -= 1
        if e.kind == "dwell" and e.value and e.value > 0:
            if k == len(cmds):
                if terminal_prompt:
                    raise RuntimeError(f"Строка {e.line}: G4 после заключительной M-команды без движения не поддерживается")
                cmds[-1]["post_dwell_s"] = cmds[-1].get("post_dwell_s", 0.0) + float(e.value)
            else:
                cmds[k]["dwell_s"] = cmds[k].get("dwell_s", 0.0) + float(e.value)
            continue
        text = None
        if e.kind == "spindle" and e.start and not lift_mm:     # any M3 / M4, also without S
            text = f"строка {e.line}: включите шпиндель ({G.rpm_text(e.value)}) и нажмите «Продолжить»"
        elif e.kind == "spindle" and not lift_mm:               # M5: the spindle is switched by hand, not by us
            text = f"строка {e.line}: выключите шпиндель и нажмите «Продолжить»"
        elif e.kind == "tool" and not lift_mm:                  # M6: the tool is changed by hand (QuickLink later)
            text = (f"строка {e.line}: смените инструмент на T{int(e.value)} "
                    "и нажмите «Продолжить»")
        elif e.kind == "pause":
            text = f"строка {e.line}: пауза в программе (M{e.value}) -- «Продолжить»"
        if text is None:
            continue
        if k == len(cmds):
            # В конце программы выключение шпинделя подсказывает machine._done_text.
            terminal_prompt = True
            continue
        if cmds[k].get("dwell_s"):
            # G4 до M5 (или M3) должна истечь ДО просьбы оператору.
            if not k or k in pauses:
                raise RuntimeError(f"Строка {e.line}: невозможно выполнить G4 перед M-командой "
                                   "без предшествующего движения. Проверьте порядок команд")
            cmds[k - 1]["post_dwell_s"] = cmds[k].pop("dwell_s")
        pauses[k] = (pauses[k] + " · " if k in pauses else "") + text
    # скругление стыков: 0 -- в конце, перед паузой, на очень коротких командах
    for i, c in enumerate(cmds):
        nxt = cmds[i + 1] if i + 1 < len(cmds) else None
        if c.get("approach") or c.get("post_dwell_s") or nxt is None or (i + 1) in pauses or nxt.get("dwell_s"):
            c["radius"] = 0.0
        else:
            c["radius"] = round(min(blend, 0.4 * c["length"], 0.4 * nxt["length"]), 3)
    return cmds, pauses


TARGET_TOL_MM = 0.5


def target_error(arm, to):
    """(мм, °) от фактической позы фланца до to; inf, если поза некорректна."""
    actual = arm.read_tcp_pose().as_tuple()
    if not np.isfinite(actual).all():
        return math.inf, math.inf
    return math.dist(actual[:3], to[:3]), U.axis_angle_deg(actual, to)


def verify_target(arm, cmd):
    """Do not cross the workpiece or descend until the previous waypoint is confirmed."""
    err, turn = target_error(arm, cmd["to"])
    if not err <= TARGET_TOL_MM or not turn <= 0.1:
        raise RuntimeError(f"Этап «{cmd['approach']}» не подтверждён ({err:.2f} мм, {turn:.2f}°). Переход отменён")


def verify_queue_position(s, arm, label="позиция очереди"):
    """A cleared controller queue also reports idle. Check its last accepted target."""
    require_frame(arm)
    if not arm.is_motion_done():
        raise RuntimeError("Контроллер не подтвердил остановку")
    cmd = s["cmds"][s["sent"] - 1] if s["sent"] else dict(to=s["start_pose"])
    verify_target(arm, dict(to=cmd["to"], approach=cmd.get("approach", label)))


def queue_ready(s, arm, idle, now):
    if idle and now - s["t_last"] >= 0.5:
        verify_queue_position(s, arm)
        s.pop("await_pose", None)
    elif s.get("await_pose"):
        return False
    if s["sent"]:
        return dwell_ready(s, s["cmds"][s["sent"] - 1], idle, s["sent"], now, field="post_dwell_s")
    return True


def dwell_ready(s, cmd, idle, sent0, now, field="dwell_s"):
    if not cmd.get(field):
        return True
    if not idle or s["sent"] != sent0 or now - s["t_last"] < 0.5:
        return False
    if s.get("dwell_until") is None:
        dwell = float(cmd[field])
        s.update(dwell_until=now + dwell, prompt=f"пауза {dwell:g} с (G4)")
        return False
    if now < s["dwell_until"]:
        return False
    s.update(dwell_until=None, prompt="")
    cmd.pop(field)
    return True


def _helical(pts):
    """Дуга, у которой точки не лежат в одной плоскости с её началом, серединой и концом -- винтовая."""
    if len(pts) < 4:
        return False
    a, b, c = (np.asarray(p, float) for p in (pts[0], pts[len(pts) // 2], pts[-1]))
    n = np.cross(b - a, c - a)
    if float(np.linalg.norm(n)) < 1e-9:                       # полный круг: начало = конец
        b2 = np.asarray(pts[len(pts) // 4], float)
        n = np.cross(b - a, b2 - a)
        if float(np.linalg.norm(n)) < 1e-9:
            return True
    n = n / np.linalg.norm(n)
    return max(abs(float((np.asarray(p, float) - a) @ n)) for p in pts) > HELIX_MM


def _seg_dist(p, a, b):
    """Расстояние от точки p до отрезка a-b (не до прямой: разворот «туда-обратно» по одной линии не сольётся)."""
    abx, aby, abz = b[0] - a[0], b[1] - a[1], b[2] - a[2]          # без numpy: зовётся сотни тысяч раз
    apx, apy, apz = p[0] - a[0], p[1] - a[1], p[2] - a[2]
    ab2 = abx * abx + aby * aby + abz * abz
    t = 0.0 if ab2 == 0 else max(0.0, min(1.0, (apx * abx + apy * aby + apz * abz) / ab2))
    dx, dy, dz = apx - t * abx, apy - t * aby, apz - t * abz
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _merge_lines(cmds, event_lines, tol=MERGE_TOL_MM, max_pts=MERGE_MAX_PTS):
    """Подряд идущие L с одной скоростью, все точки которых не дальше tol от отрезка «начало первой -- конец
    последней», -- одна L (конец, поза, строка -- от последней). Через строки событий (M3, M0) не сливает."""
    out, run = [], []

    def flush():
        if not run:
            return
        first, lastc = run[0], run[-1]
        c = dict(lastc)
        c["frm"] = first["frm"]
        c["line0"] = first.get("line0", first["line"])     # с какой строки начинается слитая команда
        c["length"] = math.dist(first["frm"], lastc["prog"])
        out.append(c)
        run.clear()

    for c in cmds:
        ok = (c["kind"] == "L" and bool(run) and c["speed"] == run[0]["speed"] and len(run) < max_pts
              and not c.get("rapid") and not run[0].get("rapid")
              and bisect.bisect_right(event_lines, run[-1]["line"]) == bisect.bisect_right(event_lines, c["line"]))
        if ok:
            a, b = run[0]["frm"], c["prog"]
            # Микроход туда и обратно может целиком укладываться в допуск.
            # Не заменяем разворот вырожденным отрезком или короткой прямой.
            dx, dy, dz = (b[i] - a[i] for i in range(3))
            last = 0.0
            for r in run:
                p = r["prog"]
                projection = (p[0] - a[0]) * dx + (p[1] - a[1]) * dy + (p[2] - a[2]) * dz
                if projection <= last or _seg_dist(p, a, b) > tol:
                    ok = False
                    break
                last = projection
            ok = ok and last < dx * dx + dy * dy + dz * dz
        if not ok:
            flush()
        if c["kind"] == "L":
            run.append(c)
        else:
            out.append(c)
    flush()
    return out
