"""Фрезеровка ПОТОКОМ (ServoEsJ контроллера): путь программы -> позы через равное время -> суставы.

Зачем (2026-12-04): очередь MoveL на G-code из CAM -- тысячи отрезков по 0,05--0,2 мм; на каждом стыке
контроллер почти останавливается (скругление -- не больше 0,4 длины отрезка), и отрезок 0,2 мм при 2500 мм/с²
занимает не меньше ~18 мс, какую подачу ни ставь: рука всё время разгоняется и тормозит. В потоке скорость
по пути считаем мы сами, заранее, и отдаём контроллеру суставы через каждые DT_S -- он ведёт руку точно по
времени, длина отрезков G-code на скорость не влияет. Проба Макса -- experiments/milling/servo_try.py.

Как считается путь (как у Grbl / LinuxCNC):
  * вершины = точки программы (дуги G2/G3 -- хордами со стрелой ARC_TOL_MM), рука проходит ЧЕРЕЗ каждую --
    углы не срезаются (в отличие от скругления MoveL);
  * скорость в вершине -- не больше подачи соседних отрезков и такая, чтобы на изломе рука ушла от угла не
    дальше JUNCTION_MM при ускорении acc (junction deviation); на прямой -- без ограничения;
  * разгон / торможение -- не больше acc (проход назад и вперёд по вершинам), в начале и в конце -- 0;
  * затем трапеция скорости на каждом отрезке и точки через DT_S по времени.
Остановки (M3 / M0 -- просьба оператору) делят путь на куски; каждый кусок -- свой запуск ServoEsJ.
"""
import math

import numpy as np

DT_S = 0.01             # dServoTime: точка суставов каждые 10 мс
LOOKAHEAD_S = 0.05      # dLookaheadTime
JUNCTION_MM = 0.01      # на изломе рука отходит от угла не дальше этого (точность -- важна)
ARC_TOL_MM = 0.005      # стрела хорды дуги
MIN_SEG_MM = 1e-4       # отрезки короче -- одна точка
BATCH = 25              # точек за один PushServoEsJ. SDK пишет «до 500», но 200 точек (~11 КБ одной строкой)
                        # контроллер не принял: 20007 «Command format error» (2026-12-14). На 20007 пачка
                        # уменьшается вдвое (machine._servo_tick), до 1 точки
PREFILL_S = 1.0         # перед стартом куска суставы посчитаны на столько вперёд ...
AHEAD_S = 2.0           # ... а дальше -- держатся на столько впереди отданного
IK_BUDGET_S = 0.04      # расчётов суставов за такт -- не дольше
READ_EVERY_S = 0.025    # ReadServoEsJState -- не чаще раза в 20 мс (SDK)
JUMP_FRAC = 0.9         # сустав между соседними точками быстрее этой доли своей макс. скорости -- стоп
JUMP_DEFAULT_DEG_S = 90.0


def _arc(a, via, b, tol=ARC_TOL_MM):
    """Точки дуги через a, via, b (мм), без a, с b. Почти прямая -- [b]."""
    a, via, b = (np.asarray(x, float) for x in (a, via, b))
    u, v = via - a, b - a
    w = np.cross(u, v)
    ww = float(w @ w)
    if ww < 1e-12:
        return [b]
    c = a + (np.cross(w, u) * float(v @ v) + np.cross(v, w) * float(u @ u)) / (2.0 * ww)
    r = float(np.linalg.norm(a - c))
    n = w / math.sqrt(ww)
    e1 = (a - c) / r
    e2 = np.cross(n, e1)

    def ang(p):
        d = p - c
        t = math.atan2(float(d @ e2), float(d @ e1))
        return t if t >= 0 else t + 2 * math.pi
    tb = ang(b) or 2 * math.pi                       # полная окружность: b == a
    step = 2 * math.acos(max(-1.0, 1 - tol / r)) if r > tol else math.pi / 8
    k = max(2, int(math.ceil(tb / max(step, 1e-3))))
    out = [c + r * (math.cos(t) * e1 + math.sin(t) * e2) for t in np.linspace(0, tb, k + 1)[1:]]
    out[-1] = b
    return out


def polyline(cmds, start_pose):
    """cmds (stream.build) -> вершины: P (N, 3) мм, rpy (N, 3), feed (N-1,) мм/с отрезка, cmd (N,) индекс команды,
    к которой вершина относится (0 -- старт)."""
    P, R, F, K = [np.asarray(start_pose[:3], float)], [np.asarray(start_pose[3:6], float)], [], [0]
    for k, c in enumerate(cmds):
        to = np.asarray(c["to"], float)
        pts = _arc(P[-1], np.asarray(c["via"][:3], float), to[:3]) if c["kind"] == "C" else [to[:3]]
        for p in pts:
            if np.linalg.norm(p - P[-1]) < MIN_SEG_MM:
                K[-1] = k
                continue
            P.append(np.asarray(p, float))
            R.append(R[-1] + (to[3:6] - R[-1] + 180.0) % 360.0 - 180.0)   # углы -- ближе к предыдущим: 179.9
                                                                          # -> -179.9 не крутит кисть на 360°
            F.append(float(c["speed"]))
            K.append(k)
    return np.array(P), np.array(R), np.array(F), np.array(K)


def speeds(P, feed, acc, stops=(), junction=JUNCTION_MM):
    """Скорость в каждой вершине (мм/с): излом, подача, разгон; 0 -- в начале, конце и вершинах stops."""
    n = len(P)
    v = np.zeros(n)
    if n < 2:
        return v
    d = np.diff(P, axis=0)
    L = np.linalg.norm(d, axis=1)
    u = d / L[:, None]
    for i in range(1, n - 1):
        cos = -float(u[i - 1] @ u[i])                  # угол между направлениями: -1 -- прямо, +1 -- назад
        vmax = min(feed[i - 1], feed[i])
        if cos > 0.999999:
            v[i] = 0.0
        elif cos < -0.999999:
            v[i] = vmax
        else:
            s = math.sqrt(0.5 * (1.0 - cos))
            v[i] = min(vmax, math.sqrt(acc * junction * s / (1.0 - s)))
    for i in stops:
        v[i] = 0.0
    for i in range(n - 2, -1, -1):                     # назад: успеть затормозить
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * acc * L[i]))
    for i in range(1, n):                              # вперёд: успеть разогнаться
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * acc * L[i - 1]))
    return v


def sample(P, v, feed, acc, dt=DT_S):
    """Трапеция на каждом отрезке, точки через dt: -> (позиции (M, 3), отрезок каждой точки (M,), доля (M,),
    время, с). Последняя точка -- ровно конец."""
    d = np.diff(P, axis=0)
    L = np.linalg.norm(d, axis=1)
    v0, v1 = v[:-1], v[1:]
    vp = np.minimum(feed, np.sqrt(np.maximum((2 * acc * L + v0 ** 2 + v1 ** 2) / 2, 0)))
    vp = np.maximum(vp, np.maximum(v0, v1))
    ta, tdn = (vp - v0) / acc, (vp - v1) / acc
    da, dd = (vp ** 2 - v0 ** 2) / (2 * acc), (vp ** 2 - v1 ** 2) / (2 * acc)
    dc = np.maximum(L - da - dd, 0.0)
    tc = np.where(vp > 1e-9, dc / np.maximum(vp, 1e-9), 0.0)
    T = ta + tc + tdn
    cum = np.r_[0.0, np.cumsum(T)]
    total = float(cum[-1])
    t = np.r_[np.arange(0.0, total, dt), total]
    i = np.clip(np.searchsorted(cum, t, side="right") - 1, 0, len(L) - 1)
    tau = t - cum[i]
    s = np.where(tau < ta[i], v0[i] * tau + 0.5 * acc * tau ** 2,
                 np.where(tau < ta[i] + tc[i], da[i] + vp[i] * (tau - ta[i]),
                          da[i] + dc[i] + vp[i] * (tau - ta[i] - tc[i]) - 0.5 * acc * (tau - ta[i] - tc[i]) ** 2))
    f = np.clip(s / np.maximum(L[i], 1e-12), 0.0, 1.0)
    pos = P[i] + d[i] * f[:, None]
    return pos, i, f, total


def chunks(cmds, pauses, start_pose, acc, pct=100.0, dt=DT_S):
    """Весь запуск -> куски между остановками: [dict(poses (M, 6) фланца, cmd (M,) индекс команды каждой точки,
    seconds, pause_k -- индекс команды, перед которой этот кусок начинается с просьбы (или None))]."""
    P, R, F, K = polyline(cmds, start_pose)
    if len(P) < 2:
        return []
    F = F * max(1.0, min(100.0, float(pct))) / 100.0
    # G4 (dwell_s на команде): рука стоит в точке, с которой эта команда начинается. Для потока это
    # отдельный кусок из одинаковых точек -- суставы держатся на месте, ServoEsJ не прерывается.
    dwell_at, dwell_cmd = {}, {}
    for k, c in enumerate(cmds):
        sec = float(c.get("dwell_s") or 0.0)
        if sec <= 0:
            continue
        before = np.flatnonzero(K < k)
        i = int(before[-1]) if len(before) else 0          # the very first command: hold at the start
        dwell_at[i] = dwell_at.get(i, 0.0) + sec
        dwell_cmd[i] = k
    # вершина, где начинается команда с паузой: последняя вершина предыдущей команды
    cut = sorted({int(np.flatnonzero(K < k)[-1]) for k in pauses if k > 0 and (K < k).any() and (K >= k).any()}
                 | {i for i in dwell_at if 0 < i < len(P) - 1})
    # Each approach leg must end at rest. The machine verifies its endpoint before the next chunk.
    cut = sorted(set(cut) | {int(np.flatnonzero(K == i)[-1]) for i, c in enumerate(cmds)
                             if c.get("approach") and (K == i).any()})
    bounds = [0] + [c for c in cut if 0 < c < len(P) - 1] + [len(P) - 1]
    out = []
    for a, b in zip(bounds, bounds[1:]):
        if b <= a:
            continue
        p, f = P[a:b + 1], F[a:b]
        v = speeds(p, f, acc)
        pos, seg, frac, total = sample(p, v, f, acc, dt)
        r = R[a:b + 1]
        rpy = r[seg] + (r[np.minimum(seg + 1, len(r) - 1)] - r[seg]) * frac[:, None]
        k_next = K[a + 1] if a + 1 < len(K) else K[a]
        out.append(dict(poses=np.hstack([pos, rpy]), cmd=K[a:b + 1][np.minimum(seg + 1, len(p) - 1)],
                        seconds=total, pause_k=int(k_next) if int(k_next) in pauses else None, start=a))
    # кусок-пауза ставится перед своим куском; просьба оператору (M3 / M0) на той же точке -- до паузы,
    # иначе шпиндель включался бы уже после неё
    final = []
    for ch in out:
        a = ch.pop("start")
        sec = dwell_at.get(a)
        if sec:
            n = max(1, int(round(sec / dt)))
            hold = np.hstack([np.repeat(P[a][None, :], n, axis=0), np.repeat(R[a][None, :], n, axis=0)])
            pause_k = ch["pause_k"]
            ch["pause_k"] = None
            final.append(dict(poses=hold, cmd=np.full(n, dwell_cmd.get(a, K[a])), seconds=n * dt,
                              pause_k=pause_k))
        final.append(ch)
    return final


def jump_limits(vmax):
    """Предел скорости суставов между соседними точками, град/с."""
    if vmax:
        return np.asarray(vmax, float) * JUMP_FRAC
    return np.full(6, JUMP_DEFAULT_DEG_S)
