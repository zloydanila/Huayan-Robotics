"""Фрезеровка ПОТОКОМ (ServoEsJ контроллера): путь программы -> позы через равное время -> суставы.

Зачем (2026-12-04): очередь MoveL на G-code из CAM -- тысячи отрезков по 0,05--0,2 мм; на каждом стыке
контроллер почти останавливается (скругление -- не больше 0,4 длины отрезка), и отрезок 0,2 мм при 2500 мм/с²
занимает не меньше ~18 мс, какую подачу ни ставь: рука всё время разгоняется и тормозит. В потоке скорость
по пути считаем мы сами, заранее, и отдаём контроллеру суставы через каждые DT_S -- он ведёт руку точно по
времени, длина отрезков G-code на скорость не влияет. Проба Макса -- experiments/milling/servo_try.py.

Как считается путь (как у Grbl / LinuxCNC):
  * расчётная ломаная проходит через вершины программы (дуги G2/G3 разбиты на хорды).
    Внутренняя вершина может оказаться между соседними отсчётами времени;
  * скорость в вершине ограничена подачей соседних отрезков, на изломе учитываются
    ускорение acc и параметр JUNCTION_MM (junction deviation);
  * разгон / торможение -- не больше acc (проход назад и вперёд по вершинам), в начале и в конце -- 0;
  * затем трапеция скорости на каждом отрезке и точки через DT_S по времени.
Остановки (M3 / M0 -- просьба оператору) делят путь на куски; каждый кусок -- свой запуск ServoEsJ.
"""
import math

import numpy as np

DT_S = 0.01             # dServoTime: точка суставов каждые 10 мс
LOOKAHEAD_S = 0.05      # dLookaheadTime
SMOOTH_S = 0.05         # сглаживание скорости (ограничение рывка): скользящее среднее по времени, с (2026-12-15:
                        # на 2500 мм/с² длинная рука тряслась на каждом изломе); рывок <= acc / SMOOTH_S
JUNCTION_MM = 0.01      # параметр расчёта скорости на изломе, без гарантии точности руки
ARC_TOL_MM = 0.005      # стрела хорды дуги
MIN_SEG_MM = 1e-4       # отрезки короче -- одна точка
BATCH = 25              # сокращаем только первый отклонённый пакет при доступных счётчиках контроллера
PREFILL_S = 1.0         # перед стартом куска суставы посчитаны на столько вперёд ...
AHEAD_S = 2.0           # ... а дальше -- держатся на столько впереди отданного
IK_BUDGET_S = 0.04      # расчётов суставов за такт -- не дольше
READ_EVERY_S = 0.025    # ReadServoEsJState -- не чаще раза в 20 мс (SDK)
JUMP_FRAC = 0.9         # сустав между соседними точками быстрее этой доли своей макс. скорости -- стоп
JUMP_DEFAULT_DEG_S = 90.0
MAX_SAMPLES = 4_000_000  # 224 МБ поз и индексов, около 11 часов при 100 Гц
SAMPLE_BLOCK = 65_536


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
                # Индекс относится к ходу, который привёл сюда. У следующей
                # команды могут быть те же координаты, но своя M3 или G4.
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


def _ticks(seconds, dt, available):
    if not math.isfinite(seconds) or seconds > available * dt:
        raise RuntimeError("Слишком много точек ServoEsJ. Проверьте подачу и G4 или разделите программу")
    return max(1, math.ceil(seconds / dt))


def sample(P, v, feed, acc, dt=DT_S, *, available=MAX_SAMPLES):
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
    # Равномерно растягиваем до целого числа тактов. Временные массивы
    # интерполяции не должны расти до размера многочасовой программы.
    ticks = _ticks(total, dt, available - 1)
    n = ticks + 1
    pos, seg, frac = np.empty((n, 3)), np.empty(n, dtype=int), np.empty(n)
    for lo in range(0, n, SAMPLE_BLOCK):
        hi = min(n, lo + SAMPLE_BLOCK)
        t = np.arange(lo, hi) * (total / ticks)
        i = np.clip(np.searchsorted(cum, t, side="right") - 1, 0, len(L) - 1)
        tau = t - cum[i]
        td = tau - ta[i] - tc[i]
        s = np.where(tau < ta[i], v0[i] * tau + 0.5 * acc * tau ** 2,
                     np.where(td < 0, da[i] + vp[i] * (tau - ta[i]),
                              da[i] + dc[i] + vp[i] * td - 0.5 * acc * td ** 2))
        f = np.clip(s / np.maximum(L[i], 1e-12), 0.0, 1.0)
        pos[lo:hi], seg[lo:hi], frac[lo:hi] = P[i] + d[i] * f[:, None], i, f
    pos[-1], seg[-1], frac[-1] = P[-1], len(L) - 1, 1.0
    return pos, seg, frac, ticks * dt


def chunks(cmds, pauses, start_pose, acc, pct=100.0, dt=DT_S, *, playback_dt=None):
    """Весь запуск -> куски между остановками: [dict(poses (M, 6) фланца, cmd (M,) индекс команды каждой точки,
    seconds, pause_k -- индекс команды, перед которой этот кусок начинается с просьбы (или None))]."""
    # Keep the original spatial sampling even in slow playback. Holds use wall time.
    playback_dt = dt if playback_dt is None else playback_dt
    if not math.isfinite(playback_dt) or playback_dt < dt:
        raise RuntimeError("Некорректный период воспроизведения ServoEsJ")
    P, R, F, K = polyline(cmds, start_pose)
    if len(P) < 2:
        return []
    F = F * max(1.0, min(100.0, float(pct))) / 100.0
    if not (np.isfinite(P).all() and np.isfinite(R).all() and np.isfinite(F).all()
            and (F > 0).all() and math.isfinite(acc) and acc > 0 and math.isfinite(dt) and dt > 0):
        raise RuntimeError("Некорректная поза, скорость, ускорение или период ServoEsJ")

    # edge[k] -- вершина ПЕРЕД командой k. У команды нулевой длины
    # edge[k] == edge[k + 1], но просьбу оператору и G4 надо сохранить.
    edge = np.searchsorted(K[1:], np.arange(len(cmds) + 1))
    out, start, pause_k, remaining = [], 0, None, MAX_SAMPLES

    def motion(end):
        nonlocal start, pause_k, remaining
        if start == end:
            return
        p, f, r = P[start:end + 1], F[start:end], R[start:end + 1]
        v = speeds(p, f, acc)
        pos, seg, frac, _ = sample(p, v, f, acc, dt, available=remaining)
        total = (len(pos) - 1) * playback_dt
        poses = np.empty((len(pos), 6))
        poses[:, :3] = pos
        for lo in range(0, len(pos), SAMPLE_BLOCK):
            block = slice(lo, lo + SAMPLE_BLOCK)
            i = seg[block]
            poses[block, 3:] = r[i] + (r[i + 1] - r[i]) * frac[block, None]
        cmd = K[start + seg + 1]
        n = max(1, int(round(SMOOTH_S / dt)))
        if n > 1 and len(poses) > 1 and remaining >= len(poses) + n - 1:
            # Сглаживание по пути (рывок): точки на той же ломаной, другое только время прохода.
            Lseg = np.linalg.norm(np.diff(p, axis=0), axis=1)
            cum = np.r_[0.0, np.cumsum(Lseg)]
            s2 = smooth_path(cum[seg] + frac * Lseg[seg], n)
            i2 = np.clip(np.searchsorted(cum, s2, side="right") - 1, 0, len(Lseg) - 1)
            f2 = np.clip((s2 - cum[i2]) / np.maximum(Lseg[i2], 1e-12), 0.0, 1.0)
            poses = np.empty((len(s2), 6))
            poses[:, :3] = p[i2] + (p[i2 + 1] - p[i2]) * f2[:, None]
            poses[:, 3:] = r[i2] + (r[i2 + 1] - r[i2]) * f2[:, None]
            poses[-1, :3], poses[-1, 3:] = p[-1], r[-1]
            cmd = K[start + i2 + 1]
            total = (len(poses) - 1) * playback_dt
        out.append(dict(poses=poses, cmd=cmd, seconds=total, pause_k=pause_k))
        start, pause_k, remaining = end, None, remaining - len(poses)

    def hold(k, seconds):
        nonlocal pause_k, remaining
        n = _ticks(float(seconds), playback_dt, remaining)
        poses = np.empty((n, 6))
        poses[:, :3], poses[:, 3:] = P[start], R[start]
        out.append(dict(poses=poses, cmd=np.full(n, k), seconds=n * playback_dt, pause_k=pause_k))
        pause_k, remaining = None, remaining - n

    for k, c in enumerate(cmds):
        if k in pauses or c.get("dwell_s"):
            motion(edge[k])
            if k in pauses:
                if pause_k is not None:
                    raise RuntimeError("Несколько пауз ServoEsJ без движения между ними. Проверьте программу")
                pause_k = k
            if c.get("dwell_s"):
                hold(k, c["dwell_s"])
        # Каждый этап подхода заканчивается остановкой и проверкой фактической позы.
        if c.get("approach") or c.get("post_dwell_s"):
            motion(edge[k + 1])
            if c.get("post_dwell_s"):
                hold(k, c["post_dwell_s"])
    motion(len(P) - 1)
    if pause_k is not None:
        raise RuntimeError("После паузы ServoEsJ нет движения. Проверьте конец программы")
    return out


def smooth_path(s, n):
    """Скользящее среднее n точек по времени для пройденного пути s (мм): разгон и торможение S-образные,
    рывок <= acc * dt / (n * dt). Геометрия не меняется -- точки остаются на той же ломаной, меняется только
    когда рука в них. Края дополняются: участок начинается и кончается стоя, ровно в тех же точках.
    -> s длиной M + n - 1 (неубывающий)."""
    if n <= 1 or len(s) < 2:
        return np.asarray(s, float)
    s = np.asarray(s, float)
    pad = np.concatenate([np.full(n - 1, s[0]), s, np.full(n - 1, s[-1])])
    c = np.concatenate([[0.0], np.cumsum(pad)])
    out = (c[n:] - c[:-n]) / n
    out[0], out[-1] = s[0], s[-1]
    return out


FILTER_HALF = 7          # окно поправки контроллера: 2*7+1 точек (0,15 с при 10 мс)
FILTER_STEP_DEG = 0.005  # поправка между соседними точками скачет больше -- модель не совпала, без фильтра
FILTER_MAX_DEG = 2.0     # поправка больше -- другая ветвь решения, без фильтра


class JointFilter:
    """Углы ServoEsJ без шума округления контроллера (2026-12-15).

    HRIF_GetInverseKin отдаёт углы с шагом 0,001° -- на кончике E10-L это ступенька ~0,015 мм, случайная в
    каждой точке. Через 10 мс это ~150 мм/с² дрожи (медиана), втрое больше самого движения при ускорении
    50: рука трясётся при любых настройках. Наша модель (elfin_kinematics) считает углы точно, но без
    калибровки контроллера. Поэтому: угол = модель + поправка (контроллер − модель), сглаженная прямой по 2*half+1
    соседним точкам. Поправка калибровки плавная и остаётся, шум округления усредняется. Отклонение пути --
    сотые мм. Если поправка не плавная (другая ветвь, модель не та) -- дальше идут углы контроллера как есть."""

    def __init__(self, half=FILTER_HALF):
        self.half = half
        self.nom, self.raw, self.d = [], [], []
        self.out = 0             # сколько точек уже отдано
        self.ok = True
        self.reason = ""

    def add(self, q_ctrl, q_nom):
        q_ctrl = np.asarray(q_ctrl, float)
        self.raw.append(q_ctrl)
        if self.ok:
            if q_nom is None:
                self._off("модель не нашла решения")
            else:
                d = q_ctrl - np.asarray(q_nom, float)
                if not np.isfinite(d).all() or np.abs(d).max() > FILTER_MAX_DEG:
                    self._off(f"модель расходится с контроллером на {np.abs(d).max():.2f}°")
                elif self.d and np.abs(d - self.d[-1]).max() > FILTER_STEP_DEG:
                    self._off("поправка контроллера не плавная")
                else:
                    self.nom.append(np.asarray(q_nom, float))
                    self.d.append(d)

    def _off(self, reason):
        self.ok, self.reason = False, reason

    def take(self, final=False):
        """Готовые точки по порядку: точке нужны half следующих (в конце куска -- сколько есть)."""
        out = []
        while self.out < len(self.raw):
            k = self.out
            if self.ok and k < len(self.d):
                if not final and k + self.half >= len(self.d):
                    break
                lo, hi = max(0, k - self.half), min(len(self.d), k + self.half + 1)
                q = self.nom[k] + _local_line(np.asarray(self.d[lo:hi]), k - lo)
            elif not self.ok or final:
                q = self.raw[k]  # после отказа -- как есть (шаг на переходе меньше 0,001°)
            else:
                break
            out.append([float(v) for v in q])
            self.out += 1
        return out


def _local_line(d, at):
    """Прямая по точкам d (M, 6) методом наименьших квадратов, значение в точке at: без смещения от наклона и
    на краю окна (в начале и конце куска)."""
    if len(d) < 3:
        return d[at]
    x = np.arange(len(d), dtype=float) - at
    xm = x.mean()
    b = ((x - xm)[:, None] * (d - d.mean(axis=0))).sum(axis=0) / ((x - xm) ** 2).sum()
    return d.mean(axis=0) - b * xm


def jump_limits(vmax):
    """Предел скорости суставов между соседними точками, град/с."""
    if vmax:
        return np.asarray(vmax, float) * JUMP_FRAC
    return np.full(6, JUMP_DEFAULT_DEG_S)
