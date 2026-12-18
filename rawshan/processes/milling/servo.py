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
  * затем трапеция скорости на каждом отрезке и точки через DT_S по времени;
  * локальная задержка у изломов и смены подачи, два окна сглаживания пути и проверка подачи.
Параметр acc задаёт тангенциальный разгон. Пики ускорения по XYZ на повороте зависят и от смены направления.
Остановки (M3 / M0 -- просьба оператору) делят путь на куски; каждый кусок -- свой запуск ServoEsJ.
"""
import math

import numpy as np

PERIODS_MS = (10, 20, 40)  # stretch playback only, preserve each sampled pose
DT_S = 0.01             # dServoTime: точка суставов каждые 10 мс
LOOKAHEAD_S = 0.05      # dLookaheadTime
IK_EVERY = 10           # поток: IK контроллера -- раз в столько точек, между ними модель E10-L + поправка (Windows)
IK_SAMPLE_JUMP_DEG = 0.05   # поправка контроллер-модель между соседними замерами скачет больше -- IK в каждой точке
APPROACH_ACC = 500.0    # ускорение этапов подхода (отход / переход / подвод), мм/с², не больше ускорения резки
SETTLE_MAX_S = 1.5      # конец участка: ждать, пока рука успокоится, не дольше
SETTLE_FIX_MM = 2.0     # этап подхода не дошёл меньше чем на столько после успокоения -- доводка MoveL
SMOOTH_S = 0.05         # окно усреднения пути, с. Само по себе не ограничивает рывок в XYZ.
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


def prefill_points(dt):
    # At 40 ms a single full packet lasts a whole second. Verify at least
    # two packets (when available) and keep room to aggregate the next one.
    return max(2 * BATCH, int(PREFILL_S / dt))


def rate_hint(rate, dt):
    # The measured initial rate excludes pushes and most status round trips.
    # Suggest a slower period only with headroom. It is never applied here.
    for ms in PERIODS_MS:
        if ms > round(dt * 1000) and rate > 1.25 * 1000 / ms:
            return f" Для отдельной проверки в воздухе выберите {ms} мс ({1000//ms} точек/с, {1000//ms}% подачи)."
    return " Проверьте задержки связи с контроллером. Доступен режим очереди."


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


def speeds(P, feed, acc, stops=(), junction=JUNCTION_MM, *, dt=DT_S):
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
    # At small acc even a junction-deviation-limited speed can reverse the velocity
    # vector too rapidly in one servo period. Constrain the turn before both passes.
    turn = np.linalg.norm(np.diff(u, axis=0), axis=1)
    v[1:-1] = np.minimum(v[1:-1], acc * dt / np.maximum(turn, 1e-12))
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


def chunks(cmds, pauses, start_pose, acc, pct=100.0, dt=DT_S, *, playback_dt=None, preview_bends=False):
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
        # Этапы подхода (отход, переход, подвод) -- в воздухе одной командой на 10-40 см: при ускорении резки
        # 2500 рука раскачивалась на ±0,3 мм и проверка этапа не проходила (2026-12-18). Свой предел.
        am = min(acc, APPROACH_ACC) if all(cmds[int(k)].get("approach") for k in K[start + 1:end + 1]) else acc
        n = max(1, int(round(SMOOTH_S / dt)))
        lengths = np.linalg.norm(np.diff(p, axis=0), axis=1)
        cum = np.r_[0., np.cumsum(lengths)]
        # Keep the original geometric vertices and feed limits for final interpolation.
        # Only the timing model starts a slower, straight feed before the material.
        tp, tf, protected = feed_guard(p, lengths, f, n, dt, am)
        v = speeds(tp, tf, am, dt=dt)
        pos, seg, frac, _ = sample(tp, v, tf, am, dt, available=remaining)
        if n > 1:
            if tp is p:
                s = cum[seg] + frac * lengths[seg]
            else:
                timing_lengths = np.linalg.norm(np.diff(tp, axis=0), axis=1)
                s = np.r_[0., np.cumsum(timing_lengths)][seg] + frac * timing_lengths[seg]
            s[-1] = cum[-1]
            del pos, seg, frac
            s = timed_path(s, cum, p, f, am, dt, n, remaining, protected, preview_bends=preview_bends)
            seg = np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(lengths) - 1)
            frac = np.clip((s - cum[seg]) / lengths[seg], 0., 1.)
        total = (len(seg) - 1) * playback_dt
        poses = np.empty((len(seg), 6))
        for lo in range(0, len(seg), SAMPLE_BLOCK):
            block = slice(lo, lo + SAMPLE_BLOCK)
            i = seg[block]
            poses[block, :3] = p[i] + (p[i + 1] - p[i]) * frac[block, None]
            poses[block, 3:] = r[i] + (r[i + 1] - r[i]) * frac[block, None]
        poses[-1, :3], poses[-1, 3:] = p[-1], r[-1]
        cmd = K[start + seg + 1]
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


def feed_guard(p, lengths, feed, n, dt, acc):
    """Decelerate before a collinear fast-to-slow transition, without stopping at it."""
    u = np.diff(p, axis=0) / lengths[:, None]
    straight = np.linalg.norm(np.diff(u, axis=0), axis=1) < .01
    guard = (n - 1) * dt * feed[1:]
    # Extra anchor ticks at a straight junction would briefly stall an otherwise
    # steady feed. If losing that speed takes more than half the acceleration
    # budget, move the braking point back by half the combined filter window.
    protect = (straight & (feed[:-1] > feed[1:]) & (feed[1:] > .5 * acc * dt)
               & (lengths[:-1] > guard + MIN_SEG_MM) & (guard >= MIN_SEG_MM))
    i = np.flatnonzero(protect)
    if not len(i):
        return p, feed, protect
    tp = np.insert(p, i + 1, p[i + 1] - u[i] * guard[i, None], axis=0)
    tf = np.insert(feed, i + 1, feed[i + 1])
    return tp, tf, protect


def timed_path(s, cum, p, feed, acc, dt, n, remaining, protected, *, preview_bends=False):
    """Slow the clock locally before averaging. Never blend a rapid into a slow plunge.

    Anchors at exact path distances keep a turn from being traversed at the average
    speed of its two legs. The final time-of-flight test integrates 1/feed over
    *all* segments crossed in one tick, including very short CAM blocks.
    """
    u = np.diff(p, axis=0) / np.diff(cum)[:, None]
    turn = np.linalg.norm(np.diff(u, axis=0), axis=1)
    edges = cum[1:-1]
    idx = np.clip(np.searchsorted(s, edges), 1, len(s) - 1)
    lo = np.maximum(0, idx - n // 2 - 1)
    hi = np.minimum(len(s) - 1, idx + n // 2)
    window = (s[hi] - s[lo]) / ((hi - lo) * dt)
    # Reserve about half the velocity change for the tangential acceleration.
    bend = (turn > .5) & (turn * window > .5 * acc * dt)
    change = feed[1:] != feed[:-1]
    counts = np.maximum(np.where(change & ~protected, max(1, n - 2), 0), np.where(bend, n - 1, 0))
    if preview_bends:
        # Simulator only. Reserve one more tick for medium turns that miss the
        # normal braking threshold. Keep both feed checks and all original vertices.
        counts += (turn > .65) & ~bend & (turn * window > .25 * acc * dt)
    min_time = np.r_[0., np.cumsum(np.diff(cum) / feed)]
    for _ in range(2):
        if len(s) + int(counts.sum()) + 2 * n - 3 > remaining:
            raise RuntimeError("Слишком много точек ServoEsJ. Разделите программу")
        padded = np.insert(s, np.repeat(idx, counts), np.repeat(edges, counts))
        result = smooth_path(smooth_path(padded, n), n - 1)
        if np.max(np.diff(np.interp(result, cum, min_time))) <= dt * (1 + 1e-7):
            return result
        # A steep speed ratio or multiple feed changes inside one window can
        # require complete separation. Do not retry on hardware.
        counts[change] = 2 * n - 2
    raise RuntimeError("ServoEsJ не выдерживает подачу на смене скорости. Проверьте программу")


def smooth_path(s, n):
    """Symmetric mean of path distance. Direct sums avoid cancellation on long programs."""
    s = np.asarray(s, float)
    if n <= 1 or len(s) < 2:
        return s
    out = np.convolve(np.pad(s, n - 1, mode="edge"), np.full(n, 1. / n), mode="valid")
    out[0], out[-1] = s[0], s[-1]
    return np.maximum.accumulate(np.clip(out, s[0], s[-1]))


FILTER_CORRECTION_DEG = .001  # разница с решением контроллера на ось
FILTER_HALF = 7          # окно поправки контроллера: 2*7+1 точек (0,15 с при 10 мс)
FILTER_STEP_DEG = 0.005  # поправка между соседними точками скачет больше -- модель не совпала, без фильтра
FILTER_MAX_DEG = 2.0     # поправка больше -- другая ветвь решения, без фильтра


class JointFilter:
    """Сглаживаем только остаток между IK контроллера и моделью E10-L.

    Угол модели берётся в каждой точке отдельно. Поправка калибровки оценивается
    взвешенной прямой по соседним отсчётам, чтобы подавить округление до 0,001°.
    При расхождении решений до конца участка остаются исходные углы контроллера.
    Первую и последнюю точку не меняем. Храним только соседей и очередь выдачи.
    """

    def __init__(self, half=FILTER_HALF):
        self.half = half
        self.nom, self.raw, self.d = [], [], []
        self.out = 0             # индекс выдачи в текущем окне
        self.sent = 0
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
                filtered = self.nom[k] + _local_line(np.asarray(self.d[lo:hi]), k - lo)
                # Fade to the exact controller endpoints without a one-sample step.
                if self.sent < self.half:
                    first = np.asarray(self.d[:self.half + 1])
                    filtered += (first[0] - _local_line(first, 0)) * (1 - self.sent / self.half)
                tail = len(self.raw) - k - 1
                if final and tail < self.half:
                    last = np.asarray(self.d[-self.half - 1:])
                    filtered += (last[-1] - _local_line(last, len(last)-1)) * (1 - tail / self.half)
                q = self.raw[k] + np.clip(filtered - self.raw[k],
                                          -FILTER_CORRECTION_DEG, FILTER_CORRECTION_DEG)
                if self.sent == 0 or (final and not tail):
                    q = self.raw[k]
            elif not self.ok or final:
                q = self.raw[k]  # после отказа -- как есть (шаг на переходе меньше 0,001°)
            else:
                break
            out.append([float(v) for v in q])
            self.out += 1
            self.sent += 1
        keep = max(0, self.out - self.half) if self.ok else self.out
        if keep:
            del self.raw[:keep], self.nom[:keep], self.d[:keep]
            self.out -= keep
        return out


def _local_line(d, at):
    """Прямая по точкам d (M, 6) методом наименьших квадратов, значение в точке at: без смещения от наклона и
    на краю окна (в начале и конце куска)."""
    if len(d) < 3:
        return d[at]
    x = np.arange(len(d), dtype=float) - at
    # Taper the entering/leaving residuals. A rectangular window produces a
    # step on each tick even with constant true calibration.
    w = 1. + np.cos(np.pi * x / (1 + max(at, len(d) - at - 1)))
    wx = w * x
    a, b, c = w.sum(), wx.sum(), wx @ x
    return ((c * w - b * wx) @ d) / (a * c - b * b)


def jump_limits(vmax):
    """Предел скорости суставов между соседними точками, град/с."""
    if vmax:
        return np.asarray(vmax, float) * JUMP_FRAC
    return np.full(6, JUMP_DEFAULT_DEG_S)
