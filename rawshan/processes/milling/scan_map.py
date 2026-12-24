"""Карта Z сканом камерой: рука проводит Ferret над траекторией программы, кадры сшиваются в одну карту.

Проверено пробой experiments/milling/surface_scan_try.py (2026-12-15, стена, пенопласт): сшивка кадров до
0,03 мм, наклон карты к касаниям UCS 0,4°, повторные касания в углах сходятся с картой до 0,4 мм.

Порядок:
  1. ScanSurvey -- режим «Скан камерой» вкладки «Поверхность Z». Кадр 0 снимается там, где стоит рука:
     камера 240-280 мм от детали, можно наклонить до TILT_MAX_DEG (против засвета проектора);
  2. ScanGuide -- объезд: только сдвиги параллельно детали на той же высоте и с той же ориентацией,
     кадры над траекторией фрезы; в конце -- возврат в старт и поворот к ориентации фрезы из UCS;
  3. ScanSurvey.solve -- сшивка по перекрытиям (сдвиг Z на кадр), подгонка плоскостью к касаниям UCS
     (убирает наклон от погрешности hand-eye и длину фрезы), проверка «по очереди», карта -> surface.Grid.

Где кончик фрезы относительно камеры вбок, касания UCS не дают (все с одной ориентацией). Это свойство
кронштейна: calib/milling_camera_tip.json, кончик во фланце, измеряется по трём меткам
(experiments.milling.ferret_tip). Z всегда берётся по касаниям текущей UCS.
"""
from copy import copy
import json
import math
import os
import tempfile
import time
import warnings

import numpy as np

from rawshan.core.paths import DATA_DIR, calib_file
from rawshan.motion.arm_route import route_check
from rawshan.processes.milling import check as C, ucs as U
from rawshan.processes.milling import guided as G, scan_quality as Q, scan_placement as placement
from rawshan.processes.milling import scan_extension, scan_reuse
from rawshan.processes.milling.guided import Guide, legs
from rawshan.processes.milling.surface import Grid

TIP_FILE = calib_file("milling_camera_tip.json")
FLAT_FILE = calib_file("ferret_depth_flat.json")   # поправка глубины Ferret по кадру (experiments/milling/ferret_flat.py)
CONFLICT_SHARE = 0.02      # спорных узлов у реза больше этой доли -- карта не принимается ...
CONFLICT_CLUSTER = 6       # ... или столько спорных узлов подряд (пятно); одиночные -- медиана кадров
EDGE_DROP_MM = 3.0         # узел ниже плоскости материала больше чем на столько -- вне материала (край заготовки)
EDGE_BAND_MM = 5.0         # у кромки кадры видят ступеньку по-разному, опираться на неё при резе нельзя
ROBUST_SPREAD = True       # разброс узла без одного самого далёкого кадра (при 3 и больше кадрах)
OUT = os.path.join(DATA_DIR, "milling", "surface_scan")
STEP = 5.0                 # шаг карты, мм
EXT = 3                    # узлов запаса вокруг программы для касаний UCS
MARGIN = 10.0              # запас вокруг программы для плана кадров, мм
OVERLAP = 0.6
USABLE = 0.7               # для плана -- середина кадра (края дальше от камеры: шумнее, 2026-12-15 верх карты пуст)
MAX_FRAMES = 40
EXTRA_MAX = 8              # дополнительных кадров за один подтверждённый оператором проход
EXTRA_ROUNDS = 2
NODE_CONFLICT = 0.5        # разброс между кадрами после сшивки у реза, мм
VERIFY_TOL = 0.1           # опытный порог независимого контроля, мм, не гарантия точности
TILT_MAX_DEG = 25.0        # наклон камеры к ориентации фрезы при скане
MIN_DEPTH = 0.35           # доля пикселей с глубиной в кадре 0; меньше -- засвет (2026-12-15: при 20 % дыры у траектории)
MAX_DEPTH_MM = 305.0       # глубина дальше -- не берётся: у Ferret с ~31 см ошибка растёт (2026-12-15: дальний
                           # край наклонённого кадра на 310-325 мм давал ложный подъём до +5 мм)
DEPTH_RANGE = (180.0, 290.0)   # медиана глубины кадра 0, мм: камера в этом диапазоне от детали
MAX_ABS_Z = 30.0           # узлы дальше от плоскости UCS -- не деталь (стена, стол за краем)
NODE_SPREAD = 1.2          # разброс высоты в узле внутри кадра (10-90 %), мм
JUMP = 2.0                 # выброс: отличие узла от медианы 5x5, мм
FILL_REACH = 15.0          # дыры заполняются, если данные ближе этого ...
MAX_OVERLAP_ERROR = 0.5    # 90-й процентиль невязок узлов перекрытия после сшивки, мм
MAX_TOUCH_ERROR = 0.05     # проверка интерполяции итоговой сетки в точках касаний, мм
PATH_REACH = 8.0           # ... или до траектории фрезы дальше этого, мм
MAX_LOO = 0.5              # допуск проверки «по очереди» на касаниях UCS, мм
MAX_SEAM = 3.0             # поправка кадра по Z больше -- кадры не сходятся
AUTO_TILT_DEG = 12.0       # автонаклон камеры против засвета (вокруг точки, куда она смотрит)
MANUAL_TILT_DEG = 3.0      # камера уже наклонена больше -- автонаклона нет
CONTROL_INSET = 3.0        # контрольные касания: углы рисунка внутрь на столько, мм
TURN_TIP_CLEAR = 15.0      # при повороте к ориентации фрезы кончик не ближе к плоскости UCS, мм


def tip_flange():
    if not os.path.isfile(TIP_FILE):
        return None
    with open(TIP_FILE, encoding="utf-8") as f:
        data = json.load(f)
    from rawshan.calib.to_base import camera_pair
    if data.get("pair_id") != camera_pair()[1]:
        return None
    t = np.asarray(data["tip_flange"], float)
    return t if t.shape == (3,) and np.isfinite(t).all() else None


_FLAT = {}


def depth_flat(shape):
    """Поправка глубины Ferret по кадру, мм (прибавить к глубине), для кадра этой формы; None -- нет файла
    или другая форма кадра. 2026-12-18: на двух сканах одна и та же картина -- низ кадра «выше» верха,
    левый край до +0,3 мм; соседние кадры расходились в перекрытиях, карта блокировалась."""
    try:
        stamp = os.path.getmtime(FLAT_FILE)
    except OSError:
        return None
    key = (tuple(shape), stamp)
    if key not in _FLAT:
        _FLAT.clear()
        with open(FLAT_FILE, encoding="utf-8") as f:
            d = json.load(f)
        B = np.asarray(d["bins"], float)
        if tuple(d.get("shape", ())) != tuple(shape) or B.ndim != 2 or not np.isfinite(B).all():
            _FLAT[key] = None
        else:
            H, W = shape
            cy = (np.arange(B.shape[0]) + .5) * H / B.shape[0]
            cx = (np.arange(B.shape[1]) + .5) * W / B.shape[1]
            rows = np.array([np.interp(np.arange(W) + .5, cx, r) for r in B])        # (r, W)
            _FLAT[key] = np.array([np.interp(np.arange(H) + .5, cy, c) for c in rows.T]).T.astype(np.float32)
    return _FLAT[key]


def corrected_depth(shot):
    F = depth_flat(shot.depth.shape)
    if F is None:
        return shot.depth
    return np.where(shot.depth > 0, shot.depth + F, 0).astype(shot.depth.dtype)


FRAME_SHAPE = (800, 1280)  # рабочий кадр Ferret; кадры других размеров не обрезаем
FRAME_LEFT_PX = 400        # у мёртвой зоны слева и у правого края глубина врёт: отклонения > 0,25 мм у 6-27 %
FRAME_RIGHT_PX = 120       # и 9-18 % точек против 2-4 % в середине (сканы 20261222_110033 и _110527)


def trim_edges(depth):
    """Глубина без краёв кадра (нули). Исходный кадр не меняется, в архив он пишется целиком."""
    if depth.shape != FRAME_SHAPE:
        return depth
    out = depth.copy()
    out[:, :FRAME_LEFT_PX] = 0
    out[:, -FRAME_RIGHT_PX:] = 0
    return out


def sample_heights(shot, xs, ys, offset, maxz=MAX_ABS_Z):
    """Высоты кадра в узлах (оси UCS, мм) минус offset (вектор фланец->кончик). NaN -- нет данных.
    Глубина -- с поправкой камеры по кадру (FLAT_FILE), если она есть, и без краёв кадра."""
    depth = trim_edges(corrected_depth(shot))
    v, u = np.nonzero((depth > 0) & (depth <= MAX_DEPTH_MM))
    nx, ny = len(xs), len(ys)
    out = np.full(nx * ny, np.nan)
    if not len(u):
        return out.reshape(ny, nx)
    x, y, z = (shot._project(u, v, depth[v, u]) - offset).T
    dx, dy = xs[1] - xs[0], ys[1] - ys[0]
    i, j = np.rint((x - xs[0]) / dx).astype(int), np.rint((y - ys[0]) / dy).astype(int)
    r = min(2.5, .45 * dx, .45 * dy)
    ok = (i >= 0) & (j >= 0) & (i < nx) & (j < ny) & ((x - xs[0] - i * dx) ** 2 + (y - ys[0] - j * dy) ** 2 < r * r)
    ids, heights = (j * nx + i)[ok], z[ok]
    # ID уже лежат в пределах сетки. Считаем пиксели без повторной сортировки,
    # а процентили узлов с одинаковым числом отсчётов вычисляем одним вызовом.
    counts = np.bincount(ids, minlength=nx * ny)
    keys = np.flatnonzero(counts >= 10)
    starts = np.cumsum(counts) - counts
    heights = heights[np.argsort(ids, kind="stable")]
    for count in np.unique(counts[keys]):
        group = keys[counts[keys] == count]
        samples = heights[starts[group, None] + np.arange(count)]
        lo, med, hi = np.percentile(samples, [10, 50, 90], axis=1)
        good = (np.abs(med) <= maxz) & (hi - lo <= NODE_SPREAD)
        out[group[good]] = med[good]
    return out.reshape(ny, nx)


def footprint(shot):
    """Что кадр видит на самой детали (без фона за ней): (lo, hi) в осях UCS, мм, или None."""
    depth = trim_edges(shot.depth)                 # план обхода -- по той же части кадра, что идёт в карту
    v, u = np.nonzero((depth > 0) & (depth <= MAX_DEPTH_MM))
    if len(u) < 1000:
        return None
    pick = np.random.default_rng(0).choice(len(u), min(len(u), 20000), replace=False)
    xyz = shot._project(u[pick], v[pick], depth[v[pick], u[pick]])
    near = np.abs(xyz[:, 2] - np.median(xyz[:, 2])) < 20
    if near.sum() > 500:
        xyz = xyz[near]
    lo, hi = np.percentile(xyz[:, :2], [5, 95], axis=0)
    return lo, hi


def plan_centers(lo, hi, fp, path, overlap=OVERLAP):
    """Центры кадров (оси UCS) змейкой с перекрытием; без кадров, в середину которых не попадает траектория."""
    size = fp[1] - fp[0]
    step = np.maximum(size * (1 - overlap), 10.0)
    axes = []
    for a in range(2):
        span = hi[a] - lo[a]
        if span <= size[a]:
            axes.append([(lo[a] + hi[a]) / 2])
        else:
            n = int(math.ceil((span - size[a]) / step[a])) + 1
            axes.append(np.linspace(lo[a] + size[a] / 2, hi[a] - size[a] / 2, n).tolist())
    centers = [(x, y) for j, y in enumerate(axes[1]) for x in (axes[0] if j % 2 == 0 else axes[0][::-1])]
    if path is not None and len(path):
        half = 0.4 * size + 1e-9
        keep = [c for c in centers if np.any(np.all(np.abs(path - np.asarray(c)) <= half, axis=1))]
        centers = keep or centers
    return centers


def stitch(H, anchor=0):
    """Сдвиг Z каждого кадра, чтобы перекрытия совпали (взвешенные наименьшие квадраты). -> (dz, пары)."""
    K = len(H)
    rows, rhs, pairs = [], [], []
    for i in range(K):
        for j in range(i + 1, K):
            both = np.isfinite(H[i]) & np.isfinite(H[j])
            n = int(both.sum())
            if n < 5:
                continue
            d = float(np.median(H[j][both] - H[i][both]))
            pairs.append((i, j, n, d))
            r = np.zeros(K)
            r[i], r[j] = 1, -1
            rows.append(r * math.sqrt(n))
            rhs.append(d * math.sqrt(n))
    r = np.zeros(K)
    r[anchor] = 1e3
    rows.append(r)
    rhs.append(0.0)
    dz = np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)[0] if pairs else np.zeros(K)
    return dz, pairs


def robust_spread(stack, med):
    """Разброс узла между кадрами: при 3 и больше кадрах -- без четверти самых далёких, но не меньше одного
    (2x следующее отклонение от медианы), иначе размах. Без одного при любом числе кадров доля спорных узлов
    росла с числом кадров сама по себе: у каждого кадра 2-5 % выбросов (2026-12-22, четыре скана одного листа:
    «спорные» узлы повторялись между сканами не хуже остальных, 0,04-0,05 мм)."""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        n = np.isfinite(stack).sum(axis=0)
        dev = np.where(np.isfinite(stack), np.abs(stack - med), -1.0)
        srt = np.sort(dev, axis=0)[::-1]
        drop = np.minimum(np.maximum(1, n // 4), len(stack) - 1)
        kept = np.take_along_axis(srt, drop[None], axis=0)[0]
        out = np.where(n >= 3, 2 * kept, np.nanmax(stack, axis=0) - np.nanmin(stack, axis=0))
    return np.where(n >= 2, out, 0.0)


def _dilate(mask, k):
    out = mask.copy()
    for _ in range(k):
        grown = out.copy()
        grown[1:, :] |= out[:-1, :]
        grown[:-1, :] |= out[1:, :]
        grown[:, 1:] |= out[:, :-1]
        grown[:, :-1] |= out[:, 1:]
        out = grown
    return out


def material_edge(Z, xs, ys, drop=EDGE_DROP_MM, band_mm=EDGE_BAND_MM, *, reference=None):
    """Край заготовки на карте (2026-12-18: рисунок у края листа, за краем пол на 8 мм ниже -- кадры видят
    ступеньку по-разному, карта блокировалась). Плоскость материала -- устойчивая подгонка по узлам; ниже неё
    больше drop -- вне материала; узлы в пределах band_mm от них -- кромка. -> (вне материала, кромка)."""
    Z = np.asarray(Z, float)
    ok = np.isfinite(Z)
    none = np.zeros_like(ok)
    # Для примерки продолжить ту же плоскость на поля кадра. Подложка вне
    # исходной сетки не должна смещать оценку уровня дерева.
    fitted = ok if reference is None else ok & reference
    if fitted.sum() < 10:
        return none, none
    X, Y = np.meshgrid(xs, ys)
    # Начало -- медианный уровень (материала больше, чем пола за краем), а не плоскость по всем узлам:
    # та наклоняется на ступеньку и край не находится.
    r = np.where(ok, Z - np.median(Z[fitted]), 0.0)
    use = fitted & (np.abs(r) < max(drop / 2, 1.0))
    uncertain = ("Не удалось отделить заготовку от фона по высоте. Сверьте кромки, ноль рисунка "
                 "и привязку камеры к кончику. Переснимите деталь")
    for _ in range(4):
        # При двух равных полках медиана может оказаться между ними.
        # У пустой или вырожденной выборки нет надёжной опорной плоскости.
        if use.sum() < 10:
            raise RuntimeError(uncertain)
        A = np.c_[np.ones(int(use.sum())), X[use], Y[use]]
        c, _, rank, _ = np.linalg.lstsq(A, Z[use], rcond=None)
        if rank < 3:
            raise RuntimeError(uncertain)
        r = np.where(ok, Z - (c[0] + c[1] * X + c[2] * Y), 0.0)
        new = fitted & (np.abs(r) < max(drop / 2, 1.0))
        if new.sum() < 10:
            raise RuntimeError(uncertain)
        if (new == use).all():
            break
        use = new
    off = ok & (r < -drop)
    # При преобладании фона медиана может оказаться на нём. Не выдавать
    # противоположную ступень за рельеф, пригодный для компенсации Z.
    high = ok & (r > drop)
    if high.any() and conflict_cluster(high) >= CONFLICT_CLUSTER:
        raise RuntimeError(uncertain)
    if not off.any():
        return none, none
    step = min(abs(xs[1] - xs[0]), abs(ys[1] - ys[0]))
    return off, _dilate(off, int(math.ceil(band_mm / step))) & ~off


def conflict_cluster(mask):
    """Самое большое связное (4-соседство) пятно узлов маски."""
    seen = np.zeros_like(mask, bool)
    best = 0
    for start in zip(*np.nonzero(mask)):
        if seen[start]:
            continue
        stack, size = [start], 0
        seen[start] = True
        while stack:
            j, i = stack.pop()
            size += 1
            for b, a in ((j + 1, i), (j - 1, i), (j, i + 1), (j, i - 1)):
                if 0 <= b < mask.shape[0] and 0 <= a < mask.shape[1] and mask[b, a] and not seen[b, a]:
                    seen[b, a] = True
                    stack.append((b, a))
        best = max(best, size)
    return best


def despeckle(Z, jump=JUMP):
    windows = np.lib.stride_tricks.sliding_window_view(
        np.pad(np.asarray(Z, float), 2, constant_values=np.nan), (5, 5))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # пустые окна
        med = np.nanmedian(windows, axis=(-2, -1))
    reject = (np.isfinite(windows).sum(axis=(-2, -1)) < 6) | (np.abs(Z - med) > jump)
    return np.where(reject, np.nan, Z)


def map_at(Z, xs, ys, x, y, reach=0):
    """Билинейная высота в фактическом XY касания. Не подменять касание соседним узлом."""
    if not (xs[0] - 1e-6 <= x <= xs[-1] + 1e-6 and ys[0] - 1e-6 <= y <= ys[-1] + 1e-6):
        return None, None
    i = max(0, min(len(xs) - 2, int(np.searchsorted(xs, x)) - 1))
    j = max(0, min(len(ys) - 2, int(np.searchsorted(ys, y)) - 1))
    u = np.clip((x - xs[i]) / (xs[i+1] - xs[i]), 0., 1.)
    v = np.clip((y - ys[j]) / (ys[j+1] - ys[j]), 0., 1.)
    weights = np.outer([1-v, v], [1-u, u])
    use = weights > 1e-9
    values = Z[j:j+2, i:i+2][use]
    if not np.isfinite(values).all():
        return None, None
    return float(weights[use] @ values), 0.


def cut_path(prog, zero):
    """Контроль покрытия вдоль каждого реза, без перемычек между раздельными ходами."""
    limit = 1_000_000
    overflow = "Слишком длинная траектория для скана. Разделите программу"
    points, ends = [], []
    for move in prog.moves:
        if move.kind != "cut" or not len(move.pts):
            continue
        if len(points) + len(move.pts) > limit:
            raise RuntimeError(overflow)
        points.extend(move.pts)
        ends.append(len(points) - 1)
    if not points:
        raise RuntimeError("Нет ходов резки для карты Z")

    # Считаем длины за один проход. Последняя точка хода остаётся в выборке
    # ровно один раз, независимо от расстояния до начала следующего хода.
    xy = np.asarray(points, float)[:, :2]
    delta = np.diff(xy, axis=0)
    delta[ends[:-1]] = 0.
    steps = np.ceil(np.linalg.norm(delta, axis=1) / (STEP / 2))
    if not np.all(steps <= limit):
        raise RuntimeError(overflow)
    counts = np.ones(len(xy), dtype=np.int64)
    counts[:-1] = np.maximum(1, steps)
    if counts.sum() > limit:
        raise RuntimeError(overflow)
    long = np.flatnonzero(counts > 1)
    if long.size:
        starts = np.cumsum(counts) - counts
        expanded = np.repeat(xy, counts, axis=0)
        for k in long:
            start, n = starts[k], counts[k]
            expanded[start:start+n] = np.linspace(xy[k], xy[k+1], n, endpoint=False)
        xy = expanded
    return xy + np.asarray(zero[:2])


def check_overlaps(H, dz, pairs):
    """Кадры без общей опоры нельзя сдвигать по Z независимо."""
    if not Q.connected(H, pairs):
        counts = ", ".join(f"№{i}: {int(np.isfinite(h).sum())}" for i, h in enumerate(H))
        raise RuntimeError("Кадры не связаны. Для перекрытия нужны минимум 5 общих узлов. "
                           f"Узлов по кадрам с полями ({counts}). Проверьте, видит ли камера рисунок в начале скана")
    worst = 0.
    for i, j, _, _ in pairs:
        both = np.isfinite(H[i]) & np.isfinite(H[j])
        residual = H[i][both] + dz[i] - H[j][both] - dz[j]
        err = float(np.percentile(np.abs(residual), 90))
        if err > MAX_OVERLAP_ERROR:
            raise RuntimeError(f"Кадры {i} и {j} расходятся после сшивки на {err:.2f} мм "
                               f"(P90, допуск {MAX_OVERLAP_ERROR} мм). Переснимите скан")
        worst = max(worst, err)
    return worst


def fit_plane(pts):
    """a + b*x + c*y по расхождениям [(x, y, r)]; при 1-2 точках -- без наклона поперёк."""
    A = np.array([[1.0, x, y] for x, y, _ in pts])
    r = np.array([v for _, _, v in pts])
    if len(pts) == 1:
        return np.array([r[0], 0.0, 0.0])
    c = A[:, 1:].mean(axis=0)
    sol = np.linalg.lstsq(A - np.r_[0, c], r, rcond=None)[0]
    return np.array([sol[0] - sol[1] * c[0] - sol[2] * c[1], sol[1], sol[2]])


def tps(pts, vals):
    """Тонкая пластина через точки [(x, y)] со значениями vals: гладкая поправка, проходит ровно через них.
    -> f(X, Y). Меньше 3 точек -- ноль."""
    pts = np.asarray(pts, float) / 100.0             # масштаб для обусловленности
    v = np.asarray(vals, float)
    n = len(pts)
    if n < 3:
        return lambda X, Y: np.zeros(np.shape(X))

    def kern(r):
        with np.errstate(divide="ignore", invalid="ignore"):
            return np.where(r > 0, r * r * np.log(np.maximum(r, 1e-12)), 0.0)
    K = kern(np.hypot(*(pts[:, None, :] - pts[None, :, :]).transpose(2, 0, 1)))
    P = np.c_[np.ones(n), pts]
    A = np.block([[K, P], [P.T, np.zeros((3, 3))]])
    sol = np.linalg.lstsq(A, np.r_[v, np.zeros(3)], rcond=None)[0]
    w, a = sol[:n], sol[n:]

    def f(X, Y):
        X, Y = np.asarray(X, float) / 100.0, np.asarray(Y, float) / 100.0
        out = a[0] + a[1] * X + a[2] * Y
        for (px, py), wi in zip(pts, w):
            out = out + wi * kern(np.hypot(X - px, Y - py))
        return out
    return f


NO_TILT = ("По этому скану нельзя определить наклон камеры: мало кадров или их сдвиги не ложатся на плоскость. "
           "Выберите 5 касаний")
TILT_FRAMES = 6            # наклон камеры по скану: столько кадров, не считая кадра 0
TILT_RESIDUAL = .15        # сдвиги кадров должны лечь на плоскость с такой точностью, мм
TILT_SCAN_MAX_DEG = 1.5    # больше -- не остаток калибровки, а сбитая привязка камеры
CORNER_GROSS = 3.          # угол UCS дальше от карты -- не нажим на лист, а чужая UCS или сдвинутая деталь


def frame_tilt(xy, dz):
    """Наклон карты от остаточной ошибки привязки камеры -> (мм/мм по X, по Y) или None.

    Камера наклонена на s: кадр над точкой c видит z + s*(x-c), сшивка сдвигает его на s*c. Значит наклон сдвигов
    кадров по их положению и есть наклон карты -- без касаний. 2026-12-22, четыре скана одного листа: X 0,25-0,29,
    Y 0,56-0,61 мм на 100 мм. Кадр 0 снят из исходной позы и может захватить фон за краем -- без него."""
    if len(dz) < TILT_FRAMES + 1:
        return None
    t = Q.shift_trend(np.asarray(xy)[1:], np.asarray(dz)[1:], TILT_RESIDUAL)
    if t is None or not t["systematic"] or t["angle_deg"] > TILT_SCAN_MAX_DEG:
        return None
    return t["x_per_100_mm"] / 100, t["y_per_100_mm"] / 100


def surface_fix(have):
    """Поправка карты по касаниям [(x, y, r)] (r -- карта минус касание): плоскость, а при 4 и больше
    касаниях -- ещё гладкая пластина через остатки (карта проходит ровно через все касания). -> f(X, Y)."""
    plane = fit_plane(have)
    base = lambda X, Y: plane[0] + plane[1] * np.asarray(X, float) + plane[2] * np.asarray(Y, float)  # noqa: E731
    if len(have) < 4:
        return base
    rest = tps([(x, y) for x, y, _ in have], [r - float(base(x, y)) for x, y, r in have])
    return lambda X, Y: base(X, Y) + rest(X, Y)


def coverage_gaps(known, xs, ys, path):
    """Count gaps in the cutter corridor, including long moves with no interior G-code vertex."""
    if not known.any():
        raise RuntimeError("В карте нет данных")
    if known.all() or path is None or not len(path):
        return 0, 0.
    X, Y = np.meshgrid(xs, ys)
    bad, far = 0, 0.
    # Limit work to the vicinity of *missing* nodes. The search uses only the
    # small portion of the sorted path within PATH_REACH along X.
    order = path[:, 0].argsort()
    px, py = path[order].T
    gx, gy = X[known], Y[known]
    for j, i in np.argwhere(~known):
        x, y = xs[i], ys[j]
        lo, hi = np.searchsorted(px, [x - PATH_REACH, x + PATH_REACH])
        if not np.any((px[lo:hi] - x)**2 + (py[lo:hi] - y)**2 < PATH_REACH**2):
            continue
        nearest = float(np.sqrt(np.min((gx - x)**2 + (gy - y)**2)))
        if nearest > FILL_REACH:
            bad += 1
            far = max(far, nearest)
    return bad, far


def fill(Z, xs, ys, path):
    """Дыры карты: гладкое заполнение по соседям. Узел без данных ближе FILL_REACH, но у траектории
    фрезы (ближе PATH_REACH) -- отказ: там угадывать нельзя. -> (Z, сколько у траектории без данных)."""
    known = np.isfinite(Z)
    bad, far = coverage_gaps(known, xs, ys, path)
    if known.all():
        return Z.copy(), bad, far
    out = np.where(known, Z, np.nanmean(Z))
    for _ in range(400):
        avg = out.copy()
        avg[1:-1, 1:-1] = (out[:-2, 1:-1] + out[2:, 1:-1] + out[1:-1, :-2] + out[1:-1, 2:]) / 4
        avg[0, :], avg[-1, :], avg[:, 0], avg[:, -1] = avg[1, :], avg[-2, :], avg[:, 1], avg[:, -2]
        out = np.where(known, Z, avg)
    return out, bad, far


class ScanSurvey:
    """Карта одной UCS, программы и нуля. Интерфейс -- как у surface.Survey для machine и страницы."""

    mode = "scan"
    size = 0
    tolerance = 0.0
    mark_mode = False
    registration = None
    shot = None

    def __init__(self, prog, digest, zero, corners, ucs, cut_rpy, tip):
        if tip is None:
            raise RuntimeError("Нет актуальной привязки кончика (calib/milling_camera_tip.json). "
                               "Измерьте его по трём меткам через experiments.milling.ferret_tip")
        if cut_rpy is None:
            raise RuntimeError("Нужна UCS «по фрезе» (ориентация фрезы из точки 1)")
        self.digest, self.zero, self.ucs = digest, list(zero), list(ucs)
        self.corners = corners
        self.cut_rpy = list(cut_rpy)
        self.tip = np.array(tip, float)
        self.offset = U.rot(*ucs[3:6]).T @ U.rot(*cut_rpy) @ self.tip         # фланец -> кончик, оси UCS
        xy = np.array([p[:2] for m in prog.moves for p in m.pts]).reshape(-1, 2) + np.asarray(zero[:2])
        if not len(xy) or not np.isfinite(xy).all():
            raise RuntimeError("Нет ходов в программе")
        self.prog_lo, self.prog_hi = xy.min(axis=0), xy.max(axis=0)
        if min(self.prog_hi - self.prog_lo) < 10:
            raise RuntimeError("Для карты нужен участок программы от 10 мм по X и Y")
        n = [int(math.ceil((b - a) / STEP)) + 1 for a, b in zip(self.prog_lo, self.prog_hi)]
        if max(n) > 160 or n[0] * n[1] > 20000:
            raise RuntimeError("Слишком большая программа для скана. Разделите её")
        self.path = cut_path(prog, zero)
        self.x = np.linspace(self.prog_lo[0], self.prog_hi[0], n[0]).tolist()
        self.y = np.linspace(self.prog_lo[1], self.prog_hi[1], n[1]).tolist()
        # Узлы с запасом EXT вокруг программы: касания UCS обычно чуть за её краем. Карта (Grid) -- без запаса.
        dx, dy = self.x[1] - self.x[0], self.y[1] - self.y[0]
        self.xe = np.r_[self.x[0] - dx * np.arange(EXT, 0, -1), self.x, self.x[-1] + dx * np.arange(1, EXT + 1)]
        self.ye = np.r_[self.y[0] - dy * np.arange(EXT, 0, -1), self.y, self.y[-1] + dy * np.arange(1, EXT + 1)]
        required = np.zeros((len(self.ye), len(self.xe)), bool)
        self.ext_band = Q.path_mask(prog, self.zero, self.xe, self.ye, PATH_REACH, support=required)
        self.band = self._crop(self.ext_band)
        # Камера может не видеть саму кромку. Послабление только вне опоры
        # интерполяции и только там, где есть все четыре границы UCS.
        inner = Q.interior(self.corners, *np.meshgrid(self.x, self.y), CONTROL_INSET)
        self.cut_support = self._crop(required)
        self.edge = np.zeros_like(self.band) if inner is None else self.band & ~inner & ~self.cut_support
        self.observations = np.zeros_like(self.band, int)
        self.spread = np.zeros_like(self.band, float)
        self.shots, self.poses, self.H = [], [], []
        self._wide_x, self._wide_y = placement.extend(self.xe), placement.extend(self.ye)
        self._wide = []
        self._retaken = {}
        self._retake_info = None
        self.folder = None
        self.return_pose = None
        self.extra_rounds = 0
        self.outside_ucs = False
        self.extension_rounds = 0
        self.extension_pending = None
        self.reuse = self.reuse_dock = None
        self.reuse_clearance = 20.
        # Привязка участвует уже в расчёте позы наклона до кадра 0.
        from rawshan.calib.to_base import calibration
        self.camera_calibration = calibration()
        self.flat_id = scan_reuse.flat_id(FLAT_FILE)
        self.previous_weak = None
        self.verification = self._verify_block = None
        self.conflicts = np.zeros_like(self.band)
        self.off_material = self.kerb = self.off_path = self.kerb_path = np.zeros_like(self.band)
        self.quality = self._progress(self.band & ~self.edge)
        self.start_pose = self.fp = None
        self.grid = self.candidate = self.viewer_grid = None
        self.support = None
        self.control_count = 5
        self.camera_tilt = None    # наклон карты по сдвигам кадров (frame_tilt) или None
        self.adaptive = False
        self.control = []          # контрольные касания после скана: [x, y, z] фланца в UCS
        self.error, self.bias, self.errors, self.controls = "", 0.0, [], []
        self.result = {}
        self.missing = len(self.x) * len(self.y)
        self.preview = [[None] * len(self.x) for _ in self.y]

    @property
    def can_control(self):
        return self.quality["can_control"]

    @property
    def views(self):
        return len(self.shots)

    def target(self):
        return None

    def touch(self, p):
        raise RuntimeError("В режиме скана касаний нет: Z берётся по касаниям UCS")

    def undo(self):
        raise RuntimeError("Нечего отменять. Для нового скана нажмите «Начать заново»")

    # --- съёмка ---

    def capture_draft(self):
        """Private append-only lists. Published arrays of earlier shots are read-only here."""
        draft = copy(self)
        for field in ("shots", "poses", "H", "_wide"):
            setattr(draft, field, list(getattr(self, field)))
        draft.reuse = copy(self.reuse)
        return draft

    def accept_draft(self, draft):
        """Only the machine tick may publish the completed projection."""
        if (draft.views != self.views + 1 or draft.digest != self.digest or
                self.grid is not None or self.candidate is not None or self._verify_block):
            raise RuntimeError("Состояние карты изменилось. Кадр отброшен")
        self.require_setup()
        for field in ("shots", "poses", "H", "_wide", "reuse", "fp", "start_pose", "folder",
                      "pairs", "spread", "merged", "off_material", "kerb", "off_path", "kerb_path",
                      "observations", "holes", "conflicts", "quality", "missing", "preview"):
            setattr(self, field, getattr(draft, field))

    def add_shot(self, shot, pose, *, cancel=None):
        if self.grid is not None or self.candidate is not None:
            raise RuntimeError("Карта уже посчитана. Для нового скана нажмите «Начать заново»")
        if not self.shots:
            self.reuse = None
        if self.reuse and shot.blocked:
            raise RuntimeError(shot.blocked)
        self.require_calibration()
        self.project_shot(shot, pose)
        if cancel is not None and cancel.is_set():
            raise RuntimeError("Съёмка отменена")
        if self.reuse:
            self.reuse["added"] += 1
        self._save(shot, pose)
        self._merge()

    def require_calibration(self):
        from rawshan.calib.to_base import calibration
        if (not np.array_equal(self.camera_calibration, calibration())
                or self.flat_id != scan_reuse.flat_id(FLAT_FILE)):
            raise RuntimeError("Привязка камеры или поправка глубины изменилась. Начните новый скан")

    def require_setup(self):
        """Привязки могут измениться между съёмкой, применением и запуском."""
        self.require_calibration()
        if not np.array_equal(self.tip, tip_flange()):
            raise RuntimeError("Вылет инструмента изменился. Начните новый скан")

    def project_shot(self, shot, pose):
        """Пересчитать узлы по сырым пикселям. Запись и сшивка выполняются вызывающей стороной."""
        if not self.shots:
            good = float(np.count_nonzero(shot.depth)) / shot.depth.size
            fp = footprint(shot)
            if shot.blocked or fp is None or good < MIN_DEPTH:
                raise RuntimeError(f"В кадре 0 мало глубины ({good:.0%}): засвет или далеко. Наклоните камеру на "
                                   "10-15° и/или поставьте её в 220-280 мм от детали, снимите снова")
            dist = float(np.median(shot.depth[shot.depth > 0]))
            if not DEPTH_RANGE[0] <= dist <= DEPTH_RANGE[1]:
                far = dist > DEPTH_RANGE[1]
                raise RuntimeError(f"Камера {'далеко' if far else 'близко'}: до детали {dist:.0f} мм, нужно "
                                   f"{DEPTH_RANGE[0]:.0f}-{DEPTH_RANGE[1]:.0f}. Сдвиньте руку по Z{'−' if far else '+'} "
                                   f"детали на {abs(dist - 250):.0f} мм и снимите снова")
            # Путь задан положениями фланца при касании, а проекция видит физическую деталь.
            self.fp = tuple(edge - self.offset[:2] for edge in fp)
            self.start_pose = list(pose)
        # Одна проекция на снимок. В модель Z, план и сшивку идёт прежнее окно.
        wide = (np.full((len(self._wide_y), len(self._wide_x)), np.nan) if shot.blocked else
                sample_heights(shot, self._wide_x, self._wide_y, self.offset))
        pad = placement.PAD
        H = wide[pad:-pad, pad:-pad]
        if self.reuse and not np.isfinite(H).any():
            raise RuntimeError("В дополнительном кадре нет измерений на карте")
        self._wide.append(wide)
        self.shots.append(shot)
        self.poses.append(list(pose))
        self.H.append(H)

    def _save(self, shot, pose):
        try:
            if self.folder is None:
                name = time.strftime("%Y%m%d_%H%M%S") + "_mill"
                os.makedirs(OUT, exist_ok=True)
                if self.reuse:
                    # Оставляем исходные кадры на месте в их собственной UCS.
                    self.folder = tempfile.mkdtemp(prefix=name + "_reuse_", dir=OUT)
                    with open(os.path.join(self.folder, "reuse.json"), "w", encoding="utf-8") as f:
                        json.dump(dict(source=self.reuse["source"], frames=self.reuse["original"],
                                       ucs=self.ucs, zero=self.zero, digest=self.digest), f)
                else:
                    path = os.path.join(OUT, name)
                    try:
                        os.mkdir(path)
                    except FileExistsError:
                        # Повторный запуск в ту же секунду не должен подменять архив.
                        path = tempfile.mkdtemp(prefix=name + "_", dir=OUT)
                    self.folder = path
            d = os.path.join(self.folder, f"shot_{len(self.shots) - 1:02d}")
            os.mkdir(d)
            np.savez_compressed(os.path.join(d, "depth.npz"), depth=np.round(shot.depth * 20).astype(np.uint16))
            k = shot.intr
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = shot.R, shot.t
            with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as f:
                json.dump(dict(flange=list(pose), transform=T.tolist(), info=shot.info, blocked=shot.blocked,
                               intr=dict(width=k.width, height=k.height, fx=k.fx, fy=k.fy, cx=k.cx, cy=k.cy)), f)
        except Exception:      # noqa: BLE001 -- журнал кадров только для разбора, карту не останавливает
            pass

    def _active(self):
        # Keep raw shots, matrices and their original shot_NN numbering for audit.
        return [np.full_like(h, np.nan) if i in self._retaken else h for i, h in enumerate(self.H)]

    def _merge(self):
        active = self._active()
        anchor = next((i for i, h in enumerate(self.H) if np.isfinite(h).any()), 0)
        dz, self.pairs = stitch(active, self._retaken.get(anchor, anchor))
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)       # узлы, которых не видел ни один кадр
            stack = np.stack([h + d for h, d in zip(active, dz)])
            Z = np.nanmedian(stack, axis=0)
            self.spread = self._crop(robust_spread(stack, Z) if ROBUST_SPREAD else
                                     np.nanmax(stack, axis=0) - np.nanmin(stack, axis=0))
        self.merged = despeckle(Z)
        # У первого ракурса может ещё не быть опорной плоскости. Не прерывать
        # сбор кадров, но запретить применение, если и итог не определён.
        edge_error = None
        try:
            off, kerb = material_edge(self.merged, self.xe, self.ye)
        except RuntimeError as exc:
            edge_error = str(exc)
            off = kerb = np.zeros_like(self.merged, bool)
        # Расчётную высоту допустимо достроить только вне опоры реза.
        self.merged = np.where(off | kerb, np.nan, self.merged)
        self.off_material, self.kerb = self._crop(off), self._crop(kerb)
        cut = self._path_nodes()
        self.off_path = cut & self.off_material
        self.kerb_path = cut & self.kerb
        crop = self._crop(self.merged)
        self.observations = self._crop(np.isfinite(stack).sum(axis=0))
        self.observations[~np.isfinite(crop)] = 0
        self.holes = self.band & ~self.edge & (self.observations == 0) & ~self.off_material & ~self.kerb
        self.conflicts = self.band & (self.spread > NODE_CONFLICT) & ~self.off_material & ~self.kerb
        self.quality = self._progress(self.holes)
        self.quality["edge_error"] = edge_error
        self.missing = int(np.isnan(crop).sum())
        self.preview = [[round(float(v), 3) if np.isfinite(v) else None for v in row] for row in crop]
        return dz

    def _placement(self, dz, *, full=False, fixed_delta=None):
        """Внешние кадры подключаем только после проверки их общей сшивки."""
        wide = len(self._wide) == len(self.H)
        xs, ys = (self._wide_x, self._wide_y) if wide else (self.xe, self.ye)
        stack = np.stack([h + dz[i] for i, h in enumerate(self._wide if wide else self.H)
                          if i not in self._retaken and (full or np.isfinite(self.H[i]).any())])
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            median = np.nanmedian(stack, axis=0)
        z = despeckle(median)
        reference = np.ones_like(z, bool)
        if wide:
            p = placement.PAD
            reference[:] = False
            reference[p:-p, p:-p] = True
            # Выбросы на внешней границе исходной сетки оцениваются так же, как при сшивке.
            z[p:-p, p:-p] = despeckle(median[p:-p, p:-p])
        off, kerb = material_edge(z, xs, ys, reference=reference)
        spread = robust_spread(stack, median)
        fit = placement.suggest(xs, ys, np.isfinite(z), off, kerb, np.isfinite(stack).sum(axis=0),
                                spread > NODE_CONFLICT, self.cut_support, self.path, self.zero, self.corners,
                                fixed_delta=fixed_delta, scout=wide and self.fp is not None)
        if fit["status"] == "preview" and fit["corners"] and not fit["inside_ucs"]:
            fit["extension"] = scan_extension.propose(self, fit, z)
            fit["reason"] = f"Рисунку не хватает {fit['outside_mm']:g} мм в текущей UCS."
        return fit

    def finish_extension(self, first, count, delta):
        """Сшиваем поля отдельно. Результат годится только для примерки, никогда для реза."""
        if (first < 2 or not 1 <= count <= EXTRA_MAX or self.views != first + count
                or len(self._wide) != self.views or self._verify_block
                or any(not np.isfinite(h).any() for h in self._wide[first:])):
            raise RuntimeError("Неполная досъёмка или кадр без данных")
        active = [np.full_like(h, np.nan) if i in self._retaken else h for i, h in enumerate(self._wide)]
        anchor = next(i for i, h in enumerate(active) if np.isfinite(h).any())
        dz, pairs = stitch(active, anchor)
        if not np.all(np.abs(dz) <= MAX_SEAM):
            raise RuntimeError("Слишком большой перепад кадров досъёмки")
        check_overlaps(active, dz, pairs)
        fit = self._placement(dz, full=True, fixed_delta=delta)
        if not fit.get("extension"):
            raise RuntimeError("После досъёмки положение рисунка не подтверждено. Проверьте кромку и привязку")
        self.error = fit["extension"]["reason"]
        self.quality.update(state="blocked", note=self.error, placement=fit, can_control=False,
                            can_rescan=False, eligible_verify=False, extra=[])

    def extension(self, stage):
        fit = self.quality.get("placement") or {}
        ext = fit.get("extension") or {}
        if (self.quality["state"] != "blocked" or fit.get("status") != "preview"
                or fit.get("inside_ucs") is not False or ext.get("status") != stage
                or self.candidate is not None or self.grid is not None or self._verify_block):
            raise RuntimeError("Нет подтверждённого плана расширения UCS. Проверьте текущий этап")
        return fit, ext

    def _path_nodes(self):
        """Узлы карты (без запаса), ближайшие к точкам реза."""
        mask = np.zeros((len(self.y), len(self.x)), bool)
        if self.path is None or not len(self.path):
            return mask
        dx, dy = self.x[1] - self.x[0], self.y[1] - self.y[0]
        i = np.clip(np.rint((self.path[:, 0] - self.x[0]) / dx).astype(int), 0, len(self.x) - 1)
        j = np.clip(np.rint((self.path[:, 1] - self.y[0]) / dy).astype(int), 0, len(self.y) - 1)
        mask[j, i] = True
        return mask

    def _crop(self, Z):
        return Z[EXT:EXT + len(self.y), EXT:EXT + len(self.x)]

    def _progress(self, holes):
        total, weak = int(self.band.sum()), int(holes.sum())
        edge = int((self.edge & (self.observations == 0) & ~self.off_material & ~self.kerb).sum())
        measured = int((self.band & (self.observations > 0)).sum())
        # При смещении между узлами в билинейном расчёте участвует до четырёх
        # высот, даже если ближайшая из них целиком на материале.
        material = Q.material_report(self.x, self.y, self.band, self.cut_support, self.off_material,
                                     self.kerb, self.off_path, EDGE_DROP_MM)
        # A disputed node can also have been rejected by despeckle. Count it only once.
        consistent = measured - int((self.conflicts & (self.observations > 0)).sum())
        return dict(state="collecting", path_nodes=total, measured=measured, edge_missing=edge,
                    material_edge=material,
                    scan_id=os.path.basename(self.folder) if self.folder else None,
                    coverage=round(100 * measured / total, 2),
                    consistent=consistent, consistent_coverage=round(100 * consistent / total, 2),
                    single=int((self.band & (self.observations == 1)).sum()), weak=weak,
                    conflict=int(self.conflicts.sum()), zones=[], extra=[], can_rescan=False, note="",
                    eligible_verify=False, can_control=False, round=self.extra_rounds)

    def require_return(self, m, pose, *, expected=None):
        """Повтор и смена XY относятся только к текущей серии после возврата."""
        if (self.return_pose is None or self.views != len(self.H) or self.views < 2 or
                len(self.poses) != self.views or self._verify_block):
            raise RuntimeError("Нет завершённого скана после возврата")
        if (not np.array_equal(self.ucs, m.ucs) or not np.array_equal(self.cut_rpy, m.fixed_rpy)
                or not np.array_equal(self.zero, m.zero) or not np.array_equal(self.tip, tip_flange())):
            raise RuntimeError("Настройки UCS, ноль или привязка изменились. Начните новый скан")
        self.require_calibration()
        if expected is None:
            expected = self.return_pose
        if (math.dist(pose[:3], expected[:3]) > G.POSE_TOL or U.axis_angle_deg(pose, expected) > .1):
            raise RuntimeError("Поза после скана изменилась. Начните новый скан")

    def abort_scan(self, reason=None):
        """Зафиксировать отмену независимо от того, успел ли фоновый поток вернуть последний кадр."""
        self.return_pose = self.candidate = self.grid = self.viewer_grid = self.verification = None
        self.extension_pending = None
        self.quality.pop("placement", None)
        self._verify_block = self.error = reason or "Обход прерван. Для новой карты начните скан заново"
        self.quality.update(state="blocked", note=self.error, can_rescan=False, can_control=False,
                            eligible_verify=False, extra=[])

    def _repeat_views(self, frames):
        """Only complete local groups, only once, from an unchanged returned scan."""
        if (self.extra_rounds or self.control or self.return_pose is None or self.start_pose is None
                or self.fp is None or len(self.poses) != self.views or len(self.H) != self.views
                or not 2 <= len(frames) <= EXTRA_MAX
                or len(frames) >= sum(np.isfinite(h).any() for h in self.H)):
            return []
        center = np.mean(self.fp, axis=0)
        start = np.asarray(U.to_ucs(self.ucs, self.start_pose[:3]))
        extra = []
        for i in frames:
            p = self.poses[i]
            xyz = np.asarray(U.to_ucs(self.ucs, p[:3]))
            if (not np.isfinite(p).all() or abs(xyz[2] - start[2]) > G.POSE_TOL
                    or U.axis_angle_deg(p, self.start_pose) > .1):
                return []
            x, y = center + (xyz - start)[:2]
            extra.append(dict(x=float(x), y=float(y), frame=i))
        return extra

    def _replace_views(self, first, frames, mask, peak):
        """Commit a complete group after returning. No per-pixel selection of the best Z."""
        replacements = dict(zip(frames, range(first, self.views)))
        if self.views != first + len(frames) or len(replacements) != len(frames):
            raise RuntimeError("Получены не все ракурсы спорной зоны")
        for old, new in replacements.items():
            a, b = self.poses[old], self.poses[new]
            if (not np.isfinite(b).all() or math.dist(a[:3], b[:3]) > G.POSE_TOL
                    or U.axis_angle_deg(a, b) > .1):
                raise RuntimeError(f"Не воспроизведена поза кадра {old}")
            required = mask & np.isfinite(self._crop(self.H[old]))
            if not np.isfinite(self._crop(self.H[new])[required]).all():
                raise RuntimeError(f"Кадр {new} не измерил все спорные узлы кадра {old}")
        before = np.zeros_like(mask)
        after = np.zeros_like(mask)
        for i, h in enumerate(self.H):
            valid = np.isfinite(self._crop(h))
            if i < first:
                before |= valid
            if i not in replacements:
                after |= valid
        if (self.band & before & ~after).any():
            raise RuntimeError("При повторе потеряны измеренные узлы в полосе реза")
        self._retaken = replacements
        self._retake_info = dict(original=list(frames), replacement=list(replacements.values()),
                                 conflict=int(mask.sum()), peak_mm=peak)

    def _supplement(self):
        if self.fp is None or self.start_pose is None or self.extra_rounds >= EXTRA_ROUNDS:
            return []
        if self.previous_weak is not None and self.quality["weak"] >= self.previous_weak:
            return []
        center = np.mean(self.fp, axis=0)
        start = np.asarray(U.to_ucs(self.ucs, self.start_pose[:3]))
        previous = [center + (np.asarray(U.to_ucs(self.ucs, pose[:3])) - start)[:2] for pose in self.poses]
        # При воспроизведении отдельных матриц высот без записанных поз оцениваем
        # покрытие в пределах программы. ScanGuide требует реальную позу возврата.
        bounds = ((np.min(previous, axis=0), np.max(previous, axis=0)) if previous
                  else (self.prog_lo, self.prog_hi))
        size = (self.fp[1] - self.fp[0]) * USABLE
        extra = Q.cover(self.x, self.y, self.holes, self.observations > 0, size, bounds,
                        previous or [center], EXTRA_MAX)
        return [dict(x=x, y=y) for x, y in extra]

    def _positions(self, centers):
        c0 = np.mean(self.fp, axis=0)
        start = np.asarray(U.to_ucs(self.ucs, self.start_pose[:3]))
        return [("frame", [float(start[0] + x - c0[0]), float(start[1] + y - c0[1]), float(start[2])])
                for x, y in centers]

    def plan_stops(self, rescan=False):
        """Позиции фланца (оси UCS) для кадров: сдвиг от кадра 0 параллельно детали, высота та же."""
        if self.fp is None:
            raise RuntimeError("Сначала снимите кадр 0")
        if rescan:
            if not self.quality["can_rescan"] or self.grid is not None or self.candidate is not None:
                raise RuntimeError("Нет участков для досъёмки. Проверьте состояние карты")
            return self._positions((p["x"], p["y"]) for p in self.quality["extra"])
        lo, hi = self.prog_lo - MARGIN, self.prog_hi + MARGIN
        c0 = np.mean(self.fp, axis=0)
        half = (self.fp[1] - self.fp[0]) * USABLE / 2
        # Даже у пустой рамки нужен измеренный центр и четыре контрольных угла.
        targets = np.vstack((self.path, _control_positions(self.path)))
        centers = plan_centers(lo, hi, (c0 - half, c0 + half), targets)
        # Длинный G1 имеет только два конца. Проверяем всю полосу между ними.
        if len(centers) < MAX_FRAMES:
            missing = self.band.copy()
            for a, b in centers:
                missing &= ((np.abs(np.asarray(self.x) - a) > half[0]) |
                            (np.abs(np.asarray(self.y)[:, None] - b) > half[1]))
            low, high = np.minimum(lo + half, (lo+hi)/2), np.maximum(hi - half, (lo+hi)/2)
            centers.extend(Q.cover(self.x, self.y, missing, None, 2*half, (low, high),
                                   centers, MAX_FRAMES + 1 - len(centers)))
        # On a small job frame 0 can see the table beside the drawing.
        # Add a stop ON the already planned segment, never beyond the centre.
        # Keep both working footprints over the entire drawing.
        if (len(centers) == 1 and len(self.H) == 1 and
                np.count_nonzero(self.observations[self.band]) < 5 and
                np.all(hi - lo <= 2 * half)):
            target = np.asarray(centers[0])
            toward_start = c0 - target
            distance = float(np.linalg.norm(toward_start))
            if distance >= 10.0:
                centers.insert(0, tuple(target + toward_start * (min(8., MARGIN) / distance)))
        if len(centers) > MAX_FRAMES:
            raise RuntimeError(f"Нужно {len(centers)} кадров (больше {MAX_FRAMES}). Отведите камеру дальше")
        return self._positions(centers)

    # --- расчёт ---

    def solve(self):
        """Сшивка, подгонка к касаниям UCS, проверка, заполнение -> candidate или error."""
        if self._verify_block:
            self.error = self._verify_block
            return
        self.error, self.result, self.errors, self.bias = "", {}, [], 0.
        self.grid = self.candidate = self.viewer_grid = None
        self.support = None
        self.quality.pop("failed_touches", None)
        touches = []
        self.camera_tilt = None
        self.quality.update(can_control=False, eligible_verify=False, can_rescan=False)
        self.verification = None
        try:
            if len(self.H) < 2:
                raise RuntimeError("Мало кадров для карты")
            dz = self._merge()
            active = self._active()
            q = self.quality
            report = Q.stitch_report([self._crop(h) for h in active], dz, self.conflicts,
                                     self.x, self.y, NODE_CONFLICT)
            for i in self._retaken:
                report["offsets_mm"][i] = None
            # pair_count describes conflicts only, not geometrical overlap.
            report.update(frame_nodes=[int(np.isfinite(self._crop(h)).sum()) for h in active],
                          overlap_pairs=[dict(frames=[i, j], nodes=n) for i, j, n, _ in self.pairs],
                          connected=Q.connected(active, self.pairs))
            worst = int(np.argmax(np.abs(dz)))
            report.update(shift_limit_mm=MAX_SEAM, max_shift_mm=float(abs(dz[worst])),
                          max_shift_frame=worst, shift_blocked=bool(abs(dz[worst]) > MAX_SEAM),
                          cut_rpy=self.cut_rpy, tip_flange_mm=self.tip.tolist(),
                          offset_ucs_mm=self.offset.tolist(), trend=None)
            if report["connected"] and len(self.poses) == len(active):
                ids = [i for i, h in enumerate(active) if np.isfinite(h).any()]
                base = self.poses[ids[0]]
                if all(U.axis_angle_deg(base, self.poses[i]) <= .1 for i in ids):
                    xyz = np.array([U.to_ucs(self.ucs, self.poses[i][:3]) for i in ids])
                    if np.ptp(xyz[:, 2]) <= G.POSE_TOL:
                        report["trend"] = Q.shift_trend(xyz[:, :2], dz[ids], NODE_CONFLICT)
                        if ids[0] == 0 and not self._retaken:
                            self.camera_tilt = frame_tilt(xyz[:, :2], dz[ids])
            q.update(stitch=report, retake=self._retake_info, hole_zones=Q.zones(self.holes, self.x, self.y))
            q["zones"] = Q.zones(self.conflicts, self.x, self.y) if self.conflicts.any() else q["hole_zones"]
            Z = self.merged
            xs, ys = self.xe, self.ye
            notes = []
            if report["shift_blocked"]:
                trend = report["trend"]
                advice = ("Проверьте крепление камеры и неподвижность при съёмке. "
                          "Повторите привязку камеры и кончика")
                if trend and trend["systematic"]:
                    advice = (f"Поправка зависит от положения руки. Эквивалентный наклон "
                              f"{trend['angle_deg']:.2f}°. " + advice)
                raise RuntimeError(f"Кадры расходятся по Z. Для кадра {worst} нужна поправка {dz[worst]:+.3f} мм "
                                   f"при пределе {MAX_SEAM:g} мм. " + advice)
            seam_error = check_overlaps(active, dz, self.pairs)
            report["p90_max_mm"] = seam_error
            if q["edge_error"]:
                raise RuntimeError(q["edge_error"])
            material = q["material_edge"]
            if material and material["blocked"]:
                if self.reuse:
                    raise RuntimeError("В новой UCS рез попал на фон или кромку. Проверьте деталь и привязку камеры")
                try:
                    q["placement"] = self._placement(dz)
                except RuntimeError as err:
                    # Неоднозначные уровни на внешних полях исключают предложение.
                    q["placement"] = dict(status="unavailable", reason=str(err))
                x0, y0, x1, y1 = material["bounds_mm"]
                why = ("По скану рисунок заходит за край материала" if material["off_path"] else
                       "У кромки нет надёжной опоры для расчёта Z")
                raise RuntimeError(f"{why}. Опорных узлов ниже поверхности более чем на {EDGE_DROP_MM:g} мм "
                                   f"— {material['support_off']}, у кромки — {material['support_kerb']}. "
                                   f"Область в UCS X {x0:g}…{x1:g}, Y {y0:g}…{y1:g} мм. "
                                   "Сверьте границы рисунка на детали, ноль и привязку камеры к кончику. "
                                   "После проверки повторите скан")
            if self.outside_ucs:
                q["placement"] = self._placement(dz, fixed_delta=(0., 0.))
                raise RuntimeError("Рез выходит за углы UCS. Скан только для примерки. " + q["placement"]["reason"])
            if self.reuse:
                scan_reuse.plan(self)
            share = float(self.conflicts.sum()) / max(1, int(self.band.sum()))
            cluster = conflict_cluster(self.conflicts) if self.conflicts.any() else 0
            # An isolated disagreement can still put the median outside the
            # tolerance of both observations right under the cutter.
            severe = self.cut_support & self.conflicts & (self.spread > 2 * NODE_CONFLICT)
            if (self.conflicts.any() and not severe.any() and
                    share <= CONFLICT_SHARE and cluster < CONFLICT_CLUSTER):
                notes.append(f"{int(self.conflicts.sum())} отдельных узлов у реза с разбросом кадров больше "
                             f"{NODE_CONFLICT:g} мм ({100 * share:.1f} %, пятна до {cluster}) -- взята медиана кадров")
            elif self.conflicts.any():
                q["extra"] = self._repeat_views(report["participants"])
                q["can_rescan"] = bool(q["extra"])
                a, b = report["worst"]["frames"]
                peak = f"{report['peak_mm']:.3f}"
                if float(peak) <= NODE_CONFLICT:
                    peak = f"чуть больше {NODE_CONFLICT:g}"
                if q["extra"]:
                    advice = "Не меняйте позу и деталь. Рассчитайте повтор спорных ракурсов"
                else:
                    n = len(report["participants"])
                    reason = ("Повтор уже выполнен. " if self._retaken else
                              f"Нужен повтор {n} ракурсов при лимите {EXTRA_MAX}. " if n > EXTRA_MAX else "")
                    advice = reason + "Проверьте крепления. Начните новый скан или выберите «Точный»"
                raise RuntimeError(f"После сшивки {q['conflict']} узлов с разбросом больше {NODE_CONFLICT:g} мм. "
                                   f"Максимум {peak} мм между кадрами {a} и {b}. " + advice)
            if self.holes.any():
                q["extra"] = self._supplement()
                q["can_rescan"] = bool(q["extra"])
                advice = ("Рассчитайте досъёмку, не меняя положения руки и детали" if q["extra"] else
                          "Нет подходящих ракурсов или улучшения. Начните новый скан либо выберите «Точный»")
                raise RuntimeError(f"В полосе реза {q['weak']} узлов без опоры. " + advice)
            # Не позволять плоскости поправки скрыть превышение до подвода.
            try:
                scan_extension.check_approach_heights(self._crop(Z))
            except ValueError as exc:
                raise RuntimeError(str(exc)) from exc
            self.support = support_map(self, dz)
            self.quality.update(can_control=True)
            points = [(n, c) for n, c in enumerate(self.corners, 1) if c is not None]
            points += [(f"К{k}", c) for k, c in enumerate(self.control, 1)]
            for n, c in points:
                z, dist = map_at(Z, xs, ys, c[0], c[1])
                touches.append(dict(n=n, xy=list(c[:2]), z=float(c[2]), map_z=z,
                                    raw=None if z is None else z - c[2], dist=dist))
            have = [t for t in touches if t["raw"] is not None]
            if self.control and (len(self.control) != self.control_count or any(
                    t["raw"] is None for t in touches if isinstance(t["n"], str))):
                count = {1: "Нужно контрольное касание", 7: "Нужны все семь контрольных касаний"}.get(
                    self.control_count, "Нужны все пять контрольных касаний")
                raise RuntimeError(f"{count} на измеренной части карты")
            single = len(self.control) == 1
            if single and self.camera_tilt is None:
                raise RuntimeError(NO_TILT)
            pts = [(t["xy"][0], t["xy"][1], t["raw"]) for t in have]
            if len(pts) < 4 and not single:
                raise RuntimeError(f"Касаний с данными {len(pts)}. Для проверки карты нужны контрольные касания (1 или 5)")
            xy = np.array([t["xy"] for t in have])
            for i in range(0 if single else len(xy)):
                other = np.delete(xy, i, axis=0)
                if np.linalg.matrix_rank(other - other.mean(axis=0)) < 2:
                    raise RuntimeError("Касания не позволяют проверить наклон карты. Проверьте контрольные точки")
            if single:                                    # высота -- по касанию, наклон -- по сдвигам кадров
                sx, sy = self.camera_tilt
                cx, cy, raw = pts[-1]
                plane = np.array([raw - sx * cx - sy * cy, sx, sy])
            else:
                plane = fit_plane(pts)
            tilt = math.degrees(math.atan(math.hypot(plane[1], plane[2])))
            if single:
                fix = lambda X, Y: plane[0] + plane[1] * np.asarray(X, float) + plane[2] * np.asarray(Y, float)  # noqa: E731
                for t in have[:-1]:                       # углы UCS -- только для сведения
                    t["loo"] = t["raw"] - float(fix(*t["xy"]))
                loo = [abs(t["loo"]) for t in have[:-1]]
                notes.append("Форма и наклон по камере, высота по касанию в центре. До применения проверьте высоту "
                             "в 3 точках")
                if loo and max(loo) > MAX_LOO:
                    far = max(have[:-1], key=lambda t: abs(t["loo"]))
                    text = f"Угол UCS {far['n']} расходится с картой на {-far['loo']:+.2f} мм"
                    if max(loo) > CORNER_GROSS:
                        raise RuntimeError(text + f" (предел {CORNER_GROSS:g} мм). Проверьте, что деталь не сдвинута "
                                           "и загружена её UCS")
                    notes.append(text + ". Высоту карты он не меняет")
            else:
                fix = surface_fix(pts)
                for t in have:
                    others = [p for q, p in zip(have, pts) if q is not t]
                    if len(others) >= 3:
                        t["loo"] = t["raw"] - float(surface_fix(others)(*t["xy"]))
                loo = [abs(t["loo"]) for t in have if "loo" in t]
                notes.append(f"Касаний с данными {len(have)}. Поправка проходит через все касания. "
                             f"При исключении одного ошибка до {max(loo):.2f} мм")
            if not self.control:
                notes.append("Внутренние точки не проверены касанием. Для гравировки выполните контрольные касания (5)")
            if not single and loo and max(loo) > MAX_LOO:
                peak = max(have, key=lambda t: abs(t["loo"]))
                x, y = peak["xy"]
                raise RuntimeError(f"Карта расходится с касаниями до {max(loo):.2f} мм (допуск {MAX_LOO}). "
                                   f"Максимум при исключении точки {peak['n']} (X {x:.2f}, Y {y:.2f}). "
                                   "Сверьте касания и скан")
            X, Y = np.meshgrid(xs, ys)
            Zfit = Z - fix(X, Y)
            cover = float(np.isfinite(self._crop(Zfit)).mean())
            filled, _, _ = fill(Zfit, xs, ys, None)  # correction preserves the support mask
            filled = self._crop(filled)
            candidate = Grid(self.x, self.y, filled)
            # Retain one fully measured ring for the finite cutter radius in the 3D viewer.
            # Do not extend the travel grid or extrapolate past the measured surface.
            self.viewer_grid = None
            halo = slice(EXT - 1, 1 - EXT)
            border = Zfit[halo, halo].copy()
            border[1:-1, 1:-1] = filled
            if np.isfinite(border).all():
                try:
                    self.viewer_grid = Grid(xs[halo].tolist(), ys[halo].tolist(), border)
                except RuntimeError:
                    notes.append("Внешний край карты не прошёл проверку. В 3D показана только рабочая область")
            for t, (_, c) in zip(touches, points):
                if t["raw"] is not None and candidate.inside(*c[:2]):
                    err = candidate(*c[:2]) - c[2]
                    t["final"] = round(err, 4)
                    if not single and abs(err) > MAX_TOUCH_ERROR:    # плоскость не обязана пройти через касания
                        raise RuntimeError(f"Итоговая сетка расходится с касанием {t['n']} на {err:+.3f} мм. "
                                           "Проверьте касания и скан")
            if len(self.control) == 5 and max(loo) > .15:
                notes.append("Заметное расхождение. Проверьте касания. " +
                             ("Можно добавить ещё две точки до применения карты." if self.adaptive else
                              "Рассмотрите адаптивный обход из 7 точек."))
            self.bias, self.errors = float(plane[0]), [t.get("loo", 0.0) for t in have[1:]]
            self.result = dict(touches=touches, tilt=round(tilt, 2), shift=round(float(plane[0]), 2),
                               control=len(self.control), seam_error=round(seam_error, 3),
                               seams=[None if i in self._retaken else round(float(v), 2) for i, v in enumerate(dz)],
                               cover=round(100 * cover, 1),
                               loo=round(max(loo), 3) if loo else None, notes=notes, folder=self.folder)
            self.preview = [[round(float(v), 3) for v in row] for row in filled]
            self.missing = 0
            self.candidate = candidate
            edge = self.quality["edge_missing"]
            if material:
                edge += material["off_band"] + material["kerb_band"]
            note = (f"Не измерены {edge} краевых узлов вне опоры реза" if edge else
                    "Вся полоса реза измерена. Покрытие не гарантирует точность Z")
            self.quality.update(state="ok", can_control=True,
                                eligible_verify=single or (len(self.control) in (5, 7) and
                                                           len(have) == len(self.control) + max(2, len(self.corners) -
                                                                                                self.corners.count(None))),
                                note=note)
        except RuntimeError as e:
            self.error = str(e)
            if touches:
                # A rejected measurement must never look like an applicable result.
                self.quality["failed_touches"] = touches
            self.quality.update(state="rescan" if self.quality["can_rescan"] else "blocked", note=self.error)

    def _begin_touches(self):
        # Если оператор остановит обход, прежний результат уже неприменим.
        grid = self.candidate
        self.candidate = self.grid = self.verification = None
        self._verify_block = self.error = "Обход не завершён. Если он прерван, повторите контрольные касания"
        self.quality.update(eligible_verify=False, state="blocked", note=self.error, can_control=True)
        return grid

    def verify(self, touches):
        """Сравнение с исходной картой, без повторного фитирования. Точки в UCS."""
        targets = verify_targets(self, len(touches))
        return self._finish_verify(touches, targets, self._begin_touches())

    def _finish_verify(self, touches, targets, grid):
        if not targets or len(touches) != len(targets):
            raise RuntimeError("Независимая проверка не завершена")
        points, deltas = [], []
        for (x, y, z), target in zip(touches, targets):
            if (not np.isfinite([x, y, z]).all() or math.dist((x, y), target) > .2
                    or abs(z) > G.MAX_Z):
                raise RuntimeError("Проверьте положение в независимой точке")
            predicted = float(grid(x, y))
            delta = float(z - predicted)
            points.append(dict(x=round(float(x), 3), y=round(float(y), 3), actual=round(float(z), 4),
                               predicted=round(predicted, 4), delta=round(delta, 4)))
            deltas.append(delta)
        peak = max(map(abs, deltas))
        self.verification = dict(points=points, max_abs=round(peak, 4), bias=round(float(np.mean(deltas)), 4),
                                 rms=round(float(np.sqrt(np.mean(np.square(deltas)))), 4),
                                 passed=peak <= VERIFY_TOL + 1e-9, tolerance=VERIFY_TOL)
        if self.verification["passed"]:
            self.error, self._verify_block = "", None
            self.candidate = grid
            self.quality.update(state="ok", eligible_verify=True, note="В проверенных точках карта в допуске")
        else:
            self._verify_block = self.error = (f"Независимые касания расходятся с картой до {peak:.4f} мм "
                                               f"(порог {VERIFY_TOL:g} мм). Повторите контрольные касания или скан")
            self.quality.update(state="blocked", note=self.error)
        return self.verification

    @property
    def outline(self):
        """Углы UCS для границ. Не снятые (UCS по камере) -- по габариту реза, касаниями они не считаются."""
        if all(p is not None for p in self.corners):
            return self.corners
        (x0, y0), (x1, y1) = self.path.min(axis=0) - CONTROL_INSET, self.path.max(axis=0) + CONTROL_INSET
        return [[x0, y0, 0.], [x1, y0, 0.], [x0, y1, 0.], [x1, y1, 0.]]

    @property
    def need_verify(self):
        """Одно касание: углы UCS ошибку не ловят, поэтому без проверки в 3 точках карту не применять."""
        v = self.verification
        return len(self.control) == 1 and not (v and v["passed"] and len(v["points"]) >= 3)

    @property
    def can_extend(self):
        return bool(self.adaptive and self.grid is None and self.candidate is not None
                    and self.can_control and len(self.control) == 5 and not self.error)

    def snapshot(self):
        z = self.grid.z if self.grid is not None else self.preview
        halo = self.viewer_grid if self.grid is not None else None
        ring = None
        if halo:
            ring = dict(bottom=halo.z[0], top=halo.z[-1], sides=[[r[0], r[-1]] for r in halo.z[1:-1]])
        return dict(viewer_ring=ring,
                    frame_info=self.shots[-1].info if self.shots else "", preview_only=False, mark_mode=False,
                    fit_mm=None, mode=self.mode, size=0, x=self.x, y=self.y, digest=self.digest, z=z,
                    target=None, tolerance=0, missing=self.missing, views=self.views, image=False, count=0,
                    bias=self.bias, errors=self.errors, error=self.error, applicable=self.candidate is not None,
                    ready=self.grid is not None, scan=dict(self.result, support=self.support, can_extend=self.can_extend, need_verify=self.need_verify, frames=self.views, can_control=self.can_control,
                                                          quality=dict(self.quality, eligible_verify=(
                                                              self.grid is None and self.quality["eligible_verify"])),
                                                          verification=self.verification,
                                                          outside_ucs=self.outside_ucs, first=self.start_pose is not None,
                                                          reuse=dict(self.reuse) if self.reuse else None))


def look_point(m, pose):
    """Где ось камеры глубины пересекает плоскость UCS (база, мм). None -- нет калибровки или не смотрит."""
    from rawshan.calib.to_base import calibration
    cal = calibration()
    if cal is None:
        return None
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = U.rot(*pose[3:6]), pose[:3]
    cam = T @ np.asarray(cal[0], float) @ np.asarray(cal[1], float)
    o, z = cam[:3, 3], cam[:3, 2]
    n = U.rot(*m.ucs[3:6])[:, 2]
    den = float(n @ z)
    if abs(den) < 1e-3:
        return None
    t = float(n @ (np.asarray(m.ucs[:3], float) + n * m.survey.offset[2] - o)) / den
    return o + t * z if 50 < t < 600 else None


def _look_diag(m, pose):
    """Для сообщения: куда смотрит камера (угол к нормали UCS, расстояние по оси до плоскости)."""
    try:
        from rawshan.calib.to_base import calibration
        cal = calibration()
        if cal is None:
            return "нет calib/hand_eye.json или color_depth.json"
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = U.rot(*pose[3:6]), pose[:3]
        cam = T @ np.asarray(cal[0], float) @ np.asarray(cal[1], float)
        n = U.rot(*m.ucs[3:6])[:, 2]
        den = float(n @ cam[:3, 2])
        t = float(n @ (np.asarray(m.ucs[:3], float) + n * m.survey.offset[2] - cam[:3, 3])) / den if abs(den) > 1e-9 else float("inf")
        return f"угол к нормали {math.degrees(math.acos(min(1.0, abs(den)))):.0f}°, до плоскости {t:.0f} мм"
    except Exception as exc:      # noqa: BLE001 -- только подсказка в тексте ошибки
        return str(exc)


def _axis_rot(a, deg):
    a = np.asarray(a, float) / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    t = math.radians(deg)
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


def tilt_pose(m, pose, deg=AUTO_TILT_DEG):
    """Поза фланца с камерой, наклонённой вокруг оси X или Y UCS через точку, куда она смотрит: кадр остаётся
    на том же месте детали. Перебор: оси X/Y, обе стороны, deg / 10 / 8° -- достижимая, с кончиком не ближе
    TURN_TIP_CLEAR; из них -- с наибольшим наклоном, затем с кончиком дальше от детали."""
    P = look_point(m, pose)
    if P is None:
        raise RuntimeError("Автонаклон: камера не смотрит на плоскость UCS или нет калибровки камеры "
                           f"({_look_diag(m, pose)}). Наклоните камеру вручную на 10-15° и снимите кадр 0")
    Ru = U.rot(*m.ucs[3:6])
    P_ucs = np.subtract(U.to_ucs(m.ucs, P), m.survey.offset)
    tip = m.survey.tip
    best = None
    low, no_ik, tips = 0, 0, []
    for angle in (deg, 10.0, 8.0):
        for axis in (Ru[:, 0], Ru[:, 1]):
            for sign in (1, -1):
                Rr = _axis_rot(axis, sign * angle)
                Rf = Rr @ U.rot(*pose[3:6])
                p = P + Rr @ (np.asarray(pose[:3], float) - P)
                cand = (*[float(v) for v in p], *U.rpy(Rf))
                tip_h = U.to_ucs(m.ucs, p + Rf @ tip)[2] - m.survey.offset[2]
                tips.append(tip_h)
                if tip_h < TURN_TIP_CLEAR:
                    low += 1
                    continue
                q = m.arm.inverse_kin(cand, m.arm.read_joint_pose(), m._tcp())
                if q is None or len(q) != 6 or not np.isfinite(q).all():
                    no_ik += 1
                    continue
                if best is None or tip_h > best[0]:
                    best = (tip_h, cand)
        if best is not None:
            break
    if best is None:
        now_tip = U.to_ucs(m.ucs, np.asarray(pose[:3], float) + U.rot(*pose[3:6]) @ tip)[2] - m.survey.offset[2]
        cam = U.to_ucs(m.ucs, pose[:3])
        raise RuntimeError(
            f"Автонаклон недоступен: из {len(tips)} вариантов кончик ближе {TURN_TIP_CLEAR:.0f} мм к детали -- {low}, "
            f"нет решения кинематики -- {no_ik}. Кончик сейчас {now_tip:.0f} мм над UCS, после наклона "
            f"{min(tips):.0f}-{max(tips):.0f} мм; камера смотрит в X {P_ucs[0]:.0f}, Y {P_ucs[1]:.0f} UCS, "
            f"фланец в X {cam[0]:.0f}, Y {cam[1]:.0f}, Z {cam[2]:.0f}. "
            + ("Поднимите руку по Z+." if low and not no_ik else
               "Рука на краю досягаемости: подвиньте её ближе к основанию робота или к центру детали." if no_ik and not low
               else "Поднимите руку по Z+ и подвиньте ближе к центру детали.")
            + " Или наклоните камеру вручную на 10-15°")
    return list(best[1])


def _control_positions(path):
    lo, hi = path.min(axis=0), path.max(axis=0)
    ctr = (lo + hi) / 2
    inset = np.minimum(CONTROL_INSET, (hi - lo) / 4)
    a, b = lo + inset, hi - inset
    return np.array([a, [b[0], a[1]], b, [a[0], b[1]], ctr])


def support_map(s, dz):
    """Ordinal evidence only. Agreement of many views cannot rule out common bias."""
    stack = np.stack([s._crop(h) + d for h, d in zip(s._active(), dz)])
    count = np.isfinite(stack).sum(axis=0)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        spread = np.nanmax(stack, axis=0) - np.nanmin(stack, axis=0)
    score = np.where((count >= 3) & (spread <= .1), 3,
                     np.where((count >= 2) & (spread <= .25), 2, 1))
    score[~np.isfinite(s._crop(s.merged))] = 0
    return score.tolist()


def adaptive_targets(s, count):
    """One supported node in each quadrant plus centre region, then two optional checks."""
    if not s.can_control or s.support is None or count not in (5, 7):
        raise RuntimeError("Нужен проверенный скан и 5 или 7 касаний")
    x, y = np.meshgrid(s.x, s.y)
    xy = np.column_stack((x.ravel(), y.ravel()))
    lo, hi = s.path.min(axis=0), s.path.max(axis=0)
    extent = hi - lo
    if np.min(extent) < 10:
        raise RuntimeError("Недостаточная площадь для адаптивного обхода")
    uv = (xy - lo) / extent
    quality = np.asarray(s.support).ravel()
    valid = (quality > 0) & (np.minimum(xy-lo, hi-xy) >= CONTROL_INSET).all(axis=1)
    # Check only points near the actual cut. No extrapolation onto the edge or into holes.
    mask = np.zeros(x.shape, dtype=bool)
    ix = np.rint((s.path[:, 0]-s.x[0])/(s.x[1]-s.x[0])).astype(int)
    iy = np.rint((s.path[:, 1]-s.y[0])/(s.y[1]-s.y[0])).astype(int)
    mask[iy.clip(0, len(s.y)-1), ix.clip(0, len(s.x)-1)] = True
    near = np.lib.stride_tricks.sliding_window_view(np.pad(mask, 1), (3, 3)).any(axis=(2, 3)).ravel()
    out = []
    anchors = ((.24,.24),(.76,.24),(.76,.76),(.24,.76),(.5,.5),None,None)
    for anchor in anchors[:count]:
        # Prefer well-spaced checks in low-support areas without sacrificing coverage.
        distance = np.ones(len(xy))
        for q in out:
            distance = np.minimum(distance, np.linalg.norm((xy-q)/extent, axis=1))
        ok = valid & (distance >= .18)
        score = (3-quality)*.32 + .38*near + .45*distance
        if anchor:
            delta = uv-anchor
            ok &= (np.abs(delta) <= (.15 if anchor[0] == .5 else .19)).all(axis=1)
            score -= np.linalg.norm(delta, axis=1)
        if not ok.any():
            raise RuntimeError("Для адаптивных точек мало опоры. Проверьте скан или выберите обычные 5 касаний")
        q = xy[np.argmax(np.where(ok, score, -np.inf))]
        if any(math.dist(q, prev) < 2 for prev in out) or map_at(s.merged, s.xe, s.ye, *q)[0] is None:
            raise RuntimeError("Точки контроля слишком близки или без опоры. Проверьте скан")
        out.append(q)
    return [q.tolist() for q in out]


def control_targets(s):
    """Искать опору в пределах двух шагов сетки, не сводить разные точки в центр."""
    if not s.can_control:
        raise RuntimeError("Сначала завершите скан камерой и проверьте перекрытие кадров")
    targets = _control_positions(s.path)
    lo, hi = s.path.min(axis=0), s.path.max(axis=0)
    out = []
    for k, point in enumerate(targets, 1):
        p = np.round(point, 1)
        if map_at(s.merged, s.xe, s.ye, *p)[0] is None:
            choices = []
            for x in s.x:
                if abs(x - p[0]) > STEP * 2:
                    continue
                for y in s.y:
                    q = np.round([x, y], 1)
                    if (math.dist(q, p) <= STEP * 2 and np.all(q >= targets[0]) and np.all(q <= targets[2])
                            and map_at(s.merged, s.xe, s.ye, *q)[0] is not None):
                        choices.append(q)
            if not choices:
                raise RuntimeError(f"У контрольной точки {k} нет измерений карты. Переснимите скан")
            p = min(choices, key=lambda q: math.dist(point, q))
        if not np.all((lo < p) & (p < hi)) or any(math.dist(q, p) < 2 for q in out):
            raise RuntimeError("Не хватает места для пяти разных точек на рисунке")
        out.append(p.tolist())
    return out


def verify_targets(s, count=3):
    """Независимые точки в полосе реза, внутри четырёх касаний, вдали от узлов привязки."""
    if type(count) is not int or not 1 <= count <= 3:
        raise RuntimeError("Для независимой проверки выберите от одной до трёх точек")
    if (s is None or s.mode != "scan" or s.candidate is None or s.grid is not None
            or not s.quality["eligible_verify"]):
        raise RuntimeError("Нужны скан, четыре угла UCS и контрольные касания с данными до применения карты")
    j, i = np.nonzero(s.band & (s.observations > 0))
    x, y = np.asarray(s.x)[i], np.asarray(s.y)[j]
    allowed = Q.interior(s.outline, x, y, CONTROL_INSET)
    if allowed is None:
        raise RuntimeError("Проверьте четыре угла UCS")
    allowed &= (x > s.x[0]+.2) & (x < s.x[-1]-.2) & (y > s.y[0]+.2) & (y < s.y[-1]-.2)
    distance = np.minimum.reduce([np.hypot(x-a, y-b) for a, b, _ in [*filter(None, s.corners), *s.control]])
    # Вдали от касаний предпочитаем места с одной опорой или большей невязкой кадров.
    weight = 1 + .3*(s.observations[j, i] == 1) + s.spread[j, i] / NODE_CONFLICT
    result = []
    for _ in range(count):
        allowed &= distance >= STEP
        if not allowed.any():
            raise RuntimeError("Недостаточно независимых точек. Выберите меньше точек или другую область")
        index = int(np.argmax(np.where(allowed, distance*weight, -1)))
        a, b = float(x[index]), float(y[index])
        result.append([a, b])
        distance = np.minimum(distance, np.hypot(x-a, y-b))
    return result


class ControlGuide(Guide):
    """Контрольные касания после скана, обычные или по опоре карты. Подвод -- «держать», касание определяет
    оператор. В конце карта пересчитывается: проходит через все касания (UCS и контрольные)."""

    def __init__(self, m, clearance, adaptive=0):
        s = m.survey
        if s is None or s.mode != "scan" or not s.quality["can_control"]:
            raise RuntimeError("Контрольные касания -- после пригодного скана камерой")
        if not G.TRANSFER <= float(clearance) <= 80:
            raise RuntimeError("Высота перехода должна быть от 20 до 80 мм")
        pose = m._working_pose()                      # и ориентация фрезы как при касаниях UCS
        self.clearance = float(clearance)
        self.adaptive = adaptive
        self.touches = []
        stops = [("contact", [x, y, G.WAIT_Z]) for x, y in self._targets(s)]
        self._init_route(stops, pose, m.ucs, s.digest)
        self.rpy = tuple(m.fixed_rpy)

    def _targets(self, s):
        adaptive = self.adaptive
        if adaptive == 2:
            if not s.can_extend:
                raise RuntimeError("Добавить две точки можно сразу после пяти адаптивных касаний")
            targets = adaptive_targets(s, 7)[5:]
            self.touches = list(s.control)
            if any(math.dist(q, c[:2]) < 2 for q in targets for c in self.touches):
                raise RuntimeError("Дополнительная точка слишком близко к предыдущим")
        elif adaptive == 1:
            if s.camera_tilt is None:
                raise RuntimeError(NO_TILT)
            targets = control_targets(s)[4:]                # только центр; наклон -- по сдвигам кадров
        else:
            targets = adaptive_targets(s, adaptive) if adaptive else control_targets(s)
        return targets

    def _begin(self, m, pose):
        s = m.survey
        s.control_count = len(self.stops) + len(self.touches)
        s.adaptive = bool(self.adaptive)
        s.control, s.result, s.errors, s.bias = [], {}, [], 0.
        s.viewer_grid = None
        s._merge()
        s._begin_touches()

    def _contact(self, m):
        return self.stops[self.index][1][:2], .2

    def _record(self, m, pose, p):
        if abs(p[2]) > G.MAX_Z:
            raise RuntimeError("Проверьте касание. Отклонение от плоскости UCS больше 6 мм")
        self.touches.append([float(v) for v in p])

    def _advance(self, m):
        if self.index < len(self.stops):
            self._travel(m, self.stops[self.index][1], "contact")
        else:
            self._travel(m, None, "finish")

    def _arrive(self, m):
        if self.kind != "finish":
            return super()._arrive(m)
        self._stationary(m)
        s = m.survey
        if len(self.touches) != s.control_count:
            raise RuntimeError(f"Подтвердите все контрольные касания ({s.control_count})")
        s.control, s._verify_block = list(self.touches), None
        s.solve()
        m.guide = None
        m.surface_rev += 1
        if s.error:
            m.surface_notice = s.error
            m.msg(f"Контрольные касания: {s.error}", "warn")
        else:
            m.msg("Карта поставлена на высоту касания в центре. Проверьте высоту в 3 точках, без этого карта не "
                  "применится" if s.need_verify else
                  f"Карта пересчитана по {len(self.touches)} контрольным касаниям. Без одного касания ошибка до "
                  f"{s.result.get('loo')} мм. Сверьте результат до применения карты Z")

    def snapshot(self):
        return dict(super().snapshot(), control=True, adaptive=self.adaptive)


class VerifyGuide(ControlGuide):
    """Контрольное измерение после коррекции. Спуск до касания только вручную."""

    def __init__(self, m, clearance=20, count=3):
        self.count = count
        super().__init__(m, clearance)

    def _targets(self, s):
        return verify_targets(s, self.count)

    def _begin(self, m, pose):
        self.original = m.survey._begin_touches()

    def _arrive(self, m):
        if self.kind != "finish":
            return super()._arrive(m)
        self._stationary(m)
        targets = [p[:2] for _, p in self.stops]
        result = m.survey._finish_verify(self.touches, targets, self.original)
        m.guide = None
        m.surface_rev += 1
        m.surface_notice = m.survey.error
        if result["passed"]:
            m.msg(f"Независимых касаний {self.count}, расхождение до {result['max_abs']} мм. Карта не менялась")
        else:
            m.msg(m.survey.error, "warn")

    def snapshot(self):
        return dict(super().snapshot(), verify=True, tolerance=VERIFY_TOL)


class ExtensionGuide(ControlGuide):
    """Только изменяемые углы. Сохраняем показания отдельно до явного принятия UCS."""

    extension = "touch"

    def __init__(self, m, clearance):
        s = m.survey
        _, ext = s.extension("touch")
        pose = m._working_pose()
        s.require_return(m, pose)
        self.clearance = float(clearance)
        self.corner_ids = [t["n"] for t in ext["targets"]]
        self.adaptive = False
        self.touches = []
        stops = [("contact", [*t["xy"], G.WAIT_Z]) for t in ext["targets"]]
        self._init_route(stops, pose, m.ucs, s.digest)
        self.rpy = tuple(m.fixed_rpy)

    def _begin(self, m, pose):
        s = m.survey
        s.require_return(m, pose)
        _, ext = s.extension("touch")
        if (self.corner_ids != [t["n"] for t in ext["targets"]] or
                [p[:2] for _, p in self.stops] != [t["xy"] for t in ext["targets"]]):
            raise RuntimeError("Углы изменились. Пересчитайте маршрут")

    def _record(self, m, pose, p):
        if abs(p[2]) > G.MAX_Z:
            raise RuntimeError("Касание за пределами ±6 мм от прежней UCS. Проверьте деталь")
        self.touches.append(tuple(pose))

    def _arrive(self, m):
        if self.kind != "finish":
            return Guide._arrive(self, m)
        pose = self._stationary(m)
        s = m.survey
        _, ext = s.extension("touch")
        if len(self.touches) != len(self.corner_ids):
            raise RuntimeError("Подтвердите каждое новое касание")
        measured = tuple(zip(self.corner_ids, self.touches))
        trial = m._expanded_frame(measured)
        s.extension_pending = (measured, tuple(pose))
        s.reuse_clearance = self.clearance
        s.error = "Новые углы измерены. Сверьте результат и подтвердите расширение UCS."
        ext.update(status="confirm", reason=s.error, tilt_deg=round(trial.tool_to_part_deg, 3),
                   z4_mm=round(trial.twist.z4, 3))
        s.quality["note"] = s.error
        m.guide = None
        m.surface_rev += 1
        m.surface_notice = s.error
        m.msg(s.error)

    def snapshot(self):
        return dict(super().snapshot(), extension=self.extension, corner_ids=self.corner_ids)


class ScanGuide(Guide):
    """Скан камерой одним запуском. Без кадра 0: (автонаклон камеры) -> кадр 0 -> план -> кадры -> возврат
    в исходную позу. С кадром 0, снятым вручную: кадры -> возврат в старт -> поворот к ориентации фрезы."""

    MOVE_SPEED = 20.0       # наклон и возврат в исходную позу, мм/с

    def __init__(self, m, clearance=20, *, rescan=False, extension=False):
        s = m.survey
        if s is None or s.mode != "scan":
            raise RuntimeError("Сначала выберите скан камерой")
        self.rescan = rescan
        self.reuse = bool(rescan and s.reuse and s.reuse["frames"])
        self.extension = "rescan" if extension else ("survey" if s.outside_ucs else None)
        self.retake = None
        if extension:
            fit, ext = s.extension("rescan")
            self.centers = [(p["x"], p["y"]) for p in ext["extra"]]
            self.delta = tuple(fit["delta"])
            self.first = s.views
        if s.can_control:
            raise RuntimeError("Скан завершён. Выберите контрольные касания или начните новый скан")
        self.clearance = float(clearance)
        pose = m._scan_pose()
        self.home = list(pose)
        self.final_rpy = list(s.cut_rpy)
        self.poses = {}
        self.unreachable = 0
        self.failed = ""
        if self.rescan:
            self._require_rescan(m, pose)
            if not extension and not self.reuse and s.quality["conflict"]:
                self.retake = (s.views, [p["frame"] for p in s.quality["extra"]],
                               s.conflicts.copy(), s.quality["stitch"]["peak_mm"])
            # При автонаклоне возврат предшествующего прохода — в исходную позу,
            # НЕ в наклонённую позу кадра 0. Повторяем только проверенный наклон.
            at = s.start_pose
            # После касаний мы у нового угла, часто всего на +20 мм.
            # На высоту скана выходим с рабочей ориентацией. Наклон повторяем
            # только из прежней позы возврата камеры, а не с последнего угла.
            dock = s.reuse_dock if self.reuse else pose
            home_xyz = U.to_ucs(m.ucs, pose[:3])
            dock_xyz = U.to_ucs(m.ucs, dock[:3])
            self.auto = U.axis_angle_deg(dock, at) > .05 or math.dist(dock[:3], at[:3]) > .5
            back = U.to_ucs(m.ucs, at[:3])
            stops = scan_reuse.transfer(home_xyz, dock_xyz, self.clearance) if self.reuse else []
            if self.auto:
                self.poses[len(stops)] = list(at)
                stops.append(("tilt", back))
            stops.extend(self._frames(m, at))
            if self.auto:
                stops.append(("back", back))
                if self.reuse:
                    self.poses[len(stops)] = list(dock)
                    stops.append(("dock", dock_xyz))
                else:
                    stops.append(("home", home_xyz))
            else:
                stops.append(("back", dock_xyz))
            if self.reuse:
                stops.extend(scan_reuse.transfer(dock_xyz, home_xyz, self.clearance))
        elif s.views:
            if s.views != 1 or s.error or s.return_pose is not None:
                raise RuntimeError("Используйте досъёмку пропусков или начните новый скан")
            if math.dist(pose[:3], s.start_pose[:3]) > .5 or U.axis_angle_deg(pose, s.start_pose) > .1:
                raise RuntimeError("Рука сдвинулась после кадра 0. Начните скан заново")
            self.auto = False
            stops = self._frames(m, pose) + [("orient", list(U.to_ucs(m.ucs, pose[:3])))]
        else:
            self.auto = U.axis_angle_deg(pose, (0, 0, 0, *self.final_rpy)) < MANUAL_TILT_DEG
            stops = []
            at = pose
            if self.auto:
                at = tilt_pose(m, pose)
                self.poses[0] = at
                stops.append(("tilt", list(U.to_ucs(m.ucs, at[:3]))))
            stops.append(("frame0", list(U.to_ucs(m.ucs, at[:3]))))
        self._init_route(stops, pose, m.ucs, s.digest)
        self.rpy = tuple(pose[3:6])
        self._check_turn(m, pose)
        if self.extension == "survey":
            self._require_clearance(m, pose)

    def _require_rescan(self, m, pose):
        s = m.survey
        if self.extension == "rescan":
            fit, ext = s.extension("rescan")
            if (not self.centers or len(self.centers) > EXTRA_MAX or s.extension_rounds >= EXTRA_ROUNDS
                    or self.first != s.views or tuple(fit["delta"]) != self.delta
                    or self.centers != [(p["x"], p["y"]) for p in ext["extra"]]):
                raise RuntimeError("План расширения изменился. Пересчитайте досъёмку")
        elif not s.quality["can_rescan"] or s.extra_rounds >= EXTRA_ROUNDS:
            raise RuntimeError("Нет готового плана досъёмки после возврата")
        s.require_return(m, pose)
        self._require_clearance(m, pose, s.start_pose)
        if self.reuse:
            C.require_orientation(pose, s.cut_rpy)
            C.require_orientation(s.reuse_dock, s.cut_rpy)
            self._require_clearance(m, s.reuse_dock)
            if not s.quality["extra"] or len(s.quality["extra"]) > EXTRA_MAX:
                raise RuntimeError("Нет готового маршрута дозамера после расширения")

    @staticmethod
    def _require_clearance(m, *poses):
        s = m.survey
        for p in poses:
            tip = np.asarray(p[:3]) + U.rot(*p[3:6]) @ s.tip
            if U.to_ucs(m.ucs, tip)[2] - s.offset[2] < TURN_TIP_CLEAR:
                raise RuntimeError("Недостаточная высота для досъёмки. Начните новый скан выше")

    def _frames(self, m, pose):
        good, bad, seed = [], 0, m.arm.read_joint_pose()
        stops = (m.survey._positions(self.centers) if self.extension == "rescan" else
                 m.survey.plan_stops(rescan=self.rescan))
        for kind, xyz in stops:
            q = m.arm.inverse_kin((*U.from_ucs(m.ucs, xyz), *pose[3:6]), seed, m._tcp())
            if q is None or len(q) != 6 or not np.isfinite(q).all():
                bad += 1
                continue
            good.append((kind, xyz))
            seed = q
        if self.reuse and bad:
            raise RuntimeError("Не все дополнительные ракурсы достижимы. Обход отменён")
        if self.extension and bad:
            raise RuntimeError("Часть ракурсов расширения недостижима. Проверьте положение руки")
        if self.retake and bad:
            raise RuntimeError("Нельзя повторить все спорные ракурсы. Начните новый скан")
        if not good:
            raise RuntimeError("Ни одна позиция скана не достижима рукой. Сдвиньте старт")
        self.unreachable = bad
        return good

    def _check_turn(self, m, pose):
        if U.axis_angle_deg(pose, (0, 0, 0, *self.final_rpy)) <= .05:
            return
        # В рабочей ориентации Z фланца в UCS равна высоте кончика над поверхностью.
        if U.to_ucs(m.ucs, pose[:3])[2] < TURN_TIP_CLEAR:
            raise RuntimeError("После поворота к ориентации фрезы кончик окажется ближе "
                               f"{TURN_TIP_CLEAR:g} мм к детали. Начните скан выше")

    def snapshot(self):
        d = super().snapshot()
        d.update(scan=True, unreachable=self.unreachable, auto_tilt=self.auto, rescan=self.rescan)
        if self.reuse:
            d["reuse"] = True
        if self.extension:
            d["extension"] = self.extension
        return d

    def _stationary(self, m):
        pose = m._scan_pose()
        C.require_orientation(pose, self.rpy)
        drift = math.dist(pose[:3], self.expected[:3])
        if drift > self.tol:
            raise RuntimeError(f"Поза изменилась на {drift:.3f} мм (допуск {self.tol:g} мм). Начните скан заново")
        return pose

    def _move_pose(self, m, pose, target, kind, label):
        """Один MoveL с поворотом (наклон камеры / возврат в исходную позу), с проверкой пути."""
        self.expected = tuple(pose)
        speed = 10. if kind == "turn" else self.MOVE_SPEED
        self.route = [(tuple(target), min(speed, m.lin_vmax, m.limits_run["rapid"]), label)]
        self.kind, self.step = kind, False
        self.phase, self.label = "check", "Проверка: " + label.lower()

        def ik(p, seed):
            tip = np.asarray(p[:3]) + U.rot(*p[3:6]) @ m.survey.tip
            if U.to_ucs(m.ucs, tip)[2] - m.survey.offset[2] < TURN_TIP_CLEAR:
                raise RuntimeError(f"{label}. На пути кончик ближе {TURN_TIP_CLEAR:g} мм к детали")
            solution = m.arm.inverse_kin(p, seed, m._tcp())
            if solution is None or len(solution) != 6 or not np.isfinite(solution).all():
                raise RuntimeError(f"{label}: нет решения кинематики")
            return solution

        self.check = route_check(self.route, ik, pose, m.arm.read_joint_pose(), m.limits, m.vmax, m.space,
                                 start_speed=self.route[0][1], step_mm=5.)
        self.deadline = time.monotonic() + 30

    def _advance(self, m):
        if self.index >= len(self.stops):
            self._finish(m)
            return
        kind, destination = self.stops[self.index]
        pose = self._stationary(m)
        if kind == "tilt":
            self._move_pose(m, pose, self.poses[self.index], kind, f"Наклон камеры на {U.axis_angle_deg(self.home, self.poses[self.index]):.0f}°")
        elif kind == "dock":
            self._move_pose(m, pose, self.poses[self.index], kind, "Возврат к рабочей ориентации над деталью")
        elif kind == "home":
            self._move_pose(m, pose, self.home, kind, "Возврат в исходную позу")
        elif kind == "frame0":
            self.kind = kind
            self.phase, self.label = "scan", "Съёмка кадра 0"
            self.deadline = time.monotonic() + 35
            m.surface_scan()
        else:
            self._prepare(m, pose, legs(U.to_ucs(self.frame, pose[:3]), destination, -1e9), kind)

    def _arrive(self, m):
        self._stationary(m)
        m.surface_rev += 1
        if self.kind == "frame":
            self.phase, self.label = "scan", f"Съёмка кадра {self.index + 1}"
            self.deadline = time.monotonic() + 35
            m.surface_scan()
        elif self.kind == "orient":
            pose = m._scan_pose()
            if U.axis_angle_deg(pose, (0, 0, 0, *self.final_rpy)) <= .05:
                self.index += 1
                self._advance(m)
                return
            self._move_pose(m, pose, (*pose[:3], *self.final_rpy), "turn", "Поворот к ориентации фрезы")
        else:                                     # tilt, home, back
            self.index += 1
            self._advance(m)

    def _after_scan(self, m):
        kind = self.stops[self.index][0]
        reason = m.capture_error or m.survey.error
        if reason:
            if kind == "frame0":
                self._fail(m, reason)
                return
            raise RuntimeError(reason)
        if kind == "frame0":
            pose = m._scan_pose()
            try:
                frames = self._frames(m, pose)
            except RuntimeError as exc:
                self._fail(m, str(exc))
                return
            tail = [("back", list(U.to_ucs(m.ucs, pose[:3])))]
            if self.auto:
                tail.append(("home", list(U.to_ucs(m.ucs, self.home[:3]))))
            if not self.auto or U.axis_angle_deg(self.home, (0, 0, 0, *self.final_rpy)) > .05:
                tail.append(("orient", list(U.to_ucs(m.ucs, self.home[:3]))))
            self.stops[self.index + 1:] = frames + tail
            m.surface_rev += 1
        self.index += 1
        self._advance(m)

    def _begin(self, m, pose):
        super()._begin(m, pose)
        from rawshan.processes.milling import surface_camera
        if self.rescan:
            self._require_rescan(m, pose)
            if self.retake and m.survey.views != self.retake[0]:
                raise RuntimeError("Набор кадров изменился. Рассчитайте досъёмку заново")
        if self.extension == "survey":
            self._require_clearance(m, pose)
            m.survey.require_setup()
        surface_camera.session_begin()            # камера открыта весь скан; закроет machine после обхода
        if self.rescan:
            s = m.survey
            if self.extension == "rescan":
                s.extension_rounds += 1
                s.quality.pop("placement", None)
            else:
                s.previous_weak = None if self.retake else s.quality.get("demand", s.quality["weak"])
                s.extra_rounds += 1
            s.error, s.return_pose = "", None
            s.quality.update(state="collecting", can_rescan=False, note="", round=s.extra_rounds)

    def _fail(self, m, reason):
        """Кадр 0 не годится: никаких кадров, только назад в исходную позу (если наклоняли)."""
        self.failed = reason
        m.surface_notice = ""
        self.stops[self.index + 1:] = [("home", list(U.to_ucs(m.ucs, self.home[:3])))] if self.auto else []
        self.index += 1
        self._advance(m)

    def _finish(self, m):
        m.guide = None
        if self.failed:
            m.surface_notice = self.failed
            m.msg("Скан: " + self.failed + (" Рука вернулась в исходную позу." if self.auto else ""), "warn")
            return
        s = m.survey
        s.return_pose = list(m._scan_pose())
        if self.extension == "rescan":
            try:
                s.require_return(m, s.return_pose, expected=self.home)
                s.finish_extension(self.first, len(self.centers), self.delta)
            except RuntimeError as exc:
                s.abort_scan(f"{exc}. Начните новый скан")
            m.surface_notice = s.error
            m.msg("Досъёмка UCS. " + s.error, "warn")
            return
        if self.reuse or self.retake:
            try:
                if self.reuse:
                    s.require_return(m, s.return_pose, expected=self.home)
                else:
                    s._replace_views(*self.retake)
            except RuntimeError as exc:
                s.abort_scan(f"{exc}. Начните новый скан")
                m.surface_notice = s.error
                m.msg("Скан: " + s.error, "warn")
                return
        s.solve()
        m.remember_camera_tilt()
        if self.reuse:
            m._plan_reuse()
        if s.error:
            m.surface_notice = s.error
            m.msg("Скан: " + s.error, "warn")
        else:
            m.surface_notice = ""
            r = s.result
            m.msg(f"Скан готов: кадров {s.views}, покрыто {r['cover']}% карты, наклон к касаниям {r['tilt']}°" +
                  (f", проверка по касаниям до {r['loo']:.2f} мм" if r["loo"] is not None else "") +
                  ". Проверьте карту и примените")

    def _basic(self, m):
        self._require_link(m)
        state = m.arm.read_state()
        if (state.error or state.emergency_stop or getattr(state, "light_curtain_tripped", False)
                or getattr(state, "paused", False) or not getattr(state, "enabled", True)):
            raise RuntimeError("Контроллер не готов к движению")
        if time.monotonic() > self.deadline:
            raise RuntimeError("Истекло время этапа обхода")

    def tick(self, m):
        if self.phase == "moving" and self.kind in ("tilt", "home", "turn", "dock"):
            self._basic(m)
            if time.monotonic() - self.sent < G.SETTLE or not m.arm.is_motion_done():
                return
            pose = m._scan_pose()
            if math.dist(pose[:3], self.expected[:3]) > self.tol or U.axis_angle_deg(pose, self.expected) > .1:
                raise RuntimeError("Рука не дошла до позы наклона / возврата. Проверьте руку")
            self.rpy = tuple(self.expected[3:6])
            self.expected = tuple(pose)
            self.phase = "send"
            return
        if self.phase == "scan" and not m.scanning:
            self._basic(m)
            self._after_scan(m)
            return
        return super().tick(m)
