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
кронштейна: calib/milling_camera_tip.json, кончик во фланце, находится один раз кликом по метке
(experiments/milling/surface_scan_try.py --click). Z всегда берётся по касаниям текущей UCS.
"""
import json
import math
import os
import time
import warnings

import numpy as np

from rawshan.core.paths import DATA_DIR, calib_file
from rawshan.motion.arm_route import route_check
from rawshan.processes.milling import check as C, ucs as U
from rawshan.processes.milling import guided as G
from rawshan.processes.milling.guided import Guide, legs
from rawshan.processes.milling.surface import Grid

TIP_FILE = calib_file("milling_camera_tip.json")
OUT = os.path.join(DATA_DIR, "milling", "surface_scan")
STEP = 5.0                 # шаг карты, мм
EXT = 3                    # узлов запаса вокруг программы для касаний UCS
MARGIN = 10.0              # запас вокруг программы для плана кадров, мм
OVERLAP = 0.6
USABLE = 0.7               # для плана -- середина кадра (края дальше от камеры: шумнее, 2026-12-15 верх карты пуст)
MAX_FRAMES = 40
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
        t = np.asarray(json.load(f)["tip_flange"], float)
    return t if t.shape == (3,) and np.isfinite(t).all() else None


def sample_heights(shot, xs, ys, offset, maxz=MAX_ABS_Z):
    """Высоты кадра в узлах (оси UCS, мм) минус offset (вектор фланец->кончик). NaN -- нет данных."""
    v, u = np.nonzero((shot.depth > 0) & (shot.depth <= MAX_DEPTH_MM))
    nx, ny = len(xs), len(ys)
    out = np.full(nx * ny, np.nan)
    if not len(u):
        return out.reshape(ny, nx)
    x, y, z = (shot._project(u, v, shot.depth[v, u]) - offset).T
    dx, dy = xs[1] - xs[0], ys[1] - ys[0]
    i, j = np.rint((x - xs[0]) / dx).astype(int), np.rint((y - ys[0]) / dy).astype(int)
    r = min(2.5, .45 * dx, .45 * dy)
    ok = (i >= 0) & (j >= 0) & (i < nx) & (j < ny) & ((x - xs[0] - i * dx) ** 2 + (y - ys[0] - j * dy) ** 2 < r * r)
    ids, heights = (j * nx + i)[ok], z[ok]
    order = np.argsort(ids)
    keys, pos, counts = np.unique(ids[order], return_index=True, return_counts=True)
    for key, start, count in zip(keys, pos, counts):
        if count < 10:
            continue
        lo, med, hi = np.percentile(heights[order[start:start + count]], [10, 50, 90])
        if abs(med) <= maxz and hi - lo <= NODE_SPREAD:
            out[key] = med
    return out.reshape(ny, nx)


def footprint(shot):
    """Что кадр видит на самой детали (без фона за ней): (lo, hi) в осях UCS, мм, или None."""
    v, u = np.nonzero((shot.depth > 0) & (shot.depth <= MAX_DEPTH_MM))
    if len(u) < 1000:
        return None
    pick = np.random.default_rng(0).choice(len(u), min(len(u), 20000), replace=False)
    xyz = shot._project(u[pick], v[pick], shot.depth[v[pick], u[pick]])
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


def despeckle(Z, jump=JUMP):
    out = Z.copy()
    for j, i in zip(*np.nonzero(np.isfinite(Z))):
        win = Z[max(0, j - 2):j + 3, max(0, i - 2):i + 3]
        if np.isfinite(win).sum() < 6 or abs(Z[j, i] - np.nanmedian(win)) > jump:
            out[j, i] = np.nan
    return out


def map_at(Z, xs, ys, x, y):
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
    blocks, count = [], 0
    for m in prog.moves:
        if m.kind != "cut":
            continue
        xy = np.asarray(m.pts, float)[:, :2]
        delta = np.diff(xy, axis=0)
        n = np.maximum(1, np.ceil(np.linalg.norm(delta, axis=1) / (STEP / 2)).astype(int))
        count += int(n.sum()) + 1
        if count > 1_000_000:
            raise RuntimeError("Слишком длинная траектория для скана. Разделите программу")
        if np.max(n, initial=0) > 1:
            xy = np.vstack([*(np.linspace(a, b, k, endpoint=False)
                             for a, b, k in zip(xy, xy[1:], n)), xy[-1]])
        blocks.append(xy)
    if not blocks:
        raise RuntimeError("Нет ходов резки для карты Z")
    return np.vstack(blocks) + np.asarray(zero[:2])


def check_overlaps(H, dz, pairs):
    """Кадры без общей опоры нельзя сдвигать по Z независимо."""
    used = {i for i, h in enumerate(H) if np.isfinite(h).any()}
    if len(used) < 2:
        raise RuntimeError("Нужно хотя бы два кадра с данными на детали. Переснимите скан")
    linked = {min(used)}
    for _ in range(len(used)):
        before = len(linked)
        for i, j, _, _ in pairs:
            if i in linked or j in linked:
                linked.update((i, j))
        if len(linked) == before:
            break
    if linked != used:
        raise RuntimeError(f"Нет общего перекрытия с кадрами {sorted(used - linked)}. Переснимите скан")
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
            raise RuntimeError("Нет смещения фрезы от камеры (calib/milling_camera_tip.json). Один раз: "
                               "experiments/milling/surface_scan_try.py --click по чёткой метке касания")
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
        self.shots, self.poses, self.H = [], [], []
        self.start_pose = self.fp = None
        self.folder = None
        self.grid = self.candidate = self.viewer_grid = None
        self.support = None
        self.control_count = 5
        self.adaptive = False
        self.control = []          # контрольные касания после скана: [x, y, z] фланца в UCS
        self.error, self.bias, self.errors, self.controls = "", 0.0, [], []
        self.result = {}
        self.can_control = False
        self.missing = len(self.x) * len(self.y)
        self.preview = [[None] * len(self.x) for _ in self.y]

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

    def add_shot(self, shot, pose):
        if self.grid is not None or self.candidate is not None:
            raise RuntimeError("Карта уже посчитана. Для нового скана нажмите «Начать заново»")
        first = not self.shots
        if first:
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
        H = np.full((len(self.ye), len(self.xe)), np.nan) if shot.blocked else \
            sample_heights(shot, self.xe, self.ye, self.offset)
        self.shots.append(shot)
        self.poses.append(list(pose))
        self.H.append(H)
        self._save(shot, pose)
        self._merge()

    def _save(self, shot, pose):
        try:
            if self.folder is None:
                self.folder = os.path.join(OUT, time.strftime("%Y%m%d_%H%M%S") + "_mill")
                os.makedirs(self.folder, exist_ok=True)
            d = os.path.join(self.folder, f"shot_{len(self.shots) - 1:02d}")
            os.makedirs(d, exist_ok=True)
            np.savez_compressed(os.path.join(d, "depth.npz"), depth=np.round(shot.depth * 20).astype(np.uint16))
            k = shot.intr
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = shot.R, shot.t
            with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as f:
                json.dump(dict(flange=list(pose), transform=T.tolist(), info=shot.info, blocked=shot.blocked,
                               intr=dict(width=k.width, height=k.height, fx=k.fx, fy=k.fy, cx=k.cx, cy=k.cy)), f)
        except Exception:      # noqa: BLE001 -- журнал кадров только для разбора, карту не останавливает
            pass

    def _merge(self):
        anchor = next((i for i, h in enumerate(self.H) if np.isfinite(h).any()), 0)
        dz, self.pairs = stitch(self.H, anchor)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)       # узлы, которых не видел ни один кадр
            Z = np.nanmedian(np.stack([h + d for h, d in zip(self.H, dz)]), axis=0)
        self.merged = despeckle(Z)
        crop = self._crop(self.merged)
        self.missing = int(np.isnan(crop).sum())
        self.preview = [[round(float(v), 3) if np.isfinite(v) else None for v in row] for row in crop]
        return dz

    def _crop(self, Z):
        return Z[EXT:EXT + len(self.y), EXT:EXT + len(self.x)]

    def plan_stops(self):
        """Позиции фланца (оси UCS) для кадров: сдвиг от кадра 0 параллельно детали, высота та же."""
        if self.fp is None:
            raise RuntimeError("Сначала снимите кадр 0")
        lo, hi = self.prog_lo - MARGIN, self.prog_hi + MARGIN
        c0 = np.mean(self.fp, axis=0)
        start = np.asarray(U.to_ucs(self.ucs, self.start_pose[:3]))
        half = (self.fp[1] - self.fp[0]) * USABLE / 2
        # Даже у пустой рамки нужен измеренный центр и четыре контрольных угла.
        targets = np.vstack((self.path, _control_positions(self.path)))
        centers = plan_centers(lo, hi, (c0 - half, c0 + half), targets)
        if len(centers) > MAX_FRAMES:
            raise RuntimeError(f"Нужно {len(centers)} кадров (больше {MAX_FRAMES}). Отведите камеру дальше")
        return [("frame", [float(start[0] + c[0] - c0[0]), float(start[1] + c[1] - c0[1]), float(start[2])])
                for c in centers]

    # --- расчёт ---

    def solve(self):
        """Сшивка, подгонка к касаниям UCS, проверка, заполнение -> candidate или error."""
        self.error, self.result, self.errors, self.bias = "", {}, [], 0.
        self.grid = self.candidate = self.viewer_grid = None
        self.can_control = False
        self.support = None
        try:
            if len(self.H) < 2:
                raise RuntimeError("Мало кадров для карты")
            dz = self._merge()
            Z = self.merged
            xs, ys = self.xe, self.ye
            notes = []
            if np.max(np.abs(dz)) > MAX_SEAM:
                raise RuntimeError(f"Кадры расходятся по Z на {np.max(np.abs(dz)):.1f} мм. Проверьте калибровку "
                                   "камеры (hand-eye) и что рука стояла неподвижно")
            seam_error = check_overlaps(self.H, dz, self.pairs)
            bad, far = coverage_gaps(np.isfinite(Z), xs, ys, self.path)
            if bad:
                raise RuntimeError(f"Вдоль реза {bad} узлов без опоры. До ближайших данных до {far:.0f} мм. "
                                   "Переснимите с другим наклоном камеры или выберите «Точный»")
            self.support = support_map(self, dz)
            self.can_control = True
            touches = []
            points = [(n, c) for n, c in enumerate(self.corners, 1) if c is not None]
            points += [(f"К{k}", c) for k, c in enumerate(self.control, 1)]
            for n, c in points:
                z, dist = map_at(Z, xs, ys, c[0], c[1])
                touches.append(dict(n=n, xy=list(c[:2]), raw=None if z is None else z - c[2], dist=dist))
            have = [t for t in touches if t["raw"] is not None]
            if self.control and (len(self.control) != self.control_count or any(
                    t["raw"] is None for t in touches if isinstance(t["n"], str))):
                count = "семь" if self.control_count == 7 else "пять"
                raise RuntimeError(f"Нужны все {count} контрольных касаний на измеренной части карты")
            pts = [(t["xy"][0], t["xy"][1], t["raw"]) for t in have]
            if len(pts) < 4:
                raise RuntimeError(f"Касаний с данными {len(pts)}. Для проверки карты нужны контрольные касания (5)")
            xy = np.array([t["xy"] for t in have])
            for i in range(len(xy)):
                other = np.delete(xy, i, axis=0)
                if np.linalg.matrix_rank(other - other.mean(axis=0)) < 2:
                    raise RuntimeError("Касания не позволяют проверить наклон карты. Проверьте контрольные точки")
            plane = fit_plane(pts)
            tilt = math.degrees(math.atan(math.hypot(plane[1], plane[2])))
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
            if loo and max(loo) > MAX_LOO:
                raise RuntimeError(f"Карта расходится с касаниями до {max(loo):.2f} мм (допуск {MAX_LOO}). "
                                   "Проверьте касания или переснимите")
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
                    if abs(err) > MAX_TOUCH_ERROR:
                        raise RuntimeError(f"Итоговая сетка расходится с касанием {t['n']} на {err:+.3f} мм. "
                                           "Проверьте касания и скан")
            if len(self.control) == 5 and max(loo) > .15:
                notes.append("Заметное расхождение. Проверьте касания. " +
                             ("Можно добавить ещё две точки до применения карты." if self.adaptive else
                              "Рассмотрите адаптивный обход из 7 точек."))
            self.bias, self.errors = float(plane[0]), [t.get("loo", 0.0) for t in have[1:]]
            self.result = dict(touches=touches, tilt=round(tilt, 2), shift=round(float(plane[0]), 2),
                               control=len(self.control), seam_error=round(seam_error, 3),
                               seams=[round(float(v), 2) for v in dz], cover=round(100 * cover, 1),
                               loo=round(max(loo), 3) if loo else None, notes=notes, folder=self.folder)
            self.preview = [[round(float(v), 3) for v in row] for row in filled]
            self.missing = 0
            self.candidate = candidate
        except RuntimeError as e:
            self.error = str(e)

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
                    ready=self.grid is not None, scan=dict(self.result, support=self.support, can_extend=self.can_extend, frames=self.views, can_control=self.can_control,
                                                          first=self.start_pose is not None))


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
    stack = np.stack([s._crop(h) + d for h, d in zip(s.H, dz)])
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


class ControlGuide(Guide):
    """Контрольные касания после скана, обычные или по опоре карты. Подвод -- «держать», касание определяет
    оператор. В конце карта пересчитывается: проходит через все касания (UCS и контрольные)."""

    def __init__(self, m, clearance, adaptive=0):
        s = m.survey
        if s is None or s.mode != "scan":
            raise RuntimeError("Контрольные касания -- после скана камерой")
        if not G.TRANSFER <= float(clearance) <= 80:
            raise RuntimeError("Высота перехода должна быть от 20 до 80 мм")
        pose = m._working_pose()                      # и ориентация фрезы как при касаниях UCS
        self.clearance = float(clearance)
        self.adaptive = adaptive
        self.touches = []
        if adaptive == 2:
            if not s.can_extend:
                raise RuntimeError("Добавить две точки можно сразу после пяти адаптивных касаний")
            targets = adaptive_targets(s, 7)[5:]
            self.touches = list(s.control)
            if any(math.dist(q, c[:2]) < 2 for q in targets for c in self.touches):
                raise RuntimeError("Дополнительная точка слишком близко к предыдущим")
        else:
            targets = adaptive_targets(s, adaptive) if adaptive else control_targets(s)
        stops = [("contact", [x, y, G.WAIT_Z]) for x, y in targets]
        self._init_route(stops, pose, m.ucs, s.digest)
        self.rpy = tuple(m.fixed_rpy)

    def _begin(self, m, pose):
        # При отмене полусобранный контроль не должен оставлять пригодной старую карту.
        s = m.survey
        s.control_count = len(self.stops) + len(self.touches)
        s.adaptive = bool(self.adaptive)
        s.control, s.result, s.errors, s.error = [], {}, [], ""
        s.candidate = s.grid = s.viewer_grid = None
        s._merge()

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
        s.control, s.grid = list(self.touches), None
        s.solve()
        m.guide = None
        m.surface_rev += 1
        if s.error:
            m.surface_notice = s.error
            m.msg(f"Контрольные касания: {s.error}", "warn")
        else:
            m.msg(f"Карта пересчитана по {len(self.touches)} контрольным касаниям: при исключении одного ошибка до "
                  f"{s.result.get('loo')} мм. Проверьте и примените карту Z")

    def snapshot(self):
        return dict(super().snapshot(), control=True, adaptive=self.adaptive)


class ScanGuide(Guide):
    """Скан камерой одним запуском. Без кадра 0: (автонаклон камеры) -> кадр 0 -> план -> кадры -> возврат
    в исходную позу. С кадром 0, снятым вручную: кадры -> возврат в старт -> поворот к ориентации фрезы."""

    MOVE_SPEED = 20.0       # наклон и возврат в исходную позу, мм/с

    def __init__(self, m, clearance=20):
        s = m.survey
        if s.can_control:
            raise RuntimeError("Скан завершён. Выберите контрольные касания или начните новый скан")
        self.clearance = float(clearance)
        pose = m._scan_pose()
        self.home = list(pose)
        self.final_rpy = list(s.cut_rpy)
        self.poses = {}
        self.unreachable = 0
        self.failed = ""
        if s.views:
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

    def _frames(self, m, pose):
        good, bad, seed = [], 0, m.arm.read_joint_pose()
        for kind, xyz in m.survey.plan_stops():
            q = m.arm.inverse_kin((*U.from_ucs(m.ucs, xyz), *pose[3:6]), seed, m._tcp())
            if q is None or len(q) != 6 or not np.isfinite(q).all():
                bad += 1
                continue
            good.append((kind, xyz))
            seed = q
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
        d.update(scan=True, unreachable=self.unreachable, auto_tilt=self.auto)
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
        reason = m.surface_notice or m.survey.error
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
        surface_camera.session_begin()            # камера открыта весь скан; закроет machine после обхода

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
        m.survey.solve()
        s = m.survey
        if s.error:
            m.surface_notice = s.error
            m.msg("Скан: " + s.error, "warn")
        else:
            r = s.result
            m.msg(f"Скан готов: кадров {s.views}, покрыто {r['cover']}% карты, наклон к касаниям {r['tilt']}°" +
                  (f", проверка по касаниям до {r['loo']:.2f} мм" if r["loo"] is not None else "") +
                  ". Проверьте карту и примените")

    def _basic(self, m):
        if m.stop_requested() or not self.alive():
            raise RuntimeError("Обход прерван. Потеряна связь со страницей или нажат СТОП")
        state = m.arm.read_state()
        if (state.error or state.emergency_stop or getattr(state, "light_curtain_tripped", False)
                or getattr(state, "paused", False) or not getattr(state, "enabled", True)):
            raise RuntimeError("Контроллер не готов к движению")
        if time.monotonic() > self.deadline:
            raise RuntimeError("Истекло время этапа обхода")

    def tick(self, m):
        if self.phase == "moving" and self.kind in ("tilt", "home", "turn"):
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
