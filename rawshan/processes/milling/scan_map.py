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
from rawshan.processes.milling import guided as G, scan_quality as Q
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
FILL_PATH_MAX = 30.0       # у траектории дыра дальше FILL_REACH допустима, если данные не дальше этого ...
FILL_PATH_NODES = 0.02     # ... и таких узлов не больше этой доли узлов карты (с предупреждением)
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
    windows = np.lib.stride_tricks.sliding_window_view(
        np.pad(np.asarray(Z, float), 2, constant_values=np.nan), (5, 5))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # пустые окна
        med = np.nanmedian(windows, axis=(-2, -1))
    reject = (np.isfinite(windows).sum(axis=(-2, -1)) < 6) | (np.abs(Z - med) > jump)
    return np.where(reject, np.nan, Z)


def map_at(Z, xs, ys, x, y, reach=2):
    """Z карты у точки: узел или медиана ближайшего кольца с данными (до reach узлов). -> (z, мм) / (None, None)."""
    dx, dy = xs[1] - xs[0], ys[1] - ys[0]
    i, j = int(round((x - xs[0]) / dx)), int(round((y - ys[0]) / dy))
    for r in range(reach + 1):
        win = Z[max(0, j - r):max(0, j + r + 1), max(0, i - r):max(0, i + r + 1)]
        if win.size and np.isfinite(win).any():
            return float(np.nanmedian(win)), r * max(dx, dy)
    return None, None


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


def fill(Z, xs, ys, path, *, band=None):
    """Гладкое заполнение вне реза. Возвращает карту и исходные число/дальность крупных дыр у пути."""
    known = np.isfinite(Z)
    if not known.any():
        raise RuntimeError("В карте нет данных")
    X, Y = np.meshgrid(xs, ys)
    pts = np.c_[X[known], Y[known]]
    if known.all():
        return Z.copy(), 0, 0.
    # ScanSurvey уже построил маску всех отрезков. У большой рамки с пустой
    # серединой не перебираем тысячи вершин G-code для каждой незанятой ячейки.
    holes = ~known if band is None else ~known & band
    bad, far = 0, 0.0
    for j, i in np.argwhere(holes):
        near = np.min(np.hypot(pts[:, 0] - xs[i], pts[:, 1] - ys[j]))
        if near > FILL_REACH and (band is not None or (path is not None and len(path)
                and np.min(np.hypot(path[:, 0] - xs[i], path[:, 1] - ys[j])) < PATH_REACH)):
            bad += 1
            far = max(far, float(near))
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
        self.offset = U.rot(*ucs[3:6]).T @ U.rot(*cut_rpy) @ tip         # фланец -> кончик, оси UCS
        xy = np.array([p[:2] for m in prog.moves for p in m.pts]).reshape(-1, 2) + np.asarray(zero[:2])
        cut = np.array([p[:2] for m in prog.moves if m.kind == "cut" for p in m.pts]).reshape(-1, 2) + np.asarray(zero[:2])
        if not len(xy) or not np.isfinite(xy).all():
            raise RuntimeError("Нет ходов в программе")
        self.prog_lo, self.prog_hi = xy.min(axis=0), xy.max(axis=0)
        if min(self.prog_hi - self.prog_lo) < 10:
            raise RuntimeError("Для карты нужен участок программы от 10 мм по X и Y")
        self.path = cut if len(cut) else xy
        n = [int(math.ceil((b - a) / STEP)) + 1 for a, b in zip(self.prog_lo, self.prog_hi)]
        if max(n) > 160 or n[0] * n[1] > 20000:
            raise RuntimeError("Слишком большая программа для скана. Разделите её")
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
        self.edge = np.zeros_like(self.band) if inner is None else self.band & ~inner & ~self._crop(required)
        self.support = np.zeros_like(self.band, int)
        self.spread = np.zeros_like(self.band, float)
        self.shots, self.poses, self.H = [], [], []
        self.return_pose = None
        self.extra_rounds = 0
        self.previous_weak = None
        self.verification = self._verify_block = None
        self.quality = self._progress(self.band & ~self.edge, 0)
        self.start_pose = self.fp = None
        self.folder = None
        self.grid = self.candidate = None
        self.control = []          # контрольные касания после скана: [x, y, z] фланца в UCS
        self.error, self.bias, self.errors, self.controls = "", 0.0, [], []
        self.result = {}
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
        from rawshan.calib.to_base import calibration
        first = not self.shots
        if first:
            self.camera_calibration = calibration()
        elif not np.array_equal(self.camera_calibration, calibration()):
            raise RuntimeError("Привязка камеры изменилась. Начните новый скан")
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
            # Как в sample_heights, XY в системе касаний, с вычетом кончика фрезы.
            self.fp = tuple(p - self.offset[:2] for p in fp)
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
        dz, pairs = stitch(self.H) if len(self.H) > 1 else (np.zeros(1), [])
        self.connected = Q.connected(self.H, pairs)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)       # узлы, которых не видел ни один кадр
            stack = np.stack([h + d for h, d in zip(self.H, dz)])
            Z = np.nanmedian(stack, axis=0)
            self.spread = self._crop(np.nanmax(stack, axis=0) - np.nanmin(stack, axis=0))
        self.merged = despeckle(Z)
        crop = self._crop(self.merged)
        self.support = self._crop(np.isfinite(stack).sum(axis=0))
        self.support[~np.isfinite(crop)] = 0
        self.holes = self.band & ~self.edge & (self.support == 0)
        self.conflicts = self.band & (self.spread > NODE_CONFLICT)
        self.quality = self._progress(self.holes, int(self.conflicts.sum()))
        self.missing = int(np.isnan(crop).sum())
        self.preview = [[round(float(v), 3) if np.isfinite(v) else None for v in row] for row in crop]
        return dz

    def _crop(self, Z):
        return Z[EXT:EXT + len(self.y), EXT:EXT + len(self.x)]

    def _progress(self, holes, conflict):
        total, weak = int(self.band.sum()), int(holes.sum())
        edge = int((self.edge & (self.support == 0)).sum())
        measured = total - weak - edge
        return dict(state="collecting", path_nodes=total, measured=measured, edge_missing=edge,
                    coverage=round(100 * measured / total, 2),
                    single=int((self.band & (self.support == 1)).sum()), weak=weak,
                    conflict=conflict, zones=[], extra=[], can_rescan=False, note="",
                    eligible_verify=False, can_control=False, round=self.extra_rounds)

    def abort_scan(self):
        """Зафиксировать отмену независимо от того, успел ли фоновый поток вернуть последний кадр."""
        self.return_pose = self.candidate = self.grid = self.verification = None
        self._verify_block = self.error = "Обход прерван. Для новой карты начните скан заново"
        self.quality.update(state="blocked", note=self.error, can_rescan=False, can_control=False,
                            eligible_verify=False, extra=[])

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
        extra = Q.cover(self.x, self.y, self.holes, self.support > 0, size, bounds,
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
        c = np.mean(self.fp, axis=0)
        half = (self.fp[1] - self.fp[0]) * USABLE / 2
        centers = plan_centers(lo, hi, (c - half, c + half), self.path)
        # Длинный G1 имеет только два конца. Проверяем всю полосу между ними.
        if len(centers) < MAX_FRAMES:
            missing = self.band.copy()
            for a, b in centers:
                missing &= ((np.abs(np.asarray(self.x) - a) > half[0]) |
                            (np.abs(np.asarray(self.y)[:, None] - b) > half[1]))
            low, high = np.minimum(lo + half, (lo+hi)/2), np.maximum(hi - half, (lo+hi)/2)
            centers.extend(Q.cover(self.x, self.y, missing, None, 2*half, (low, high),
                                   centers, MAX_FRAMES + 1 - len(centers)))
        if len(centers) > MAX_FRAMES:
            raise RuntimeError(f"Нужно {len(centers)} кадров (больше {MAX_FRAMES}). Отведите камеру дальше")
        return self._positions(centers)

    # --- расчёт ---

    def solve(self):
        """Сшивка, подгонка к касаниям UCS, проверка, заполнение -> candidate или error."""
        self.error = ""
        self.candidate = self.grid = None
        self.result = {}
        if self._verify_block:
            self.error = self._verify_block
            return
        self.verification = None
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
            if not self.connected:
                raise RuntimeError("Кадры не связаны перекрытиями. Переснимите участок с перекрытием")
            if self.conflicts.any():
                self.quality["zones"] = Q.zones(self.conflicts, self.x, self.y)
                raise RuntimeError(f"В полосе реза {self.quality['conflict']} узлов с расхождением кадров "
                                   f"больше {NODE_CONFLICT:g} мм после сшивки. Проверьте крепление и переснимите")
            touches = []
            points = [(n, c) for n, c in enumerate(self.corners, 1) if c is not None]
            points += [(f"К{k}", c) for k, c in enumerate(self.control, 1)]
            for n, c in points:
                z, dist = map_at(Z, xs, ys, c[0], c[1])
                touches.append(dict(n=n, xy=[round(c[0], 1), round(c[1], 1)],
                                    raw=None if z is None else round(z - c[2], 3), dist=dist))
            have = [t for t in touches if t["raw"] is not None]
            if not have:
                raise RuntimeError("Ни у одного касания UCS нет данных карты -- Z не к чему привязать. "
                                   "Касания должны попасть в кадры (не в засвет и не на кромку)")
            pts = [(t["xy"][0], t["xy"][1], t["raw"]) for t in have]
            plane = fit_plane(pts)
            tilt = math.degrees(math.atan(math.hypot(plane[1], plane[2])))
            fix = surface_fix(pts)
            for t in have:
                others = [p for q, p in zip(have, pts) if q is not t]
                if len(others) >= 3:
                    t["loo"] = round(t["raw"] - float(surface_fix(others)(*t["xy"])), 3)
            loo = [abs(t["loo"]) for t in have if "loo" in t]
            if len(have) < 3:
                notes.append(f"Касаний с данными {len(have)} -- наклон карты не исправлен и не проверен. "
                             "Сделайте «Контрольные касания»")
            elif len(have) == 3:
                notes.append("Касаний с данными 3 -- плоскость проходит через них, независимой проверки нет. "
                             "Сделайте «Контрольные касания»")
            elif len(have) >= 4:
                notes.append(f"Касаний с данными {len(have)} — карта проходит через все. Без одного касания "
                             f"карта ошибается до {max(loo):.2f} мм")
            if loo and max(loo) > MAX_LOO:
                raise RuntimeError(f"Карта расходится с касаниями UCS до {max(loo):.2f} мм (допуск {MAX_LOO}). "
                                   "Проверьте касания или переснимите")
            if self.holes.any():
                q = self.quality
                q["zones"] = Q.zones(self.holes, self.x, self.y)
                q["extra"] = self._supplement()
                q["can_rescan"] = bool(q["extra"])
                advice = ("Рассчитайте досъёмку, не меняя положения руки и детали" if q["extra"] else
                          "Нет подходящих ракурсов или улучшения. Начните новый скан либо выберите «Точный»")
                raise RuntimeError(f"В полосе реза {q['weak']} узлов без измерений. " + advice)
            X, Y = np.meshgrid(xs, ys)
            Zfit = Z - fix(X, Y)
            cover = float(np.isfinite(self._crop(Zfit)).mean())
            filled, bad, far = fill(Zfit, xs, ys, self.path, band=self.ext_band)
            filled = self._crop(filled)
            if bad and (far > FILL_PATH_MAX or bad > FILL_PATH_NODES * filled.size):
                raise RuntimeError(f"У траектории фрезы {bad} узлов без данных, до данных до {far:.0f} мм (засвет, "
                                   "кромка, недостижимые кадры). Переснимите с другим наклоном камеры или выберите «Точный»")
            if bad:
                notes.append(f"У траектории {bad} узлов без данных заполнены по соседям (данные не дальше {far:.0f} мм). "
                             "Проверьте там высоту касанием")
            self.bias, self.errors = float(plane[0]), [t.get("loo", 0.0) for t in have[1:]]
            self.result = dict(touches=touches, tilt=round(tilt, 2), shift=round(float(plane[0]), 2),
                               control=len(self.control),
                               seams=[round(float(v), 2) for v in dz], cover=round(100 * cover, 1),
                               loo=round(max(loo), 3) if loo else None, notes=notes, folder=self.folder)
            self.preview = [[round(float(v), 3) for v in row] for row in filled]
            self.missing = 0
            self.candidate = Grid(self.x, self.y, filled)
            edge = self.quality["edge_missing"]
            note = (f"Не измерены {edge} краевых узлов вне опоры реза" if edge else
                    "Вся полоса реза измерена. Покрытие не гарантирует точность Z")
            self.quality.update(state="ok", can_control=True,
                                eligible_verify=len(self.control) == 5 and len(have) == 9, note=note)
        except RuntimeError as e:
            self.error = str(e)
            self.quality.update(state="rescan" if self.quality["can_rescan"] else "blocked", note=self.error)

    def _begin_touches(self):
        # Если оператор остановит обход, прежний результат уже неприменим.
        grid = self.candidate
        self.candidate = self.grid = self.verification = None
        self._verify_block = self.error = "Обход не завершён. Если он прерван, повторите пять касаний"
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
                                               f"(порог {VERIFY_TOL:g} мм). Повторите пять касаний или скан")
            self.quality.update(state="blocked", note=self.error)
        return self.verification

    def snapshot(self):
        z = self.grid.z if self.grid is not None else self.preview
        return dict(frame_info=self.shots[-1].info if self.shots else "", preview_only=False, mark_mode=False,
                    fit_mm=None, mode=self.mode, size=0, x=self.x, y=self.y, digest=self.digest, z=z,
                    target=None, tolerance=0, missing=self.missing, views=self.views, image=False, count=0,
                    bias=self.bias, errors=self.errors, error=self.error, applicable=self.candidate is not None,
                    ready=self.grid is not None, scan=dict(self.result, frames=self.views,
                                                          quality=dict(self.quality, eligible_verify=(
                                                              self.grid is None and self.quality["eligible_verify"])),
                                                          verification=self.verification,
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
    t = float(n @ (np.asarray(m.ucs[:3], float) - o)) / den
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
        t = float(n @ (np.asarray(m.ucs[:3], float) - cam[:3, 3])) / den if abs(den) > 1e-9 else float("inf")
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
    P_ucs = U.to_ucs(m.ucs, P)
    tip = tip_flange()
    best = None
    low, no_ik, tips = 0, 0, []
    for angle in (deg, 10.0, 8.0):
        for axis in (Ru[:, 0], Ru[:, 1]):
            for sign in (1, -1):
                Rr = _axis_rot(axis, sign * angle)
                Rf = Rr @ U.rot(*pose[3:6])
                p = P + Rr @ (np.asarray(pose[:3], float) - P)
                cand = (*[float(v) for v in p], *U.rpy(Rf))
                tip_h = U.to_ucs(m.ucs, p + Rf @ tip)[2]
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
        now_tip = U.to_ucs(m.ucs, np.asarray(pose[:3], float) + U.rot(*pose[3:6]) @ tip)[2]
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


def control_targets(s):
    """Контрольные касания: 4 угла рисунка (внутрь на CONTROL_INSET) и центр, там, где у карты есть данные."""
    if getattr(s, "merged", None) is None:
        raise RuntimeError("Сначала снимите скан камерой")
    lo, hi = s.path.min(axis=0), s.path.max(axis=0)
    ctr = (lo + hi) / 2
    out = []
    for c in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]), tuple(ctr)):
        p = np.array(c, float)
        p += np.sign(ctr - p) * CONTROL_INSET
        for _ in range(12):
            if map_at(s.merged, s.xe, s.ye, *p, reach=0)[0] is not None:
                break
            p += (ctr - p) * 0.15                    # засвет или дыра -- ближе к центру
        else:
            raise RuntimeError("У угла рисунка нет данных карты. Переснимите скан")
        out.append([round(float(p[0]), 1), round(float(p[1]), 1)])
    return out


def verify_targets(s, count=3):
    """Независимые точки в полосе реза, внутри четырёх касаний, вдали от узлов привязки."""
    if type(count) is not int or not 1 <= count <= 3:
        raise RuntimeError("Для независимой проверки выберите от одной до трёх точек")
    if (s is None or s.mode != "scan" or s.candidate is None or s.grid is not None
            or not s.quality["eligible_verify"]):
        raise RuntimeError("Нужны скан, четыре угла UCS и пять касаний с данными до применения карты")
    j, i = np.nonzero(s.band & (s.support > 0))
    x, y = np.asarray(s.x)[i], np.asarray(s.y)[j]
    allowed = Q.interior(s.corners, x, y, CONTROL_INSET)
    if allowed is None:
        raise RuntimeError("Проверьте четыре угла UCS")
    allowed &= (x > s.x[0]+.2) & (x < s.x[-1]-.2) & (y > s.y[0]+.2) & (y < s.y[-1]-.2)
    distance = np.minimum.reduce([np.hypot(x-a, y-b) for a, b, _ in [*s.corners, *s.control]])
    # Вдали от касаний предпочитаем места с одной опорой или большей невязкой кадров.
    weight = 1 + .3*(s.support[j, i] == 1) + s.spread[j, i] / NODE_CONFLICT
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
    """Контрольные касания после скана: 4 угла рисунка и центр. Подвод -- «держать», касание определяет
    оператор. В конце карта пересчитывается: проходит через все касания (UCS и контрольные)."""

    def __init__(self, m, clearance):
        s = m.survey
        if s is None or s.mode != "scan" or not s.quality["can_control"]:
            raise RuntimeError("Контрольные касания -- после пригодного скана камерой")
        if not G.TRANSFER <= float(clearance) <= 80:
            raise RuntimeError("Высота перехода должна быть от 20 до 80 мм")
        pose = m._working_pose()                      # и ориентация фрезы как при касаниях UCS
        self.clearance = float(clearance)
        stops = [("contact", [x, y, G.WAIT_Z]) for x, y in self._targets(s)]
        self._init_route(stops, pose, m.ucs, s.digest)
        self.rpy = tuple(m.fixed_rpy)
        self.touches = []

    def _targets(self, s):
        return control_targets(s)

    def _begin(self, m, pose):
        self.original = m.survey._begin_touches()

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
        if len(self.touches) != 5:
            raise RuntimeError("Не все пять касаний подтверждены")
        s.control, s._verify_block = list(self.touches), None
        s.solve()
        if s.error:
            s.quality.update(can_control=True)
        m.guide = None
        m.surface_rev += 1
        if s.error:
            m.surface_notice = s.error
            m.msg(f"Контрольные касания: {s.error}", "warn")
        else:
            m.msg(f"Карта пересчитана по {len(self.touches)} контрольным касаниям. Без одного касания ошибка до "
                  f"{s.result.get('loo')} мм. Сверьте результат до применения карты Z")

    def snapshot(self):
        return dict(super().snapshot(), control=True)


class VerifyGuide(ControlGuide):
    """Контрольное измерение после коррекции. Спуск до касания только вручную."""

    def __init__(self, m, clearance=20, count=3):
        self.count = count
        super().__init__(m, clearance)

    def _targets(self, s):
        return verify_targets(s, self.count)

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


class ScanGuide(Guide):
    """Скан камерой одним запуском. Без кадра 0: (автонаклон камеры) -> кадр 0 -> план -> кадры -> возврат
    в исходную позу. С кадром 0, снятым вручную: кадры -> возврат в старт -> поворот к ориентации фрезы."""

    MOVE_SPEED = 20.0       # наклон и возврат в исходную позу, мм/с

    def __init__(self, m, clearance=20, *, rescan=False):
        s = m.survey
        if s is None or s.mode != "scan":
            raise RuntimeError("Сначала выберите скан камерой")
        self.rescan = rescan
        self.clearance = float(clearance)
        pose = m._scan_pose()
        self.home = list(pose)
        self.final_rpy = list(s.cut_rpy)
        self.poses = {}
        self.unreachable = 0
        self.failed = ""
        self.turn_target = None
        if self.rescan:
            self._require_rescan(m, pose)
            # При автонаклоне возврат предшествующего прохода — в исходную позу,
            # НЕ в наклонённую позу кадра 0. Повторяем только проверенный наклон.
            at = s.start_pose
            self.auto = U.axis_angle_deg(pose, at) > .05 or math.dist(pose[:3], at[:3]) > .5
            back = list(U.to_ucs(m.ucs, at[:3]))
            stops = []
            if self.auto:
                self.poses[0] = list(at)
                stops.append(("tilt", back))
            stops.extend(self._frames(m, at))
            if self.auto:
                stops.extend([("back", back), ("home", list(U.to_ucs(m.ucs, pose[:3])))])
            else:
                stops.append(("back", list(U.to_ucs(m.ucs, pose[:3]))))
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
        if s.views and not self.rescan:
            self._check_turn(m, pose)

    def _require_rescan(self, m, pose):
        from rawshan.calib.to_base import calibration
        s = m.survey
        if (not s.quality["can_rescan"] or s.return_pose is None or s.views != len(s.H)
                or len(s.poses) != s.views or s.extra_rounds >= EXTRA_ROUNDS):
            raise RuntimeError("Нет готового плана досъёмки после возврата")
        if (not np.array_equal(s.ucs, m.ucs) or not np.array_equal(s.cut_rpy, m.fixed_rpy)
                or not np.array_equal(s.zero, m.zero) or not np.array_equal(s.tip, tip_flange())
                or not np.array_equal(s.camera_calibration, calibration())):
            raise RuntimeError("Настройки UCS, ноль или привязка изменились. Начните новый скан")
        if (math.dist(pose[:3], s.return_pose[:3]) > G.POSE_TOL or
                U.axis_angle_deg(pose, s.return_pose) > .1):
            raise RuntimeError("Поза после скана изменилась. Начните новый скан")
        for p in (pose, s.start_pose):
            tip = np.asarray(p[:3]) + U.rot(*p[3:6]) @ s.tip
            if U.to_ucs(m.ucs, tip)[2] < TURN_TIP_CLEAR:
                raise RuntimeError("Недостаточная высота для досъёмки. Начните новый скан выше")

    def _frames(self, m, pose):
        good, bad, seed = [], 0, m.arm.read_joint_pose()
        for kind, xyz in m.survey.plan_stops(rescan=self.rescan):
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
        tip = U.rot(*m.ucs[3:6]).T @ U.rot(*self.final_rpy) @ np.asarray(tip_flange())
        flange = np.asarray(U.to_ucs(m.ucs, pose[:3]))
        if flange[2] + tip[2] < TURN_TIP_CLEAR:
            raise RuntimeError("После поворота к ориентации фрезы кончик окажется ближе "
                               f"{TURN_TIP_CLEAR:g} мм к детали. Начните скан выше")

    def snapshot(self):
        d = super().snapshot()
        d.update(scan=True, unreachable=self.unreachable, auto_tilt=self.auto, rescan=self.rescan)
        return d

    def _stationary(self, m):
        pose = m._scan_pose()
        C.require_orientation(pose, self.rpy)
        if math.dist(pose[:3], self.expected[:3]) > self.tol:
            raise RuntimeError("Поза изменилась. Начните скан заново")
        return pose

    def _move_pose(self, m, pose, target, kind, label):
        """Один MoveL с поворотом (наклон камеры / возврат в исходную позу), с проверкой пути."""
        self.expected = tuple(pose)
        self.route = [(tuple(target), min(self.MOVE_SPEED, m.limits_run["rapid"]), label)]
        self.kind, self.step = kind, False
        self.phase, self.label = "check", "Проверка: " + label.lower()

        def ik(p, seed):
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
            target = (*pose[:3], *self.final_rpy)
            q = m.arm.inverse_kin(target, m.arm.read_joint_pose(), m._tcp())
            if q is None or len(q) != 6 or not np.isfinite(q).all():
                raise RuntimeError("Поворот к ориентации фрезы недоступен. Верните ориентацию вручную")
            m.arm.move_to_pose(target, speed_mm_s=10., acc_mm_s2=G.WALK_ACC, radius_mm=0.)
            self.turn_target = target
            self.phase, self.label = "turning", "Поворот к ориентации фрезы"
            self.sent = time.monotonic()
            self.deadline = self.sent + 30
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
            tail.append(("home", list(U.to_ucs(m.ucs, self.home[:3]))) if self.auto else
                        ("orient", list(U.to_ucs(m.ucs, pose[:3]))))
            if not self.auto:
                self._check_turn(m, pose)
            self.stops[self.index + 1:] = frames + tail
            m.surface_rev += 1
        self.index += 1
        self._advance(m)

    def _begin(self, m, pose):
        super()._begin(m, pose)
        from rawshan.processes.milling import surface_camera
        if self.rescan:
            self._require_rescan(m, pose)
        surface_camera.session_begin()            # камера открыта весь скан; закроет machine после обхода
        if self.rescan:
            s = m.survey
            s.previous_weak = s.quality["weak"]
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
        s.solve()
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
        if self.phase == "turning":
            self._basic(m)
            if time.monotonic() - self.sent < G.SETTLE or not m.arm.is_motion_done():
                return
            pose = m._scan_pose()
            if (U.axis_angle_deg(pose, (0, 0, 0, *self.final_rpy)) > .1 or
                    math.dist(pose[:3], self.turn_target[:3]) > .5):
                raise RuntimeError("Ориентация фрезы не восстановилась. Проверьте руку")
            self.index += 1
            self._advance(m)
            return
        if self.phase == "moving" and self.kind in ("tilt", "home"):
            self._basic(m)
            if time.monotonic() - self.sent < G.SETTLE or not m.arm.is_motion_done():
                return
            pose = m._scan_pose()
            if math.dist(pose[:3], self.expected[:3]) > .5 or U.axis_angle_deg(pose, self.expected) > .1:
                raise RuntimeError("Рука не дошла до позы наклона / возврата. Проверьте руку")
            self.rpy = tuple(self.expected[3:6])
            self.phase = "send"
            return
        if self.phase == "scan" and not m.scanning:
            self._basic(m)
            self._after_scan(m)
            return
        return super().tick(m)
