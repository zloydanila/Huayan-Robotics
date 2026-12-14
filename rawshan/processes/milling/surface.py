"""Session-only height compensation in the taught UCS. All values in mm."""
import math

import numpy as np

from rawshan.processes.milling.twist import CHORD_ERROR_MM

# Initial rejection limits for shallow relief. These are not accuracy specifications.
MAX_Z = 6.0
MAX_SLOPE = 0.18
MAX_ERROR = 0.5
MAX_BIAS = 1.0
PITCH = 8.0


class Grid:
    """Rectangular, bilinear absolute height in UCS. Never extrapolate."""

    def __init__(self, x, y, z):
        self.x, self.y = tuple(x), tuple(y)
        self.dx, self.dy = x[1] - x[0], y[1] - y[0]
        if z.shape != (len(y), len(x)) or not np.isfinite(z).all():
            raise RuntimeError("В карте остались пропуски")
        if np.max(np.abs(z)) > MAX_Z:
            raise RuntimeError(f"Отклонение от UCS больше {MAX_Z:g} мм. Проверьте касания и привязку")
        if (np.max(np.abs(np.diff(z, axis=1))) > self.dx * MAX_SLOPE or
                np.max(np.abs(np.diff(z, axis=0))) > self.dy * MAX_SLOPE):
            raise RuntimeError("Резкий перепад высоты. Проверьте точки, края детали и перекрытие кадров")
        self.z = z.tolist()
        self.max_dz = max(0., float(z.max()))

    def inside(self, x, y):
        return (self.x[0] - 1e-6 <= x <= self.x[-1] + 1e-6 and
                self.y[0] - 1e-6 <= y <= self.y[-1] + 1e-6)

    def dz(self, x, y):
        if not self.inside(x, y):
            raise RuntimeError(f"За картой Z при X {x:.2f}, Y {y:.2f} мм. Пересоберите карту")
        u, v = (x - self.x[0]) / self.dx, (y - self.y[0]) / self.dy
        i, j = min(int(u), len(self.x) - 2), min(int(v), len(self.y) - 2)
        a, b = u - i, v - j
        z, w = self.z[j], self.z[j + 1]
        return (1-b) * ((1-a)*z[i] + a*z[i+1]) + b * ((1-a)*w[i] + a*w[i+1])

    __call__ = dz

    def refine(self, points, zero):
        # Split on all cell boundaries. Within each cell z(t) is quadratic,
        # so the midpoint gives the exact maximum error of a straight chord.
        out = [points[0]]
        for a, b in zip(points, points[1:]):
            x, y = a[0] + zero[0], a[1] + zero[1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            cuts = {0., 1.}
            for start, step, axis in ((x, dx, self.x), (y, dy, self.y)):
                if step:
                    cuts.update((k-start)/step for k in axis[1:-1] if 0 < (k-start)/step < 1)
            left, h = 0., self(x, y)
            for right in sorted(cuts)[1:]:
                end = self(x + right*dx, y + right*dy)
                mid = (left + right) / 2
                err = abs(self(x + mid*dx, y + mid*dy) - (h + end)/2)
                n = max(1, math.ceil(math.sqrt(err / CHORD_ERROR_MM)))
                for i in range(1, n+1):
                    t = left + (right-left)*i/n
                    out.append(b if right == 1 and i == n else tuple(p + t*(q-p) for p, q in zip(a, b)))
                left, h = right, end
        return out


class Survey:
    """Measurements belong to a single UCS, program digest and program origin."""

    def __init__(self, mode, size, prog, digest, zero, corners, *, setup_extent=None):
        if mode not in ("precise", "auto") or size not in (3, 5):
            raise RuntimeError("Выберите режим и сетку 3×3 или 5×5")
        self.mode, self.size, self.digest = mode, int(size), digest
        xy = np.array([p[:2] for m in prog.moves for p in m.pts]) + zero[:2]
        lo, hi = xy.min(axis=0), xy.max(axis=0)
        if not np.isfinite(xy).all() or min(hi-lo) < 10:
            raise RuntimeError("Для карты нужен участок программы от 10 мм по X и Y")
        if setup_extent is not None:
            # From corner 3, traverse rows from top to bottom. Keep the interpolation axes ascending.
            if mode != "precise" or np.any(lo < 0) or np.any(hi > setup_extent):
                raise RuntimeError("Ходы G-code выходят за прямоугольник UCS. Проверьте ноль и холостые ходы")
            lo, hi = np.zeros(2), np.asarray(setup_extent, float)
        counts = [self.size]*2 if mode == "precise" else [max(3, math.ceil(d/PITCH)+1) for d in hi-lo]
        if max(counts) > 101 or math.prod(counts) > 6000:
            raise RuntimeError("Слишком большая область для камеры. Разделите программу")
        self.x, self.y = [np.linspace(a, b, n).tolist() for a, b, n in zip(lo, hi, counts)]
        self.raw = np.full((len(self.y), len(self.x)), np.nan)
        self.corners = corners
        self.shot = self.offset = self.grid = self.candidate = None
        self.footprint = self.shot_origin = None
        self.registration = None
        self.mark_mode = False
        self.views = 0
        self.controls = []
        self.error = ""
        if mode == "precise":
            rows = self.y if setup_extent is None else reversed(self.y)
            self.targets = [(x, y) for j, y in enumerate(rows) for x in self.x[::1 if j % 2 == 0 else -1]]
            self.tolerance = min(.5, min(hi-lo)/(self.size-1)/5)
            # Only reuse a corner actually coinciding with the requested node.
            for x, y in self.targets:
                for p in corners:
                    if p and math.dist(p[:2], (x, y)) <= .05 and abs(p[2]) <= MAX_Z:
                        self.raw[self.y.index(y), self.x.index(x)] = p[2]
                        break
        else:
            # One offset measurement plus three independent, widely separated checks.
            self.targets = [(lo + (hi-lo)*uv).tolist() for uv in
                            ((.5, .5), (.12, .12), (.88, .22), (.45, .88))]
            self.tolerance = min(2., min(hi-lo)*.08)
        self.evaluate()

    def target(self):
        if self.mode == "precise":
            for x, y in self.targets:
                if np.isnan(self.raw[self.y.index(y), self.x.index(x)]):
                    return [x, y]
        elif not self.missing and not self.error and len(self.controls) < len(self.targets):
            return self.targets[len(self.controls)]
        return None

    def touch(self, p):
        target = self.target()
        if not target or not np.isfinite(p).all() or math.dist(target, p[:2]) > self.tolerance:
            raise RuntimeError("Подведите кончик к указанным X и Y в осях детали")
        if abs(p[2]) > MAX_Z:
            raise RuntimeError(f"До плоскости UCS больше {MAX_Z:g} мм. Проверьте касание")
        if self.mode == "precise":
            self.raw[self.y.index(target[1]), self.x.index(target[0])] = p[2]
        self.controls.append((target, list(p)))
        self.evaluate()

    def undo(self):
        if not self.controls:
            raise RuntimeError("Нет касаний для отмены")
        (x, y), _ = self.controls.pop()
        if self.mode == "precise":
            self.raw[self.y.index(y), self.x.index(x)] = np.nan
        self.evaluate()

    def add_view(self, shot, anchor=None, *, registered=False):
        offset = np.zeros(3) if registered else self.offset
        if offset is None:
            if not anchor:
                raise RuntimeError("Укажите метку на первом снимке")
            n, u, v = anchor
            if n not in (1, 2, 3, 4) or not self.corners[int(n)-1]:
                raise RuntimeError("Выберите снятую точку UCS")
            offset = shot.point(u, v) - self.corners[int(n)-1]
        heights = shot.sample(self.x, self.y, offset)
        valid = np.isfinite(heights)
        overlap = valid & np.isfinite(self.raw)
        if not valid.any():
            raise RuntimeError("Кадр не покрывает узлы программы. Проверьте метку и область съёмки")
        if self.views:
            if overlap.sum() < 3 or not (valid & ~overlap).any():
                raise RuntimeError("Нужны новые узлы и перекрытие хотя бы по трём узлам")
            if np.max(np.abs(self.raw[overlap] - heights[overlap])) > MAX_ERROR:
                raise RuntimeError("Снимки расходятся больше чем на 0,5 мм. Переснимите участок")
        if not self.views and self.shot_origin is not None:
            self.footprint = valid.copy(), self.shot_origin
        self.raw[valid & ~overlap] = heights[valid & ~overlap]
        self.shot, self.offset = None, offset
        self.views += 1
        self.evaluate()

    def evaluate(self):
        self.grid = self.candidate = None
        self.error, self.bias, self.errors = "", 0., []
        self.missing = int(np.isnan(self.raw).sum())
        try:
            if not self.missing:
                base = Grid(self.x, self.y, self.raw)
                if self.mode == "precise":
                    self.candidate = base
                elif self.controls:
                    residual = [float(z-base(x, y)) for _, (x, y, z) in self.controls]
                    self.bias = residual[0]
                    self.errors = [r-self.bias for r in residual[1:]]
                    if abs(self.bias) > MAX_BIAS or any(abs(e) > MAX_ERROR for e in self.errors):
                        raise RuntimeError("Камера расходится с касаниями. Перепроверьте касание или переснимите карту")
                    corrected = Grid(self.x, self.y, self.raw + self.bias)
                    for n, p in enumerate(self.corners, 1):
                        if p and corrected.inside(*p[:2]):
                            err = corrected(*p[:2]) - p[2]
                            if abs(err) > MAX_ERROR:
                                raise RuntimeError(f"В точке UCS {n} расхождение {err:+.2f} мм. Проверьте привязку")
                    if len(residual) == len(self.targets):
                        self.candidate = corrected
        except RuntimeError as e:
            self.error = str(e)
        z = self.raw + self.bias
        self.preview = [[round(v, 3) if math.isfinite(v) else None for v in row] for row in z.tolist()]

    def snapshot(self):
        return dict(frame_info=self.shot.info if self.shot else "", preview_only=bool(self.shot and self.shot.blocked),
                    mark_mode=self.mark_mode, fit_mm=None if self.registration is None else round(self.registration[2], 3),
                    mode=self.mode, size=self.size, x=self.x, y=self.y, digest=self.digest,
                    z=self.grid.z if self.grid is not None else self.preview, target=self.target(),
                    tolerance=self.tolerance, missing=self.missing, views=self.views, image=self.shot is not None,
                    count=len(self.controls), bias=self.bias, errors=self.errors, error=self.error,
                    applicable=self.candidate is not None, ready=self.grid is not None)
