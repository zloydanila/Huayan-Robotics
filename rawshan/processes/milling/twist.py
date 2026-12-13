"""Поправка Z по четвёртой точке UCS (дальний угол детали): «пропеллер» поверхности и просадка руки на вылете.

Три касания задают плоскость UCS (точка 1 -- ноль, 2 -- по +X, 3 -- по +Y). Четвёртое касание в дальнем
углу показывает, на сколько поверхность там отходит от этой плоскости (z4). Поправка -- билинейная:

    точка (x, y) в UCS = u * (точка 2) + v * (точка 3)      (u, v -- доли сторон 0→2 и 0→3)
    dz(x, y) = z4 * (u * v) / (u4 * v4)

В точках 1, 2, 3 (u = 0 или v = 0) поправка 0, в точке 4 -- ровно z4, между ними -- плавно. За пределами
снятого угла u и v не растут дальше (поправка держится краевой): экстраполировать перекос опасно.

2026-12-03: картон на X 294 оказался на 2,9 мм ниже нуля -- три точки на краях этого не видят, если
поверхность перекошена по диагонали.
"""
import math

CHORD_ERROR_MM = 0.02   # geometry only, before controller smoothing and mechanical errors
MIN_UV = 0.25          # точка 4 должна стоять подальше от сторон 0→2 и 0→3 (u4 * v4 не меньше этого)


class TwistError(ValueError):
    pass


class Twist:
    def __init__(self, p2, p3, p4):
        """p2, p3, p4 -- точки 2, 3, 4 в осях UCS (мм); точка 1 -- начало UCS."""
        a, b, c, d = p2[0], p3[0], p2[1], p3[1]           # [x; y] = [[a b] [c d]] [u; v]
        det = a * d - b * c
        if abs(det) < 1e-6:
            raise TwistError("точки 2 и 3 на одной прямой с нулём")
        self._inv = (d / det, -b / det, -c / det, a / det)
        self.u4, self.v4 = self._uv(p4[0], p4[1])
        if min(self.u4, self.v4) <= 0 or self.u4 * self.v4 < MIN_UV:
            raise TwistError("точка 4 слишком близко к краю 0→2 или 0→3 -- коснитесь в дальнем углу детали "
                             f"(сейчас {self.u4:.2f} и {self.v4:.2f} сторон, нужно около 1 и 1)")
        self.z4 = float(p4[2])
        self.p2, self.p3, self.p4 = [list(map(float, p)) for p in (p2, p3, p4)]
        self._k = self.z4 / (self.u4 * self.v4)
        self._umax, self._vmax = max(1.0, self.u4), max(1.0, self.v4)

    def _uv(self, x, y):
        i = self._inv
        return i[0] * x + i[1] * y, i[2] * x + i[3] * y

    def dz(self, x, y):
        """Поправка Z (мм, в осях UCS) в точке (x, y) UCS."""
        u, v = self._uv(x, y)
        u = min(max(u, 0.0), self._umax)
        v = min(max(v, 0.0), self._vmax)
        return self._k * u * v

    def refine(self, points, zero):
        """Return program points before correction, splitting where the corrected chord bends.

        In one clamped region Z(t) is quadratic. Its maximum deviation from a chord is
        |k * du * dv| / 4 and falls by n² for n equal chords. Split at clamp boundaries
        first, including on paths entering and leaving the patch between two outside points.
        """
        if not self.z4 or len(points) < 2:
            return points
        out = [points[0]]
        for a, b in zip(points, points[1:]):
            u, v = self._uv(a[0] + zero[0], a[1] + zero[1])
            du, dv = self._uv(b[0] - a[0], b[1] - a[1])
            breaks = {0.0, 1.0}
            for start, delta, limit in ((u, du, self._umax), (v, dv, self._vmax)):
                if delta:
                    for edge in (0.0, limit):
                        t = (edge - start) / delta
                        if 1e-10 < t < 1 - 1e-10:
                            breaks.add(t)
            cuts = sorted(breaks)
            for left, right in zip(cuts, cuts[1:]):
                mid = (left + right) / 2
                n = 1
                if 0 < u + du * mid < self._umax and 0 < v + dv * mid < self._vmax:
                    error = abs(self._k * du * dv) * (right - left) ** 2 / 4
                    n = max(1, math.ceil(math.sqrt(error / CHORD_ERROR_MM)))
                    if n > 10000:
                        raise RuntimeError("Слишком большая поправка Z. Проверьте точки UCS")
                for i in range(1, n + 1):
                    t = left + (right - left) * i / n
                    out.append(b if i == n and right == 1 else tuple(x + (y - x) * t for x, y in zip(a, b)))
        return out

    @property
    def max_dz(self):
        """Upper bound over the entire clamped patch, including beyond the fourth touch."""
        return max(0.0, self._k * self._umax * self._vmax)

    __call__ = dz

    def to_dict(self):
        return dict(p2=self.p2, p3=self.p3, p4=self.p4)

    @classmethod
    def from_dict(cls, d):
        return cls(d["p2"], d["p3"], d["p4"]) if d else None

    @property
    def angle_deg(self):
        """Перекос как угол: z4 на диагонали 0→4."""
        return math.degrees(math.atan2(abs(self.z4), math.hypot(self.p4[0], self.p4[1])))
