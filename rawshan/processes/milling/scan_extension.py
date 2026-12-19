"""Геометрия расширения по Ferret. Только проект границ и центры кадров в осях детали."""
import numpy as np

from rawshan.processes.milling import scan_quality as Q, ucs as U
from rawshan.processes.milling.surface import MAX_Z


MARGIN = 3.0          # запас за габаритом рисунка, как у автоматической UCS
MAX_EXTENSION = 100.0  # не дальше дополнительных полей скана
MAX_EXTRA = 8
MAX_ROUNDS = 2


def extend_corners(corners, bounds):
    """Сместить дальние прямые, сохранив лучи от точки 1 и нумерацию углов."""
    if len(corners) != 4 or any(p is None for p in corners):
        raise ValueError("Для расширения нужны четыре касания UCS")
    hull = np.array([corners[i][:2] for i in (0, 1, 3, 2)], float)
    edges = np.roll(hull, -1, axis=0) - hull
    size = np.linalg.norm(edges, axis=1)
    if not np.isfinite(hull).all() or min(size) < 20:
        raise ValueError("Проверьте углы UCS")
    normals = np.column_stack((-edges[:, 1], edges[:, 0])) / size[:, None]
    expected = np.array([[0, 1], [-1, 0], [0, -1], [1, 0]])
    if np.min((normals * expected).sum(axis=1)) < np.cos(np.deg2rad(10)):
        raise ValueError("Для расширения нужен прямоугольный контур UCS без сильного перекоса")
    box = np.array([[x, y] for x in bounds[::2] for y in bounds[1::2]])
    lines = (hull * normals).sum(axis=1)
    gap = lines - (box @ normals.T).min(axis=0)
    if gap[0] > 1e-6 or gap[3] > 1e-6:
        raise ValueError("Рисунок выходит за сторону точки 1. Задайте начало UCS заново")
    right, top = gap[1] > 1e-6, gap[2] > 1e-6
    if not right and not top:
        raise ValueError("Расширение UCS не требуется")
    lines -= np.where(gap > 1e-6, gap + MARGIN, 0.)
    # Пересечение двух соседних прямых. Z не назначается до фактического касания.
    targets = []
    for i, n, move in ((1, 2, right), (2, 4, True), (3, 3, top)):
        if move:
            pair = [i-1, i]
            xy = np.linalg.solve(normals[pair], lines[pair])
            if np.linalg.norm(xy - hull[i]) > MAX_EXTENSION:
                raise ValueError("Для расширения больше 100 мм задайте UCS заново")
            hull[i] = xy
            targets.append(dict(n=n, xy=xy.tolist()))
    return hull[[0, 1, 3, 2]].tolist(), targets


def _required(s, placement, corners, targets):
    """Вся добавленная площадь, перенесённые опоры реза и окрестности касаний."""
    g = placement["grid"]
    x, y = np.asarray(g["x"], float), np.asarray(g["y"], float)
    mask = np.array([list(row) for row in g["mask"]])
    if (mask.shape != (len(y), len(x)) or not np.isin(mask, list("01234")).all()
            or min(len(x), len(y)) < 2):
        raise ValueError("Неполная сетка примерки Ferret")
    for axis in (x, y):
        if not np.isfinite(axis).all() or not np.all(np.diff(axis) > 0):
            raise ValueError("Неизвестный шаг карты")
    X, Y = np.meshgrid(x, y)
    inside = Q.interior(corners, X, Y, -1e-6)
    old = Q.interior(s.corners, X, Y, -1e-6)
    if old is None or inside is None:
        raise ValueError("Проверьте выпуклость четырёх углов UCS")
    need = inside & ~old
    for target in targets:
        a, b = target["xy"]
        i, j = np.argmin(abs(x-a)), np.argmin(abs(y-b))
        if not (0 < i < len(x)-1 and 0 < j < len(y)-1):
            raise ValueError("Новые углы за областью измерений Ferret. Начните новый скан")
        need[j-1:j+2, i-1:i+2] = True
    # Целый сдвиг на исходной сетке. Любое несовпадение трактуется как устаревший план.
    dx, dy = placement["delta"]
    a, b = np.asarray(s.x) + dx, np.asarray(s.y) + dy
    i, j = np.argmin(abs(x-a[0])), np.argmin(abs(y-b[0]))
    area = np.s_[j:j+len(b), i:i+len(a)]
    if (need[area].shape != s.cut_support.shape or not np.allclose(x[i:i+len(a)], a, rtol=0)
            or not np.allclose(y[j:j+len(b)], b, rtol=0)):
        raise ValueError("Сдвиг не совпадает с сеткой Ferret")
    need[area] |= s.cut_support
    if np.any(need & ((mask == "2") | (mask == "3"))):
        raise ValueError("В зоне расширения обнаружен фон или кромка. Проверьте заготовку и привязку камеры")
    return x, y, mask, need


def centers(s, x, y, mask, missing, corners):
    if s.fp is None or getattr(s, "extension_rounds", 0) >= MAX_ROUNDS:
        raise ValueError("Досъёмка недоступна или исчерпаны две попытки. Проверьте привязку и переснимите")
    fp = np.asarray(s.fp, float)
    if fp.shape != (2, 2) or not np.isfinite(fp).all() or np.any(fp[1] <= fp[0]):
        raise ValueError("Проверьте область видимости Ferret")
    size = .7 * (fp[1] - fp[0])
    # В каждом дополнительном ракурсе нужно перекрытие со старыми
    # подтверждёнными измерениями. После съёмки оно проверяется заново.
    known = mask == "1"
    limits = np.min(corners, axis=0), np.max(corners, axis=0)
    center = fp.mean(axis=0)
    previous = [center]
    if s.start_pose is not None:
        start = np.asarray(U.to_ucs(s.ucs, s.start_pose[:3]))
        for pose in s.poses:
            previous.append(center + (np.asarray(U.to_ucs(s.ucs, pose[:3])) - start)[:2])
    # Неизмеренный узел должен попасть в два разных кадра. Для узла с
    # одним измерением или спорным разбросом на этом проходе добираем одно.
    left = missing.astype(int) * (1 + (mask == "0").astype(int))
    extra = []
    for _ in range(2):
        for a, b in Q.cover(x, y, left > 0, known, size, limits, previous,
                            MAX_EXTRA - len(extra), distinct=True):
            extra.append(dict(x=a, y=b))
            previous.append((a, b))
            left -= (abs(x-a) <= .45*size[0]) & (abs(y[:, None]-b) <= .45*size[1])
        if not (left > 0).any():
            return extra
    raise ValueError("Не удалось закрыть всю область с перекрытием за восемь кадров. Измените исходную позу")


def check_approach_heights(heights):
    """Проверка относительно действующей UCS до коррекции по касаниям."""
    if np.any(np.abs(heights) > MAX_Z):
        raise ValueError(f"До подгонки к касаниям перепад от UCS больше {MAX_Z:g} мм. "
                         "Автоподвод запрещён. Проверьте деталь и привязку камеры")


def propose(s, placement, heights):
    """Результат не меняет ни контур, ни ноль. Окончательные границы требуют касаний."""
    plan = dict(status="blocked", reason="", targets=[], extra=[], bounds=[])
    if not placement or placement.get("status") != "preview" or placement.get("inside_ucs") is not False:
        return dict(plan, reason="Нет примерки за четырьмя углами UCS")
    try:
        box = np.asarray(placement["bounds"], float).reshape(2, 2) + placement["delta"]
        if not np.isfinite(box).all() or np.any(box[1] < box[0]):
            raise ValueError("Проверьте габариты программы")
        plan["bounds"] = box.ravel().tolist()
        corners, targets = extend_corners(s.corners, plan["bounds"])
        x, y, mask, need = _required(s, placement, corners, targets)
        # Маска качества описывает согласие кадров. Даже два согласованных
        # наблюдения могут оказаться выше остановки перед касанием.
        z = np.asarray(heights, float)
        if z.shape != need.shape or not np.isfinite(z[need & (mask == "1")]).all():
            raise ValueError("Нет надёжных высот для автоматического подвода")
        inside = Q.interior(corners, *np.meshgrid(x, y), -1e-6)
        check_approach_heights(z[need | (inside & (z > 0))])
        missing = need & (mask != "1")
        if missing.any():
            extra = centers(s, x, y, mask, missing, corners)
            return dict(plan, status="rescan", targets=targets, extra=extra,
                        reason=f"Нужно уточнить {int(missing.sum())} узлов. Дополнительных кадров — {len(extra)}")
        return dict(plan, status="touch", targets=targets,
                    reason="Поверхность подтверждена кадрами. Проверьте новые углы касаниями")
    except ValueError as exc:
        return dict(plan, reason=str(exc))
