"""Опора измерений Ferret в полосе реза и локальное планирование кадров в координатах UCS."""
import math

import numpy as np


def path_mask(prog, zero, xs, ys, reach, *, support=None):
    """Узлы вдоль реальных отрезков реза. Между штрихами G0 ничего не дорисовываем."""
    xs, ys = np.asarray(xs), np.asarray(ys)
    dx, dy = xs[1] - xs[0], ys[1] - ys[0]
    mask = np.zeros((len(ys), len(xs)), bool)
    pitch = min(dx, dy) * .5
    # В точке между отсчётами расстояние до ближайшего из них больше, чем до прямой.
    radius = math.hypot(reach, pitch / 2)
    rx, ry = math.ceil(radius / dx), math.ceil(radius / dy)
    any_cut = any(m.kind == "cut" for m in prog.moves)
    total = 0

    def mark(points):
        x, y, sx, sy = np.asarray(points, float).T
        x, y = x + zero[0], y + zero[1]
        if support is not None:
            # Прямоугольник подотрезка, расширенный на один шаг сетки.
            # Вне него вес узла в билинейной интерполяции везде нулевой.
            xlo, xhi = np.minimum(x, x-sx) - dx, np.maximum(x, x-sx) + dx
            ylo, yhi = np.minimum(y, y-sy) - dy, np.maximum(y, y-sy) + dy
        i = np.floor((x - xs[0]) / dx).astype(int)
        j = np.floor((y - ys[0]) / dy).astype(int)
        for jj in range(-ry + 1, ry + 1):
            v = np.clip(j + jj, 0, len(ys) - 1)
            rem = radius**2 - (ys[v] - y)**2
            if support is not None:
                rows = (ylo + 1e-9 < ys[v]) & (ys[v] < yhi - 1e-9)
            for ii in range(-rx + 1, rx + 1):
                u = np.clip(i + ii, 0, len(xs) - 1)
                ok = (xs[u] - x)**2 <= rem
                mask[v[ok], u[ok]] = True
                if support is not None:
                    used = rows & (xlo + 1e-9 < xs[u]) & (xs[u] < xhi - 1e-9)
                    support[v[used], u[used]] = True

    # Память не зависит от произведения числа команд на число узлов карты.
    points = []
    last_xy = None
    for move in prog.moves:
        if any_cut and move.kind != "cut":
            continue
        if not move.pts:
            continue
        # Общая вершина двух G1 уже входит в маску и опору предыдущего отрезка.
        # После разрыва обязательно отмечаем начало нового штриха отдельно.
        start_xy = tuple(move.pts[0][:2])
        if start_xy != last_xy:
            points.append((*start_xy, 0., 0.))
        last_xy = tuple(move.pts[-1][:2])
        for a, b in zip(move.pts, move.pts[1:]):
            n = max(1, math.ceil(math.dist(a[:2], b[:2]) / pitch))
            total += n
            if total > 2_000_000:
                raise RuntimeError("Слишком длинная траектория для скана. Разделите программу")
            sx, sy = (b[0] - a[0])/n, (b[1] - a[1])/n
            if n > 1:
                points.extend((a[0] + sx*i, a[1] + sy*i, sx, sy) for i in range(1, n))
            points.append((*b[:2], sx, sy))
            if len(points) >= 16384:
                mark(points)
                points.clear()
    if points:
        mark(points)
    if not mask.any():
        raise RuntimeError("Нет траектории для сканирования")
    return mask


def material_report(xs, ys, band, support, off, kerb, off_path, drop):
    """Маска в порядке y, x карты. 1/2 — низкий уровень/ободок, 3/4 — там же под резом."""
    if not (off | kerb).any():
        return None
    on_low, on_kerb = support & off, support & kerb
    j, i = np.nonzero(on_low | on_kerb)
    bounds = None
    if i.size:
        bounds = [round(float(v), 3) for v in (xs[i.min()], ys[j.min()], xs[i.max()], ys[j.max()])]
    codes = np.zeros(off.shape, np.uint8)
    codes[off], codes[kerb] = 1, 2
    codes[on_low], codes[on_kerb] = 3, 4
    return dict(blocked=bool(i.size), drop_mm=drop, off_path=int(off_path.sum()),
                support_off=int(on_low.sum()), support_kerb=int(on_kerb.sum()),
                off_band=int((band & off).sum()), kerb_band=int((band & kerb).sum()),
                bounds_mm=bounds, mask=[row.tobytes().decode("ascii") for row in codes + ord("0")])


def interior(corners, x, y, inset):
    """Маска внутри выпуклого контура UCS с отступом от его сторон."""
    if len(corners) != 4 or any(p is None for p in corners):
        return None
    hull = np.asarray([corners[k][:2] for k in (0, 1, 3, 2)], float)
    if not np.isfinite(hull).all():
        return None
    edges = np.roll(hull, -1, axis=0) - hull
    allowed = np.ones_like(x, bool)
    for (a, b), (dx, dy), (ex, ey) in zip(hull, edges, np.roll(edges, -1, axis=0)):
        if dx*ey <= dy*ex:
            return None
        allowed &= (dx*(y-b) - dy*(x-a)) > inset*math.hypot(dx, dy)
    return allowed


def connected(H, pairs):
    """Пустые кадры не дают данных. Все остальные должны быть связаны перекрытиями."""
    active = {i for i, h in enumerate(H) if np.isfinite(h).any()}
    if len(active) < 2:
        return False
    seen = {min(active)}
    while True:
        before = len(seen)
        for a, b, _, _ in pairs:
            if a in seen or b in seen:
                seen.update((a, b))
        if before == len(seen):
            return seen == active


def shift_trend(xy, shifts, limit):
    """Diagnostic only. Estimate reproducibility of frame shifts across XY, never correct a map."""
    p = np.asarray(xy, float)
    z = np.asarray(shifts, float)
    if len(z) < 5 or p.shape != (len(z), 2) or not np.isfinite(p).all() or not np.isfinite(z).all():
        return None
    x = p - p.mean(axis=0)
    # An almost straight line of shots cannot resolve both slopes.
    if np.linalg.svd(x, compute_uv=False)[-1] / math.sqrt(len(z)) < 10.:
        return None
    a = np.linalg.lstsq(x, z - z.mean(), rcond=None)[0]
    residual = float(np.max(np.abs(z - z.mean() - x @ a)))
    return dict(x_per_100_mm=round(float(a[0]*100), 3), y_per_100_mm=round(float(a[1]*100), 3),
                angle_deg=round(math.degrees(math.atan(float(np.linalg.norm(a)))), 3),
                max_residual_mm=round(residual, 4), systematic=bool(residual <= limit))


def stitch_report(heights, offsets, conflicts, xs, ys, limit):
    """Contributors to *all* disputed nodes. The worst pair alone may not be at fault."""
    report = dict(limit_mm=limit, offsets_mm=[round(float(d), 5) for d in offsets],
                  participants=[], pairs=[], pair_count=0, peak_mm=None, worst=None)
    if not conflicts.any():
        return report
    z = np.stack([h[conflicts] + d for h, d in zip(heights, offsets)])
    report["participants"] = np.flatnonzero(np.isfinite(z).any(axis=1)).tolist()
    # Assign each node once to the pair producing its full post-stitch spread.
    low, high = np.nanargmin(z, axis=0), np.nanargmax(z, axis=0)
    k = np.arange(len(low))
    spread = z[high, k] - z[low, k]
    worst = int(spread.argmax())
    row, col = np.nonzero(conflicts)
    a, b = int(low[worst]), int(high[worst])
    report.update(peak_mm=float(spread[worst]),
                  worst=dict(x=float(xs[col[worst]]), y=float(ys[row[worst]]), frames=[a, b],
                             heights_mm=[float(z[a, worst]), float(z[b, worst])]))
    pairs = {}
    for i, j, d in zip(low.tolist(), high.tolist(), spread.tolist()):
        key = (min(i, j), max(i, j))
        pair = pairs.setdefault(key, dict(frames=list(key), nodes=0, peak_mm=0.))
        pair["nodes"] += 1
        pair["peak_mm"] = max(pair["peak_mm"], d)
    report["pairs"] = sorted(pairs.values(), key=lambda p: (-p["nodes"], -p["peak_mm"]))[:12]
    report["pair_count"] = len(pairs)
    return report


def zones(mask, xs, ys, limit=12):
    """Центры крупнейших 8-связных зон информационно. Для плана берётся вся маска."""
    todo = mask.copy()
    out = []
    for j, i in zip(*np.nonzero(mask)):
        if not todo[j, i]:
            continue
        todo[j, i] = False
        queue = [(j, i)]
        x = y = 0.
        for r, c in queue:
            x += xs[c]
            y += ys[r]
            for v in range(max(0, r-1), min(len(ys), r+2)):
                for u in range(max(0, c-1), min(len(xs), c+2)):
                    if todo[v, u]:
                        todo[v, u] = False
                        queue.append((v, u))
        n = len(queue)
        out.append(dict(x=round(float(x/n), 2), y=round(float(y/n), 2), n=n))
    out.sort(key=lambda z: -z["n"])
    return out[:limit]


def cover(xs, ys, missing, known, size, bounds, previous, limit, *, distinct=False):
    """Жадный выбор центров по выигрышу на маске. Предсказание не заменяет измерения."""
    if not missing.any() or limit <= 0:
        return []
    xs, ys = np.asarray(xs), np.asarray(ys)
    # Центры в уже запланированном (для досъёмки — пройденном) прямоугольнике.
    lo, hi = bounds
    cx, cy = np.unique(np.clip(xs, lo[0], hi[0])), np.unique(np.clip(ys, lo[1], hi[1]))
    half = .45 * np.asarray(size)
    left, right = np.searchsorted(xs, cx - half[0]), np.searchsorted(xs, cx + half[0], side="right")
    bottom = np.searchsorted(ys, cy - half[1])[:, None]
    top = np.searchsorted(ys, cy + half[1], side="right")[:, None]

    def count(mask):
        # Число нужных узлов в каждом окне без матрицы «все центры × все узлы».
        t = np.pad(mask, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        return t[top, right] - t[top, left] - t[bottom, right] + t[bottom, left]

    missing = missing.copy()
    viable = count(known) >= 5 if known is not None else np.ones((len(cy), len(cx)), bool)
    old = np.zeros_like(viable)
    for x, y in previous:
        old |= (cx - x)**2 + (cy[:, None] - y)**2 < 9
    if distinct:
        viable &= ~old
    here = previous[-1]
    result = []
    for _ in range(limit):
        score = count(missing)*viable
        gain = score.max()
        if gain == 0:
            break
        # Пропуски ближе к центру кадра. При равном выигрыше предпочитаем
        # новый ракурс, при равном центрировании — короткий переезд.
        mx = count(missing * xs) / gain
        my = count(missing * ys[:, None]) / gain
        travel = (cx - here[0])**2 + (cy[:, None] - here[1])**2
        distance = (cx - mx)**2 + (cy[:, None] - my)**2 + .001 * travel
        distance[old] += distance.max() + 1
        distance[score != gain] = np.inf
        j, i = np.unravel_index(distance.argmin(), distance.shape)
        here = float(cx[i]), float(cy[j])
        result.append(here)
        if distinct:
            viable &= (cx - here[0])**2 + (cy[:, None] - here[1])**2 >= 9
        missing[bottom[j, 0]:top[j, 0], left[i]:right[i]] = False
    return result
